# 합성 전류의 해석 적분과 시간격자 수렴, 1D 파일과 표준 3D 과도 케이스를 함께 확인한다.
using Test
using NuriCore
using TOML
import NuriHeat3D as Heat
include("run_transient.jl")
using .ModuleHistory
using .ModuleHistory.TransientModule

const input_path = joinpath(@__DIR__, "drive4.toml")

function expected_current_A(t)
    if t <= 60
        return -12.0 * t / 60
    elseif t <= 240
        return -12.0
    elseif t <= 300
        return -12.0 * (300 - t) / 60
    end
    return 0.0
end

function check_contacts(calculation)
    transient = calculation.solution.transient
    indices = ModuleHistory.free_indices(transient.operator.space)
    for t in (0.0, 60.0, 240.0, 300.0, 600.0)
        index = only(findall(==(t), transient.times_s))
        row = calculation.history.rows[index]
        temperatures = transient.temperatures_K[index]
        sample = Heat.HeatSolution(transient.operator, temperatures[indices], temperatures,
            Heat.LinearSolveStats(0, 0.0, 0.0))
        # 1ᵀK(T-T냉각)로 얻은 열과 접촉면을 다시 적분한 두 방법을 대조한다.
        @test Heat.link_heat(sample) ≈ row.contact_W[1:4] atol=1e-7
        boundary, heat_W = Heat.boundary_heat(sample, t)
        @test -sum(boundary) ≈ row.cooling_W atol=1e-7
        @test heat_W ≈ row.input_W atol=1e-7
    end
end

function check_solution(calculation)
    run = calculation.run
    history = calculation.history
    rows = history.rows
    @test history.names == ["C01", "C02", "C03", "C04", "plate"]
    @test all(row -> isfinite(row.maximum_K), rows)
    @test all(row -> abs(sum(row.contact_W)) < 1e-7, rows)
    @test first(rows).maximum_K ≈ 298.15 atol=1e-9
    @test last(rows).input_W ≈ 0.0 atol=1e-12
    @test last(rows).input_J ≈ sum(values(run.energy_J)) atol=1e-7
    @test abs(last(rows).balance_J) < 0.001 * last(rows).input_J
    @test maximum(row -> abs(row.balance_J), rows) < 0.002 * last(rows).input_J
    @test 240 < history.hottest.time_s < 300
    @test 298.15 < last(rows).maximum_K < history.hottest.maximum_K
    @test argmax(history.hottest.peaks_K) == 3
    @test last(rows).cooling_W > 0.0
    @test history.film_W_K ≈ 0.064^2 * 350 rtol=1e-8
    heat_capacity = (4 * 0.024^2 * 0.048 * 2400 * 900 + 0.064^2 * 0.008 * 2700 * 900)
    @test history.capacity_J_K ≈ heat_capacity rtol=1e-8
    @test length(rows) == length(calculation.solution.transient.times_s)
    println("THERMAL ", calculation.solution.transient.time_step_s, " ", length(rows), " ",
        history.hottest.time_s, " ", history.hottest.maximum_K, " ", last(rows).maximum_K, " ",
        last(rows).balance_J, " ", maximum(row -> abs(row.balance_J), rows))
    flush(stdout)
end

function run_tests(out)
    if ispath(out)
        throw(ArgumentError("검증 결과용 새 폴더를 지정하세요."))
    end
    mkpath(out)
    original = NuriCore.load_case(input_path)
    layout = original.params["thermal_layout"]
    inertia = original.params["thermal_inertia"]
    before = deepcopy(original.params)
    @testset "발열에서 열량으로" begin
        for steps in (0, -1, 1.0, true, big(typemax(Int)) + 1)
            @test_throws ArgumentError transient_module_case(original, layout, inertia; substeps=steps)
        end
        @test_throws ArgumentError transient_module_case(original, layout, nothing)
        @test_throws ArgumentError TransientModule.thermal_load(Float64[], Float64[], 0.1)
        @test_throws ArgumentError TransientModule.heat_capacity(Dict(
            "cell_density_kg_m3" => 1e-200, "cell_specific_heat_J_kgK" => 1e-200), "cell")
        for key in keys(inertia)
            @test_throws ArgumentError transient_module_case(original, layout, merge(inertia, Dict(key => 0.0)))
        end
        @test_throws ArgumentError TransientModule.sample_spacing_s([1.0, 2.0])
        @test_throws ArgumentError TransientModule.sample_spacing_s([0.0, 1.0, 1.0])
        @test_throws ArgumentError TransientModule.sample_spacing_s([0.0, 1.0, 3.0])
        @test_throws ArgumentError TransientModule.thermal_load([0.0, 1.0], [1.0, Inf], 2.0)
        idle = TransientModule.thermal_load([0.0, 1.0], [0.0, 0.0], 2.0)
        @test idle["volumetric"] == 0.0
        @test !haskey(idle, "time_profile")
        signed = TransientModule.thermal_load([0.0, 1.0], [-2.0, 2.0], 0.5)
        @test signed["volumetric"] == 4.0
        @test signed["time_profile"]["factors"] == [-1.0, 1.0]
        exact_J = (180 + 2 * 60 / 3) * 12^2 * 0.034
        errors = Float64[]
        for steps in (120, 240, 480)
            source = deepcopy(original)
            source.params["simulation"]["n_steps"] = steps
            run = transient_module_case(source, layout, inertia)
            t = run.trace.time_s
            currents = expected_current_A.(t)
            for (i, name) in enumerate(("C01", "C02", "C03", "C04"))
                @test run.trace.current_A[name] ≈ currents atol=1e-7
                resistance = (0.006, 0.009, 0.012, 0.007)[i]
                @test run.trace.power_W[name] ≈ resistance .* currents.^2 atol=1e-7
                part = run.generated["part"][i]
                scale = part["source"]["volumetric"] * prod(layout["cell_size_m"])
                table = part["source"]["time_profile"]
                @test table["times"] == t
                @test table["factors"] .* scale ≈ run.trace.power_W[name] atol=1e-11
            end
            push!(errors, abs(sum(values(run.energy_J)) - exact_J))
        end
        orders = log2.(errors[1:2] ./ errors[2:3])
        @test all(order -> abs(order - 2) < 1e-6, orders)
        @test original.params == before
        println("POWER ", exact_J, " ", errors, " ", orders)
        flush(stdout)
    end

    @testset "3D 표준 파일, 전력과 온도 이력" begin
        series = Vector{Float64}[]
        for count in (2, 4, 8)
            folder = joinpath(out, "clock-$(count)")
            calculation = solve_history(input_path, folder; spacing_m=0.004, substeps=count)
            @test NuriCore.load_case(joinpath(folder, "case.toml")).solver == "heat3d_transient"
            @test_throws ArgumentError solve_history(input_path, folder)
            @test_throws ArgumentError write_history(folder, calculation.history)
            @test_throws ArgumentError write_transient_case(input_path, joinpath(folder, "case.toml"))
            check_solution(calculation)
            if count == 4
                check_contacts(calculation)
            end
            # 자동으로 더 저장한 극값 시각은 제외하고 1D가 기록한 공통 시각에서만 비교한다.
            points = [row.peaks_K[3] for row in calculation.history.rows if isinteger(row.time_s / 5)]
            @test length(points) == 121
            push!(series, points)
            GC.gc()
        end
        errors = [maximum(abs, series[i] - series[i + 1]) for i in 1:2]
        observed = log2(errors[1] / errors[2])
        println("TIME_ORDER ", errors, " ", observed)
        @test errors[2] < errors[1]
        @test errors[1] < 0.01
        flush(stdout)
    end

    @testset "회로와 별도 배치 파일, 전류를 끈 모듈" begin
        folder = joinpath(out, "idle")
        circuit_path = joinpath(out, "idle.toml")
        layout_path = joinpath(out, "inertia.toml")
        circuit = TOML.parsefile(input_path)
        package = Dict("thermal_layout" => pop!(circuit, "thermal_layout"),
            "thermal_inertia" => pop!(circuit, "thermal_inertia"))
        circuit["block"][2]["y_start"] .= 0.0
        circuit["block"][2]["y_end"] .= 0.0
        open(circuit_path, "w") do stream
            TOML.print(stream, circuit)
        end
        open(layout_path, "w") do stream
            TOML.print(stream, package)
        end
        @test_throws ArgumentError write_transient_case(circuit_path, joinpath(out, "bad.toml"))
        result = solve_history(circuit_path, folder; layout_file=layout_path)
        @test maximum(row -> abs(row.input_W), result.history.rows) < 1e-12
        @test maximum(row -> abs(row.maximum_K - 298.15), result.history.rows) < 1e-7
        @test maximum(row -> abs(row.stored_J), result.history.rows) < 1e-6
        @test maximum(row -> abs(row.cooling_J), result.history.rows) < 1e-6
        @test all(part -> !haskey(part["source"], "time_profile"), result.run.generated["part"])
        @test !isfile(joinpath(out, "bad.toml"))
    end

    @testset "내려받을 표본과 독립 접촉 적분" begin
        folder = joinpath(out, "display")
        calculation = solve_history(input_path, folder; spacing_m=0.002, substeps=4)
        check_solution(calculation)
        check_contacts(calculation)
        target = joinpath(folder, "field.csv")
        write_temperature_samples(target, calculation)
        @test countlines(target) == 1 + 5 * 9 * 9 * 13
        @test_throws ArgumentError write_temperature_samples(target, calculation)
        @test occursin("C03_contact_W", readline(joinpath(folder, "history.csv")))
    end
end

@testset "Nuri 1D 회로를 과도 열전도에 연결" begin
    run_tests(only(ARGS))
end
