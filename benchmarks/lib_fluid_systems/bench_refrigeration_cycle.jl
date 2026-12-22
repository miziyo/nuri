# 513a MATLAB R2026a의 정격 초기화. 열교환기 냉매측 네 비엔탈피, 외부 기체측
# 질량 유량과 정적 비엔탈피 차를 이용한 정격 열량·동력·유량을 상대 1e-7 이내로 대조한다.
module RefrigerationCycleComparison
using Test
using NuriCore: load_case, run_case
using NuriNetwork: SystemLevelRefrigerationCycle2P, cycle_compressor_point
using NuriSystem

function compare(k, solver)
    file = "simscape_lib_fluid_systems_refrigeration_cycle_$(lpad(k, 2, '0')).csv"
    lines = readlines(joinpath(dirname(@__DIR__), "data", file))
    row = parse.(Float64, split(only(lines[2:end]), ','))
    @test length(row) == 21
    @test all(isfinite, row)
    cooling, cop, mechanical, high, low, subcooling, superheat = row[1:7]
    cycle = SystemLevelRefrigerationCycle2P(; cooling_W=cooling, cooling_cop=cop,
        mechanical_efficiency=mechanical, condenser_Pa=high, evaporator_Pa=low,
        subcooling_K=subcooling, superheat_K=superheat)
    enthalpy_error = maximum(abs, (collect(cycle.enthalpies_J_kg) .- row[8:11]) ./ row[8:11])
    @test enthalpy_error < 1e-7

    # 기체측 정격 상태로 두 열량을 독립 산출한다. 축동력은 기계 손실을 포함한다.
    condenser = row[12] * (row[14] - row[13])
    evaporator = row[15] * (row[16] - row[17])
    shaft = (condenser - evaporator) / mechanical
    flow = evaporator / (row[8] - row[11])
    reference = [condenser, evaporator, shaft, flow]
    @test minimum(reference) > 0
    @test abs(flow * (row[9] - row[10]) / condenser - 1) < 1e-7

    example = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems",
        "system_level_refrigeration_cycle_2p.toml")
    case = load_case(example)
    net = only(case.params["block"])
    net["linear_solver"] = solver
    part = last(net["component"])
    part["Q_evap_nominal"] = cooling
    part["COP_nominal"] = cop
    part["comp_eta_m"] = mechanical
    part["p_cond_nominal"] = high
    part["p_evap_nominal"] = low
    part["delta_T_sub_nominal"] = subcooling
    part["delta_T_sup_nominal"] = superheat
    result = run_case(case)
    outputs = result.outputs["net"]
    @test size(outputs) == (4, 101)
    rating_error = maximum(abs, (outputs .- reference) ./ reference)
    @test rating_error < 1e-7
    # 정격값과 시각 0의 과도 포트 출력을 혼동하지 않도록 차이를 따로 출력한다.
    initial_gap = (outputs[1:3, 1] - row[18:20]) ./ row[18:20]
    println("CYCLE $solver $k enthalpy=$enthalpy_error rating=$rating_error initial_gap=$initial_gap")
end

@testset "513a 정격 냉동사이클과 Simscape 초기 조건" begin
    for k in 1:5, solver in ("dense", "sparse")
        compare(k, solver)
    end
end

# 압력과 흡입 엔탈피는 Simscape 측정 신호로 고정한다. 축동력, 유량, 토출
# 비엔탈피, 체적 효율은 독립 계산한다. 두 열량은 적분 간격 사이에서만 대조한다.
function compare_compressor(k)
    rated_file = "simscape_lib_fluid_systems_refrigeration_cycle_$(lpad(k, 2, '0')).csv"
    rated = readlines(joinpath(dirname(@__DIR__), "data", rated_file))
    row = parse.(Float64, split(only(rated[2:end]), ','))
    cooling, cop, mechanical, high, low, subcooling, superheat = row[1:7]
    cycle = SystemLevelRefrigerationCycle2P(; cooling_W=cooling, cooling_cop=cop,
        mechanical_efficiency=mechanical, condenser_Pa=high, evaporator_Pa=low,
        subcooling_K=subcooling, superheat_K=superheat)
    traces = Matrix{Float64}[]
    for level in 1:3
        file = "simscape_lib_fluid_systems_refrigeration_trace_$(lpad(k, 2, '0'))_$(level).csv"
        lines = readlines(joinpath(dirname(@__DIR__), "data", file))
        data = reduce(hcat, (parse.(Float64, split(line, ',')) for line in lines[2:end]))
        @test size(data) == (11, 101)
        @test all(isfinite, data)
        @test maximum(abs, data[1, :] - range(0.0, 0.001; length=101)) < 1e-13
        @test maximum(abs, data[5, :]) < 1e-10
        @test maximum(abs, data[2:4, 1] ./ row[18:20] .- 1) < 1e-7
        push!(traces, data)

        predicted = zeros(4, 101)
        for i in axes(data, 2)
            stage = cycle_compressor_point(cycle, data[9, i], data[10, i], data[7, i])
            predicted[1, i] = stage.shaft_W
            predicted[2, i] = stage.mass_flow_kg_s
            predicted[3, i] = stage.outlet_J_kg
            predicted[4, i] = stage.volumetric_efficiency
        end
        measured = data[[4, 6, 8, 11], :]
        errors = maximum(abs, predicted ./ measured .- 1; dims=2)
        for error in errors
            @test error < 1e-7
        end
        println("CYCLE $k grid=$level compressor_error=$(vec(errors))")
    end
    for i in 2:4
        scale = maximum(abs, traces[3][i, :])
        first_gap = maximum(abs, traces[1][i, :] - traces[2][i, :]) / scale
        second_gap = maximum(abs, traces[2][i, :] - traces[3][i, :]) / scale
        @test first_gap < 1e-7
        @test second_gap < 1e-7
        if min(first_gap, second_gap) > 0
            order = log2(first_gap / second_gap)
            println("CYCLE $k signal=$i grid_gaps=$first_gap,$second_gap apparent_order=$order")
        end
    end
end

@testset "513a 냉매 압축기 상태 대조" begin
    for k in 1:5
        compare_compressor(k)
    end
end

# 같은 입력에서 신호 경로와 해석해를 대조한다. 속도비만 정현파로 바꾸면
# 양정은 같고 동력과 유량은 속도비에 비례한다.
function compare_signals(solver)
    example = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems",
        "refrigeration_cycle_compressor.toml")
    case = load_case(example)
    blocks = case.params["block"]
    blocks[end]["linear_solver"] = solver
    delete!(blocks[4], "value")
    blocks[4]["type"] = "sine_wave"
    blocks[4]["amplitude"] = 0.25
    blocks[4]["bias"] = 1.0
    blocks[4]["frequency_SI"] = 1000.0
    blocks[4]["phase"] = 0.0
    result = run_case(case)
    outputs = result.outputs["net"]
    @test size(outputs) == (8, 101)
    expected = 1 .+ 0.25 .* sin.(2000π .* result.t)
    @test maximum(abs, outputs[5, :] ./ outputs[5, 1] - expected) < 1e-10
    @test maximum(abs, outputs[6, :] ./ outputs[6, 1] - expected) < 1e-10
    @test maximum(abs, outputs[7, :] ./ outputs[7, 1] .- 1) < 1e-10
    @test maximum(abs, outputs[8, :] ./ outputs[8, 1] .- 1) < 1e-10
end

@testset "513a 압축기 속도 신호" begin
    for solver in ("dense", "sparse")
        compare_signals(solver)
    end
end
end
