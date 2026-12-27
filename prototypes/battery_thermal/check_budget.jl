# 1D 기록 간격의 사다리꼴 합과 실제 시간 적분기가 푼 에너지 방정식을 구별한다.
using Test
using TOML
using NuriCore
include("run_transient.jl")
using .ModuleHistory

# 첫 단계의 후진 오일러와 그 뒤 BDF2를 모든 물리량에 똑같이 적용한다.
# 열량의 변화는 ΔE₁ = Δt·P₁, ΔEₙ = (2Δt·Pₙ + ΔEₙ₋₁)/3이다.
function check_balance(rows)
    energy_J = 0.0
    change_J = 0.0
    gaps_J = Float64[]
    for i in 2:length(rows)
        dt = rows[i].time_s - rows[i - 1].time_s
        net_W = rows[i].input_W - rows[i].cooling_W
        if i == 2
            change_J = dt * net_W
        else
            change_J = (2.0 * dt * net_W + change_J) / 3.0
        end
        energy_J += change_J
        push!(gaps_J, energy_J - rows[i].stored_J)
    end
    return maximum(abs, gaps_J), last(gaps_J)
end

function examine_budget(source, layout_file, folder, substeps)
    mkdir(folder)
    target = joinpath(folder, "standard.toml")
    history_input = ModuleHistory.TransientModule.write_transient_case(source, target; layout_file, spacing_m=0.004, substeps)
    model = TOML.parsefile(target)
    model["time"]["save_every"] = 1
    full = joinpath(folder, "all_steps.toml")
    open(full, "w") do stream
        TOML.print(stream, model; sorted=true)
    end
    solution = NuriCore.run_case(NuriCore.load_case(full))
    history = module_history(history_input, solution)
    rows = history.rows
    @test length(rows) == 60 * substeps + 1
    @test all(diff(getproperty.(rows, :time_s)) .== 10.0 / substeps)
    @test last(rows).input_J ≈ 1524.48
    max_gap, end_gap = check_balance(rows)
    simple_gap = last(rows).balance_J
    println("BUDGET ", substeps, " ", history.hottest.time_s, " ", history.hottest.maximum_K - 273.15,
        " ", simple_gap, " ", max_gap, " ", end_gap)
    flush(stdout)
    @test isfinite(max_gap)
    @test max_gap < abs(simple_gap)
    return simple_gap
end

function check_all(layout_file, output)
    source = joinpath(@__DIR__, "drive5.toml")
    mkdir(output)
    all_gaps = Float64[]
    for substeps in (2, 4, 8, 16)
        push!(all_gaps, examine_budget(source, layout_file, joinpath(output, string(substeps)), substeps))
        GC.gc()
    end
    @test all(diff(abs.(all_gaps)) .< 0.0)
    orders = log2.(abs.(all_gaps[1:end-1] ./ all_gaps[2:end]))
    println("시간 간격별 열량 차이의 관측 차수 ", orders)
end

if abspath(PROGRAM_FILE) == @__FILE__
    @testset "배치 수정 사례의 열수지" begin
        check_all(ARGS[1], ARGS[2])
    end
end
