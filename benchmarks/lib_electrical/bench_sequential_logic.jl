# 작업 305c: D Flip-Flop, D Latch, S-R Latch 모델 S1~S4을 기준해와 Simscape 기록에 비교한다.
module ElectricalSequentialLogicBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("sequential_logic_fixtures.jl")
using .ElectricalSequentialLogicFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 닫힌 식 기준해. rtol 1e-10에서 관측한 최대 오차 (보고서 305c)보다 큰 1e-8.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5
# Simscape는 시작 조건을 풀 때 출력 용량 전압을 부하가 걸린 값 (V_OL R_L/(R_L + R_out))으로 맞춘다. Nuri는 매개변수
# V_OL에서 시작하므로 t = 0 기록 한 점은 비교에서 뺀다 (312h, 다음 점부터 같다).

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_sequential_logic_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "305c Electrical D Flip-Flop·D Latch·S-R Latch S1~S4" begin
    for name in SEQUENTIAL_CASE_NAMES
        @testset "$name" begin
            case = SEQUENTIAL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = sequential_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = sequential_case_system(name)
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = sequential_relative_error(outputs, reference)
                @printf("ELECTRICAL_SEQUENTIAL_LOGIC %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = sequential_relative_error(outputs[:, 2:end], simscape[:, 2:end])
                    @printf("ELECTRICAL_SEQUENTIAL_LOGIC %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

# 312j: PC 탐침 40개 (D Flip-Flop Simscape 규칙). 기준해를 Simscape 기록 시각에서 비교하고 (처음 Q는 기록 값),
# Nuri는 같은 기준해에 1 µs 간격으로 비교한다.
# 뺀 기록 (docs/tasks/312j): rising_sine_new3 (1084 µs에 D 극값이 문턱을 1.6e-5 V 넘는데 Simscape는 사건을 놓침).
const PROBE_SKIPPED = ("rising_sine_new3",)

function probe_record(case)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312i_probe_dff_$(case.name).csv")
    lines = readlines(path)
    header = split(lines[1], ',')
    rows = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    column(name) = rows[findfirst(==(name), header), :]
    return column("t_s"), vcat(column("Q_V")', column("Qbar_V")')
end

@testset "312j Electrical D Flip-Flop Simscape 탐침" begin
    for case in FLIP_FLOP_PROBES
        if case.name in PROBE_SKIPPED
            continue
        end
        @testset "$(case.name)" begin
            times_s, record = probe_record(case)
            scale = get(case.parameters, :high_output_V, 5.0)
            reference = flip_flop_probe_outputs(case, times_s; start_V=record[1, 1])
            simscape_error = maximum(abs, reference .- record) / scale
            steps = round(Int, case.stop_s / 1e-6)
            grid = collect(range(0.0, case.stop_s; length=steps + 1))
            # 입력이 문턱을 1 µs 남짓만 넘는 경우가 있다 (falling_sine_new3, 1411 µs). 한 걸음 안에서 두 번 지나면
            # 사건을 놓치므로 최대 걸음을 0.5 µs로 둔다 (Simscape 기록도 최대 걸음 0.64 µs).
            method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12, maximum_step_s=0.5e-6)
            result = simulate(flip_flop_probe_system(case), method; t_end=case.stop_s, n_steps=steps)
            reference_error = maximum(abs, result.outputs["net"] .- flip_flop_probe_outputs(case, grid)) / scale
            @printf("ELECTRICAL_DFF_PROBE %s simscape=%.3e nuri=%.3e\n", case.name, simscape_error, reference_error)
            @test simscape_error <= SIMSCAPE_LIMIT
            @test reference_error <= REFERENCE_LIMIT
        end
    end
end

end
