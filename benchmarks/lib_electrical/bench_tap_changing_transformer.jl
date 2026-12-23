# 작업 311t: Tap-Changing Transformer T1·T2를 기준해에 비교하고, 등가 회로 어드미턴스와 탭 논리를 Simscape 측정에 비교한다.
module ElectricalTapChangingTransformerBenchmark

using NuriNetwork
using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("tap_changing_transformer_fixtures.jl")
using .ElectricalTapChangingTransformerFixtures

# 사건 (탭 전환)이 있는 선형 회로망이다.
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 5.3e-11, BDF 1.9e-9다.
const REFERENCE_LIMITS = Dict("DOPRI5" => 1e-9, "BDF" => 1e-8)
# Simscape (R2026a) 단자 어드미턴스 (PC linmod, 탭 −5·0·+3, 1차·2차, 60·600 Hz)와 등가 회로의 차이는 8e-16 이하다.
const SIMSCAPE_LIMIT = 1e-12

data_path(name) = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_tap_changing_transformer_$(name).csv")

function simscape_admittance()
    records = Dict{Tuple{String, Float64}, Matrix{ComplexF64}}()
    for line in readlines(data_path("admittance"))[2:end]
        fields = split(line, ',')
        matrix = get!(records, (String(fields[1]), parse(Float64, fields[2])), zeros(ComplexF64, 4, 4))
        matrix[parse(Int, fields[3]), parse(Int, fields[4])] = parse(Float64, fields[5]) + im * parse(Float64, fields[6])
    end
    return records
end

# 탭 논리 기록: 사례마다 제어 계단 열 [(시각, 값)]과 탭이 바뀐 시각의 탭 [(시각, 탭)].
function simscape_logic()
    records = Dict{String, Dict{String, Vector{Tuple{Float64, Float64}}}}()
    for line in readlines(data_path("logic"))[2:end]
        fields = split(line, ',')
        events = get!(get!(records, String(fields[1]), Dict{String, Vector{Tuple{Float64, Float64}}}()),
            String(fields[2]), Tuple{Float64, Float64}[])
        push!(events, (parse(Float64, fields[3]), parse(Float64, fields[4])))
    end
    return records
end

# 블록의 감시 함수와 next_mode로 계단 입력을 다시 돈다. 감시 값이 0 이하에서 양으로 바뀌면 사건이다 (상승 교차).
function replay_taps(control, initial_tap)
    transformer = TapChangingTransformer(; change_per_tap_percent=4, initial_tap=initial_tap)
    mode = NuriNetwork.initial_mode(transformer)
    guard(value) = (value - transformer.control_threshold, -transformer.control_threshold - value)
    taps = [(control[1][1], Float64(initial_tap))]
    previous = guard(control[1][2])
    for (time_s, value) in control[2:end]
        current = guard(value)
        for k in 1:2
            if previous[k] <= 0 < current[k]
                mode = NuriNetwork.next_mode(transformer, mode, k)
            end
        end
        tap = mode + transformer.minimum_tap
        if tap != taps[end][2]
            push!(taps, (time_s, Float64(tap)))
        end
        previous = current
    end
    return taps
end

@testset "311t Electrical Tap-Changing Transformer" begin
    @testset "Simscape 단자 어드미턴스" begin
        for ((name, frequency_Hz), measured) in simscape_admittance()
            side = startswith(name, "primary") ? :primary : :secondary
            tap = parse(Int, split(name, "tap")[2])
            error = maximum(abs, tap_changing_admittance(side, tap, frequency_Hz) - measured) / maximum(abs, measured)
            @printf("ELECTRICAL_TAP_CHANGING_TRANSFORMER %s %g Hz simscape=%.3e\n", name, frequency_Hz, error)
            @test error <= SIMSCAPE_LIMIT
        end
    end
    @testset "Simscape 탭 논리" begin
        for (name, events) in simscape_logic()
            initial_tap = Int(events["tap"][1][2])
            @test replay_taps(events["control"], initial_tap) == events["tap"]
        end
    end
    for name in TAP_CHANGING_CASE_NAMES
        @testset "$name" begin
            case = TAP_CHANGING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = tap_changing_reference_outputs(name, times_s)
            system = tap_changing_case_system(name)
            # 회로망 출력은 [1차 전원 전류, 2차 전압]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                reference_error = tap_changing_relative_error(result.outputs["net"], reference)
                @printf("ELECTRICAL_TAP_CHANGING_TRANSFORMER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
            end
        end
    end
end

end
