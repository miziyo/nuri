# 약한 허용 오차부터 엄격한 허용 오차까지 전기 회로의 자체 기준해 및 Simscape 차이를 검사한다.
module ElectricalNetworkBenchmark

using Printf
using Test
using NuriNetwork
using NuriSystem

include("electrical_network_fixtures.jl")
using .ElectricalNetworkFixtures

const DATA = joinpath(@__DIR__, "data")
const TOLERANCES = (1e-6, 1e-8, 1e-10)

# B1: C21 이상은 BigFloat 닫힌 해, 구간 선형은 DOP853, 지수 모델은 DOP853과 Radau 비교로 검증했다.
# 정류기의 DOP853과 Radau 기준해 차이는 1.3e-12 V다. 한계는 017b B1의 시제품 관측값을 바탕으로 정했다.
# B2: 같은 격자의 Simscape R2026a 결과와 비교한다. 한계에 자체 기준해와 Simscape의 차이를 포함한다.
const DIODE_CASES = (
    (name="c21_ideal", build=() -> c21_network(ideal_diode()), t_end=500e-6, n_steps=5000,
        reference="electrical_c21_ideal_reference.csv", events=150,
        event_file="electrical_c21_ideal_events.csv", event_column=2, simscape=nothing,
        explicit=(3e-6, 4e-8, 3e-10), implicit=(2e-5, 4e-7, 9e-9), simscape_limit=nothing),
    (name="c21_pwl", build=() -> c21_network(PiecewiseLinearDiode(;
        forward_voltage_V=0.01, on_resistance_Ohm=5, off_conductance_S=1e-6)), t_end=500e-6, n_steps=5000,
        reference="electrical_c21_pwl_reference.csv", events=150,
        event_file="electrical_c21_pwl_switches.csv", event_column=1, simscape="simscape_electrical_c21_pwl.csv",
        explicit=(3e-6, 2e-8, 2e-10), implicit=(3e-5, 8e-7, 2e-8), simscape_limit=(3e-10, 2e-8)),
    (name="c21_shockley", build=() -> c21_network(c21_shockley()), t_end=500e-6, n_steps=5000,
        reference="electrical_c21_shockley_full_reference.csv", events=0,
        event_file=nothing, event_column=1, simscape="simscape_electrical_c21_shockley.csv",
        explicit=(3e-6, 2e-8, 2e-10), implicit=(8e-5, 2e-6, 5e-8), simscape_limit=(5e-10, 5e-8)),
    (name="c21_cutoff", build=() -> c21_network(c21_shockley(; cutoff=true)), t_end=500e-6, n_steps=5000,
        reference="electrical_c21_shockley_cutoff_reference.csv", events=149,
        event_file="electrical_c21_shockley_cutoff_kinks.csv", event_column=1, simscape=nothing,
        explicit=(4e-6, 4e-8, 3e-10), implicit=(1e-4, 2e-6, 5e-8), simscape_limit=nothing),
    (name="rectifier", build=rectifier_network, t_end=40e-3, n_steps=4000,
        reference="electrical_rectifier_reference.csv", events=0,
        event_file=nothing, event_column=1, simscape="simscape_electrical_rectifier.csv",
        explicit=(6e-6, 2e-7, 2e-9), implicit=(3e-5, 4e-7, 4e-9), simscape_limit=(4e-7, 4e-7)),
)

function diode_benchmarks(problem)
    system = circuit_system(problem.build())
    output_count = n_outputs(only(system.blocks))
    columns = 2:(output_count + 1)
    reference = read_electrical_columns(joinpath(DATA, problem.reference), columns)
    simscape = problem.simscape === nothing ? nothing : read_electrical_columns(joinpath(DATA, problem.simscape), columns)
    times_s = problem.event_file === nothing ? nothing :
        vec(read_electrical_columns(joinpath(DATA, problem.event_file), (problem.event_column,)))
    for (name, method_type) in ELECTRICAL_METHODS
        limits = name == "dopri5" ? problem.explicit : problem.implicit
        for (i, rtol) in enumerate(TOLERANCES)
            result = simulate(system, electrical_method(method_type, rtol); problem.t_end, problem.n_steps)
            values = result.outputs["circuit"]
            relative = electrical_relative_error(values, reference)
            count = length(result.events)
            @test relative <= limits[i]
            @test count == problem.events
            @printf("ELECTRICAL B1 %s %s rtol=%.0e relative=%.9e events=%d",
                problem.name, name, rtol, relative, count)
            if rtol == 1e-10 && times_s !== nothing
                # 사건 시각 차이는 보고값이며 수치 판정에 넣지 않는다.
                event_error_s = count == length(times_s) ? maximum(abs, event_times(result, "circuit") - times_s) : NaN
                @printf(" event_error_s=%.9e", event_error_s)
            end
            println()
            if rtol == 1e-10 && simscape !== nothing
                difference = electrical_relative_error(values, simscape)
                limit = name == "dopri5" ? problem.simscape_limit[1] : problem.simscape_limit[2]
                @test difference <= limit
                @printf("ELECTRICAL B2 %s %s rtol=%.0e relative=%.9e events=%d\n",
                    problem.name, name, rtol, difference, count)
            end
        end
    end
end

function component_benchmarks(case_number)
    system, t_end, exact = component_case(Val(case_number))
    times = range(0.0, t_end; length=101)
    reference = reduce(hcat, map(exact, times))
    simscape = read_electrical_columns(joinpath(DATA, "simscape_components_E$case_number.csv"), (2, 3))
    # B3: E1~E7의 기준은 017b의 해석해다. Simscape CSV는 ode15s 1e-10, 동일한 기록 101개다.
    for (name, method_type) in ELECTRICAL_METHODS, rtol in (1e-6, 1e-10)
        result = simulate(system, electrical_method(method_type, rtol); t_end, n_steps=100)
        values = result.outputs["circuit"]
        relative = electrical_relative_error(values, reference)
        if name == "dopri5"
            limit = rtol == 1e-6 ? 1e-5 : 2e-9
        else
            limit = rtol == 1e-6 ? 3e-5 : 1e-8
        end
        @test relative <= limit
        @printf("ELECTRICAL B3 E%d %s rtol=%.0e relative=%.9e events=%d",
            case_number, name, rtol, relative, length(result.events))
        if rtol == 1e-10
            difference = electrical_relative_error(values, simscape)
            @test difference <= 1.5e-8
            @printf(" simscape=%.9e", difference)
        end
        println()
    end
end

@testset "전기 회로망 B1~B3" begin
    for problem in DIODE_CASES
        @testset "$(problem.name)" begin
            diode_benchmarks(problem)
        end
    end
    for case_number in 1:7
        @testset "E$case_number" begin
            component_benchmarks(case_number)
        end
    end
end

end
