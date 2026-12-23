# 작업 176: 앞의 묶음에 없던 시험 모델과 블록을 Simscape 기록과 비교한다.
#
# 사용: julia --project=. benchmarks/compare/simscape_remaining.jl
# 기록은 benchmarks/data/simscape_lib_<사례>.csv다 (benchmarks/matlab/simscape_lib_remaining.m이 만든다).
# 오차는 열마다 최대 차이를 기록의 최댓값으로 나눈 값이고, 한계는 1e-5다. t는 두 번째 실행의 계산 시간 [s]다.
# 합격 판정은 benchmarks/bench_remaining_blocks.jl이 한다. 저장소에는 맞는 사례의 기록만 있고, 다른 사례의 기록은
# 브랜치 claude/project-thread-3vghyk에 있다 (docs/problems/176-pc-remaining-comparison.md).
module SimscapeRemaining

using DelimitedFiles
using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf

include(joinpath(@__DIR__, "..", "lib_electrical", "three_phase_fixtures.jl"))
using .ElectricalThreePhaseFixtures: three_phase_case_system

const LIMIT = 1e-5

function network_system(network, sources)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (k, source) in enumerate(sources)
        add_block!(system, "u$k", source)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

# 크기가 다른 세 상 전압 → 전류계 → 직렬 RL → Neutral Port → 5 Ω → 접지. 출력 [i_a, i_b, i_c, 중성점 전압].
function neutral_port_system()
    network = PhysicalNetwork()
    add_component!(network, "source", ControlledThreePhaseSource(), "sa", "sb", "sc", "ground")
    add_component!(network, "current", ThreePhaseCurrentSensor(), "sa", "sb", "sc", "la", "lb", "lc")
    rlc = RLCThreePhase(; structure=:series_RL, resistance_Ohm=10, inductance_H=0.02)
    add_component!(network, "rlc", rlc, "la", "lb", "lc", "na", "nb", "nc")
    add_component!(network, "neutral", NeutralPort(), "na", "nb", "nc", "n")
    add_component!(network, "resistor", Resistor(; resistance_Ohm=5), "n", "ground")
    add_component!(network, "voltage", VoltageSensor(), "n", "ground")
    phases = (0.0, -2pi / 3, 2pi / 3)
    sources = [SineWave(; amplitude, frequency_Hz=50, phase_rad) for (amplitude, phase_rad) in zip((100, 60, 30), phases)]
    return network_system(network, sources)
end

function reference_system(name)
    network = PhysicalNetwork()
    bias_Pa = 2e5
    if name == "G1"
        add_component!(network, "reservoir", ReservoirG(; pressure_input=true), "a")
        add_component!(network, "sensor", PressureTemperatureSensorG(; reference=:difference, temperature=true), "a", "ground")
    elseif name == "MA1"
        add_component!(network, "fluid", MoistAirPropertiesMA(), "a")
        add_component!(network, "reservoir", ReservoirMA(; pressure_input=true), "a")
        add_component!(network, "sensor", PressureTemperatureSensorMA(; reference=:difference, temperature=true), "a", "ground")
    else
        add_component!(network, "fluid", TwoPhaseFluidProperties2P(), "a")
        add_component!(network, "reservoir", Reservoir2P(), "r")
        add_component!(network, "source", PressureSource2P(), "r", "a")
        add_component!(network, "sensor", PressureInternalEnergySensor2P(; reference=:difference, internal_energy=true), "a",
            "ground")
        bias_Pa -= 101325
    end
    return network_system(network, [SineWave(; amplitude=5e4, bias=bias_Pa, frequency_Hz=1, phase_rad=0.3)])
end

function actuator_system(name)
    network = PhysicalNetwork()
    if name == "PA1" || name == "PA2"
        add_component!(network, "actuator", ProportionalValveActuator())
        amplitude = name == "PA1" ? 8.0 : 14.0
        return network_system(network, [SineWave(; amplitude, frequency_Hz=2)])
    end
    orientation = name == "FF1" ? :positive : :negative
    bias_m = name == "FF1" ? 2e-3 : -2e-3
    add_component!(network, "inlet", ReservoirIL(), "tank")
    add_component!(network, "flow", FlowRateSourceIL(), "tank", "a")
    add_component!(network, "force", SpoolOrificeFlowForceIL(; opening_orientation=orientation), "a", "b")
    add_component!(network, "outlet", ReservoirIL(), "b")
    return network_system(network, [SineWave(; amplitude=0.4, bias=0.1, frequency_Hz=1, phase_rad=0.3),
        SineWave(; amplitude=2.5e-3, bias=bias_m, frequency_Hz=1.7, phase_rad=0.5)])
end

# (기록 이름, 시스템, 출력 배율). 2상 내부 에너지 기록은 kJ/kg다.
function cases()
    list = Any[("electrical_three_phase_T$k", three_phase_case_system("T$k"), ones(3)) for k in 1:6]
    push!(list, ("electrical_three_phase_N1", neutral_port_system(), ones(4)))
    push!(list, ("absolute_reference_G1", reference_system("G1"), ones(2)))
    push!(list, ("absolute_reference_MA1", reference_system("MA1"), ones(2)))
    push!(list, ("absolute_reference_P1", reference_system("P1"), [1.0, 1e-3]))
    for name in ("FF1", "FF2", "PA1", "PA2")
        push!(list, ("valve_actuators_$name", actuator_system(name), [1.0]))
    end
    return list
end

record_path(name) = joinpath(@__DIR__, "..", "data", "simscape_lib_$name.csv")

function compare_case(name, system, factors)
    data = Float64.(readdlm(record_path(name), ','; skipstart=1))
    method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
    t_end = data[end, 1]
    n_steps = size(data, 1) - 1
    simulate(system, method; t_end, n_steps)
    seconds = @elapsed result = simulate(system, method; t_end, n_steps)
    outputs = factors .* result.outputs["net"]
    errors = [maximum(abs, outputs[k, :] .- data[:, k + 1]) / max(maximum(abs, data[:, k + 1]), 1e-30) for k in axes(outputs, 1)]
    return (; errors, outputs, data, seconds)
end

function run()
    for (name, system, factors) in cases()
        if !isfile(record_path(name))
            println(rpad(name, 29), "기록 없음")
            continue
        end
        try
            result = compare_case(name, system, factors)
            verdict = maximum(result.errors) <= LIMIT ? "pass" : "DIFF"
            @printf("%-28s %s %.2e t=%.4f %s\n", name, verdict, maximum(result.errors), result.seconds,
                join([@sprintf("%.1e", value) for value in result.errors], " "))
        catch problem
            println(rpad(name, 29), "ERROR ", first(sprint(showerror, problem), 250))
        end
        flush(stdout)
    end
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    SimscapeRemaining.run()
end
