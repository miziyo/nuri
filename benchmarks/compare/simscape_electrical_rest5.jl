# 작업 178: 3상 가지의 병렬 구조와 스테핑 전동기의 철손을 Simscape 기록과 비교한다. 회로는
# benchmarks/matlab/simscape_lib_electrical_rest5.m의 머리말에 있다.
#
# 사용: julia --project=. benchmarks/compare/simscape_electrical_rest5.jl
# 오차는 열마다 최대 차이를 기록의 최댓값으로 나눈 값이고 한계는 1e-5다. 합격 판정은 benchmarks/bench_remaining_blocks.jl이 한다. t는 두 번째 실행의 계산 시간 [s]다.
module SimscapeElectricalRest5

using DelimitedFiles
using NuriNetwork
using NuriODE: BDF, DormandPrince
using NuriSystem
using Printf

const LIMIT = 1e-5

function parallel_system(name)
    network = PhysicalNetwork()
    source = ThreePhaseVoltageSource(; line_voltage_rms_V=400, frequency_Hz=50, impedance=:series_rl, resistance_Ohm=0.5,
        inductance_H=2e-3, harmonic_orders=[5.0, 7.0], harmonic_ratios=[0.1, 0.05])
    add_component!(network, "source", source, "sa", "sb", "sc", "ground")
    add_component!(network, "current", ThreePhaseCurrentSensor(), "sa", "sb", "sc", "la", "lb", "lc")
    branch = (structure=endswith(name, "1") ? :parallel_RC : :parallel_LC, resistance_Ohm=20, inductance_H=0.05,
        capacitance_F=1e-4, capacitor_series_resistance_Ohm=0.1)
    if startswith(name, "R")
        add_component!(network, "rlc", RLCThreePhase(; branch...), "la", "lb", "lc", "na", "nb", "nc")
        add_component!(network, "neutral", GroundedNeutral(), "na", "nb", "nc")
    elseif startswith(name, "W")
        add_component!(network, "load", ThreePhaseLoad(; parameterization=:values, branch...), "la", "lb", "lc", "ground")
    else
        add_component!(network, "load", ThreePhaseLoad(; connection=:delta, parameterization=:values, branch...), "la", "lb", "lc")
        add_component!(network, "reference", DeltaReference(), "la", "lb", "lc")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function stepper_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    # (마디, 부호, 위상): 단극은 A−, B−에 반대 부호 전압을 준다.
    drives = [("a", 1, pi / 2), ("b", 1, 0.0)]
    if name == "U1"
        append!(drives, [("am", -1, pi / 2), ("bm", -1, 0.0)])
    end
    for (node, sign, phase_rad) in drives
        add_component!(network, "source_$node", ControlledVoltageSource(), "s_$node", "ground")
        add_component!(network, "current_$node", CurrentSensor(), "s_$node", node)
        add_block!(system, "drive_$node", SineWave(; amplitude=3 * sign, frequency_Hz=10, phase_rad))
    end
    if name == "U1"
        add_component!(network, "motor", UnipolarStepperMotor(; magnetizing_resistance_Ohm=20), "a", "ground", "am", "b", "ground",
            "bm", "ground", "r")
    else
        add_component!(network, "motor", StepperMotor(; magnetizing_resistance_Ohm=20), "a", "ground", "b", "ground", "ground", "r")
    end
    add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=1e-3), "r", "ground")
    add_component!(network, "speed", RotationalMotionSensor(), "r", "ground")
    add_block!(system, "net", NetworkBlock(network))
    for (k, drive) in enumerate(drives)
        connect!(system, ("drive_$(drive[1])", 1), ("net", k))
    end
    return system
end

# (기록 이름, 시스템, 회로망 출력에서 비교할 행)
cases() = [[("three_phase_parallel_$name", parallel_system(name), 1:3) for name in ("W1", "W2", "R1", "R2", "D2")];
    [("stepper_core_loss_B1", stepper_system("B1"), 1:3), ("stepper_core_loss_U1", stepper_system("U1"), [1, 2, 5])]]

const METHODS = (("DOPRI5", DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))

function compare_case(name, system, rows, method)
    data = Float64.(readdlm(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_$name.csv"), ','; skipstart=1))
    options = (t_end=data[end, 1], n_steps=size(data, 1) - 1)
    simulate(system, method; options...)
    seconds = @elapsed result = simulate(system, method; options...)
    outputs = result.outputs["net"][rows, :]
    error = maximum(maximum(abs, outputs[k, :] .- data[:, k + 1]) / maximum(abs, data[:, k + 1]) for k in axes(outputs, 1))
    return (; error, seconds)
end

function run()
    for (name, system, rows) in cases()
        for (label, method) in METHODS
            result = compare_case(name, system, rows, method)
            @printf("%-24s %-6s %s %.2e t=%.4f\n", name, label, result.error <= LIMIT ? "pass" : "DIFF", result.error, result.seconds)
        end
    end
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    SimscapeElectricalRest5.run()
end
