# 작업 312k: Synchronous Machine Field Circuit 시험 모델과 기준해.
#
# 시험 모델 (PC Simscape 측정 field_alone_si, field_alone_pu와 같음): 블록 기본값, E_fd = 1.5 + 0.5 sin(2π·20 t)
# (SI면 V, pu면 pu), 부하 0.5 Ω + 0.1 H. 0.1 s, 1000 걸음. 출력: I_fd (SI면 A, pu면 pu), 계자 전압 [V], 전류 [A].
# 기준해: L di/dt = E_fd E_base − R i를 NuriODE DOPRI5 (rtol 1e-12)로 기록 점 사이마다 푼다.
module ElectricalFieldCircuitFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export FIELD_CASES, field_case_system, field_reference_outputs, field_relative_error

const FIELD_CASES = Dict("F1" => (unit=:si, record="field_alone_si"), "F2" => (unit=:pu, record="field_alone_pu"))
const LOAD_OHM = 0.5
const LOAD_H = 0.1

field_command(t) = 1.5 + 0.5 * sin(2pi * 20 * t)

function field_case_system(name)
    network = PhysicalNetwork()
    add_component!(network, "field", SynchronousMachineFieldCircuit(; unit=FIELD_CASES[name].unit), "p", "ground")
    add_component!(network, "load", Resistor(; resistance_Ohm=LOAD_OHM), "s", "m")
    add_component!(network, "coil", Inductor(; inductance_H=LOAD_H), "m", "ground")
    add_component!(network, "voltage", VoltageSensor(), "p", "ground")
    add_component!(network, "current", CurrentSensor(), "p", "s")
    system = BlockSystem()
    add_block!(system, "command", SineWave(; amplitude=0.5, bias=1.5, frequency_Hz=20))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("command", 1), ("net", 1))
    return system
end

function field_reference_outputs(name, times_s)
    # 기준값은 블록 코드와 따로 계산한다: E_base = R_fd S/(L_adu² I_base), I_base = 1300 A.
    if FIELD_CASES[name].unit == :si
        voltage_base, current_base = 1.0, 1.0
    else
        current_base = 1300.0
        voltage_base = 0.0006 * 555e6 / (1.66^2 * current_base)
    end
    rhs!(dx, x, t) = (dx[1] = (field_command(t) * voltage_base - LOAD_OHM * x[1]) / LOAD_H; nothing)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    values = zeros(3, length(times_s))
    x = [0.0]
    for (column, t) in enumerate(times_s)
        if column > 1
            x = solve_ode(ODEProblem(rhs!, x, (times_s[column - 1], t)), method).x[:, end]
        end
        values[:, column] = [x[1] / current_base, field_command(t) * voltage_base, x[1]]
    end
    return values
end

function field_relative_error(result, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = maximum(abs, reference[row, :])
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
