# 작업 310s: Machine Mechanical Power의 시험 모델과 기준해를 만든다.
#
# 회로망: 블록의 R은 토크 센서를 거쳐 부하 감쇠기 (B_L, R–접지)와 회전 운동 센서에 잇고, C는 접지다. 입력 전력은
# SineWave 블록 P(t) = P_0 + P_1 sin(2π f t)다. 출력은 [축 토크 (센서), 속도, 각]이다. 5 s, 기록 50 구간.
# 정격 100 kVA, 50 Hz, 극쌍 2 (ω_base = 50π rad/s, T_base = 636.6 N·m), 최대 토크 비 2.
#
# 기준해는 블록 코드와 따로 쓴 식 J dω/dt = T_m(P, ω) − (D + B_L) ω, dθ/dt = ω를 NuriODE DOPRI5 (rtol 1e-12)로 푼다.
# 축 토크 (센서, 부하 쪽으로) = B_L ω다.
# - G1: 발전기 관례, SI 입력 P = 5e4 + 2e4 sin(π t) W, 관성 상수 H 1 s, D_pu 0.01, 처음 전기 주파수 50 Hz. B_L 3.
# - M1: 전동기 관례, pu 입력 P = −0.4 + 0.1 sin(π t) pu (음수 = 기계가 전력을 받음), 실제 J 5 kg m², SI D 0.1,
#       처음 기계 주파수 20 Hz. B_L 2.
# - L1: 발전기 관례, P = 8e4 W, H 0.5 s, 처음 기계 주파수 2 Hz (P/ω가 최대 토크를 넘어 잘린 뒤 풀린다). B_L 4.
module ElectricalMachineMechanicalPowerFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export MACHINE_POWER_CASE_NAMES, MACHINE_POWER_CASES, machine_power_case_system, machine_power_reference_outputs,
    machine_power_relative_error

const MACHINE_POWER_CASE_NAMES = ("G1", "M1", "L1")
const MACHINE_POWER_CASES = Dict(name => (stop_s=5.0, steps=50) for name in MACHINE_POWER_CASE_NAMES)

const RATED_VA = 1e5
const RATED_HZ = 50.0
const POLE_PAIRS = 2
const BASE_SPEED = 2pi * RATED_HZ / POLE_PAIRS
const BASE_TORQUE = RATED_VA / BASE_SPEED

const PARAMETERS = Dict(
    "G1" => (keywords=(; convention=:generator, inertia=:constant, inertia_constant_s=1.0, damping=:per_unit,
        damping_pu=0.01, initialization=:electrical, initial_electrical_frequency_Hz=50.0), bias=5e4, amplitude=2e4,
        load=3.0, J=2 * 1.0 * RATED_VA / BASE_SPEED^2, D=0.01 * BASE_TORQUE / BASE_SPEED, omega0=BASE_SPEED, sign=1.0,
        scale=1.0),
    "M1" => (keywords=(; convention=:motor, input_unit=:per_unit, inertia=:actual, inertia_kg_m2=5.0, damping=:si,
        damping_N_m_s_rad=0.1, initialization=:mechanical, initial_mechanical_frequency_Hz=20.0), bias=-0.4,
        amplitude=0.1, load=2.0, J=5.0, D=0.1, omega0=2pi * 20, sign=-1.0, scale=RATED_VA),
    "L1" => (keywords=(; convention=:generator, inertia=:constant, inertia_constant_s=0.5, damping=:per_unit,
        damping_pu=0.01, initialization=:mechanical, initial_mechanical_frequency_Hz=2.0), bias=8e4, amplitude=0.0,
        load=4.0, J=2 * 0.5 * RATED_VA / BASE_SPEED^2, D=0.01 * BASE_TORQUE / BASE_SPEED, omega0=2pi * 2, sign=1.0,
        scale=1.0))

function machine_power_case_system(name)
    parameters = PARAMETERS[name]
    network = PhysicalNetwork()
    machine = MachineMechanicalPower(; rated_power_VA=RATED_VA, rated_frequency_Hz=RATED_HZ, pole_pairs=POLE_PAIRS,
        peak_torque_ratio=2, parameters.keywords...)
    add_component!(network, "machine", machine, "r", "ground")
    add_component!(network, "torque", TorqueSensor(), "r", "l")
    add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=parameters.load), "l", "ground")
    add_component!(network, "motion", RotationalMotionSensor(), "l", "ground")
    system = BlockSystem()
    add_block!(system, "power", SineWave(; amplitude=parameters.amplitude, bias=parameters.bias, frequency_Hz=0.5))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("power", 1), ("net", 1))
    return system
end

# 문서 식: T_m = s P/ω, |P/ω| ≥ T_pk이면 s T_pk sign(P) sign(ω).
function applied_torque(parameters, power_W, omega)
    if power_W < 0
        return 0.0    # 바꿈 22: 음수 전력에서는 토크가 0이다.
    end
    peak = 2 * BASE_TORQUE
    if abs(power_W / omega) >= peak
        return parameters.sign * peak * sign(power_W) * sign(omega)
    end
    return parameters.sign * power_W / omega
end

function machine_power_reference_outputs(name, times_s)
    parameters = PARAMETERS[name]
    function rhs!(du, u, t)
        power_W = parameters.scale * (parameters.bias + parameters.amplitude * sin(pi * t))
        du[1] = (applied_torque(parameters, power_W, u[1]) - (parameters.D + parameters.load) * u[1]) / parameters.J
        du[2] = u[1]
        return nothing
    end
    state = [parameters.omega0, 0.0]
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    values = zeros(3, length(times_s))
    values[:, 1] = [parameters.load * state[1], state[1], state[2]]
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values[:, k] = [parameters.load * state[1], state[1], state[2]]
    end
    return values
end

function machine_power_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
