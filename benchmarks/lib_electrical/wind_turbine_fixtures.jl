# 작업 310y: Wind Turbine (Mechanical)의 시험 모델과 기준해를 만든다.
#
# 회로: 터빈 (반지름 40 m, 기본 C_p 표) 축 r → 토크 센서 → 발전기 대신 회전 감쇠 B_g → 접지. 바람 V = 11 + 3 sin(2π 0.05 t)
# [m/s], 날개 각 β = 4 + 4 sin(2π 0.1 t) [deg] (표 행 0, 3, 5, 10 사이를 지난다). 출력 [토크, 속도, 각]. 20 s, 기록 40 구간.
# - W1: 터빈 관성 없음, 축에 Inertia 3e6 kg·m² (처음 속도 1.2 rad/s), 터빈 감쇠 2e4, B_g 2.5e6 N·m·s/rad.
# - I1: 터빈 관성 2e6 kg·m² (처음 속도 0.8 rad/s), 감쇠 0, B_g 1.8e6 N·m·s/rad.
# 기준해는 블록 코드와 따로 쓴 식 J dω/dt = T_a(ω) − (B + B_g) ω를 NuriODE DOPRI5 rtol 1e-12로 기록 점 사이마다 푼 것이다.
# T_a는 문서 식 (λ_s, P_s)과 표 보간을 다시 썼다.
module ElectricalWindTurbineFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export TURBINE_CASE_NAMES, TURBINE_CASES, turbine_case_system, turbine_reference_outputs, turbine_relative_error

const TURBINE_CASE_NAMES = ("W1", "I1")
const TURBINE_CASES = Dict(name => (stop_s=20.0, steps=40) for name in TURBINE_CASE_NAMES)

const RADIUS_M = 40.0
const PARAMETERS = Dict(
    "W1" => (inertia=false, J=3e6, omega0=1.2, B=2e4, load=2.5e6),
    "I1" => (inertia=true, J=2e6, omega0=0.8, B=0.0, load=1.8e6))

wind_m_s(t) = 11 + 3 * sin(2pi * 0.05 * t)
pitch_deg(t) = 4 + 4 * sin(2pi * 0.1 * t)

function turbine_case_system(name)
    parameters = PARAMETERS[name]
    network = PhysicalNetwork()
    if parameters.inertia
        turbine = WindTurbineMechanical(; radius_m=RADIUS_M, include_inertia=true, inertia_kg_m2=parameters.J,
            damping_N_m_s_rad=parameters.B, initial_speed_rad_s=parameters.omega0)
    else
        turbine = WindTurbineMechanical(; radius_m=RADIUS_M, damping_N_m_s_rad=parameters.B)
        add_component!(network, "rotor", Inertia(; inertia_kg_m2=parameters.J, initial_velocity_rad_s=parameters.omega0),
            "r")
    end
    add_component!(network, "turbine", turbine, "r")
    add_component!(network, "torque", TorqueSensor(), "r", "l")
    add_component!(network, "generator", RotationalDamper(; damping_N_m_s_rad=parameters.load), "l", "ground")
    add_component!(network, "motion", RotationalMotionSensor(), "l", "ground")
    system = BlockSystem()
    add_block!(system, "wind", SineWave(; amplitude=3.0, bias=11.0, frequency_Hz=0.05))
    add_block!(system, "pitch", SineWave(; amplitude=4.0, bias=4.0, frequency_Hz=0.1))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("wind", 1), ("net", 1))
    connect!(system, ("pitch", 1), ("net", 2))
    return system
end

# 기본 표 (문서 β = 0 행과 β = 90 행 −0.01 사이 β 선형 보간)를 따로 만든다.
const PITCHES = [0.0, 3.0, 5.0, 10.0, 20.0, 90.0]
const RATIOS = [0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 15.0]
const FIRST_ROW = [0.0010, 0.0161, 0.1446, 0.3865, 0.5009, 0.4404, 0.2545, 0.0002, -0.1384]
table_value(row, column) = FIRST_ROW[column] + PITCHES[row] / 90 * (-0.01 - FIRST_ROW[column])

# 범위 밖은 끝 값으로 자른 뒤 구간 i와 무게 w.
function locate(points, x)
    clamped = min(max(x, points[1]), points[end])
    i = searchsortedlast(points, clamped)
    i = min(i, length(points) - 1)
    return i, (clamped - points[i]) / (points[i + 1] - points[i])
end

function power_coefficient(beta, ratio)
    i, wi = locate(PITCHES, beta)
    j, wj = locate(RATIOS, ratio)
    return (1 - wi) * (1 - wj) * table_value(i, j) + wi * (1 - wj) * table_value(i + 1, j) +
        (1 - wi) * wj * table_value(i, j + 1) + wi * wj * table_value(i + 1, j + 1)
end

function aero_torque(t, omega)
    V = wind_m_s(t)
    V2 = V^2 + 0.01^2
    ratio = RADIUS_M * omega * V / V2
    power = 0.5 * power_coefficient(pitch_deg(t), ratio) * 1.225 * pi * RADIUS_M^2 * V2^1.5
    return power / sqrt(omega^2 + 0.01^2)    # 바꿈 23
end

function turbine_reference_outputs(name, times_s)
    parameters = PARAMETERS[name]
    function rhs!(du, u, t)
        du[1] = (aero_torque(t, u[1]) - (parameters.B + parameters.load) * u[1]) / parameters.J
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

function turbine_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
