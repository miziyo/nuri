# 작업 311b: Solenoid의 시험 모델과 기준해를 만든다.
#
# 회로: 사인 전압원 v = a (1 − cos 2π f t)/2 → 전류 센서 → 솔레노이드 + (− 접지). C 접지.
# - P1: 문서 기본값 (질량 0.05 kg, 여자 때 R이 C로), a = 50 V, f = 5 Hz. 끌려 들어가 x = 0 멈춤에 닿는다.
#       R 자유. 0.2 s, 기록 40 구간.
# - Z1: 질량 0, R이 C에서 멀어짐, 최대 행정 6 mm, a = 30 V, f = 10 Hz. R에 바깥 질량 0.02 kg과 감쇠 2 N·s/m.
#       0.1 s, 기록 40 구간.
# 출력 [전류, R 속도, R 위치]. 기준해는 블록 코드와 따로 쓴 행정 좌표 식 (α, β는 두 측정점에서 다시 풂)을 NuriODE
# DOPRI5 rtol 1e-12로 기록 점 사이마다 푼 것이다.
module ElectricalSolenoidFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SOLENOID_CASE_NAMES, SOLENOID_CASES, solenoid_case_system, solenoid_reference_outputs, solenoid_relative_error

const SOLENOID_CASE_NAMES = ("P1", "Z1")
const SOLENOID_CASES = Dict("P1" => (stop_s=0.2, steps=40), "Z1" => (stop_s=0.1, steps=40))

const PARAMETERS = Dict(
    "P1" => (keywords=(;), amplitude=50.0, frequency=5.0, load_mass=0.0, load_damping=0.0, sign=1.0, mass=0.05,
        x_max=Inf),
    "Z1" => (keywords=(; direction=:away, plunger_mass_kg=0, maximum_stroke_m=6e-3), amplitude=30.0, frequency=10.0,
        load_mass=0.02, load_damping=2.0, sign=-1.0, mass=0.0, x_max=6e-3))

function solenoid_case_system(name)
    parameters = PARAMETERS[name]
    network = PhysicalNetwork()
    # a (1 − cos 2π f t)/2 = a/2 + a/2 sin(2π f t − π/2).
    add_component!(network, "source", SineVoltageSource(; offset_V=parameters.amplitude / 2,
        amplitude_V=parameters.amplitude / 2, frequency_Hz=parameters.frequency, phase_rad=-pi / 2), "s", "ground")
    add_component!(network, "current", CurrentSensor(), "s", "p")
    add_component!(network, "solenoid", Solenoid(; parameters.keywords...), "p", "ground", "ground", "r")
    if parameters.load_mass > 0
        add_component!(network, "load", Mass(; mass_kg=parameters.load_mass), "r")
        add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=parameters.load_damping), "r", "ground")
    end
    add_component!(network, "motion", TranslationalMotionSensor(), "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 두 점 (1 mm, 7.5 N), (5 mm, 0.75 N), i₀ = 0.05 A에서 F = ½ i₀² β/(α + β X)²의 α, β.
function constants()
    r = sqrt(10)
    i0 = 0.05
    beta = i0^2 * (1 - r)^2 / (2 * 7.5 * (4e-3)^2)
    alpha = beta * (r * 1e-3 - 5e-3) / (1 - r)
    return alpha, beta
end

# 바꿈 20: 상태는 [i, x, u]다. 멈춤 안 (x < 0)에서 L과 L'는 x = 0의 값이고, 운동 기전력 i L' u는 남는다.
# 상태 [Ψ, x, u]. 행정 방향 질량 = 플런저 + 바깥 질량 (부호 s로 위치 R = s (x − x₀)).
function solenoid_reference_outputs(name, times_s)
    parameters = PARAMETERS[name]
    alpha, beta = constants()
    resistance = 50 / 0.05
    voltage(t) = parameters.amplitude * (1 - cos(2pi * parameters.frequency * t)) / 2
    function contact(x, u)
        if x < 0
            return -1e6 * x - 500 * u
        elseif x > parameters.x_max
            return -1e6 * (x - parameters.x_max) - 500 * u
        end
        return 0.0
    end
    function rhs!(du, u, t)
        inverse_H = alpha + beta * max(u[2], 0.0)
        slope_H_m = -beta / inverse_H^2
        du[1] = (voltage(t) - resistance * u[1] - u[1] * slope_H_m * u[3]) * inverse_H
        force = 0.5 * u[1]^2 * slope_H_m - 1.0 * u[3] - 200 * (u[2] - 5e-3) + contact(u[2], u[3]) -
            parameters.load_damping * u[3]
        du[2] = u[3]
        du[3] = force / (parameters.mass + parameters.load_mass)
        return nothing
    end
    output(t, u) = [u[1], parameters.sign * u[3], parameters.sign * (u[2] - 5e-3)]
    state = [0.0, 5e-3, 0.0]
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-16)
    values = zeros(3, length(times_s))
    values[:, 1] = output(times_s[1], state)
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values[:, k] = output(times_s[k], state)
    end
    return values
end

function solenoid_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
