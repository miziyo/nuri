# 작업 310z: Piezo Stack의 시험 모델과 기준해를 만든다.
#
# 회로: 사인 전압원 → 직렬 저항 R_s → 압전 + (− 접지). 기계: C 접지, R에 부하 스프링 k_L과 질량 m_L (접지 기준).
# 출력 [전류, R 속도, R 위치].
# - D1: 데이터시트 값 (문서 기본: 100 mm², x₀ 0.038 mm, F_b 3800 N, V₀ 120 V, 13 µF), f_r 20 kHz, Q_m 10.
#       원천 100 sin(2π 500 t) V, R_s 10 Ω, k_L 2e7 N/m, m_L 0.05 kg. 4 ms, 기록 40 구간.
# - M1: 재료 값 (문서 기본: 층 0.3 mm × 50, d 500e-12 m/V, ε 2.124e-8 F/m, s 19e-12 m²/N), 유효 질량 5 g, 감쇠
#       200 N·s/m. 원천 150 sin(2π 1000 t) V, R_s 10 Ω, k_L 5e7 N/m, m_L 0. 2 ms, 기록 40 구간.
# 기준해는 블록 코드와 따로 쓴 식이다 (집중 계수 α, k, C_S를 문서 구성식에서 다시 유도):
#   i = (v_s − v)/R_s,  C_S dv/dt = i − α u,  dx/dt = u,  (M + m_L) du/dt = α v − (k + k_L) x − b u.
# NuriODE DOPRI5 rtol 1e-12로 기록 점 사이마다 푼다.
module ElectricalPiezoStackFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export PIEZO_CASE_NAMES, PIEZO_CASES, piezo_case_system, piezo_reference_outputs, piezo_relative_error

const PIEZO_CASE_NAMES = ("D1", "M1")
const PIEZO_CASES = Dict("D1" => (stop_s=4e-3, steps=40), "M1" => (stop_s=2e-3, steps=40))

const PARAMETERS = Dict(
    "D1" => (keywords=(; parameterization=:datasheet, resonant_frequency_Hz=20e3, quality_factor=10), amplitude=100.0,
        frequency=500.0, Rs=10.0, kL=2e7, mL=0.05),
    "M1" => (keywords=(; parameterization=:material, effective_mass_kg=5e-3, damping_N_s_m=200), amplitude=150.0,
        frequency=1000.0, Rs=10.0, kL=5e7, mL=0.0))

function piezo_case_system(name)
    parameters = PARAMETERS[name]
    network = PhysicalNetwork()
    add_component!(network, "source", SineVoltageSource(; amplitude_V=parameters.amplitude,
        frequency_Hz=parameters.frequency), "s", "ground")
    add_component!(network, "resistor", Resistor(; resistance_Ohm=parameters.Rs), "s", "m")
    add_component!(network, "current", CurrentSensor(), "m", "p")
    add_component!(network, "stack", PiezoStack(; parameters.keywords...), "p", "ground", "ground", "r")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=parameters.kL), "r", "ground")
    if parameters.mL > 0
        add_component!(network, "load", Mass(; mass_kg=parameters.mL), "r")
    end
    add_component!(network, "motion", TranslationalMotionSensor(), "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 문서 구성식 S = s T + d E, D = d T + ε E에서 다시 유도한 집중 계수.
function lumped(name)
    if name == "D1"
        k = 3800 / 0.038e-3
        alpha = 3800 / 120
        CT = 13e-6
        M = k / (2pi * 20e3)^2
        b = sqrt(M * k) / 10
    else
        A = 100e-6
        t = 0.3e-3
        N = 50
        s = 19e-12
        d = 500e-12
        k = A / (s * N * t)
        alpha = A * d / (s * t)
        CT = N * 2.1240e-8 * A / t
        M = 5e-3
        b = 200.0
    end
    return (k=k, alpha=alpha, CS=CT - alpha^2 / k, M=M, b=b)
end

function piezo_reference_outputs(name, times_s)
    parameters = PARAMETERS[name]
    c = lumped(name)
    function rhs!(du, u, t)
        current = (parameters.amplitude * sin(2pi * parameters.frequency * t) - u[1]) / parameters.Rs
        du[1] = (current - c.alpha * u[3]) / c.CS
        du[2] = u[3]
        du[3] = (c.alpha * u[1] - (c.k + parameters.kL) * u[2] - c.b * u[3]) / (c.M + parameters.mL)
        return nothing
    end
    output(t, u) = [(parameters.amplitude * sin(2pi * parameters.frequency * t) - u[1]) / parameters.Rs, u[3], u[2]]
    state = zeros(3)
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

function piezo_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
