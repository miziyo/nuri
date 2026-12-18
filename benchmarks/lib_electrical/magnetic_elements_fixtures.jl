# 작업 310i: Nonlinear Reluctance, Eddy Current의 시험 모델 R1~R3, E1~E2와 기준해를 만든다.
#
# 회로: 전압 원천 v_s = V cos(2π 50 t) → 전류 센서 → 직렬 저항 R_s → Winding (N 10, R_w 0, 누설 없음) → 접지.
# 권선 자기 포트 N → 자속 센서 → 시험 소자 → 접지 (S). 출력은 [전류 i, 소자 자속 Φ (N → S)].
# 권선은 mmf F = N i, v_w = N dΦ/dt다 (310h). 기준해는 NuriODE DOPRI5 (rtol 1e-12)로 푼다:
# - 릴럭턴스: dΦ/dt = (v_s − R_s i)/N, i = F(Φ)/N. F(Φ)는 블록과 따로 쓴 정방향 B(H)를 이분법으로 거꾸로 푼다.
# - 맴돌이: Φ = P F + Φ_L, dΦ_L/dt = (N i − R Φ_L)/G, P N² di/dt = (v_s − R_s i) − N dΦ_L/dt.
# 경우 (0.06 s, 기록 600점):
# - R1: :bh 기본 표 (l_eff 0.032 m, s_eff 1.6e-5 m²), V 0.07 V, R_s 0.05 Ω (B 최대 약 1.39 T, 무릎 지남).
# - R2: :linear μ_r 5000, V 0.07 V, R_s 0.05 Ω.
# - R3: :saturation_point (μ_r 5000, B_sat 1.5 T), V 0.08 V, R_s 0.05 Ω (포화 영역에 들어감).
# - E1: Eddy Current 기본값 (G 1, R 1e-3, P 1e-6), V 1 V, R_s 1 Ω.
# - E2: Eddy Current G 0.1, R 1e3, P 1e-7, V 1 V, R_s 1 Ω.
module ElectricalMagneticElementsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export MAGNETIC_CASE_NAMES, MAGNETIC_CASES, magnetic_case_system, magnetic_reference_outputs, magnetic_relative_error

const MAGNETIC_CASE_NAMES = ("R1", "R2", "R3", "E1", "E2")
# 자속이 1e-5 Wb 크기라서 절대 허용 오차를 1e-17로 둔다.
const MAGNETIC_CASES = Dict(name => (stop_s=0.06, steps=600, absolute_tolerance=1e-17) for name in MAGNETIC_CASE_NAMES)

const TURNS = 10.0
const LENGTH_M = 0.032
const AREA_M2 = 1.6e-5
const MU0 = 4pi * 1e-7
const TABLE_H = [0, 200, 400, 600, 800, 1000]
const TABLE_B = [0, 1.25, 1.35, 1.44, 1.48, 1.49]

function case_parameters(name)
    if name == "R1" || name == "R2"
        return (V=0.07, Rs=0.05)
    elseif name == "R3"
        return (V=0.08, Rs=0.05)
    elseif name == "E1"
        return (V=1.0, Rs=1.0, G=1.0, R=1e-3, P=1e-6)
    end
    return (V=1.0, Rs=1.0, G=0.1, R=1e3, P=1e-7)
end

function magnetic_element(name)
    if name == "R1"
        return NonlinearReluctance()
    elseif name == "R2"
        return NonlinearReluctance(; parameterization=:linear)
    elseif name == "R3"
        return NonlinearReluctance(; parameterization=:saturation_point)
    elseif name == "E1"
        return EddyCurrent()
    end
    return EddyCurrent(; conductance_S=0.1, series_reluctance_1_H=1e3, parallel_permeance_H=1e-7)
end

function magnetic_case_system(name)
    p = case_parameters(name)
    network = PhysicalNetwork()
    add_component!(network, "source", ControlledVoltageSource(), "s", "ground")
    add_component!(network, "current", CurrentSensor(), "s", "x")
    add_component!(network, "series", Resistor(; resistance_Ohm=p.Rs), "x", "p")
    add_component!(network, "winding", Winding(; turns=TURNS, resistance_Ohm=0, leakage_reluctance_1_H=Inf),
        "p", "ground", "north", "ground")
    add_component!(network, "flux", FluxSensor(), "north", "m")
    add_component!(network, "element", magnetic_element(name), "m", "ground")
    system = BlockSystem()
    add_block!(system, "source", SineWave(; amplitude=p.V, frequency_Hz=50, phase_rad=pi / 2))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("source", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해.

# 정방향 B(H) (원점 대칭, 끝 구간 외삽).
function flux_density(name, field)
    magnitude = abs(field)
    if name == "R2"
        return MU0 * 5000 * field
    elseif name == "R3"
        knee = 1.5 / (MU0 * 5000)
        if magnitude < knee
            return MU0 * 5000 * field
        end
        return sign(field) * (1.5 + MU0 * (magnitude - knee))
    end
    k = 1
    while k < length(TABLE_H) - 1 && magnitude > TABLE_H[k + 1]
        k += 1
    end
    value = TABLE_B[k] + (TABLE_B[k + 1] - TABLE_B[k]) / (TABLE_H[k + 1] - TABLE_H[k]) * (magnitude - TABLE_H[k])
    return sign(field) * value
end

# Φ = s B(F/l)를 F에 대해 이분법으로 푼다.
function magnetomotive_force(name, flux)
    low = -1e6
    high = 1e6
    for _ in 1:200
        middle = (low + high) / 2
        if AREA_M2 * flux_density(name, middle / LENGTH_M) < flux
            low = middle
        else
            high = middle
        end
    end
    return (low + high) / 2
end

function magnetic_reference_outputs(name, times_s)
    p = case_parameters(name)
    source(t) = p.V * cos(100pi * t)
    if startswith(name, "R")
        function reluctance!(dx, x, t)
            current = magnetomotive_force(name, x[1]) / TURNS
            dx[1] = (source(t) - p.Rs * current) / TURNS
            return nothing
        end
        rhs! = reluctance!
        state = [0.0]
        output = x -> [magnetomotive_force(name, x[1]) / TURNS, x[1]]
    else
        # 상태 [i, Φ_L].
        function eddy!(dx, x, t)
            loop_rate = (TURNS * x[1] - p.R * x[2]) / p.G
            dx[1] = ((source(t) - p.Rs * x[1]) - TURNS * loop_rate) / (p.P * TURNS^2)
            dx[2] = loop_rate
            return nothing
        end
        rhs! = eddy!
        state = [0.0, 0.0]
        output = x -> [x[1], p.P * TURNS * x[1] + x[2]]
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-18)
    values = reduce(hcat, [output(state)])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function magnetic_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
