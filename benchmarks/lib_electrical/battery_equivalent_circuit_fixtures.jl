# 작업 320a: Battery Equivalent Circuit (Simscape Battery)의 시험 모델 E1~E3과 기준해를 만든다.
#
# 모두 ControlledCurrentSource로 셀 전류 I (p로 들어감, 충전이 양)를 준다. 출력은 [단자 전압] (E3은 [전압, 온도]).
# - E1: 기본 열 모델 (일정 온도 298.15 K, SOC × T 기본 표), RC 2쌍, 자가 방전 (R_sd(T) 기본 [8000, 7000, 6000] Ω),
#       처음 SOC 0.9, I = −(20 + 15 sin(2π t/600)) A, 3600 s.
# - E2: 온도 무관 1차원 표, 방향 R₀ (충전 표 = 1.3 × 기본, 방전 = 기본), RC 1쌍 (방향 같은 표), 히스테리시스
#       (M 0.03 V, V_inst 0.004 V, 속도 0.1), 선형 보외, 처음 SOC 0.95, I = 25 sin(2π t/800) A, 2400 s.
# - E3: 덩어리 열 모델 (m_th 100 J/K, 처음 290 K), 대류 hA = 0.5 W/K로 298.15 K 주변에 연결, 전류 축 표
#       (I = [−50, 0, 50] A, R₀ = 기본 × [1.2, 1, 1.1]), 가역 발열 dU/dT = −0.2 mV/K, RC 1쌍, 처음 SOC 0.8,
#       I = −30 + 20 sin(2π t/300) A, 1800 s.
# 기준해는 블록 코드와 따로 쓴 표 보간 (축마다 차례로 1차원 보간)과 상태 식을 NuriODE DOPRI5 (rtol 1e-12)로
# 기록 점 사이마다 푼 것이다. 1000점.
module ElectricalBatteryEquivalentCircuitFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export BEC_CASE_NAMES, BEC_CASES, bec_case_system, bec_reference_outputs, bec_relative_error

const BEC_CASE_NAMES = ("E1", "E2", "E3")
const BEC_CASES = Dict(
    "E1" => (stop_s=3600.0, steps=1000),
    "E2" => (stop_s=2400.0, steps=1000),
    "E3" => (stop_s=1800.0, steps=1000))

const SOCS = [0, 0.1, 0.25, 0.5, 0.75, 0.9, 1]
const TEMPERATURES = [278.0, 293, 313]
const CAPACITY_C = 27 * 3600.0
const OCV_T = [3.49 3.50 3.51; 3.55 3.57 3.56; 3.62 3.63 3.64; 3.71 3.71 3.72; 3.91 3.93 3.94; 4.07 4.08 4.08;
    4.19 4.19 4.19]
const R0_T = [0.0117 0.0085 0.0090; 0.0110 0.0085 0.0090; 0.0114 0.0087 0.0092; 0.0107 0.0082 0.0088;
    0.0107 0.0083 0.0091; 0.0113 0.0085 0.0089; 0.0116 0.0085 0.0089]
const R1_T = [0.0109 0.0029 0.0013; 0.0069 0.0024 0.0012; 0.0047 0.0026 0.0013; 0.0034 0.0016 0.0010;
    0.0033 0.0023 0.0014; 0.0033 0.0018 0.0011; 0.0028 0.0017 0.0011]
const TAU1_T = [20.0 36 39; 31 45 39; 109 105 61; 36 29 26; 59 77 67; 40 33 29; 25 39 33]
const OCV_1 = [3.5057, 3.5660, 3.6337, 3.7127, 3.9259, 4.0777, 4.1928]
const R0_1 = [0.0085, 0.0085, 0.0087, 0.0082, 0.0083, 0.0085, 0.0085]
const R1_1 = [0.0029, 0.0024, 0.0026, 0.0016, 0.0023, 0.0018, 0.0017]
const TAU1_1 = [36.0, 45, 105, 29, 77, 33, 39]
const CURRENTS = [-50.0, 0, 50]
const CURRENT_SCALE = [1.2, 1.0, 1.1]
const ENTROPIC_V_K = -2e-4
const AMBIENT_K = 298.15
const CONVECTION_W_K = 0.5
const THERMAL_MASS = 100.0

e1_current(t) = -(20 + 15 * sin(2pi * t / 600))
e2_current(t) = 25 * sin(2pi * t / 800)
e3_current(t) = -30 + 20 * sin(2pi * t / 300)

# E3의 SOC × T × I 표 (I 방향 배율).
current_cube(table) = cat([table .* CURRENT_SCALE[k] for k in 1:3]...; dims=3)

function bec_component(name)
    if name == "E1"
        return BatteryEquivalentCircuit(; rc_pairs=2, self_discharge=true, initial_soc=0.9)
    elseif name == "E2"
        return BatteryEquivalentCircuit(; thermal_model=:temperature_independent, rc_pairs=1,
            current_dependence=:directional, charge_series_resistance_Ohm=1.3 .* R0_1, hysteresis=true,
            hysteresis_max_V=0.03, hysteresis_instant_V=0.004, hysteresis_rate=0.1, extrapolation=:linear,
            initial_soc=0.95)
    end
    return BatteryEquivalentCircuit(; thermal_model=:lumped, rc_pairs=1, current_dependence=:current,
        resistance_current_points_A=CURRENTS, series_resistance_Ohm=current_cube(R0_T),
        rc_resistances_Ohm=current_cube(R1_T), rc_time_constants_s=current_cube(TAU1_T), entropic_heat=true,
        entropic_coefficient_V_K=ENTROPIC_V_K, initial_soc=0.8, initial_temperature_K=290)
end

function bec_case_system(name)
    network = PhysicalNetwork()
    if name == "E3"
        add_component!(network, "battery", bec_component(name), "p", "ground", "h")
        add_component!(network, "convection", ConvectiveHeatTransfer(; area_m2=1, coefficient_W_m2_K=CONVECTION_W_K),
            "h", "ambient")
        add_component!(network, "ambient", TemperatureSource(; temperature_K=AMBIENT_K), "ambient")
    else
        add_component!(network, "battery", bec_component(name), "p", "ground")
    end
    add_component!(network, "source", ControlledCurrentSource(), "p", "ground")
    add_component!(network, "voltage", VoltageSensor(), "p", "ground")
    if name == "E3"
        add_component!(network, "temperature", TemperatureSensor(), "h", "ground")
    end
    system = BlockSystem()
    if name == "E1"
        add_block!(system, "current", SineWave(; amplitude=-15, bias=-20, frequency_Hz=1 / 600))
    elseif name == "E2"
        add_block!(system, "current", SineWave(; amplitude=25, frequency_Hz=1 / 800))
    else
        add_block!(system, "current", SineWave(; amplitude=20, bias=-30, frequency_Hz=1 / 300))
    end
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("current", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해.

# 1차원 선형 보간 (nearest면 끝 값).
function interpolate(points, values, x, nearest)
    if nearest
        x = clamp(x, points[1], points[end])
    end
    k = clamp(searchsortedlast(points, x), 1, length(points) - 1)
    return values[k] + (values[k + 1] - values[k]) * (x - points[k]) / (points[k + 1] - points[k])
end

# 2차원: 열 (T) 방향으로 먼저 줄인 뒤 SOC 방향 (보간 순서를 블록 코드와 다르게 둔다).
function interpolate_2d(table, soc, temperature, nearest)
    column = [interpolate(TEMPERATURES, table[row, :], temperature, nearest) for row in axes(table, 1)]
    return interpolate(SOCS, column, soc, nearest)
end

# 3차원 (SOC × T × I): I 방향으로 먼저 줄인다.
function interpolate_3d(cube, soc, temperature, current, nearest)
    plane = [interpolate(CURRENTS, cube[row, column, :], current, nearest) for row in axes(cube, 1),
        column in axes(cube, 2)]
    return interpolate_2d(plane, soc, temperature, nearest)
end

function bec_reference_outputs(name, times_s)
    if name == "E1"
        current_of = e1_current
        rc_count = 2
        state0 = [0.9 * CAPACITY_C, 0.0, 0.0]
    elseif name == "E2"
        current_of = e2_current
        rc_count = 1
        state0 = [0.95 * CAPACITY_C, 0.0, 0.0]
    else
        current_of = e3_current
        rc_count = 1
        state0 = [0.8 * CAPACITY_C, 0.0, 290.0]
    end
    # (OCV, R₀, [(R_k, τ_k)], g_sd, 열 Q_gen 계산에 쓰는 값)을 상태와 전류에서 구한다.
    function quantities(x, current)
        if name == "E1"
            soc = x[1] / CAPACITY_C
            temperature = 298.15
            open_V = interpolate_2d(OCV_T, soc, temperature, true)
            r0 = interpolate_2d(R0_T, soc, temperature, true)
            pairs = [(interpolate_2d(R1_T, soc, temperature, true), interpolate_2d(TAU1_T, soc, temperature, true))
                for k in 1:2]
            leak = 1 / interpolate(TEMPERATURES, [8000.0, 7000, 6000], temperature, true)
            return open_V, r0, pairs, leak, soc, temperature
        elseif name == "E2"
            soc = x[1] / CAPACITY_C
            open_V = interpolate(SOCS, OCV_1, soc, false) + x[3] * 0.03 + sign(current) * 0.004
            r0 = current >= 0 ? interpolate(SOCS, 1.3 .* R0_1, soc, false) : interpolate(SOCS, R0_1, soc, false)
            pairs = [(interpolate(SOCS, R1_1, soc, false), interpolate(SOCS, TAU1_1, soc, false))]
            return open_V, r0, pairs, 0.0, soc, 298.15
        end
        soc = x[1] / CAPACITY_C
        temperature = x[3]
        open_V = interpolate_2d(OCV_T, soc, temperature, true)
        r0 = interpolate_3d(current_cube(R0_T), soc, temperature, current, true)
        pairs = [(interpolate_3d(current_cube(R1_T), soc, temperature, current, true),
            interpolate_3d(current_cube(TAU1_T), soc, temperature, current, true))]
        return open_V, r0, pairs, 0.0, soc, temperature
    end
    function rhs!(dx, x, t)
        current = current_of(t)
        open_V, r0, pairs, leak, soc, temperature = quantities(x, current)
        dx[1] = current - leak * open_V
        for k in 1:rc_count
            dx[1 + k] = (pairs[k][1] * current - x[1 + k]) / pairs[k][2]
        end
        if name == "E2"
            dx[3] = 0.1 / CAPACITY_C * (current - abs(current) * x[3])
        elseif name == "E3"
            heat = current^2 * r0 + x[2]^2 / pairs[1][1] + current * temperature * ENTROPIC_V_K
            dx[3] = (heat + CONVECTION_W_K * (AMBIENT_K - temperature)) / THERMAL_MASS
        end
        return nothing
    end
    function output(x, t)
        current = current_of(t)
        open_V, r0, _, _, _, _ = quantities(x, current)
        voltage = open_V + current * r0 + sum(x[2:(1 + rc_count)])
        if name == "E3"
            return [voltage, x[3]]
        end
        return [voltage]
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = copy(state0)
    values = reduce(hcat, [output(state, times_s[1])])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state, times_s[k]))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값 (E3 온도는 290 K 위 상승분 척도로 잰다).
function bec_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        offset = row == 2 ? 290.0 : 0.0
        scale = max(1e-12, maximum(abs, reference[row, :] .- offset))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
