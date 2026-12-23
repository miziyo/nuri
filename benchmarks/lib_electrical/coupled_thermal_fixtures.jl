# 작업 306a: 결합 인덕터와 열 모델의 시험 모델 H1~H7과 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 상미분 방정식이고 DOPRI5 (rtol 1e-12)로 적분한다.
# - H1: Mutual Inductor 기본값 (L₁ 10 H, L₂ 0.1 H, k 0.9, R 0.001 Ω, G 1e-9 S). 1차 100 sin(2π 50 t) V, 2차 10 Ω.
#       출력 2차 전압. 0.1 s.
# - H2: Three-Winding (L 1, 2, 0.5 mH, K₁₂ 0.9, K₁₃ 0.8, K₂₃ 0.7). 1차 5 sin(2π 1 kHz t) V → 1 Ω, 2차 5 Ω, 3차 2 Ω.
#       출력 2차·3차 전압. 5 ms.
# - H3: Cauer 기본값. A에 100 W, B는 298.15 K 고정, 처음 298.15 K. 출력 T_A. 5 s.
# - H4: Foster 기본값, 같은 연결, 처음 온도차 0. 출력 T_A. 5 s.
# - H5: Heatsink 사각 핀 자연 대류 기본값. C에 30 W, A는 298.15 K. 출력 T_C. 600 s.
# - H6: Heatsink 데이터시트 강제 대류, v = 3 sin(2π t/600) m/s (|v|를 쓴다). 나머지는 H5와 같다.
# - H7: Heatsink 표 (h, 효율) 자연 대류. 나머지는 H5와 같다.
module ElectricalCoupledThermalFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export COUPLED_THERMAL_CASE_NAMES, COUPLED_THERMAL_CASES, coupled_thermal_case_system,
    coupled_thermal_reference_outputs, coupled_thermal_relative_error

const COUPLED_THERMAL_CASE_NAMES = ("H1", "H2", "H3", "H4", "H5", "H6", "H7")
const COUPLED_THERMAL_CASES = Dict("H1" => (stop_s=0.1, steps=400), "H2" => (stop_s=5e-3, steps=400),
    "H3" => (stop_s=5.0, steps=400), "H4" => (stop_s=5.0, steps=400), "H5" => (stop_s=600.0, steps=400),
    "H6" => (stop_s=600.0, steps=400), "H7" => (stop_s=600.0, steps=400))

const AMBIENT_K = 298.15
const H2 = (L=(1e-3, 2e-3, 0.5e-3), K=(0.9, 0.8, 0.7), amplitude_V=5.0, frequency_Hz=1000.0, source_Ohm=1.0,
    loads_Ohm=(5.0, 2.0))
const CAUER_R = 1e-3 .* [2.6468, 3.8701, 1.2007, 0.8824]
const CAUER_TAU = [0.0086, 0.054, 0.3624, 1.651]
const FOSTER_R = [0.0016, 0.0043, 0.0013, 0.0014]
const FOSTER_TAU = [0.0068, 0.064, 0.32, 2.0]
const HEAT_W = 100.0
const HEATSINK_W = 30.0
const SPEED_AMPLITUDE_M_S = 3.0

function heatsink_component(name)
    if name == "H5"
        return Heatsink()
    elseif name == "H6"
        return Heatsink(; parameterization=:datasheet, convection=:forced)
    end
    return Heatsink(; parameterization=:tabulated)
end

function coupled_thermal_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "H1"
        add_component!(network, "source", ACVoltageSource(; amplitude_V=100, frequency_Hz=50), "p", "ground")
        add_component!(network, "transformer", EEMutualInductor(), "p", "ground", "s", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=10), "s", "ground")
        add_component!(network, "voltage", VoltageSensor(), "s", "ground")
    elseif name == "H2"
        add_component!(network, "source", ACVoltageSource(; amplitude_V=H2.amplitude_V, frequency_Hz=H2.frequency_Hz),
            "v", "ground")
        add_component!(network, "series", Resistor(; resistance_Ohm=H2.source_Ohm), "v", "p")
        inductor = ThreeWindingMutualInductor(; inductances_H=H2.L, couplings=H2.K)
        add_component!(network, "transformer", inductor, "p", "ground", "s", "ground", "t", "ground")
        add_component!(network, "load2", Resistor(; resistance_Ohm=H2.loads_Ohm[1]), "s", "ground")
        add_component!(network, "load3", Resistor(; resistance_Ohm=H2.loads_Ohm[2]), "t", "ground")
        add_component!(network, "voltage2", VoltageSensor(), "s", "ground")
        add_component!(network, "voltage3", VoltageSensor(), "t", "ground")
    elseif name == "H3" || name == "H4"
        model = name == "H3" ? CauerThermalModel() : FosterThermalModel()
        add_component!(network, "heater", HeatFlowRateSource(; heat_flow_W=HEAT_W), "ground", "a")
        add_component!(network, "model", model, "a", "b")
        add_component!(network, "ambient", TemperatureSource(; temperature_K=AMBIENT_K), "b")
        add_component!(network, "temperature", TemperatureSensor(), "a", "ground")
    else
        add_component!(network, "heater", HeatFlowRateSource(; heat_flow_W=HEATSINK_W), "ground", "c")
        add_component!(network, "heatsink", heatsink_component(name), "air", "c")
        add_component!(network, "ambient", TemperatureSource(; temperature_K=AMBIENT_K), "air")
        add_component!(network, "temperature", TemperatureSensor(), "c", "ground")
        if name == "H6"
            add_block!(system, "speed", SineWave(; amplitude=SPEED_AMPLITUDE_M_S, frequency_Hz=1 / 600))
        end
    end
    add_block!(system, "net", NetworkBlock(network))
    if name == "H6"
        connect!(system, ("speed", 1), ("net", 1))
    end
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준 방열판 식 (문서 식을 따로 다시 썼다)

function interpolate(points, values, x)
    if x <= points[1]
        k = 1
    elseif x >= points[end]
        k = length(points) - 1
    else
        k = searchsortedlast(points, x)
    end
    return values[k] + (values[k + 1] - values[k]) * (x - points[k]) / (points[k + 1] - points[k])
end

clamped(points, values, x) = interpolate(points, values, clamp(x, points[1], points[end]))

function rectangular_heat(rise_K)
    H = 38.1e-3
    t = 6.5e-4
    d = 139.7e-3
    N = 11
    nu = 1.51e-5
    alpha = 2.07e-5
    k_fluid = 25e-3
    beta = 3.3e-3
    Pr = nu / alpha
    Ra = 9.81 * beta / (nu * alpha) * H^3 * abs(rise_K)
    h = k_fluid / H * (0.825 + 0.387 * Ra^(1 / 6) / (1 + (0.492 / Pr)^(9 / 16))^(8 / 27))^2
    area = (2H * (d + t) + d * t) * N
    m = sqrt(2h / (237 * t))
    efficiency = tanh(m * H) / (m * H)
    return h * area * efficiency * rise_K
end

function datasheet_forced_heat(rise_K, speed_m_s)
    rises = [0.0, 10, 30, 50, 70, 90]
    speeds = [0.0, 1, 2, 3]
    table = [0 0 0 0; 6.1 18.8 22.8 25.7; 23.6 61.1 73 81.5; 44.5 106.4 125.9 140.1; 67.5 153.5 180.7 200.3;
        92.3 202.1 236.9 262]
    column_values = [interpolate(rises, table[:, j], abs(rise_K)) for j in 1:4]
    return sign(rise_K) * clamped(speeds, column_values, speed_m_s)
end

function tabulated_heat(rise_K)
    h = clamped([10.0, 30, 50, 70, 90], [5.4, 7.02, 7.98, 8.68, 9.26], abs(rise_K))
    efficiency = clamped([5.0, 10, 15, 20, 25, 30], [96.97, 94.16, 91.53, 89.08, 86.78, 84.62], h)
    return h * 0.1171 * efficiency / 100 * rise_K
end

# ---------------------------------------------------------------------------------------------------------------
# 기준 상미분 방정식

function reference_problem(name)
    if name == "H1"
        L1 = 10.0
        L2 = 0.1
        M = 0.9 * sqrt(L1 * L2)
        R = 0.001
        G = 1e-9
        load = 10.0
        function h1!(dx, x, t)
            v1 = 100 * sin(2pi * 50 * t)
            # 2차: v₂ = −R_L (i_L2 + G v₂).
            v2 = -load * x[2] / (1 + load * G)
            a = v1 - R * x[1]
            b = v2 - R * x[2]
            determinant = L1 * L2 - M^2
            dx[1] = (L2 * a - M * b) / determinant
            dx[2] = (L1 * b - M * a) / determinant
            return nothing
        end
        output(x, t) = [-load * x[2] / (1 + load * G)]
        return h1!, zeros(2), output
    elseif name == "H2"
        L = H2.L
        K = H2.K
        M12 = K[1] * sqrt(L[1] * L[2])
        M13 = K[2] * sqrt(L[1] * L[3])
        M23 = K[3] * sqrt(L[2] * L[3])
        matrix = [L[1] M12 M13; M12 L[2] M23; M13 M23 L[3]]
        function h2!(dx, x, t)
            source_V = H2.amplitude_V * sin(2pi * H2.frequency_Hz * t)
            voltages = [source_V - H2.source_Ohm * x[1], -H2.loads_Ohm[1] * x[2], -H2.loads_Ohm[2] * x[3]]
            dx .= matrix \ voltages
            return nothing
        end
        output2(x, t) = [-H2.loads_Ohm[1] * x[2], -H2.loads_Ohm[2] * x[3]]
        return h2!, zeros(3), output2
    elseif name == "H3"
        # 마디 k 온도 T_k, C_k dT_k/dt = Q_{k−1} − Q_k, Q_0 = 100 W, T_5 = 298.15 K.
        capacities = CAUER_TAU ./ CAUER_R
        function h3!(dx, x, t)
            inflow = HEAT_W
            for k in 1:4
                next_K = k == 4 ? AMBIENT_K : x[k + 1]
                outflow = (x[k] - next_K) / CAUER_R[k]
                dx[k] = (inflow - outflow) / capacities[k]
                inflow = outflow
            end
            return nothing
        end
        output3(x, t) = [x[1]]
        return h3!, fill(AMBIENT_K, 4), output3
    elseif name == "H4"
        capacities = FOSTER_TAU ./ FOSTER_R
        function h4!(dx, x, t)
            for k in 1:4
                dx[k] = (HEAT_W - x[k] / FOSTER_R[k]) / capacities[k]
            end
            return nothing
        end
        output4(x, t) = [AMBIENT_K + sum(x)]
        return h4!, zeros(4), output4
    end
    capacity = 0.35 * 437
    function heatsink!(dx, x, t)
        rise_K = x[1] - AMBIENT_K
        if name == "H5"
            heat_W = rectangular_heat(rise_K)
        elseif name == "H6"
            heat_W = datasheet_forced_heat(rise_K, abs(SPEED_AMPLITUDE_M_S * sin(2pi * t / 600)))
        else
            heat_W = tabulated_heat(rise_K)
        end
        # 바꿈 19: 저항 1/G의 0.1 %는 C와 질량 사이, 99.9 %는 질량과 공기 사이에 있다. 상태는 질량 온도다.
        dx[1] = (HEATSINK_W - heat_W / 0.999) / capacity
        return nothing
    end
    function output5(x, t)
        rise_K = max(x[1] - AMBIENT_K, 1e-60)
        if name == "H5"
            heat_W = rectangular_heat(rise_K)
        elseif name == "H6"
            heat_W = datasheet_forced_heat(rise_K, abs(SPEED_AMPLITUDE_M_S * sin(2pi * t / 600)))
        else
            heat_W = tabulated_heat(rise_K)
        end
        return [x[1] + 1e-3 * HEATSINK_W * rise_K / heat_W]
    end
    return heatsink!, [AMBIENT_K], output5
end

function coupled_thermal_reference_outputs(name, times_s)
    rhs!, state, output = reference_problem(name)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    values = reduce(hcat, [output(state, times_s[1])])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state, times_s[k]))
    end
    return values
end

# 열 모델 (H3~H7)은 주변 온도를 뺀 온도 상승으로 상대 오차를 잰다 (절대 온도 300 K가 오차를 가리지 않게).
function coupled_thermal_relative_error(name, result, reference)
    offset = name in ("H1", "H2") ? 0.0 : AMBIENT_K
    scale = max(1e-12, maximum(abs, reference .- offset))
    return maximum(abs, result .- reference) / scale
end

end
