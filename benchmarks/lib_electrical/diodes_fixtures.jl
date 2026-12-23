# 작업 304c: Electrical Diode와 SPICE Diode의 시험 모델 E1~E4와 기준해를 만든다.
#
# 모든 모델은 사인 원천 → 직렬 저항 R → 다이오드 → 접지다. 기준해는 블록 코드와 따로 쓴 식이다.
# 대수 모델은 v (또는 접합 전압)에 대한 단조 함수의 근을 이분법으로, 용량 모델은 DOPRI5 (rtol 1e-12)로 구한다.
# - E1: 구간 선형 + Zener (V_f 0.6, R_on 0.3, BV 5, R_z 1), 10 sin(2π 50 t) V, R = 100 Ω. 출력 다이오드 전압.
# - E2: 지수 (두 점 기본값), T_s = 50 °C, BV = 8 V (TCV 0.01 V/K), 직렬 2·병렬 3, 20 sin(2π 50 t) V, R = 100 Ω.
# - E3: SPICE (CJO 1e-7, TT 1e-6, RS 1, IKF 0.1, ISR 1e-12, BV 6, IBV 1e-6, TOFFSET 25 K), 8 sin(2π 1000 t) V, R = 100 Ω.
# - E4: SPICE 용량 없음 (AREA 2, SCALE 3, N 1.5, RS 0.5), 5 sin(2π 50 t) V, R = 50 Ω.
module ElectricalDiodesFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export DIODE_CASE_NAMES, DIODE_CASES, diode_case_system, diode_reference_outputs, diode_relative_error

const DIODE_CASE_NAMES = ("E1", "E2", "E3", "E4")
const DIODE_CASES = Dict("E1" => (stop_s=0.04, steps=400), "E2" => (stop_s=0.04, steps=400),
    "E3" => (stop_s=2e-3, steps=400), "E4" => (stop_s=0.04, steps=400))

const CHARGE_C = 1.602176e-19
const BOLTZMANN_J_K = 1.3806503e-23
thermal_voltage(T) = BOLTZMANN_J_K * T / CHARGE_C

const E1 = (amplitude_V=10.0, series_Ohm=100.0, forward_V=0.6, on_Ohm=0.3, off_S=1e-8, breakdown_V=5.0, zener_Ohm=1.0)
const E2 = (amplitude_V=20.0, series_Ohm=100.0, measurement_K=298.15, simulation_K=323.15, breakdown_V=8.0,
    breakdown_coefficient=0.01, series_count=2, parallel_count=3)
const E3 = (amplitude_V=8.0, frequency_Hz=1000.0, series_Ohm=100.0, CJO=1e-7, TT=1e-6, RS=1.0, IKF=0.1, ISR=1e-12,
    BV=6.0, IBV=1e-6, TOFFSET=25.0)
const E4 = (amplitude_V=5.0, series_Ohm=50.0, area=2.0, scale=3.0, N=1.5, RS=0.5)

function diode_component(name)
    if name == "E1"
        return EEDiode(; forward_voltage_V=E1.forward_V, on_resistance_Ohm=E1.on_Ohm, off_conductance_S=E1.off_S,
            zener=true, breakdown_voltage_V=E1.breakdown_V, zener_resistance_Ohm=E1.zener_Ohm)
    elseif name == "E2"
        return EEDiode(; model=:exponential, measurement_temperature_K=E2.measurement_K,
            simulation_temperature_K=E2.simulation_K, breakdown_voltage_V=E2.breakdown_V,
            breakdown_temperature_coefficient_V_K=E2.breakdown_coefficient, series_count=E2.series_count,
            parallel_count=E2.parallel_count)
    elseif name == "E3"
        return SpiceDiode(; RS=E3.RS, IKF=E3.IKF, ISR=E3.ISR, junction_capacitance=true, CJO=E3.CJO, TT=E3.TT,
            breakdown=true, BV=E3.BV, IBV=E3.IBV, TOFFSET=E3.TOFFSET)
    elseif name == "E4"
        return SpiceDiode(; area=E4.area, scale=E4.scale, N=E4.N, RS=E4.RS)
    end
    throw(ArgumentError("unknown case $name"))
end

function case_source(name)
    if name == "E1"
        return E1.amplitude_V, 50.0, E1.series_Ohm
    elseif name == "E2"
        return E2.amplitude_V, 50.0, E2.series_Ohm
    elseif name == "E3"
        return E3.amplitude_V, E3.frequency_Hz, E3.series_Ohm
    end
    return E4.amplitude_V, 50.0, E4.series_Ohm
end

function diode_case_system(name)
    amplitude_V, frequency_Hz, series_Ohm = case_source(name)
    network = PhysicalNetwork()
    add_component!(network, "source", ACVoltageSource(; amplitude_V, frequency_Hz), "s", "ground")
    add_component!(network, "series", Resistor(; resistance_Ohm=series_Ohm), "s", "a")
    add_component!(network, "diode", diode_component(name), "a", "ground")
    add_component!(network, "voltage", VoltageSensor(), "a", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function bisect(f, low, high)
    for _ in 1:300
        middle = (low + high) / 2
        if f(middle) > 0
            high = middle
        else
            low = middle
        end
        if high - low <= 1e-14 * max(1.0, abs(middle))
            break
        end
    end
    return (low + high) / 2
end

function e1_current(v)
    if v >= E1.forward_V
        return E1.off_S * E1.forward_V + (v - E1.forward_V) / E1.on_Ohm
    elseif v <= -E1.breakdown_V
        return -E1.off_S * E1.breakdown_V + (v + E1.breakdown_V) / E1.zener_Ohm
    end
    return E1.off_S * v
end

function limited_exp(x)
    if x > 80
        return (x - 79) * exp(80.0)
    elseif x < -79
        return (x + 80) * exp(-79.0)
    end
    return exp(x)
end

function e2_current_function()
    measured_Vt = thermal_voltage(E2.measurement_K)
    emission = ((0.6 - 0.7) / measured_Vt) / (log(0.0137) - log(0.545))
    emission_V = emission * measured_Vt
    saturation_A = (0.0137 / (exp(0.6 / emission_V) - 1) + 0.545 / (exp(0.7 / emission_V) - 1)) / 2
    ratio = E2.simulation_K / E2.measurement_K
    saturation_A *= ratio^(3 / emission) *
        exp(-(1.11 * CHARGE_C / (emission * BOLTZMANN_J_K * E2.simulation_K)) * (1 - ratio))
    breakdown_V = E2.breakdown_V - E2.breakdown_coefficient * (E2.simulation_K - E2.measurement_K)
    Vt = thermal_voltage(E2.simulation_K)
    function current(v)
        single_V = v / E2.series_count
        x = single_V / (emission * Vt)
        if single_V > -breakdown_V
            single_A = saturation_A * (limited_exp(x) - 1)
        else
            single_A = -saturation_A * (exp(-(single_V + breakdown_V) / Vt) - limited_exp(x))
        end
        return E2.parallel_count * single_A
    end
    return current
end

# SPICE 식 (기본값 TMEAS = 300.15 K, EG 1.11, XTI 3, M 0.5, VJ 1, FC 0.5, GMIN 1e-12).
function spice_functions(; area=1.0, scale=1.0, N=1.0, RS=0.01, IKF=Inf, ISR=0.0, CJO=0.0, TT=0.0, BV=Inf, IBV=1e-10,
                         breakdown=false, TOFFSET=0.0)
    T = 300.15 + TOFFSET
    Tm = 300.15
    # 옛 SPICE 상수 (docs/problems/171 10번).
    Vt = 1.3806226e-23 * T / 1.6021918e-19
    ratio = T / Tm
    IS = 1e-14 * area * scale * ratio^(3 / N) * exp((ratio - 1) * 1.11 / (N * Vt))
    ISRt = ISR * area * scale * ratio^(3 / 2) * exp((ratio - 1) * 1.11 / (2 * Vt))
    gap(t) = 1.16 - 7.02e-4 * t^2 / (t + 1108)
    VJ = 1.0 * ratio - 3 * Vt * log(ratio) - ratio * gap(Tm) + gap(T)
    CJ = CJO * area * scale * (1 + 0.5 * (400e-6 * (T - Tm) - (VJ - 1.0) / 1.0))
    function forward(v)
        normal = IS * (exp(v / (N * Vt)) - 1)
        knee = IKF * area * scale
        injection = isfinite(knee) ? sqrt(knee / (knee + normal)) : 1.0
        recombination = ISRt * (exp(v / (2 * Vt)) - 1)
        generation = ((1 - v / VJ)^2 + 0.005)^(0.5 / 2)
        return normal * injection + recombination * generation
    end
    function current(v)
        # 면적은 IS, ISR, IKF, IBV에 한 번만 곱하고 GMIN에는 SCALE만 곱한다 (docs/problems/171 6번, PC 재측정).
        reverse = breakdown ? IBV * area * scale * exp(-(v + BV) / Vt) : 0.0
        return forward(v) - reverse + 1e-12 * scale * v
    end
    # C = TT dI_fwd/dv + 공핍 용량. dI_fwd/dv는 중앙 차분 대신 복소 단계를 못 쓰므로 정확한 차분 몫을 쓴다.
    function capacitance(v)
        step = 1e-7 * max(1.0, abs(v))
        slope = (forward(v + step) - forward(v - step)) / (2 * step)
        if v < 0.5 * VJ
            depletion = CJ * (1 - v / VJ)^(-0.5)
        else
            depletion = CJ / (0.5^1.5) * (1 - 0.5 * 1.5 + 0.5 * v / VJ)
        end
        return TT * slope + depletion
    end
    return current, capacitance, RS / (area * scale)
end

function algebraic_reference(times_s, amplitude_V, frequency_Hz, series_Ohm, current, internal_Ohm, low, high)
    values = Float64[]
    for t in times_s
        source_V = amplitude_V * sin(2pi * frequency_Hz * t)
        junction_V = bisect(v -> v + (series_Ohm + internal_Ohm) * current(v) - source_V, low, high)
        push!(values, junction_V + internal_Ohm * current(junction_V))
    end
    return values
end

function e3_reference(times_s)
    current, _, series_Ohm = spice_functions(; RS=E3.RS, IKF=E3.IKF, ISR=E3.ISR, CJO=E3.CJO, TT=E3.TT, BV=E3.BV,
        IBV=E3.IBV, breakdown=true, TOFFSET=E3.TOFFSET)
    _, depletion, _ = spice_functions(; RS=E3.RS, IKF=E3.IKF, ISR=E3.ISR, CJO=E3.CJO, TT=0.0, BV=E3.BV,
        IBV=E3.IBV, breakdown=true, TOFFSET=E3.TOFFSET)
    _, diffusion, _ = spice_functions(; RS=E3.RS, IKF=E3.IKF, ISR=E3.ISR, CJO=0.0, TT=E3.TT, BV=E3.BV,
        IBV=E3.IBV, breakdown=true, TOFFSET=E3.TOFFSET)
    # 용량은 두 단자 사이에 있다 (docs/problems/171 7번). 상태는 단자 전압 v, 접합 전압 v_d는 v = v_d + RS I(v_d)의 해다.
    # Q = Q_dep(v) + TT I_fwd(v_d)이므로 dQ/dv = C_dep(v) + TT I_fwd'(v_d) dv_d/dv다.
    slope(f, v) = (step = 1e-7 * max(1.0, abs(v)); (f(v + step) - f(v - step)) / (2 * step))
    function rhs!(dx, x, t)
        terminal_V = x[1]
        source_V = E3.amplitude_V * sin(2pi * E3.frequency_Hz * t)
        branch_A = (source_V - terminal_V) / E3.series_Ohm
        junction_V = bisect(v -> v + series_Ohm * current(v) - terminal_V, -20.0, 20.0)
        junction_slope = 1 / (1 + series_Ohm * slope(current, junction_V))
        capacitance_F = depletion(terminal_V) + diffusion(junction_V) * junction_slope
        dx[1] = (branch_A - current(junction_V)) / capacitance_F
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    values = zeros(length(times_s))
    state = [0.0]
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values[k] = state[1]
    end
    return values
end

function diode_reference_outputs(name, times_s)
    if name == "E1"
        values = algebraic_reference(times_s, E1.amplitude_V, 50.0, E1.series_Ohm, e1_current, 0.0, -20.0, 20.0)
    elseif name == "E2"
        values = algebraic_reference(times_s, E2.amplitude_V, 50.0, E2.series_Ohm, e2_current_function(), 0.0, -30.0,
            30.0)
    elseif name == "E3"
        values = e3_reference(times_s)
    elseif name == "E4"
        current, _, series_Ohm = spice_functions(; area=E4.area, scale=E4.scale, N=E4.N, RS=E4.RS)
        values = algebraic_reference(times_s, E4.amplitude_V, 50.0, E4.series_Ohm, current, series_Ohm, -10.0, 2.0)
    else
        throw(ArgumentError("unknown case $name"))
    end
    return reshape(values, 1, :)
end

function diode_relative_error(result, reference)
    scale = max(1e-12, maximum(abs, reference))
    return maximum(abs, result .- reference) / scale
end

end
