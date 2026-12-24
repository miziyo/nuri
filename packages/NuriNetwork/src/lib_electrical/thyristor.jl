# 작업 312q: Thyristor (ee_lib/Semiconductors & Converters).
#
# 식 출처: MathWorks 문서 (thyristor)와 PC Simscape 측정 (docs/problems/312q-pc-probe.md 2·3절, 블록 원본은 열지 않음).
# 기본 방식 (`:equations`)은 2-트랜지스터 등가 회로 (SPICE Gummel-Poon 핵심 310p 재사용), 표 방식 (`:tabulated`)은
# 켜짐 상태를 붙잡는 모드 부품이다. Thyristor (Piecewise Linear)는 `PiecewiseLinearThyristor` (switching_devices.jl)다.

const EE_THYRISTOR_SERIES_OHM = (base=0.01, collector=0.01, emitter=1e-4)
const EE_THYRISTOR_SMALL_CONDUCTANCE_S = 2.5e-10
# Simscape 반도체 블록의 열 전압 상수 (PC 측정 V_t = 25.6926 mV at 25 °C). SPICE 상수 (optoelectronics.jl)와 조금 다르다.
const EE_THYRISTOR_BOLTZMANN_J_K = 1.3806503e-23
const EE_THYRISTOR_CHARGE_C = 1.602176e-19

ee_thyristor_thermal_voltage_V(temperature_K) = EE_THYRISTOR_BOLTZMANN_J_K * temperature_K / EE_THYRISTOR_CHARGE_C

"""
    EEThyristorLeakage(; current_A, thermal_V)

등가 회로의 누설 가지다. 포트 (a, K). i = I_DRM tanh(v/(2 V_t)) (PC 측정: 누설은 ±I_DRM에서 멈춘다).
"""
struct EEThyristorLeakage <: Component
    current_A::Float64
    thermal_V::Float64
end

port_domains(::EEThyristorLeakage) = (Electrical, Electrical)
is_linear(::EEThyristorLeakage) = false

@inline function evaluate!(residual, jacobian, component::EEThyristorLeakage, view, point, mode)
    voltage_V = across(point, view, 1) - across(point, view, 2)
    ratio = voltage_V / (2 * component.thermal_V)
    current_A = component.current_A * tanh(ratio)
    slope_S = component.current_A * (1 - tanh(ratio)^2) / (2 * component.thermal_V)
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, slope_S, current_A - slope_S * voltage_V)
    return nothing
end

"""
    ThyristorEquivalent

Thyristor 기본 방식 합성 부품이다. 바깥 포트 (A, K, G). 안쪽 마디: g (안쪽 게이트), x (n 베이스), a (안쪽 양극).

    R_g (G, g), R_s (g, K), R_on (A, a)
    NPN: B = g, C = x, E = K (β_F = 이득 곱, β_R = 1, I_s)
    PNP: B = x, C = g, E = a (β_F = 1, β_R = 1, I_s/100)
    두 트랜지스터 직렬 저항: 베이스 10 mΩ, 컬렉터 10 mΩ, 이미터 0.1 mΩ
    누설 (a, K): I_DRM tanh(v/(2 V_t)),  작은 컨덕턴스 2.5e-10 S: (x, K), (a, g)
    접합 전하: Q_bc = C_bc v, Q_be = C_be v + τ I_F (용량은 전압과 무관)

`Thyristor`로 만든다.
"""
struct ThyristorEquivalent <: CompositeComponent
    npn::SpiceBipolarTransistor
    pnp::SpiceBipolarTransistor
    gate_resistance_Ohm::Float64
    shunt_resistance_Ohm::Float64
    on_resistance_Ohm::Float64
    leakage::EEThyristorLeakage
end

composite_port_domains(::ThyristorEquivalent) = (Electrical, Electrical, Electrical)

# 합성 트랜지스터의 하위 부품을 바깥 합성 부품에 펼친다. ports[k]는 트랜지스터 포트 (B, C, E, S) k의 마디다.
function ee_flatten_transistor!(parts, prefix, transistor::SpiceBipolarTransistor, ports)
    for (suffix, component, inner_ports) in composite_parts(transistor)
        mapped = Tuple(port isa Integer ? ports[port] : "$(prefix)_$(port)" for port in inner_ports)
        push!(parts, ("$(prefix)_$(suffix)", component, mapped))
    end
    return parts
end

function composite_parts(composite::ThyristorEquivalent)
    parts = Tuple{String, Component, Tuple}[]
    # 바깥 포트: 1 = A, 2 = K, 3 = G.
    push!(parts, ("rg", Resistor(; resistance_Ohm=composite.gate_resistance_Ohm), (3, "g")))
    push!(parts, ("rs", Resistor(; resistance_Ohm=composite.shunt_resistance_Ohm), ("g", 2)))
    push!(parts, ("ron", Resistor(; resistance_Ohm=composite.on_resistance_Ohm), (1, "a")))
    ee_flatten_transistor!(parts, "npn", composite.npn, ("g", "x", 2, 2))
    ee_flatten_transistor!(parts, "pnp", composite.pnp, ("x", "g", "a", 2))
    push!(parts, ("leakage", composite.leakage, ("a", 2)))
    small_Ohm = 1 / EE_THYRISTOR_SMALL_CONDUCTANCE_S
    push!(parts, ("gx", Resistor(; resistance_Ohm=small_Ohm), ("x", 2)))
    push!(parts, ("ga", Resistor(; resistance_Ohm=small_Ohm), ("a", "g")))
    return parts
end

# 등가 회로의 직류 식 (직렬 저항, 누설, 작은 컨덕턴스 뺌). Ebers-Moll: 컬렉터로 들어가는 전류와 베이스로 들어가는 전류.
function ee_thyristor_transistor(base_emitter_V, base_collector_V, saturation_A, forward_gain, thermal_V)
    forward_A = saturation_A * expm1(base_emitter_V / thermal_V)
    reverse_A = saturation_A * expm1(base_collector_V / thermal_V)
    collector_A = forward_A - 2 * reverse_A
    base_A = forward_A / forward_gain + reverse_A
    return collector_A, base_A
end

# KCL 잔차 [x, a, g]. 미지수: 안쪽 게이트 v_g, n 베이스 v_x, 안쪽 양극 v_a (음극 기준).
function ee_thyristor_residual(gate_V, base_V, anode_V, anode_A, gate_A, saturation_A, gain, shunt_Ohm, thermal_V)
    npn_collector, npn_base = ee_thyristor_transistor(gate_V, gate_V - base_V, saturation_A, gain, thermal_V)
    # PNP는 극성을 뒤집는다: 이미터 a, 베이스 x, 컬렉터 g. 컬렉터·베이스 전류는 밖으로 나간다.
    pnp_collector, pnp_base = ee_thyristor_transistor(anode_V - base_V, gate_V - base_V, saturation_A / 100, 1.0,
        thermal_V)
    return [pnp_base - npn_collector, anode_A - (pnp_collector + pnp_base),
            gate_A + pnp_collector - npn_base - gate_V / shunt_Ohm]
end

# 작은 3차 Newton (유한 차분 야코비안, 걸음 0.05 V로 자름). 생성자에서만 쓴다.
function ee_thyristor_newton(residual, guess)
    unknowns = collect(Float64, guess)
    for iteration in 1:500
        values = residual(unknowns)
        jacobian = zeros(3, 3)
        for j in 1:3
            step = 1e-7 * max(1.0, abs(unknowns[j]))
            shifted = copy(unknowns)
            shifted[j] += step
            jacobian[:, j] = (residual(shifted) - values) / step
        end
        change = clamp.(-(jacobian \ values), -0.05, 0.05)
        unknowns += change
        if maximum(abs, change) < 1e-14
            return unknowns
        end
    end
    throw(ArgumentError("Thyristor parameterization did not converge"))
end

"""
    Thyristor(; model=:equations, on_voltage_V=1.2, on_current_A=1, off_current_A=1e-5, off_voltage_V=400,
        gate_trigger_current_A=3e-6, gate_trigger_voltage_V=0.6, test_voltage_V=12, test_resistance_Ohm=120,
        critical_dvdt_V_s=150e6, test_gate_resistance_Ohm=1000, npn_transit=:turn_on_time, turn_on_time_s=2e-6,
        turn_on_gate_current_A=0.01, npn_transit_time_s=0.3e-6, pnp_transit=:equal, pnp_transit_time_s=0.3e-6,
        shunt_resistance_Ohm=87e3, gate_resistance_Ohm=10, gain_product=10, measurement_temperature_K=298.15,
        on_voltages_V=[0.75, 1, 1.25, 1.5, 1.75, 2, 2.25], on_currents_A=[0.015, 0.22, 0.75, 1.4, 2, 2.75, 3.45],
        holding_current_A=1e-3, delay_time_s=0, delay_gate_current_A=1e-3, rise_time_s=0, on_resistance_Ohm=nothing)

Simscape Electrical Thyristor다. 포트 (A, K, G). V_t = k T_meas/q (k = 1.3806503e-23, q = 1.602176e-19).

`:equations` (기본): 2-트랜지스터 등가 회로 `ThyristorEquivalent`. 상수 (PC 측정):

    I_s: 켜진 시험점 i_A = (V_D − V_T)/R_시험, i_G = I_GT에서 게이트 전압 = V_GT (직류 식을 풀어 정함)
    C_tot = V_GT/(dV/dt) (1/R_GK + 1/R_s),  C_bc = C_tot/4 (둘 다),  C_be = 5 C_tot (NPN), 1.25 C_tot (PNP)
    τ_NPN = (T_on i_on − C_be,NPN V_GT)/(I_s e^(V_GT/V_t)) (`:turn_on_time`) 또는 npn_transit_time_s
    R_on = (V_T − v(I_T))/I_T,  v(I_T)는 i_G = 0에서 위 직류 식의 켜짐 전압

유지 전류는 쓰지 않는다. dV/dt 켜짐은 접합 용량 전류로 생긴다. 접합 전하는 0에서 시작한다 (0 s에 양극 전압을 걸면
켜질 수 있다). Simscape R_on은 이 정확한 값과 0.2 % 다르다 (PC 측정 0.41132 Ω, 정확한 값 0.41201 Ω). Simscape 값을
그대로 쓰려면 `on_resistance_Ohm`에 준다 (주면 위 R_on 식 대신 그 값).

`:tabulated`: `TabulatedThyristor`를 본다.
"""
function Thyristor(; model=:equations, on_voltage_V=1.2, on_current_A=1, off_current_A=1e-5, off_voltage_V=400,
        gate_trigger_current_A=3e-6, gate_trigger_voltage_V=0.6, test_voltage_V=12, test_resistance_Ohm=120,
        critical_dvdt_V_s=150e6, test_gate_resistance_Ohm=1000, npn_transit=:turn_on_time, turn_on_time_s=2e-6,
        turn_on_gate_current_A=0.01, npn_transit_time_s=0.3e-6, pnp_transit=:equal, pnp_transit_time_s=0.3e-6,
        shunt_resistance_Ohm=87e3, gate_resistance_Ohm=10, gain_product=10, measurement_temperature_K=298.15,
        on_voltages_V=[0.75, 1, 1.25, 1.5, 1.75, 2, 2.25], on_currents_A=[0.015, 0.22, 0.75, 1.4, 2, 2.75, 3.45],
        holding_current_A=1e-3, delay_time_s=0, delay_gate_current_A=1e-3, rise_time_s=0, on_resistance_Ohm=nothing)
    if model === :tabulated
        return TabulatedThyristor(; off_current_A, off_voltage_V, gate_trigger_current_A, gate_trigger_voltage_V,
            gate_resistance_Ohm, on_voltages_V, on_currents_A, holding_current_A, delay_time_s, delay_gate_current_A,
            rise_time_s, measurement_temperature_K)
    end
    if model !== :equations
        throw(ArgumentError("model must be :equations or :tabulated"))
    end
    if npn_transit ∉ (:turn_on_time, :direct)
        throw(ArgumentError("npn_transit must be :turn_on_time or :direct"))
    end
    if pnp_transit ∉ (:equal, :direct)
        throw(ArgumentError("pnp_transit must be :equal or :direct"))
    end
    temperature_K = ee_positive_parameter(measurement_temperature_K, :measurement_temperature_K)
    thermal_V = ee_thyristor_thermal_voltage_V(temperature_K)
    gate_Ohm = ee_positive_parameter(gate_resistance_Ohm, :gate_resistance_Ohm)
    shunt_Ohm = ee_positive_parameter(shunt_resistance_Ohm, :shunt_resistance_Ohm)
    gain = ee_positive_parameter(gain_product, :gain_product)
    trigger_A = ee_positive_parameter(gate_trigger_current_A, :gate_trigger_current_A)
    trigger_V = ee_positive_parameter(gate_trigger_voltage_V, :gate_trigger_voltage_V)
    on_V = ee_positive_parameter(on_voltage_V, :on_voltage_V)
    on_A = ee_positive_parameter(on_current_A, :on_current_A)
    test_A = (ee_positive_parameter(test_voltage_V, :test_voltage_V) - on_V) /
             ee_positive_parameter(test_resistance_Ohm, :test_resistance_Ohm)
    if test_A <= 0
        throw(ArgumentError("test_voltage_V must exceed on_voltage_V"))
    end

    # 1. I_s: 시험점에서 [v_x, v_a, ln I_s]를 푼다.
    inner_gate_V = trigger_V - gate_Ohm * trigger_A
    solution = ee_thyristor_newton(
        z -> ee_thyristor_residual(inner_gate_V, z[1], z[2], test_A, trigger_A, exp(z[3]), gain, shunt_Ohm, thermal_V),
        (0.03, 0.73, log(1e-11)))
    saturation_A = exp(solution[3])
    # 2. R_on: i_G = 0, i_A = I_T에서 [v_g, v_x, v_a]를 푼다.
    on_state = ee_thyristor_newton(
        z -> ee_thyristor_residual(z[1], z[2], z[3], on_A, 0.0, saturation_A, gain, shunt_Ohm, thermal_V),
        (0.75, 0.1, 0.85))
    if on_resistance_Ohm === nothing
        on_resistance_Ohm = (on_V - on_state[3]) / on_A
    end
    if on_resistance_Ohm <= 0
        throw(ArgumentError("on_voltage_V is below the equivalent circuit on-state voltage"))
    end
    # 3. 접합 용량과 천이 시간.
    total_F = trigger_V / ee_positive_parameter(critical_dvdt_V_s, :critical_dvdt_V_s) *
              (1 / ee_positive_parameter(test_gate_resistance_Ohm, :test_gate_resistance_Ohm) + 1 / shunt_Ohm)
    npn_be_F = 5 * total_F
    if npn_transit === :turn_on_time
        npn_tau_s = (ee_positive_parameter(turn_on_time_s, :turn_on_time_s) *
                     ee_positive_parameter(turn_on_gate_current_A, :turn_on_gate_current_A) - npn_be_F * trigger_V) /
                    (saturation_A * exp(trigger_V / thermal_V))
        if npn_tau_s <= 0
            throw(ArgumentError("turn_on_time_s is too short for the junction capacitance"))
        end
    else
        npn_tau_s = ee_positive_parameter(npn_transit_time_s, :npn_transit_time_s)
    end
    pnp_tau_s = pnp_transit === :equal ? npn_tau_s : ee_positive_parameter(pnp_transit_time_s, :pnp_transit_time_s)
    # SPICE 핵심은 SPICE 상수로 V_t를 만든다. 같은 V_t가 되도록 소자 온도 = 측정 온도를 바꿔 준다 (I_s 온도 보정 없음).
    spice_K = thermal_V * EE_SPICE_CHARGE_C / EE_SPICE_BOLTZMANN_J_K
    common = (; BR=1, RB=EE_THYRISTOR_SERIES_OHM.base, RC=EE_THYRISTOR_SERIES_OHM.collector,
        RE=EE_THYRISTOR_SERIES_OHM.emitter, junction_capacitance=true, MJE=0, MJC=0, CJC=total_F / 4, TMEAS=spice_K,
        circuit_temperature_K=spice_K, GMIN=0)
    npn = SpiceNPN(; common..., IS=saturation_A, BF=gain, CJE=npn_be_F, TF=npn_tau_s)
    pnp = SpicePNP(; common..., IS=saturation_A / 100, BF=1, CJE=1.25 * total_F, TF=pnp_tau_s)
    leakage = EEThyristorLeakage(ee_positive_parameter(off_current_A, :off_current_A), thermal_V)
    return ThyristorEquivalent(npn, pnp, gate_Ohm, shunt_Ohm, on_resistance_Ohm, leakage)
end

"""
    TabulatedThyristor(; off_current_A=1e-5, off_voltage_V=400, gate_trigger_current_A=3e-6,
        gate_trigger_voltage_V=0.6, gate_resistance_Ohm=10, on_voltages_V=[0.75, 1, 1.25, 1.5, 1.75, 2, 2.25],
        on_currents_A=[0.015, 0.22, 0.75, 1.4, 2, 2.75, 3.45], holding_current_A=1e-3, delay_time_s=0,
        delay_gate_current_A=1e-3, rise_time_s=0, measurement_temperature_K=298.15)

Thyristor 표 방식이다. 포트 (A, K, G). 식 (PC 측정, docs/problems/312q-pc-probe.md 3절):

    꺼짐:  i_A = G_off v,  G_off = I_DRM/V_DRM (역방향, 켜진 상태의 v < 0도 같다)
    켜짐:  i_A = G_off v + i_표(v) (e^(15 s) − 1)/(e^15 − 1),  i_표는 (0, 0)을 더한 표의 직선 보간, 표 위는 마지막 기울기
    게이트: G → R_g → 안쪽 마디 d → 다이오드 i = I_s,g (e^(v_d/V_t) − 1) ∥ C_g → K
           I_s,g = I_GT/(e^((V_GT − R_g I_GT)/V_t) − 1),  C_g = t_지연 i_지연/V_GT (지연 0이면 C_g = 0)
    켜기:  v_d > V_GT.  끄기: v_d ≤ V_GT이고 i_A ≤ I_H (바로 꺼진다)
    상승:  켜지면 ds/dt = 1/t_상승 (s ≤ 1), 꺼지면 ds/dt = −1/t_상승 (s ≥ 0). t_상승 = 0이면 s = 1 (켜짐)

모드: 1 꺼짐, 2 상승 중, 3 켜짐. 출력 [s]. dV/dt로 켜지지 않고 접합 용량, 온도 의존은 없다.
"""
struct TabulatedThyristor <: Component
    off_conductance_S::Float64
    trigger_V::Float64
    gate_resistance_Ohm::Float64
    gate_saturation_A::Float64
    gate_capacitance_F::Float64
    thermal_V::Float64
    table_voltages_V::Vector{Float64}
    table_currents_A::Vector{Float64}
    holding_current_A::Float64
    rise_time_s::Float64
end

function TabulatedThyristor(; off_current_A=1e-5, off_voltage_V=400, gate_trigger_current_A=3e-6,
        gate_trigger_voltage_V=0.6, gate_resistance_Ohm=10, on_voltages_V=[0.75, 1, 1.25, 1.5, 1.75, 2, 2.25],
        on_currents_A=[0.015, 0.22, 0.75, 1.4, 2, 2.75, 3.45], holding_current_A=1e-3, delay_time_s=0,
        delay_gate_current_A=1e-3, rise_time_s=0, measurement_temperature_K=298.15)
    voltages = Float64.(collect(on_voltages_V))
    currents = Float64.(collect(on_currents_A))
    if length(voltages) != length(currents) || length(voltages) < 1
        throw(ArgumentError("on_voltages_V and on_currents_A need the same length"))
    end
    if voltages[1] <= 0 || any(diff(voltages) .<= 0) || currents[1] <= 0 || any(diff(currents) .<= 0)
        throw(ArgumentError("on_voltages_V and on_currents_A must be positive and strictly increasing"))
    end
    thermal_V = ee_thyristor_thermal_voltage_V(ee_positive_parameter(measurement_temperature_K, :measurement_temperature_K))
    trigger_A = ee_positive_parameter(gate_trigger_current_A, :gate_trigger_current_A)
    trigger_V = ee_positive_parameter(gate_trigger_voltage_V, :gate_trigger_voltage_V)
    gate_Ohm = ee_positive_parameter(gate_resistance_Ohm, :gate_resistance_Ohm)
    diode_V = trigger_V - gate_Ohm * trigger_A
    if diode_V <= 0
        throw(ArgumentError("gate_trigger_voltage_V must exceed gate_resistance_Ohm * gate_trigger_current_A"))
    end
    delay = ee_nonnegative_parameter(delay_time_s, :delay_time_s)
    capacitance_F = delay * ee_positive_parameter(delay_gate_current_A, :delay_gate_current_A) / trigger_V
    off_conductance_S = ee_positive_parameter(off_current_A, :off_current_A) /
                        ee_positive_parameter(off_voltage_V, :off_voltage_V)
    return TabulatedThyristor(off_conductance_S, trigger_V, gate_Ohm, trigger_A / expm1(diode_V / thermal_V),
        capacitance_F, thermal_V, [0.0; voltages], [0.0; currents],
        ee_positive_parameter(holding_current_A, :holding_current_A),
        ee_nonnegative_parameter(rise_time_s, :rise_time_s))
end

ee_thyristor_has_gate_state(component::TabulatedThyristor) = component.gate_capacitance_F > 0
ee_thyristor_has_rise_state(component::TabulatedThyristor) = component.rise_time_s > 0

port_domains(::TabulatedThyristor) = (Electrical, Electrical, Electrical)
component_states(component::TabulatedThyristor) =
    Int(ee_thyristor_has_gate_state(component)) + Int(ee_thyristor_has_rise_state(component))
component_internals(component::TabulatedThyristor) = 1 + Int(!ee_thyristor_has_gate_state(component))
component_outputs(::TabulatedThyristor) = 1
initial_states(component::TabulatedThyristor) = zeros(component_states(component))
is_linear(::TabulatedThyristor) = false
component_guards(::TabulatedThyristor) = 2
guard_directions(::TabulatedThyristor) = (1, 1)
crosses_from_rest(::TabulatedThyristor) = true
initial_mode(::TabulatedThyristor) = 1

# 게이트 다이오드의 역함수 v_d(i) = V_t ln(1 + i/I_s,g)와 기울기 dv_d/di. i < −I_s,g/2에서는 그 점의 접선으로 늘린다.
function ee_thyristor_diode_V(component::TabulatedThyristor, current_A)
    saturation_A = component.gate_saturation_A
    knee_A = -0.5 * saturation_A
    if current_A >= knee_A
        return component.thermal_V * log1p(current_A / saturation_A),
               component.thermal_V / (saturation_A + current_A)
    end
    slope_Ohm = component.thermal_V / (saturation_A + knee_A)
    return component.thermal_V * log1p(knee_A / saturation_A) + slope_Ohm * (current_A - knee_A), slope_Ohm
end

# 게이트 다이오드 전압 v_d (상태, 또는 내부 미지수 2인 게이트 전류에서 구함).
function ee_thyristor_gate_V(component::TabulatedThyristor, view, point)
    if ee_thyristor_has_gate_state(component)
        return state(point, view, 1)
    end
    return ee_thyristor_diode_V(component, internal(point, view, 2))[1]
end

function ee_thyristor_on_fraction(component::TabulatedThyristor, view, point, mode)
    if ee_thyristor_has_rise_state(component)
        return clamp(state(point, view, component_states(component)), 0.0, 1.0)
    end
    return mode == 1 ? 0.0 : 1.0
end

# 켜짐 표 전류와 기울기: (0, 0)을 더한 표의 직선 보간, 표 위는 마지막 기울기, v ≤ 0이면 0.
function ee_thyristor_table_A(component::TabulatedThyristor, voltage_V)
    if voltage_V <= 0
        return 0.0, 0.0
    end
    voltages = component.table_voltages_V
    currents = component.table_currents_A
    k = min(searchsortedlast(voltages, voltage_V), length(voltages) - 1)
    slope = (currents[k + 1] - currents[k]) / (voltages[k + 1] - voltages[k])
    return currents[k] + slope * (voltage_V - voltages[k]), slope
end

# 양극 전류 i_A(v)와 기울기.
function ee_thyristor_anode_A(component::TabulatedThyristor, voltage_V, fraction, mode)
    current_A = component.off_conductance_S * voltage_V
    slope_S = component.off_conductance_S
    if mode == 1
        return current_A, slope_S
    end
    table_A, table_S = ee_thyristor_table_A(component, voltage_V)
    weight = expm1(15 * fraction) / expm1(15.0)
    return current_A + weight * table_A, slope_S + weight * table_S
end

@inline function evaluate!(residual, jacobian, component::TabulatedThyristor, view, point, mode)
    # 양극 전류 (내부 미지수 1): A로 들어가 K로 나간다.
    anode_A = internal(point, view, 1)
    add_flow!(residual, view, 1, anode_A)
    add_flow!(residual, view, 2, -anode_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    voltage_V = across(point, view, 1) - across(point, view, 2)
    fraction = ee_thyristor_on_fraction(component, view, point, mode)
    value_A, slope_S = ee_thyristor_anode_A(component, voltage_V, fraction, mode)
    add_equation!(residual, view, 1, anode_A - value_A)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], 1.0)
    add_jacobian!(jacobian, view.internals[1], port_node(view, 1), -slope_S)
    add_jacobian!(jacobian, view.internals[1], port_node(view, 2), slope_S)
    if ee_thyristor_has_gate_state(component)
        # 게이트 전류 i_g = (v_G − v_K − v_d)/R_g (v_d는 상태): G로 들어가 K로 나간다.
        gate_V = state(point, view, 1)
        conductance_S = 1 / component.gate_resistance_Ohm
        gate_A = (across(point, view, 3) - across(point, view, 2) - gate_V) * conductance_S
        add_flow!(residual, view, 3, gate_A)
        add_flow!(residual, view, 2, -gate_A)
        for (port, sign) in ((3, 1.0), (2, -1.0))
            row = port_node(view, port)
            if row != 0
                add_jacobian!(jacobian, row, port_node(view, 3), sign * conductance_S)
                add_jacobian!(jacobian, row, port_node(view, 2), -sign * conductance_S)
            end
        end
        return nothing
    end
    # 용량이 없으면 게이트 전류 i_g가 내부 미지수 2다: v_G − v_K − R_g i_g − v_d(i_g) = 0.
    gate_A = internal(point, view, 2)
    add_flow!(residual, view, 3, gate_A)
    add_flow!(residual, view, 2, -gate_A)
    stamp_internal_flow!(jacobian, view, 3, 2, 2, 1.0)
    diode_V, diode_Ohm = ee_thyristor_diode_V(component, gate_A)
    add_equation!(residual, view, 2,
        across(point, view, 3) - across(point, view, 2) - component.gate_resistance_Ohm * gate_A - diode_V)
    stamp_across_difference!(jacobian, view, 2, 3, 2)
    add_jacobian!(jacobian, view.internals[2], view.internals[2], -component.gate_resistance_Ohm - diode_Ohm)
    return nothing
end

@inline function state_derivatives!(dx, component::TabulatedThyristor, view, point, mode)
    if ee_thyristor_has_gate_state(component)
        gate_V = state(point, view, 1)
        gate_A = (across(point, view, 3) - across(point, view, 2) - gate_V) / component.gate_resistance_Ohm
        diode_A = component.gate_saturation_A * expm1(gate_V / component.thermal_V)
        dx[view.states[1]] = (gate_A - diode_A) / component.gate_capacitance_F
    end
    if ee_thyristor_has_rise_state(component)
        index = component_states(component)
        fraction = state(point, view, index)
        rate = 1 / component.rise_time_s
        if mode == 2
            dx[view.states[index]] = rate
        elseif mode == 1 && fraction > 0
            dx[view.states[index]] = -rate
        else
            dx[view.states[index]] = 0.0
        end
    end
    return nothing
end

@inline function guards!(values, component::TabulatedThyristor, view, point, mode)
    gate_margin = ee_thyristor_gate_V(component, view, point) - component.trigger_V
    if mode == 1
        # 꺼짐: 게이트 다이오드 전압이 V_GT를 넘으면 켠다.
        values[view.guards[1]] = threshold_guard(gate_margin, false)
        values[view.guards[2]] = -1.0
        return nothing
    end
    # 켜짐: 게이트도 꺼지고 i_A ≤ I_H이면 끈다 (두 여유 중 작은 값, 상대 크기).
    holding_margin = (component.holding_current_A - internal(point, view, 1)) / component.holding_current_A
    values[view.guards[2]] = min(-gate_margin / component.trigger_V, holding_margin)
    if values[view.guards[2]] == 0
        values[view.guards[2]] = nextfloat(0.0)
    end
    if mode == 2
        # 상승 끝: s가 1에 닿으면 켜짐 모드 3.
        values[view.guards[1]] = state(point, view, component_states(component)) - 1
    else
        values[view.guards[1]] = -1.0
    end
    return nothing
end

function next_mode(component::TabulatedThyristor, mode, guard, view, point)
    if guard == 2
        return 1
    end
    if mode == 1
        return ee_thyristor_has_rise_state(component) ? 2 : 3
    end
    return 3
end

@inline function component_outputs!(y, component::TabulatedThyristor, view, point, mode)
    y[view.outputs[1]] = ee_thyristor_on_fraction(component, view, point, mode)
    return nothing
end
