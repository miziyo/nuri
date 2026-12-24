# 작업 312v: Simscape Electrical N-Channel IGBT, 식 방식. 식은 PC 측정 docs/problems/312s-pc-probe.md 1절
# (문서에는 상수를 정하는 규칙이 없다).

# 지수를 x > 40 (접합 순방향 약 1 V, I_S e⁴⁰ ≈ 10¹² A)에서 접선으로 잇는다. 물리 범위의 값은 바뀌지 않는다.
# 80에서 이으면 BDF 예측값이 순방향으로 넘친 걸음에서 야코비안이 10³¹이 되어 LU가 특이해진다.
const EE_IGBT_EXPONENT_LIMIT = 40.0

@inline function ee_igbt_exponential(x)
    if x > EE_IGBT_EXPONENT_LIMIT
        return (x - EE_IGBT_EXPONENT_LIMIT + 1) * exp(EE_IGBT_EXPONENT_LIMIT)
    end
    return exp(x)
end

# Simscape 반도체 열전압 kT/q (k = 1.3806503e-23, q = 1.602176e-19, SPICE 상수와 다르다).
ee_igbt_thermal_V(temperature_K) = 1.3806503e-23 * temperature_K / 1.602176e-19

"""
    EEIGBTCore(; saturation_current_A, gain_A_V2, threshold_V, forward_beta=50, early_voltage_V=200, emission=1,
               transit_time_s=0, temperature_K=298.15)

IGBT 안쪽 회로다. 포트 (안쪽 컬렉터 c', PNP 베이스 b, 안쪽 이미터 e', 안쪽 게이트 g'). PNP의 이미터가 c', 컬렉터가 e'이고
MOSFET (드레인 b, 소스 e')이 PNP의 베이스 전류를 흘린다. V_EB = v_c' − v_b, V_BC = v_b − v_e' (역방향 양수), φ = N kT/q.

- MOSFET: V_ov = V_GS − V_th. V_ov ≤ 0이면 I_D = 0, V_DS < V_ov이면 I_D = K (V_ov V_DS − V_DS²/2), 아니면 K V_ov²/2.
  여기에 GMIN 1e-12 S × V_DS를 더한다 (V_DS = V_BC).
- PNP: I_cc = I_S (exp(V_EB/φ) − 1), I_ec = I_S (exp(−V_BC/φ) − 1).
  베이스에서 나가는 전류 I_cc/BF + I_ec, 이미터로 들어가는 전류 (I_cc − I_ec)(1 + V_BC/VAF) + I_cc/BF.
- `transit_time_s` TF > 0이면 베이스 전하 q = TF I_cc를 둔다. 상태는 V_EB이고 내부 미지수는 전하 전류 dq/dt (c' → b)다.
"""
struct EEIGBTCore <: Component
    saturation_current_A::Float64
    gain_A_V2::Float64
    threshold_V::Float64
    forward_beta::Float64
    early_voltage_V::Float64
    thermal_V::Float64
    transit_time_s::Float64
end

port_domains(::EEIGBTCore) = (Electrical, Electrical, Electrical, Electrical)
component_states(component::EEIGBTCore) = component.transit_time_s > 0 ? 1 : 0
component_internals(component::EEIGBTCore) = component.transit_time_s > 0 ? 1 : 0
initial_states(component::EEIGBTCore) = component.transit_time_s > 0 ? [0.0] : Float64[]
is_linear(::EEIGBTCore) = false

const EE_IGBT_GMIN_S = 1e-12

# MOSFET 드레인 전류 (GMIN 포함). 실수와 LocalDual 모두 받는다.
function ee_igbt_channel_A(gain_A_V2, threshold_V, gate_V, drain_V; gmin=EE_IGBT_GMIN_S)
    overdrive_V = gate_V - threshold_V
    current_A = gmin * drain_V
    if overdrive_V <= 0
        return current_A
    end
    if drain_V < overdrive_V
        return current_A + gain_A_V2 * (overdrive_V * drain_V - drain_V^2 / 2)
    end
    return current_A + gain_A_V2 * overdrive_V^2 / 2
end

# PNP 전류 (I_cc, 베이스에서 나가는 전류, 이미터로 들어가는 전류).
function ee_igbt_pnp_A(component::EEIGBTCore, emitter_base_V, base_collector_V)
    forward_A = component.saturation_current_A * (ee_igbt_exponential(emitter_base_V / component.thermal_V) - 1)
    reverse_A = component.saturation_current_A * (ee_igbt_exponential(-base_collector_V / component.thermal_V) - 1)
    base_A = forward_A / component.forward_beta + reverse_A
    emitter_A = (forward_A - reverse_A) * (1 + base_collector_V / component.early_voltage_V) +
        forward_A / component.forward_beta
    return forward_A, base_A, emitter_A
end

@inline function evaluate!(residual, jacobian, component::EEIGBTCore, view, point, mode)
    transit = component.transit_time_s > 0
    charge_A_value = transit ? internal(point, view, 1) : 0.0
    collector, base, emitter, gate, charge_A = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), across(point, view, 4), charge_A_value))
    base_collector_V = base - emitter
    # 전하가 있으면 V_EB는 상태다 (접합 전압 상태 + 전하 전류, SPICE BJT와 같은 꼴).
    emitter_base_V = transit ? state(point, view, 1) + 0.0 * collector : collector - base
    _, base_A, emitter_A = ee_igbt_pnp_A(component, emitter_base_V, base_collector_V)
    drain_A = ee_igbt_channel_A(component.gain_A_V2, component.threshold_V, gate - emitter, base_collector_V)
    # 포트로 들어가는 전류: c' = I_E + dq/dt, b = I_D − I_B − dq/dt, e' = −(c'와 b의 합).
    flows = (emitter_A + charge_A, drain_A - base_A - charge_A, base_A - emitter_A - drain_A, 0.0 * gate)
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4),
        transit ? view.internals[1] : 0)
    for k in 1:3
        row = columns[k]
        add_flow!(residual, view, k, dual_value(flows[k]))
        if row != 0
            for j in 1:5
                add_jacobian!(jacobian, row, columns[j], flows[k].partials[j])
            end
        end
    end
    if transit
        # 접합 전압 상태가 단자 전압과 같다.
        equation = collector - base - emitter_base_V
        add_equation!(residual, view, 1, dual_value(equation))
        for j in 1:4
            add_jacobian!(jacobian, view.internals[1], columns[j], equation.partials[j])
        end
    end
    return nothing
end

# Newton 보정 z ← z − s Δz에서 순방향 접합 전압 (V_EB, −V_BC)이 1 V를 넘어 0.2 V보다 크게 오르면 s를 줄인다
# (지수가 넘쳐 야코비안이 무한이 되지 않게).
ee_igbt_step_entry(view, step, port) = port_node(view, port) == 0 ? 0.0 : step[port_node(view, port)]

function ee_igbt_junction_scale(old_V, change_V)
    new_V = old_V + change_V
    limit_V = max(old_V, 1.0) + 0.2
    if change_V <= 0 || new_V <= limit_V
        return 1.0
    end
    return max(limit_V - old_V, 0.0) / change_V
end

function newton_step_scale(component::EEIGBTCore, view, point, step)
    collector_change = -ee_igbt_step_entry(view, step, 1)
    base_change = -ee_igbt_step_entry(view, step, 2)
    emitter_change = -ee_igbt_step_entry(view, step, 3)
    scale = ee_igbt_junction_scale(across(point, view, 3) - across(point, view, 2), emitter_change - base_change)
    if component.transit_time_s <= 0
        scale = min(scale, ee_igbt_junction_scale(across(point, view, 1) - across(point, view, 2),
            collector_change - base_change))
    end
    return max(scale, 1e-3)
end

@inline function state_derivatives!(dx, component::EEIGBTCore, view, point, mode)
    if component.transit_time_s > 0
        # dq/dt = TF dI_cc/dV_EB · dV_EB/dt = 전하 전류.
        emitter_base_V = state(point, view, 1)
        slope = component.saturation_current_A * ee_igbt_exponential(emitter_base_V / component.thermal_V) /
            component.thermal_V
        dx[view.states[1]] = internal(point, view, 1) / (component.transit_time_s * slope)
    end
    return nothing
end

# 정적 상태의 컬렉터 전류 (게이트 전류 0, 리드 저항 R_C, R_E 포함: V_GS = V_GE − R_E i). V_CE ≤ 0은 0을
# 돌려준다 (맞춤에만 쓴다). series = (R_C, R_E).
function ee_igbt_static_collector_A(component::EEIGBTCore, gate_emitter_V, collector_emitter_V, series;
        gmin=EE_IGBT_GMIN_S)
    if collector_emitter_V <= 0
        return 0.0
    end
    collector_Ohm, emitter_Ohm = series
    series_Ohm = collector_Ohm + emitter_Ohm
    function inner_collector_A(inner_V, gate_V)
        if inner_V <= 0
            return 0.0
        end
        # 베이스 KCL: I_cc/BF + I_ec = I_D(V_DS = inner − V_EB)를 V_EB에 대해 이분법으로 푼다.
        function base_balance(emitter_base_V)
            _, base_A, _ = ee_igbt_pnp_A(component, emitter_base_V, inner_V - emitter_base_V)
            return base_A - ee_igbt_channel_A(component.gain_A_V2, component.threshold_V, gate_V,
                inner_V - emitter_base_V; gmin)
        end
        low_V = -1.0
        high_V = min(inner_V, 3.0)
        for _ in 1:200
            middle_V = (low_V + high_V) / 2
            if base_balance(middle_V) > 0
                high_V = middle_V
            else
                low_V = middle_V
            end
        end
        emitter_base_V = (low_V + high_V) / 2
        _, _, emitter_A = ee_igbt_pnp_A(component, emitter_base_V, inner_V - emitter_base_V)
        return emitter_A
    end
    # i = f(V_CE − (R_C + R_E) i)를 i에 대해 이분법으로 푼다.
    low_A = 0.0
    high_A = collector_emitter_V / series_Ohm
    for _ in 1:200
        middle_A = (low_A + high_A) / 2
        if middle_A - inner_collector_A(collector_emitter_V - series_Ohm * middle_A,
                gate_emitter_V - emitter_Ohm * middle_A) > 0
            high_A = middle_A
        else
            low_A = middle_A
        end
    end
    return (low_A + high_A) / 2
end

function ee_igbt_bisect(f, low, high)
    f_low = f(low)
    if f_low * f(high) > 0
        throw(ArgumentError("IGBT parameter fit has no solution in [$low, $high]"))
    end
    for _ in 1:200
        middle = (low + high) / 2
        f_middle = f(middle)
        if f_low * f_middle <= 0
            high = middle
        else
            low = middle
            f_low = f_middle
        end
    end
    return (low + high) / 2
end

ee_igbt_core(saturation_A, gain, threshold_V, beta, early_V, thermal_V) =
    EEIGBTCore(saturation_A, gain, threshold_V, beta, early_V, thermal_V, 0.0)

# I_S: 게이트 0 V, V_CE = V_ces에서 i_C = I_ces (MOSFET GMIN을 빼고 푼다, Simscape와 같음).
function ee_igbt_fit_saturation_A(Ices_A, Vces_V, threshold_V, beta, early_V, thermal_V, series_Ohm)
    guess_A = Ices_A / ((beta + 1) * (1 + Vces_V / early_V) + 1)
    return ee_igbt_bisect(guess_A / 10, guess_A * 10) do saturation_A
        core = ee_igbt_core(saturation_A, 1.0, threshold_V, beta, early_V, thermal_V)
        log(ee_igbt_static_collector_A(core, 0.0, Vces_V, series_Ohm; gmin=0.0) / Ices_A)
    end
end

# 게이트 V_ge, 전류 I에서 V_CE를 푼다. 1 kV에서도 전류가 모자라면 Inf다 (K 맞춤의 이분법 끝 값).
function ee_igbt_saturation_V(core::EEIGBTCore, gate_V, current_A, series_Ohm)
    if ee_igbt_static_collector_A(core, gate_V, 1e3, series_Ohm; gmin=0.0) < current_A
        return Inf
    end
    return ee_igbt_bisect(1e-3, 1e3) do collector_V
        ee_igbt_static_collector_A(core, gate_V, collector_V, series_Ohm; gmin=0.0) - current_A
    end
end

# K: V_GE = V_ge,sat, i_C = I_ce,sat에서 V_CE = V_ce,sat (R_C, R_E 강하 포함).
function ee_igbt_fit_gain(saturation_A, threshold_V, beta, early_V, thermal_V, series_Ohm, Vce_sat_V, Ice_sat_A,
        Vge_sat_V)
    return exp(ee_igbt_bisect(log(1e-4), log(1e4)) do log_gain
        core = ee_igbt_core(saturation_A, exp(log_gain), threshold_V, beta, early_V, thermal_V)
        Vce_sat_V - ee_igbt_saturation_V(core, Vge_sat_V, Ice_sat_A, series_Ohm)
    end)
end

"""
    NChannelIGBT(; Ices_A=2e-3, Vces_V=600, threshold_V=6, Vce_sat_V=2.6, Ice_sat_A=400, Vge_sat_V=10, emission=1,
                 early_voltage_V=200, forward_beta=50, collector_resistance_Ohm=1e-3, emitter_resistance_Ohm=1e-3,
                 gate_resistance_Ohm=1e-3, measurement_temperature_K=298.15, temperature_K=298.15,
                 temperature_dependence=:none, Ices2_A=0.1, Vce_sat2_V=3, second_temperature_K=398.15,
                 bandgap_eV=1.11, saturation_exponent=3, mobility_exponent=-1.5, capacitance_spec=:input,
                 Cies_F=26.4e-9, Cres_F=2.7e-9, Coes_F=0, Cge_F=23.7e-9, Cgc_F=2.7e-9, Cce_F=0, transit_time_s=0)

Simscape Electrical N-Channel IGBT의 식 방식이다. 포트 (G, C, E). 회로는 G–R_G–g', C–R_C–c', e'–R_E–E와 `EEIGBTCore`
(MOSFET + PNP), 용량 C_GE (g'–E), C_GC (g'–C), C_CE (C–E, 0이면 없음)다. 용량은 리드 저항 바깥 단자에 붙는다
(Simscape 기록: 게이트가 떠 있을 때 V_GE/V_CE = C_GC/(C_GE + C_GC)가 단자 전압에서 맞는다).

상수 (PC 측정):
- I_S: 게이트 0 V, V_CE = V_ces에서 i_C = I_ces (MOSFET GMIN을 뺀 정적 풀이).
- K: V_GE = V_ge,sat에서 i_C = I_ce,sat일 때 V_CE = V_ce,sat (R_C, R_E 강하 포함).
- 온도 (`temperature_dependence`): `:none`은 측정 온도 값. `:ices_vcesat`은 두 번째 온도 T₂에서 I_ces2와 V_ce,sat2를
  지나게 I_S(T₂)와 V_th(T₂)를 맞추고, I_S는 ln I_S가 1/T에 직선, V_th는 T에 직선이다. `:vcesat_eg`는
  I_S(T) = I_S (T/T_m)^XTI exp((E_g/k)(1/T_m − 1/T)), V_th는 T₂에서 V_ce,sat2를 지나는 값 (아래 "다른 점").
  K(T) = K (T/T_m)^BEX는 두 방식 모두 같다.
- 용량: `:input` (C_ies, C_res, C_oes) → C_GE = C_ies − C_res, C_GC = C_res, C_CE = C_oes − C_res (C_oes = 0이면 없음).
  `:terminal`은 C_GE, C_GC, C_CE를 그대로 쓴다.
- `transit_time_s` TF: PNP 베이스 전하 q = TF I_cc (꼬리 전류).
"""
struct NChannelIGBT <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}
    core::EEIGBTCore
end

composite_port_domains(::NChannelIGBT) = (Electrical, Electrical, Electrical)
composite_parts(component::NChannelIGBT) = component.parts

function NChannelIGBT(; Ices_A=2e-3, Vces_V=600, threshold_V=6, Vce_sat_V=2.6, Ice_sat_A=400, Vge_sat_V=10,
        emission=1, early_voltage_V=200, forward_beta=50, collector_resistance_Ohm=1e-3, emitter_resistance_Ohm=1e-3,
        gate_resistance_Ohm=1e-3, measurement_temperature_K=298.15, temperature_K=298.15, temperature_dependence=:none,
        Ices2_A=0.1, Vce_sat2_V=3, second_temperature_K=398.15, bandgap_eV=1.11, saturation_exponent=3,
        mobility_exponent=-1.5, capacitance_spec=:input, Cies_F=26.4e-9, Cres_F=2.7e-9, Coes_F=0, Cge_F=23.7e-9,
        Cgc_F=2.7e-9, Cce_F=0, transit_time_s=0)
    beta = ee_positive_parameter(forward_beta, :forward_beta)
    early_V = ee_positive_parameter(early_voltage_V, :early_voltage_V)
    emission = ee_positive_parameter(emission, :emission)
    collector_Ohm = ee_positive_parameter(collector_resistance_Ohm, :collector_resistance_Ohm)
    emitter_Ohm = ee_positive_parameter(emitter_resistance_Ohm, :emitter_resistance_Ohm)
    gate_Ohm = ee_positive_parameter(gate_resistance_Ohm, :gate_resistance_Ohm)
    series_Ohm = (collector_Ohm, emitter_Ohm)
    measurement_K = ee_positive_parameter(measurement_temperature_K, :measurement_temperature_K)
    device_K = ee_positive_parameter(temperature_K, :temperature_K)
    threshold_V = finite_electrical_parameter(threshold_V, :threshold_V)
    measured_thermal_V = emission * ee_igbt_thermal_V(measurement_K)
    saturation_A = ee_igbt_fit_saturation_A(ee_positive_parameter(Ices_A, :Ices_A), ee_positive_parameter(Vces_V, :Vces_V),
        threshold_V, beta, early_V, measured_thermal_V, series_Ohm)
    gain = ee_igbt_fit_gain(saturation_A, threshold_V, beta, early_V, measured_thermal_V, series_Ohm,
        ee_positive_parameter(Vce_sat_V, :Vce_sat_V), ee_positive_parameter(Ice_sat_A, :Ice_sat_A),
        finite_electrical_parameter(Vge_sat_V, :Vge_sat_V))
    device_thermal_V = emission * ee_igbt_thermal_V(device_K)
    if temperature_dependence == :none
        device_saturation_A = saturation_A
        device_gain = gain
        device_threshold_V = threshold_V
    elseif temperature_dependence == :ices_vcesat || temperature_dependence == :vcesat_eg
        second_K = ee_positive_parameter(second_temperature_K, :second_temperature_K)
        if second_K == measurement_K
            throw(ArgumentError("second_temperature_K must differ from measurement_temperature_K"))
        end
        second_thermal_V = emission * ee_igbt_thermal_V(second_K)
        mobility = finite_electrical_parameter(mobility_exponent, :mobility_exponent)
        device_gain = gain * (device_K / measurement_K)^mobility
        second_gain = gain * (second_K / measurement_K)^mobility
        exponent = finite_electrical_parameter(saturation_exponent, :saturation_exponent)
        if temperature_dependence == :ices_vcesat
            second_saturation_A = ee_igbt_fit_saturation_A(ee_positive_parameter(Ices2_A, :Ices2_A), Vces_V, threshold_V,
                beta, early_V, second_thermal_V, series_Ohm)
            # ln I_S가 1/T에 직선이다.
            fraction = (1 / measurement_K - 1 / device_K) / (1 / measurement_K - 1 / second_K)
            device_saturation_A = saturation_A * (second_saturation_A / saturation_A)^fraction
        else
            boltzmann_eV_K = 1.3806503e-23 / 1.602176e-19
            arrhenius(T) = saturation_A * (T / measurement_K)^exponent *
                exp(bandgap_eV / boltzmann_eV_K * (1 / measurement_K - 1 / T))
            second_saturation_A = arrhenius(second_K)
            device_saturation_A = arrhenius(device_K)
        end
        second_threshold_V = ee_igbt_bisect(threshold_V - 5, threshold_V + 5) do candidate_V
            core = ee_igbt_core(second_saturation_A, second_gain, candidate_V, beta, early_V, second_thermal_V)
            ee_igbt_saturation_V(core, Vge_sat_V, Ice_sat_A, series_Ohm) - ee_positive_parameter(Vce_sat2_V, :Vce_sat2_V)
        end
        device_threshold_V = threshold_V + (second_threshold_V - threshold_V) * (device_K - measurement_K) /
            (second_K - measurement_K)
    else
        throw(ArgumentError("temperature_dependence must be :none, :ices_vcesat or :vcesat_eg"))
    end
    transit = ee_nonnegative_parameter(transit_time_s, :transit_time_s)
    core = EEIGBTCore(device_saturation_A, device_gain, device_threshold_V, beta, early_V, device_thermal_V, transit)
    if capacitance_spec == :input
        gate_emitter_F = ee_positive_parameter(Cies_F, :Cies_F) - ee_positive_parameter(Cres_F, :Cres_F)
        gate_collector_F = Cres_F
        output_F = ee_nonnegative_parameter(Coes_F, :Coes_F)
        collector_emitter_F = output_F > 0 ? output_F - Cres_F : 0.0
    elseif capacitance_spec == :terminal
        gate_emitter_F = ee_positive_parameter(Cge_F, :Cge_F)
        gate_collector_F = ee_positive_parameter(Cgc_F, :Cgc_F)
        collector_emitter_F = ee_nonnegative_parameter(Cce_F, :Cce_F)
    else
        throw(ArgumentError("capacitance_spec must be :input or :terminal"))
    end
    if gate_emitter_F <= 0 || collector_emitter_F < 0
        throw(ArgumentError("capacitances must give C_GE > 0 and C_CE ≥ 0"))
    end
    parts = Tuple{String, Component, Tuple}[
        ("gate_resistor", Resistor(; resistance_Ohm=gate_Ohm), (1, "gate")),
        ("collector_resistor", Resistor(; resistance_Ohm=collector_Ohm), (2, "collector")),
        ("emitter_resistor", Resistor(; resistance_Ohm=emitter_Ohm), ("emitter", 3)),
        ("core", core, ("collector", "base", "emitter", "gate")),
        ("gate_emitter", Capacitor(; capacitance_F=gate_emitter_F, series_resistance_Ohm=0), ("gate", 3)),
        ("gate_collector", Capacitor(; capacitance_F=gate_collector_F, series_resistance_Ohm=0), ("gate", 2))]
    if collector_emitter_F > 0
        push!(parts, ("collector_emitter", Capacitor(; capacitance_F=collector_emitter_F, series_resistance_Ohm=0),
            (2, 3)))
    end
    return NChannelIGBT(parts, core)
end
