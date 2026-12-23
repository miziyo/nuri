# 작업 304d: Simscape Electrical 트랜지스터 (NPN·PNP Bipolar Transistor, N·P-Channel JFET, N·P-Channel MOSFET).
#
# 각 블록은 합성 부품이다. 안쪽 "핵심" 부품이 정적 전류식 (접합, 채널)을 맡고, 단자 저항과 고정 용량은
# Foundation `Resistor`, `Capacitor`를 안쪽 마디에 붙여서 만든다. 저항이 0이면 안쪽 마디 없이 바깥 포트에 바로 잇는다.
#
# 극성 p는 N형 (NPN, N 채널) +1, P형 −1이다. 핵심 부품은 극성 전압 u = p e로 식을 세운다. 단자 전류는 p I(u)이고
# ∂(p I)/∂e = p (∂I/∂u) p = ∂I/∂u라서 야코비안에는 극성이 남지 않는다.
#
# 식 출처: MathWorks 문서 (NPN Bipolar Transistor, N-Channel JFET, N-Channel MOSFET). ee_lib 원본은 암호화 (.sscp)라서
# 문서에 없는 부분은 가정이고 docs/tasks/304d-transistors.md에 적었다.

const EE_TRANSISTOR_EXPONENT_UPPER = 40.0
const EE_TRANSISTOR_EXPONENT_LOWER = -39.0

"""
    ee_transistor_exponential(x)

트랜지스터 접합 지수 함수 exp(x)와 그 미분을 돌려준다. x > 40이면 (x − 39) e⁴⁰, x < −39이면 (x + 40) e⁻³⁹로
잇는다 (MathWorks NPN Bipolar Transistor 문서의 넘침 방지 규칙).
"""
@inline function ee_transistor_exponential(x)
    if x > EE_TRANSISTOR_EXPONENT_UPPER
        slope = exp(EE_TRANSISTOR_EXPONENT_UPPER)
        return (x - 39) * slope, slope
    elseif x < EE_TRANSISTOR_EXPONENT_LOWER
        slope = exp(EE_TRANSISTOR_EXPONENT_LOWER)
        return (x + 40) * slope, slope
    end
    value = exp(x)
    return value, value
end

# 양수이거나 Inf인 값 (Early 전압처럼 Inf가 "효과 없음"인 매개변수)을 Float64로 돌려준다.
function ee_positive_or_infinite_parameter(value, name)
    if !isa(value, Real)
        throw(ArgumentError("$name must be a real number"))
    end
    parameter = Float64(value)
    if isnan(parameter) || parameter <= 0
        throw(ArgumentError("$name must be positive (Inf allowed)"))
    end
    return parameter
end

# 극성 :n은 +1, :p는 −1이다.
function ee_polarity_sign(polarity)
    if polarity == :n
        return 1.0
    elseif polarity == :p
        return -1.0
    end
    throw(ArgumentError("polarity must be :n or :p"))
end

# 포트 port로 들어가는 전류 current_A와 그 미분 ∂current/∂e (ports 순서의 gradients)를 더한다.
@inline function ee_add_port_current!(residual, jacobian, view, port, current_A, ports, gradients)
    add_flow!(residual, view, port, current_A)
    row = port_node(view, port)
    for k in eachindex(ports)
        add_jacobian!(jacobian, row, port_node(view, ports[k]), gradients[k])
    end
    return nothing
end

# 극성 전압 u = p (e_a − e_b)에 대한 Newton 보정 −p (step_a − step_b).
@inline function ee_polarized_change(polarity, step, view, port_a, port_b)
    return -polarity * (node_value(step, view, port_a) - node_value(step, view, port_b))
end

# 온도 보정 선택지를 검사한다.
function ee_transistor_temperature_option(temperature)
    if temperature ∉ (:none, :equation)
        throw(ArgumentError("temperature must be :none or :equation"))
    end
    return temperature
end

# 합성 부품에 단자 저항을 붙인다. 저항이 0이면 바깥 포트 번호를, 아니면 안쪽 마디 이름을 돌려준다.
function ee_terminal_node!(parts, suffix, outer_port, inner_node, resistance_Ohm)
    if resistance_Ohm == 0
        return outer_port
    end
    push!(parts, (suffix, Resistor(; resistance_Ohm), (outer_port, inner_node)))
    return inner_node
end

# 합성 부품에 고정 용량을 붙인다 (용량 0이면 붙이지 않는다). 직렬 저항은 0이다.
function ee_fixed_capacitor!(parts, suffix, node_a, node_b, capacitance_F)
    if capacitance_F > 0
        push!(parts, (suffix, Capacitor(; capacitance_F, series_resistance_Ohm=0), (node_a, node_b)))
    end
    return nothing
end

"""
    CapacitorTriangle(; gate_source_F, gate_drain_F, drain_source_F)

세 마디 (G, D, S)를 잇는 세 고정 용량 (삼각형 고리)이다. 세 용량 전압은 고리라서 둘만 독립이다.
상태 x₁ = e_G − e_S, x₂ = e_G − e_D (처음 값 0), 내부 변수는 두 가지 전류 i_GS = C_GS dx₁/dt, i_GD = C_GD dx₂/dt다.
D-S 가지 전류는 i_DS = C_DS d(x₁ − x₂)/dt = C_DS (i_GS/C_GS − i_GD/C_GD)이고

    G로 들어가는 전류 = i_GS + i_GD
    D로 들어가는 전류 = −i_GD + i_DS
    S로 들어가는 전류 = −i_GS − i_DS

이다. 용량 셋을 따로 넣으면 상태 셋이 고리 식에 묶여서 회로망이 풀리지 않는다. 세 용량은 모두 양수다.
"""
struct CapacitorTriangle <: Component
    gate_source_F::Float64
    gate_drain_F::Float64
    drain_source_F::Float64
end

function CapacitorTriangle(; gate_source_F, gate_drain_F, drain_source_F)
    return CapacitorTriangle(positive_electrical_parameter(gate_source_F, :gate_source_F),
        positive_electrical_parameter(gate_drain_F, :gate_drain_F),
        positive_electrical_parameter(drain_source_F, :drain_source_F))
end

port_domains(::CapacitorTriangle) = (Electrical, Electrical, Electrical)
component_states(::CapacitorTriangle) = 2
component_internals(::CapacitorTriangle) = 2
initial_states(::CapacitorTriangle) = [0.0, 0.0]

@inline function evaluate!(residual, jacobian, component::CapacitorTriangle, view, point, mode)
    gate_source_A = internal(point, view, 1)
    gate_drain_A = internal(point, view, 2)
    # i_DS = a i_GS − b i_GD, a = C_DS/C_GS, b = C_DS/C_GD.
    source_ratio = component.drain_source_F / component.gate_source_F
    drain_ratio = component.drain_source_F / component.gate_drain_F
    drain_source_A = source_ratio * gate_source_A - drain_ratio * gate_drain_A
    add_flow!(residual, view, 1, gate_source_A + gate_drain_A)
    add_flow!(residual, view, 2, -gate_drain_A + drain_source_A)
    add_flow!(residual, view, 3, -gate_source_A - drain_source_A)
    gs_column = view.internals[1]
    gd_column = view.internals[2]
    add_jacobian!(jacobian, port_node(view, 1), gs_column, 1.0)
    add_jacobian!(jacobian, port_node(view, 1), gd_column, 1.0)
    add_jacobian!(jacobian, port_node(view, 2), gs_column, source_ratio)
    add_jacobian!(jacobian, port_node(view, 2), gd_column, -1 - drain_ratio)
    add_jacobian!(jacobian, port_node(view, 3), gs_column, -1 - source_ratio)
    add_jacobian!(jacobian, port_node(view, 3), gd_column, drain_ratio)
    # 전압 구속: e_G − e_S = x₁, e_G − e_D = x₂.
    add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 3) - state(point, view, 1))
    stamp_across_difference!(jacobian, view, 1, 1, 3)
    add_equation!(residual, view, 2, across(point, view, 1) - across(point, view, 2) - state(point, view, 2))
    stamp_across_difference!(jacobian, view, 2, 1, 2)
    return nothing
end

@inline function state_derivatives!(dx, component::CapacitorTriangle, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1) / component.gate_source_F
    dx[view.states[2]] = internal(point, view, 2) / component.gate_drain_F
    return nothing
end

# ---------------------------------------------------------------------------------------------------------------
# 쌍극 트랜지스터

"""
    BipolarJunction(; polarity=:n, saturation_current_A=1e-14, forward_beta=100, reverse_beta=1,
                    forward_early_voltage_V=200, measurement_temperature_K=298.15)

쌍극 트랜지스터의 정적 Ebers-Moll 핵심 부품이다. 포트 (B, C, E). 극성 전압 V_BE = p (e_B − e_E),
V_BC = p (e_B − e_C), U_T = k T_m1 / q일 때

    I_C = I_S [(e^{V_BE/U_T} − e^{V_BC/U_T}) (1 − V_BC/V_A) − (e^{V_BC/U_T} − 1)/β_R]
    I_B = I_S [(e^{V_BE/U_T} − 1)/β_F + (e^{V_BC/U_T} − 1)/β_R]

이다. C, B로 들어가는 전류는 p I_C, p I_B이고 E로 들어가는 전류는 −p (I_C + I_B)다. 지수는
`ee_transistor_exponential`로 넘침을 막는다. Newton 걸음은 V_BE, V_BC마다 pnjlim으로 줄인다.
"""
struct BipolarJunction <: Component
    polarity::Float64
    saturation_current_A::Float64
    forward_beta::Float64
    reverse_beta::Float64
    forward_early_voltage_V::Float64
    thermal_voltage_V::Float64
end

function BipolarJunction(; polarity=:n, saturation_current_A=1e-14, forward_beta=100, reverse_beta=1,
                         forward_early_voltage_V=200, measurement_temperature_K=298.15)
    measurement_K = positive_electrical_parameter(measurement_temperature_K, :measurement_temperature_K)
    return BipolarJunction(ee_polarity_sign(polarity),
        positive_electrical_parameter(saturation_current_A, :saturation_current_A),
        positive_electrical_parameter(forward_beta, :forward_beta),
        positive_electrical_parameter(reverse_beta, :reverse_beta),
        ee_positive_or_infinite_parameter(forward_early_voltage_V, :forward_early_voltage_V),
        ee_thermal_voltage_V(measurement_K))
end

port_domains(::BipolarJunction) = (Electrical, Electrical, Electrical)
is_linear(::BipolarJunction) = false

"""
    bipolar_currents_A(component, base_emitter_V, base_collector_V)

극성 전압 (V_BE, V_BC)에서 (I_C, I_B, ∂I_C/∂V_BE, ∂I_C/∂V_BC, ∂I_B/∂V_BE, ∂I_B/∂V_BC)를 돌려준다.
식은 `BipolarJunction` 설명과 같다.
"""
@inline function bipolar_currents_A(component::BipolarJunction, base_emitter_V, base_collector_V)
    Vt = component.thermal_voltage_V
    IS = component.saturation_current_A
    forward, forward_slope = ee_transistor_exponential(base_emitter_V / Vt)
    reverse, reverse_slope = ee_transistor_exponential(base_collector_V / Vt)
    early = 1 - base_collector_V / component.forward_early_voltage_V
    collector_A = IS * ((forward - reverse) * early - (reverse - 1) / component.reverse_beta)
    base_A = IS * ((forward - 1) / component.forward_beta + (reverse - 1) / component.reverse_beta)
    collector_be = IS * forward_slope / Vt * early
    collector_bc = IS * (-reverse_slope / Vt * early - (forward - reverse) / component.forward_early_voltage_V -
        reverse_slope / (Vt * component.reverse_beta))
    base_be = IS * forward_slope / (Vt * component.forward_beta)
    base_bc = IS * reverse_slope / (Vt * component.reverse_beta)
    return collector_A, base_A, collector_be, collector_bc, base_be, base_bc
end

@inline function evaluate!(residual, jacobian, component::BipolarJunction, view, point, mode)
    p = component.polarity
    base_emitter_V = p * (across(point, view, 1) - across(point, view, 3))
    base_collector_V = p * (across(point, view, 1) - across(point, view, 2))
    collector_A, base_A, c_be, c_bc, b_be, b_bc = bipolar_currents_A(component, base_emitter_V, base_collector_V)
    # ∂/∂(e_B, e_C, e_E): V_BE → (1, 0, −1), V_BC → (1, −1, 0) (극성은 위 설명처럼 지워진다).
    ports = (1, 2, 3)
    ee_add_port_current!(residual, jacobian, view, 2, p * collector_A, ports, (c_be + c_bc, -c_bc, -c_be))
    ee_add_port_current!(residual, jacobian, view, 1, p * base_A, ports, (b_be + b_bc, -b_bc, -b_be))
    emitter_gradients = (-(c_be + c_bc + b_be + b_bc), c_bc + b_bc, c_be + b_be)
    ee_add_port_current!(residual, jacobian, view, 3, -p * (collector_A + base_A), ports, emitter_gradients)
    return nothing
end

@inline function newton_step_scale(component::BipolarJunction, view, point, step)
    p = component.polarity
    Vt = component.thermal_voltage_V
    critical_V = Vt * log(Vt / (sqrt(2) * component.saturation_current_A))
    base_emitter_V = p * (across(point, view, 1) - across(point, view, 3))
    base_collector_V = p * (across(point, view, 1) - across(point, view, 2))
    emitter_scale = ee_pnjlim_scale(base_emitter_V, ee_polarized_change(p, step, view, 1, 3), Vt, critical_V)
    collector_scale = ee_pnjlim_scale(base_collector_V, ee_polarized_change(p, step, view, 1, 2), Vt, critical_V)
    return min(emitter_scale, collector_scale)
end

"""
    BipolarTransistor

NPN·PNP Bipolar Transistor 합성 부품이다. 바깥 포트 (B, C, E). 하위 부품:

    rb (B, b), rc (C, c), re (E, e)         저항이 0이면 없다
    junction = BipolarJunction (b, c, e)
    cbe (b, e), cbc (b, c)                  고정 용량, 0이면 없다

`NPNBipolarTransistor`, `PNPBipolarTransistor`로 만든다.
"""
struct BipolarTransistor <: CompositeComponent
    junction::BipolarJunction
    base_resistance_Ohm::Float64
    collector_resistance_Ohm::Float64
    emitter_resistance_Ohm::Float64
    base_emitter_capacitance_F::Float64
    base_collector_capacitance_F::Float64
end

composite_port_domains(::BipolarTransistor) = (Electrical, Electrical, Electrical)

function composite_parts(composite::BipolarTransistor)
    parts = Tuple{String, Component, Tuple}[]
    base = ee_terminal_node!(parts, "rb", 1, "b", composite.base_resistance_Ohm)
    collector = ee_terminal_node!(parts, "rc", 2, "c", composite.collector_resistance_Ohm)
    emitter = ee_terminal_node!(parts, "re", 3, "e", composite.emitter_resistance_Ohm)
    push!(parts, ("junction", composite.junction, (base, collector, emitter)))
    ee_fixed_capacitor!(parts, "cbe", base, emitter, composite.base_emitter_capacitance_F)
    ee_fixed_capacitor!(parts, "cbc", base, collector, composite.base_collector_capacitance_F)
    return parts
end

"""
    BipolarTransistor(; polarity=:n, parameterization=:datasheet, hfe=100, hoe_S=50e-6, collector_current_A=1e-3,
                      collector_emitter_voltage_V=5, base_emitter_voltage_V=0.55, base_current_A=0.5e-3,
                      datasheet_method=:simscape, BF=100, IS=1e-14, VAF=200, BR=1,
                      measurement_temperature_K=298.15, RC=0.01, RE=1e-4, RB=1, CBC=5e-12, CBE=5e-12, TF=0, TR=0,
                      temperature=:none, XTB=0, EG=1.11, XTI=3, simulation_temperature_K=298.15)

`parameterization=:datasheet`이면 (Simscape 방식, PC 측정 docs/problems/171 1번; 극성 값, U = k T_m1/q)

    I_S/β_F = I_b / (e^{(V_be − I_b RB)/U} − 1),   V_be,h = U ln((I_c/h_fe)/(I_S/β_F) + 1)
    V_A = I_c/h_oe − V_ce + V_be,h,   β_F = h_fe / (1 + (V_ce − V_be,h − U)/V_A)

이다 (I_c, V_ce는 h 매개변수를 잰 점, `collector_emitter_voltage_V`). `datasheet_method=:simple`이면 예전 식
β_F = h_fe, V_A = I_c/h_oe, I_S = β_F I_b / (e^{V_be/U} − 1)을 쓴다. `:equation`이면 IS, BF, VAF를 그대로 쓴다.
온도 모델을 켜면 열전압도 모의 온도 T_s로 계산한다 (Simscape, docs/problems/171 2번).
`temperature=:equation`이면 I_S(T_s) = I_S (T_s/T_m1)^XTI exp(−(EG q/(k T_s))(1 − T_s/T_m1)),
β_F,R(T_s) = β_F,R (T_s/T_m1)^XTB다. 전송 시간 TF, TR은 0만 받는다 (전하 동특성 없음).
P형 값 (V_be, I_b, I_c)은 물리 부호 그대로 준다.
"""
function BipolarTransistor(; polarity=:n, parameterization=:datasheet, hfe=100, hoe_S=50e-6,
                           collector_current_A=1e-3, collector_emitter_voltage_V=5, base_emitter_voltage_V=0.55,
                           base_current_A=0.5e-3, datasheet_method=:simscape, BF=100,
                           IS=1e-14, VAF=200, BR=1, measurement_temperature_K=298.15, RC=0.01, RE=1e-4, RB=1,
                           CBC=5e-12, CBE=5e-12, TF=0, TR=0, temperature=:none, XTB=0, EG=1.11, XTI=3,
                           simulation_temperature_K=298.15)
    p = ee_polarity_sign(polarity)
    measurement_K = positive_electrical_parameter(measurement_temperature_K, :measurement_temperature_K)
    Vt = ee_thermal_voltage_V(measurement_K)
    if parameterization == :datasheet
        forward_beta = positive_electrical_parameter(hfe, :hfe)
        early_V = abs(finite_electrical_parameter(collector_current_A, :collector_current_A)) /
            positive_electrical_parameter(hoe_S, :hoe_S)
        polarized_base_A = p * finite_electrical_parameter(base_current_A, :base_current_A)
        polarized_base_V = p * finite_electrical_parameter(base_emitter_voltage_V, :base_emitter_voltage_V)
        if polarized_base_A <= 0 || polarized_base_V <= 0
            throw(ArgumentError("datasheet base current and voltage must be forward biased for the polarity"))
        end
        if datasheet_method == :simscape
            collector_A = abs(finite_electrical_parameter(collector_current_A, :collector_current_A))
            collector_V = p * finite_electrical_parameter(collector_emitter_voltage_V, :collector_emitter_voltage_V)
            if collector_V <= 0
                throw(ArgumentError("collector_emitter_voltage_V must be forward biased for the polarity"))
            end
            ratio_A = polarized_base_A / expm1((polarized_base_V - polarized_base_A * ee_nonnegative_parameter(RB, :RB)) / Vt)
            h_point_V = Vt * log(collector_A / forward_beta / ratio_A + 1)
            early_V = collector_A / positive_electrical_parameter(hoe_S, :hoe_S) - collector_V + h_point_V
            if early_V <= 0
                throw(ArgumentError("datasheet values give a nonpositive Early voltage"))
            end
            forward_beta = forward_beta / (1 + (collector_V - h_point_V - Vt) / early_V)
            saturation_A = forward_beta * ratio_A
        elseif datasheet_method == :simple
            saturation_A = forward_beta * polarized_base_A / expm1(polarized_base_V / Vt)
        else
            throw(ArgumentError("datasheet_method must be :simscape or :simple"))
        end
    elseif parameterization == :equation
        forward_beta = positive_electrical_parameter(BF, :BF)
        early_V = ee_positive_or_infinite_parameter(VAF, :VAF)
        saturation_A = positive_electrical_parameter(IS, :IS)
    else
        throw(ArgumentError("parameterization must be :datasheet or :equation"))
    end
    reverse_beta = positive_electrical_parameter(BR, :BR)
    junction_K = measurement_K
    if ee_transistor_temperature_option(temperature) == :equation
        simulation_K = positive_electrical_parameter(simulation_temperature_K, :simulation_temperature_K)
        junction_K = simulation_K
        ratio = simulation_K / measurement_K
        gap_eV = finite_electrical_parameter(EG, :EG)
        saturation_A *= ratio^finite_electrical_parameter(XTI, :XTI) *
            exp(-(gap_eV * EE_ELEMENTARY_CHARGE_C / (EE_BOLTZMANN_J_K * simulation_K)) * (1 - ratio))
        beta_scale = ratio^finite_electrical_parameter(XTB, :XTB)
        forward_beta *= beta_scale
        reverse_beta *= beta_scale
    end
    if finite_electrical_parameter(TF, :TF) != 0 || finite_electrical_parameter(TR, :TR) != 0
        throw(ArgumentError("nonzero transit times TF, TR are not supported (no charge dynamics)"))
    end
    junction = BipolarJunction(; polarity, saturation_current_A=saturation_A, forward_beta, reverse_beta,
        forward_early_voltage_V=early_V, measurement_temperature_K=junction_K)
    return BipolarTransistor(junction, ee_nonnegative_parameter(RB, :RB), ee_nonnegative_parameter(RC, :RC),
        ee_nonnegative_parameter(RE, :RE), ee_nonnegative_parameter(CBE, :CBE), ee_nonnegative_parameter(CBC, :CBC))
end

"""
    NPNBipolarTransistor(; kwargs...)

Simscape NPN Bipolar Transistor다. `BipolarTransistor(; polarity=:n, kwargs...)`와 같다.
"""
NPNBipolarTransistor(; kwargs...) = BipolarTransistor(; polarity=:n, kwargs...)

"""
    PNPBipolarTransistor(; collector_current_A=-1e-3, base_emitter_voltage_V=-0.55, base_current_A=-0.5e-3, kwargs...)

Simscape PNP Bipolar Transistor다. 데이터시트 기본값은 NPN 값의 부호를 바꾼 것이다 (가정).
"""
function PNPBipolarTransistor(; collector_current_A=-1e-3, collector_emitter_voltage_V=-5, base_emitter_voltage_V=-0.55,
                              base_current_A=-0.5e-3, kwargs...)
    return BipolarTransistor(; polarity=:p, collector_current_A, collector_emitter_voltage_V, base_emitter_voltage_V,
        base_current_A, kwargs...)
end

# ---------------------------------------------------------------------------------------------------------------
# JFET

"""
    JFETChannel(; polarity=:n, beta_A_V2=6.2e-4, threshold_voltage_V=-2.3, channel_modulation_1_V=0.003,
                saturation_current_A=5e-10, measurement_temperature_K=298.15)

JFET 핵심 부품이다. 포트 (G, D, S). 극성 전압 V_GS, V_GD, V_DS (u = p e)로 채널 전류 (D → S)

    V_DS ≥ 0:  x = V_GS − V_t0,  x ≤ 0: 0,  V_DS < x: β V_DS (2x − V_DS)(1 + λ V_DS),  그 밖: β x² (1 + λ V_DS)
    V_DS < 0:  y = V_GD − V_t0,  y ≤ 0: 0,  −V_DS < y: β V_DS (2y + V_DS)(1 − λ V_DS),  그 밖: −β y² (1 − λ V_DS)

이다 (역방향 포화의 음 부호는 선형 구간과 이어지도록 정했다). 게이트 접합 I_GD = I_S (e^{V_GD/U_T} − 1),
I_GS = I_S (e^{V_GS/U_T} − 1), U_T = k T/q (T는 `measurement_temperature_K`로 받는 접합 온도). 단자 전류는
D: p (I_D − m I_GD), G: p (I_GD + I_GS), S: 나머지다. m = 2 (`gate_drain_leakage=:simscape`, 기본)는 Simscape처럼
게이트–드레인 접합 전류를 드레인에 두 번 넣고 소스에서 그만큼 뺀다 (PC 측정 docs/problems/171 3번, 세 전류 합은 0).
`:physical`이면 m = 1 (접합 전류가 게이트와 드레인 사이만 흐름)이다.
"""
struct JFETChannel <: Component
    polarity::Float64
    beta_A_V2::Float64
    threshold_voltage_V::Float64
    channel_modulation_1_V::Float64
    saturation_current_A::Float64
    thermal_voltage_V::Float64
    drain_leakage_factor::Float64
end

function JFETChannel(; polarity=:n, beta_A_V2=6.2e-4, threshold_voltage_V=-2.3, channel_modulation_1_V=0.003,
                     saturation_current_A=5e-10, measurement_temperature_K=298.15, gate_drain_leakage=:simscape)
    measurement_K = positive_electrical_parameter(measurement_temperature_K, :measurement_temperature_K)
    if gate_drain_leakage == :simscape
        factor = 2.0
    elseif gate_drain_leakage == :physical
        factor = 1.0
    else
        throw(ArgumentError("gate_drain_leakage must be :simscape or :physical"))
    end
    return JFETChannel(ee_polarity_sign(polarity), positive_electrical_parameter(beta_A_V2, :beta_A_V2),
        finite_electrical_parameter(threshold_voltage_V, :threshold_voltage_V),
        ee_nonnegative_parameter(channel_modulation_1_V, :channel_modulation_1_V),
        positive_electrical_parameter(saturation_current_A, :saturation_current_A),
        ee_thermal_voltage_V(measurement_K), factor)
end

port_domains(::JFETChannel) = (Electrical, Electrical, Electrical)
is_linear(::JFETChannel) = false

"""
    jfet_channel_current_A(component, gate_source_V, gate_drain_V)

극성 전압에서 채널 전류 I_D와 (∂I_D/∂u_G, ∂I_D/∂u_D, ∂I_D/∂u_S)를 돌려준다. 식은 `JFETChannel` 설명과 같다.
"""
@inline function jfet_channel_current_A(component::JFETChannel, gate_source_V, gate_drain_V)
    beta = component.beta_A_V2
    lambda = component.channel_modulation_1_V
    drain_source_V = gate_source_V - gate_drain_V
    if drain_source_V >= 0
        overdrive_V = gate_source_V - component.threshold_voltage_V
        if overdrive_V <= 0
            return 0.0, 0.0, 0.0, 0.0
        end
        modulation = 1 + lambda * drain_source_V
        if drain_source_V < overdrive_V
            current_A = beta * drain_source_V * (2 * overdrive_V - drain_source_V) * modulation
            d_gs = 2 * beta * drain_source_V * modulation
            d_ds = beta * (2 * overdrive_V - 2 * drain_source_V) * modulation +
                beta * drain_source_V * (2 * overdrive_V - drain_source_V) * lambda
        else
            current_A = beta * overdrive_V^2 * modulation
            d_gs = 2 * beta * overdrive_V * modulation
            d_ds = beta * overdrive_V^2 * lambda
        end
        # V_GS = u_G − u_S, V_DS = u_D − u_S.
        return current_A, d_gs, d_ds, -d_gs - d_ds
    end
    overdrive_V = gate_drain_V - component.threshold_voltage_V
    if overdrive_V <= 0
        return 0.0, 0.0, 0.0, 0.0
    end
    modulation = 1 - lambda * drain_source_V
    if -drain_source_V < overdrive_V
        current_A = beta * drain_source_V * (2 * overdrive_V + drain_source_V) * modulation
        d_gd = 2 * beta * drain_source_V * modulation
        d_ds = beta * (2 * overdrive_V + 2 * drain_source_V) * modulation -
            lambda * beta * drain_source_V * (2 * overdrive_V + drain_source_V)
    else
        current_A = -beta * overdrive_V^2 * modulation
        d_gd = -2 * beta * overdrive_V * modulation
        d_ds = beta * overdrive_V^2 * lambda
    end
    # V_GD = u_G − u_D, V_DS = u_D − u_S.
    return current_A, d_gd, -d_gd + d_ds, -d_ds
end

@inline function evaluate!(residual, jacobian, component::JFETChannel, view, point, mode)
    p = component.polarity
    Vt = component.thermal_voltage_V
    IS = component.saturation_current_A
    gate_source_V = p * (across(point, view, 1) - across(point, view, 3))
    gate_drain_V = p * (across(point, view, 1) - across(point, view, 2))
    channel_A, c_g, c_d, c_s = jfet_channel_current_A(component, gate_source_V, gate_drain_V)
    gd_exp, gd_slope = ee_transistor_exponential(gate_drain_V / Vt)
    gs_exp, gs_slope = ee_transistor_exponential(gate_source_V / Vt)
    gate_drain_A = IS * (gd_exp - 1)
    gate_source_A = IS * (gs_exp - 1)
    gd_conductance = IS * gd_slope / Vt
    gs_conductance = IS * gs_slope / Vt
    ports = (1, 2, 3)
    m = component.drain_leakage_factor
    drain_gradients = (c_g - m * gd_conductance, c_d + m * gd_conductance, c_s)
    gate_gradients = (gd_conductance + gs_conductance, -gd_conductance, -gs_conductance)
    source_gradients = (-drain_gradients[1] - gate_gradients[1], -drain_gradients[2] - gate_gradients[2],
        -drain_gradients[3] - gate_gradients[3])
    drain_A = p * (channel_A - m * gate_drain_A)
    gate_A = p * (gate_drain_A + gate_source_A)
    ee_add_port_current!(residual, jacobian, view, 2, drain_A, ports, drain_gradients)
    ee_add_port_current!(residual, jacobian, view, 1, gate_A, ports, gate_gradients)
    ee_add_port_current!(residual, jacobian, view, 3, -drain_A - gate_A, ports, source_gradients)
    return nothing
end

@inline function newton_step_scale(component::JFETChannel, view, point, step)
    p = component.polarity
    Vt = component.thermal_voltage_V
    critical_V = Vt * log(Vt / (sqrt(2) * component.saturation_current_A))
    gate_source_V = p * (across(point, view, 1) - across(point, view, 3))
    gate_drain_V = p * (across(point, view, 1) - across(point, view, 2))
    source_scale = ee_pnjlim_scale(gate_source_V, ee_polarized_change(p, step, view, 1, 3), Vt, critical_V)
    drain_scale = ee_pnjlim_scale(gate_drain_V, ee_polarized_change(p, step, view, 1, 2), Vt, critical_V)
    return min(source_scale, drain_scale)
end

"""
    FieldEffectTransistor

JFET과 MOSFET 합성 부품이다. 바깥 포트 (G, D, S). 하위 부품:

    rd (D, d), rs (S, s)                  저항이 0이면 없다
    channel (G, d, s)                     `JFETChannel` 또는 `MOSFETChannel`
    cgs (G, s), cgd (G, d), cds (d, s)    고정 용량, 0이면 없다. 셋 모두 있으면 capacitance = `CapacitorTriangle` (G, d, s)
"""
struct FieldEffectTransistor{C <: Component} <: CompositeComponent
    channel::C
    drain_resistance_Ohm::Float64
    source_resistance_Ohm::Float64
    gate_source_capacitance_F::Float64
    gate_drain_capacitance_F::Float64
    drain_source_capacitance_F::Float64
end

composite_port_domains(::FieldEffectTransistor) = (Electrical, Electrical, Electrical)

function composite_parts(composite::FieldEffectTransistor)
    parts = Tuple{String, Component, Tuple}[]
    drain = ee_terminal_node!(parts, "rd", 2, "d", composite.drain_resistance_Ohm)
    source = ee_terminal_node!(parts, "rs", 3, "s", composite.source_resistance_Ohm)
    push!(parts, ("channel", composite.channel, (1, drain, source)))
    gate_source_F = composite.gate_source_capacitance_F
    gate_drain_F = composite.gate_drain_capacitance_F
    drain_source_F = composite.drain_source_capacitance_F
    # 세 용량이 모두 있으면 고리라서 상태 둘인 `CapacitorTriangle` 하나로 넣는다.
    if gate_source_F > 0 && gate_drain_F > 0 && drain_source_F > 0
        triangle = CapacitorTriangle(; gate_source_F, gate_drain_F, drain_source_F)
        push!(parts, ("capacitance", triangle, (1, drain, source)))
        return parts
    end
    ee_fixed_capacitor!(parts, "cgs", 1, source, gate_source_F)
    ee_fixed_capacitor!(parts, "cgd", 1, drain, gate_drain_F)
    ee_fixed_capacitor!(parts, "cds", drain, source, drain_source_F)
    return parts
end

"""
    JFET(; polarity=:n, parameterization=:datasheet, Igss_A=-1e-9, Idss_A=3e-3, Idss_point_V=(0, 15),
         small_signal_S=(3000e-6, 10e-6), small_signal_point_V=(0, 15), beta_A_V2=6.2e-4, IS=5e-10, Vt0=-2.3,
         lambda_1_V=0.003, measurement_temperature_K=298.15, capacitance=:datasheet, Ciss=4.5e-12, Crss=1.5e-12,
         Cgs=3e-12, Cgd=1.5e-12, RS=1e-4, RD=0.01, temperature=:none, EG=1.11, XTI=3, dVt0_dT=-2e-3, BEX=-1.5,
         simulation_temperature_K=298.15, gate_drain_leakage=:simscape)

`parameterization=:datasheet`이면 두 측정점 [V_GS, V_DS]가 같아야 하고 (포화 구간) 극성 값으로
x = 2 I_dss / g_fs, V_t0 = V_GS − x, λ = (g_os/I_dss) / (1 − V_DS g_os/I_dss), β = I_dss / (x² (1 + λ V_DS)),
I_S = −I_gss / 2 (게이트 두 접합이 모두 역방향인 누설로 가정)이다. 용량은 `:datasheet`면 C_GD = C_rss,
C_GS = C_iss − C_rss, `:equation`이면 Cgs, Cgd다. `temperature=:equation`이면 β (T_s/T_m1)^BEX,
V_t0 + α (T_s − T_m1), I_S (T_s/T_m1)^XTI exp(−(EG q/(k T_s))(1 − T_s/T_m1))이고 열전압도 T_s로 계산한다
(Simscape, docs/problems/171 2번). `gate_drain_leakage`는 [`JFETChannel`](@ref)을 본다.
"""
function JFET(; polarity=:n, parameterization=:datasheet, Igss_A=-1e-9, Idss_A=3e-3, Idss_point_V=(0, 15),
              small_signal_S=(3000e-6, 10e-6), small_signal_point_V=(0, 15), beta_A_V2=6.2e-4, IS=5e-10,
              Vt0=-2.3, lambda_1_V=0.003, measurement_temperature_K=298.15, capacitance=:datasheet, Ciss=4.5e-12,
              Crss=1.5e-12, Cgs=3e-12, Cgd=1.5e-12, RS=1e-4, RD=0.01, temperature=:none, EG=1.11, XTI=3,
              dVt0_dT=-2e-3, BEX=-1.5, simulation_temperature_K=298.15, gate_drain_leakage=:simscape)
    p = ee_polarity_sign(polarity)
    measurement_K = positive_electrical_parameter(measurement_temperature_K, :measurement_temperature_K)
    if parameterization == :datasheet
        if length(Idss_point_V) != 2 || length(small_signal_point_V) != 2 || length(small_signal_S) != 2
            throw(ArgumentError("measurement points and small-signal parameters need two values"))
        end
        if Float64.(Idss_point_V) != Float64.(small_signal_point_V)
            throw(ArgumentError("datasheet parameterization needs equal Idss and small-signal measurement points"))
        end
        gate_V = p * finite_electrical_parameter(Idss_point_V[1], :Idss_point_V)
        drain_V = p * finite_electrical_parameter(Idss_point_V[2], :Idss_point_V)
        drain_A = p * finite_electrical_parameter(Idss_A, :Idss_A)
        if drain_A <= 0 || drain_V <= 0
            throw(ArgumentError("Idss_A and the drain-source measurement voltage must match the polarity"))
        end
        transconductance_S = positive_electrical_parameter(small_signal_S[1], :small_signal_S)
        output_S = ee_nonnegative_parameter(small_signal_S[2], :small_signal_S)
        overdrive_V = 2 * drain_A / transconductance_S
        threshold_V = gate_V - overdrive_V
        ratio = output_S / drain_A
        if drain_V * ratio >= 1
            throw(ArgumentError("output conductance is too large for the Idss measurement point"))
        end
        lambda = ratio / (1 - drain_V * ratio)
        beta = drain_A / (overdrive_V^2 * (1 + lambda * drain_V))
        leakage_A = p * finite_electrical_parameter(Igss_A, :Igss_A)
        if leakage_A >= 0
            throw(ArgumentError("Igss_A must be a reverse (gate leakage) current for the polarity"))
        end
        saturation_A = -leakage_A / 2
    elseif parameterization == :equation
        beta = positive_electrical_parameter(beta_A_V2, :beta_A_V2)
        threshold_V = p * finite_electrical_parameter(Vt0, :Vt0)
        lambda = ee_nonnegative_parameter(lambda_1_V, :lambda_1_V)
        saturation_A = positive_electrical_parameter(IS, :IS)
    else
        throw(ArgumentError("parameterization must be :datasheet or :equation"))
    end
    junction_K = measurement_K
    if ee_transistor_temperature_option(temperature) == :equation
        simulation_K = positive_electrical_parameter(simulation_temperature_K, :simulation_temperature_K)
        junction_K = simulation_K
        ratio = simulation_K / measurement_K
        beta *= ratio^finite_electrical_parameter(BEX, :BEX)
        threshold_V += p * finite_electrical_parameter(dVt0_dT, :dVt0_dT) * (simulation_K - measurement_K)
        saturation_A *= ratio^finite_electrical_parameter(XTI, :XTI) *
            exp(-(finite_electrical_parameter(EG, :EG) * EE_ELEMENTARY_CHARGE_C /
                (EE_BOLTZMANN_J_K * simulation_K)) * (1 - ratio))
    end
    if capacitance == :datasheet
        gate_drain_F = ee_nonnegative_parameter(Crss, :Crss)
        gate_source_F = ee_nonnegative_parameter(Ciss, :Ciss) - gate_drain_F
        if gate_source_F < 0
            throw(ArgumentError("Ciss must be at least Crss"))
        end
    elseif capacitance == :equation
        gate_drain_F = ee_nonnegative_parameter(Cgd, :Cgd)
        gate_source_F = ee_nonnegative_parameter(Cgs, :Cgs)
    else
        throw(ArgumentError("capacitance must be :datasheet or :equation"))
    end
    channel = JFETChannel(; polarity, beta_A_V2=beta, threshold_voltage_V=threshold_V, channel_modulation_1_V=lambda,
        saturation_current_A=saturation_A, measurement_temperature_K=junction_K, gate_drain_leakage)
    return FieldEffectTransistor(channel, ee_nonnegative_parameter(RD, :RD), ee_nonnegative_parameter(RS, :RS),
        gate_source_F, gate_drain_F, 0.0)
end

"""
    NChannelJFET(; kwargs...)

Simscape N-Channel JFET다. `JFET(; polarity=:n, kwargs...)`와 같다.
"""
NChannelJFET(; kwargs...) = JFET(; polarity=:n, kwargs...)

"""
    PChannelJFET(; Igss_A=1e-9, Idss_A=-3e-3, Idss_point_V=(0, -15), small_signal_point_V=(0, -15), Vt0=2.3, kwargs...)

Simscape P-Channel JFET다. 기본값은 N 채널 값의 부호를 바꾼 것이다 (가정). 임계 전압 등은 물리 부호로 준다.
"""
function PChannelJFET(; Igss_A=1e-9, Idss_A=-3e-3, Idss_point_V=(0, -15), small_signal_point_V=(0, -15), Vt0=2.3,
                      kwargs...)
    return JFET(; polarity=:p, Igss_A, Idss_A, Idss_point_V, small_signal_point_V, Vt0, kwargs...)
end

# ---------------------------------------------------------------------------------------------------------------
# MOSFET

"""
    MOSFETChannel(; polarity=:n, gain_A_V2=4.86, threshold_voltage_V=1.7, channel_modulation_1_V=0)

임계 전압 기반 (Shichman-Hodges) MOSFET 채널이다. 포트 (G, D, S), 게이트 전류는 0이다. 극성 전압으로

    V_DS ≥ 0:  x = V_GS − V_th,  x ≤ 0: 0,  V_DS < x: K [x V_DS − V_DS²/2](1 + λ V_DS),  그 밖: (K/2) x² (1 + λ V_DS)

이고 V_DS < 0이면 D와 S를 바꾼 같은 식 I_D = −f(V_GD, −V_DS)다 (대칭 소자로 가정).
"""
struct MOSFETChannel <: Component
    polarity::Float64
    gain_A_V2::Float64
    threshold_voltage_V::Float64
    channel_modulation_1_V::Float64
end

function MOSFETChannel(; polarity=:n, gain_A_V2=4.86, threshold_voltage_V=1.7, channel_modulation_1_V=0)
    return MOSFETChannel(ee_polarity_sign(polarity), positive_electrical_parameter(gain_A_V2, :gain_A_V2),
        finite_electrical_parameter(threshold_voltage_V, :threshold_voltage_V),
        ee_nonnegative_parameter(channel_modulation_1_V, :channel_modulation_1_V))
end

port_domains(::MOSFETChannel) = (Electrical, Electrical, Electrical)
is_linear(::MOSFETChannel) = false

# 순방향 (V_DS ≥ 0) 채널 전류와 (∂/∂V_GS, ∂/∂V_DS).
@inline function mosfet_forward_current_A(component::MOSFETChannel, gate_source_V, drain_source_V)
    gain = component.gain_A_V2
    lambda = component.channel_modulation_1_V
    overdrive_V = gate_source_V - component.threshold_voltage_V
    if overdrive_V <= 0
        return 0.0, 0.0, 0.0
    end
    modulation = 1 + lambda * drain_source_V
    if drain_source_V < overdrive_V
        core_A = gain * (overdrive_V * drain_source_V - drain_source_V^2 / 2)
        return core_A * modulation, gain * drain_source_V * modulation,
            gain * (overdrive_V - drain_source_V) * modulation + core_A * lambda
    end
    core_A = gain / 2 * overdrive_V^2
    return core_A * modulation, gain * overdrive_V * modulation, core_A * lambda
end

"""
    mosfet_channel_current_A(component, gate_source_V, gate_drain_V)

극성 전압에서 채널 전류 I_D (D → S)와 (∂I_D/∂u_G, ∂I_D/∂u_D, ∂I_D/∂u_S)를 돌려준다.
"""
@inline function mosfet_channel_current_A(component::MOSFETChannel, gate_source_V, gate_drain_V)
    drain_source_V = gate_source_V - gate_drain_V
    if drain_source_V >= 0
        current_A, d_gs, d_ds = mosfet_forward_current_A(component, gate_source_V, drain_source_V)
        return current_A, d_gs, d_ds, -d_gs - d_ds
    end
    # 거꾸로: f(V_GD, V_SD), V_SD = u_S − u_D, I_D = −f.
    current_A, d_gd, d_sd = mosfet_forward_current_A(component, gate_drain_V, -drain_source_V)
    return -current_A, -d_gd, d_gd + d_sd, -d_sd
end

@inline function evaluate!(residual, jacobian, component::MOSFETChannel, view, point, mode)
    p = component.polarity
    gate_source_V = p * (across(point, view, 1) - across(point, view, 3))
    gate_drain_V = p * (across(point, view, 1) - across(point, view, 2))
    channel_A, c_g, c_d, c_s = mosfet_channel_current_A(component, gate_source_V, gate_drain_V)
    ports = (1, 2, 3)
    ee_add_port_current!(residual, jacobian, view, 2, p * channel_A, ports, (c_g, c_d, c_s))
    ee_add_port_current!(residual, jacobian, view, 3, -p * channel_A, ports, (-c_g, -c_d, -c_s))
    return nothing
end

"""
    MOSFET(; polarity=:n, parameterization=:datasheet, Rds_on_Ohm=0.025, rds_on_includes_terminals=true,
           drain_current_A=6, gate_source_V=10, Vth=1.7, K=4.86, lambda_1_V=0, measurement_temperature_K=298.15, Ciss=350e-12, Crss=80e-12, Coss=0,
           RS=1e-4, RD=0.01, temperature=:none, dVth_dT=0, BEX=-1.5, simulation_temperature_K=298.15)

임계 전압 기반 3단자 MOSFET이다. `parameterization=:datasheet`이면 극성 값으로 채널 전압 V_DS = I_D (R_DS(on) − RS − RD)이고
K = I_D / ((V_GS − V_th) V_DS − V_DS²/2)다 (λ 무시). 데이터시트 R_DS(on)은 단자 저항을 포함한다 (Simscape, PC 측정
docs/problems/171 4번). 채널 게이트 전압도 V_GS − I_D RS다. `rds_on_includes_terminals=false`이면 예전처럼
V_DS = I_D R_DS(on)으로 둔다. `:equation`이면 K를 그대로 쓴다.
용량은 C_GD = C_rss, C_GS = C_iss − C_rss, C_DS = max(C_oss − C_rss, 0)이다 (C_oss < C_rss면 0으로 가정).
`temperature=:equation`이면 K (T_s/T_m1)^BEX, V_th + α (T_s − T_m1)다. 몸체 다이오드, 4단자, 표 용량은 없다.
"""
function MOSFET(; polarity=:n, parameterization=:datasheet, Rds_on_Ohm=0.025, rds_on_includes_terminals=true,
                drain_current_A=6, gate_source_V=10,
                Vth=1.7, K=4.86, lambda_1_V=0, measurement_temperature_K=298.15, Ciss=350e-12, Crss=80e-12, Coss=0,
                RS=1e-4, RD=0.01, temperature=:none, dVth_dT=0, BEX=-1.5, simulation_temperature_K=298.15)
    p = ee_polarity_sign(polarity)
    threshold_V = p * finite_electrical_parameter(Vth, :Vth)
    if parameterization == :datasheet
        polarized_drain_A = p * finite_electrical_parameter(drain_current_A, :drain_current_A)
        polarized_gate_V = p * finite_electrical_parameter(gate_source_V, :gate_source_V)
        channel_Ohm = positive_electrical_parameter(Rds_on_Ohm, :Rds_on_Ohm)
        source_drop_V = 0.0
        if rds_on_includes_terminals
            channel_Ohm -= ee_nonnegative_parameter(RS, :RS) + ee_nonnegative_parameter(RD, :RD)
            if channel_Ohm <= 0
                throw(ArgumentError("Rds_on_Ohm must exceed RS + RD"))
            end
            source_drop_V = polarized_drain_A * RS
        end
        drain_source_V = polarized_drain_A * channel_Ohm
        overdrive_V = polarized_gate_V - source_drop_V - threshold_V
        if polarized_drain_A <= 0 || drain_source_V >= overdrive_V
            throw(ArgumentError("datasheet Rds_on point must be in the linear region for the polarity"))
        end
        gain = polarized_drain_A / (overdrive_V * drain_source_V - drain_source_V^2 / 2)
    elseif parameterization == :equation
        gain = positive_electrical_parameter(K, :K)
    else
        throw(ArgumentError("parameterization must be :datasheet or :equation"))
    end
    if ee_transistor_temperature_option(temperature) == :equation
        measurement_K = positive_electrical_parameter(measurement_temperature_K, :measurement_temperature_K)
        simulation_K = positive_electrical_parameter(simulation_temperature_K, :simulation_temperature_K)
        gain *= (simulation_K / measurement_K)^finite_electrical_parameter(BEX, :BEX)
        threshold_V += p * finite_electrical_parameter(dVth_dT, :dVth_dT) * (simulation_K - measurement_K)
    end
    gate_drain_F = ee_nonnegative_parameter(Crss, :Crss)
    gate_source_F = ee_nonnegative_parameter(Ciss, :Ciss) - gate_drain_F
    if gate_source_F < 0
        throw(ArgumentError("Ciss must be at least Crss"))
    end
    drain_source_F = max(ee_nonnegative_parameter(Coss, :Coss) - gate_drain_F, 0.0)
    channel = MOSFETChannel(; polarity, gain_A_V2=gain, threshold_voltage_V=threshold_V,
        channel_modulation_1_V=lambda_1_V)
    return FieldEffectTransistor(channel, ee_nonnegative_parameter(RD, :RD), ee_nonnegative_parameter(RS, :RS),
        gate_source_F, gate_drain_F, drain_source_F)
end

"""
    NChannelMOSFET(; kwargs...)

Simscape N-Channel MOSFET (임계 전압 기반, 3단자)다. `MOSFET(; polarity=:n, kwargs...)`와 같다.
"""
NChannelMOSFET(; kwargs...) = MOSFET(; polarity=:n, kwargs...)

"""
    PChannelMOSFET(; drain_current_A=-6, gate_source_V=-10, Vth=-1.7, kwargs...)

Simscape P-Channel MOSFET (임계 전압 기반, 3단자)다. 기본값은 N 채널 값의 부호를 바꾼 것이다 (가정).
"""
function PChannelMOSFET(; drain_current_A=-6, gate_source_V=-10, Vth=-1.7, kwargs...)
    return MOSFET(; polarity=:p, drain_current_A, gate_source_V, Vth, kwargs...)
end
