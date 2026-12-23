# 작업 310p: SPICE NPN, SPICE PNP (Gummel-Poon 모델).
#
# 식 출처는 MathWorks 문서 (SPICE NPN)다. ee_lib 원본은 암호화 .sscp다. 블록은 합성 부품이다:
# 컬렉터·이미터 직렬 저항은 Foundation `Resistor` (rc, re)이고, 핵심 부품 `SpiceBipolarCore`가 바깥 베이스 B와 안쪽
# 베이스 b 사이의 베이스 저항 r_bb (q_b, I_B에 따라 바뀜), 정적 전류, 접합 전하를 맡는다.
#
# 극성 p는 NPN +1, PNP −1이다. 핵심 부품은 극성 전압 u_be = p (V_b − V_e), u_bc = p (V_b − V_c)로 식을 세우고
# 단자 전류는 p I다 (`BipolarJunction`과 같은 방식).

const EE_SPICE_BJT_EPSILON = 1e-4
const EE_SPICE_BJT_EXPONENT_LIMIT = 80.0

"""
    SpiceBipolarCore

SPICE NPN·PNP의 핵심 부품이다. 포트 (B, b, c, e, S): 바깥 베이스, 안쪽 베이스, 안쪽 컬렉터, 안쪽 이미터, 기판.
U_F = NF U_T, U_E = NE U_T, U_R = NR U_T, U_C = NC U_T, U_T = k T/q다.

    I_bef = IS (exp(u_be/U_F) − 1) + GMIN u_be,   I_bee = ISE (exp(u_be/U_E) − 1)
    I_bcr = IS (exp(u_bc/U_R) − 1) + GMIN u_bc,   I_bcc = ISC (exp(u_bc/U_C) − 1)
    q_1 = 1/(1 − u_bc/VAF − u_be/VAR),   q_2 = I_bef/IKF + I_bcr/IKR
    s = 1 + 4 q_2 − ε,   q_b = (q_1/2) (1 + √(½(√(s² + ε²) + s) + ε)),   ε = 1e-4
    I_C = (I_bef − I_bcr)/q_b − I_bcr/BR − I_bcc,   I_B = I_bef/BF + I_bee + I_bcr/BR + I_bcc

u_be > 80 U_F이면 지수는 접선으로 잇는다 (I_bee도 같은 문턱 80 U_F에서). 베이스 저항은 IRB = ∞이면
r_bb = RBM + (RB − RBM)/q_b, 아니면 r_bb = RBM + 3 (RB − RBM) (tan z − z)/(z tan² z),
z = (√(1 + 144 I_B/(π² IRB)) − 1)/((24/π²) √(I_B/IRB))다. 내부 미지수 1은 B → b 전류 i_rb이고 식은
V_B − V_b = r_bb i_rb다.

접합 용량을 켜면 상태 (u_be, u_bc, [u_bx], [u_cs])와 전하 전류 내부 미지수를 둔다:

    Q_be = τ_F I_bef + Q_dep(u_be; CJE, VJE, MJE),   τ_F = TF (1 + XTF e^{u_bc/(1.44 VTF)} (I_bef/(I_bef + ITF))²)/q_b
    Q_bc = TR I_bcr + XCJC Q_dep(u_bc; CJC, VJC, MJC)       (안쪽 b–c)
    Q_bx = (1 − XCJC) Q_dep(u_bx; CJC, VJC, MJC)           (바깥 B–c, u_bx = p (V_B − V_c))
    Q_cs = 공핍 (u_cs < 0) 또는 CJS (1 + MJS u_cs/(2 VJS)) u_cs   (u_cs = p (V_S − V_c), SPICE3 꼴, 가정)

dQ/dt = 전하 전류이고 Q_be는 u_be, u_bc 둘에 따라 바뀐다 (2×2 용량 행렬, 아래 삼각).
"""
struct SpiceBipolarCore <: Component
    polarity::Float64
    saturation_current_A::Float64
    forward_beta::Float64
    reverse_beta::Float64
    forward_emission_V::Float64
    reverse_emission_V::Float64
    leakage_be_current_A::Float64
    leakage_be_emission_V::Float64
    leakage_bc_current_A::Float64
    leakage_bc_emission_V::Float64
    forward_early_V::Float64
    reverse_early_V::Float64
    forward_knee_A::Float64
    reverse_knee_A::Float64
    base_resistance_Ohm::Float64
    minimum_base_resistance_Ohm::Float64
    base_half_current_A::Float64
    minimum_conductance_S::Float64
    capacitance::Bool
    has_external_bc::Bool
    has_substrate::Bool
    be_capacitance_F::Float64
    be_potential_V::Float64
    be_grading::Float64
    bc_capacitance_F::Float64
    bc_potential_V::Float64
    bc_grading::Float64
    bc_fraction::Float64
    substrate_capacitance_F::Float64
    substrate_potential_V::Float64
    substrate_grading::Float64
    depletion_coefficient::Float64
    forward_transit_s::Float64
    transit_bias::Float64
    transit_voltage_V::Float64
    transit_current_A::Float64
    reverse_transit_s::Float64
    initial_states::Vector{Float64}
end

"""
    SpiceBipolarTransistor

SPICE NPN·PNP 합성 부품이다. 바깥 포트 (B, C, E, S). 하위 부품:

    rc (C, c), re (E, e)            Foundation `Resistor`, 저항이 0이면 없다
    core = SpiceBipolarCore (B, b, c, e, S)

`SpiceNPN`, `SpicePNP`로 만든다.
"""
struct SpiceBipolarTransistor <: CompositeComponent
    core::SpiceBipolarCore
    collector_resistance_Ohm::Float64
    emitter_resistance_Ohm::Float64
end

composite_port_domains(::SpiceBipolarTransistor) = (Electrical, Electrical, Electrical, Electrical)

function composite_parts(composite::SpiceBipolarTransistor)
    parts = Tuple{String, Component, Tuple}[]
    collector = ee_terminal_node!(parts, "rc", 2, "c", composite.collector_resistance_Ohm)
    emitter = ee_terminal_node!(parts, "re", 3, "e", composite.emitter_resistance_Ohm)
    push!(parts, ("core", composite.core, (1, "b", collector, emitter, 4)))
    return parts
end

"""
    spice_junction_potential_V(potential_V, device_K, measurement_K)

SPICE 접합 전위의 온도 보정 [V]:

    VJ(T) = VJ r − 3 U_T ln r − r EG(T_m) + EG(T),   r = T/T_m,   EG(T) = 1.16 − 7.02e-4 T²/(T + 1108) [eV]
"""
function spice_junction_potential_V(potential_V, device_K, measurement_K)
    ratio = device_K / measurement_K
    measured_gap_V = 1.16 - 7.02e-4 * measurement_K^2 / (measurement_K + 1108)
    device_gap_V = 1.16 - 7.02e-4 * device_K^2 / (device_K + 1108)
    return potential_V * ratio - 3 * ee_spice_thermal_voltage_V(device_K) * log(ratio) - ratio * measured_gap_V +
        device_gap_V
end

# 접합 기울기 계수 M은 [0, 1)이어야 한다.
function spice_grading_check(grading, name)
    if grading < 0 || grading >= 1
        throw(ArgumentError("$name must be in [0, 1)"))
    end
    return grading
end

"""
    SpiceNPN(; area=1, scale=1, IS=1e-16, BF=100, NF=1, VAF=Inf, IKF=Inf, ISE=0, NE=1.5, BR=1, NR=1, VAR=Inf,
             IKR=Inf, ISC=0, NC=2, RB=1, IRB=Inf, RBM=0, RE=1e-4, RC=0.01, junction_capacitance=false, FC=0.5,
             initial_condition=false, ICVBE=0, ICVCE=0, CJE=0, VJE=0.75, MJE=0.33, TF=0, XTF=0, VTF=Inf, ITF=0,
             CJC=0, VJC=0.75, MJC=0.33, XCJC=1, TR=0, CJS=0, VJS=0.75, MJS=0, temperature=:device, XTB=0, EG=1.11,
             XTI=3, TOFFSET=0, TFIXED=300.15, TMEAS=300.15, circuit_temperature_K=300.15, GMIN=1e-12, polarity=:n)

SPICE NPN (Gummel-Poon)이다. 포트 (B, C, E, S). 식은 `SpiceBipolarCore`를 본다.

면적: IS, ISE, ISC, IKF, IKR, IRB, ITF, CJE, CJC, CJS에 AREA·SCALE을 곱하고 RB, RBM, RE, RC는 나눈다.
온도 T = T_C + TOFFSET (`:device`) 또는 TFIXED (`:fixed`), r = T/TMEAS:

    IS(T) = IS r^XTI exp((r − 1) EG/U_T),   β(T) = β r^XTB
    ISE(T) = ISE r^(−XTB) (IS(T)/IS)^(1/NE),   ISC(T) = ISC r^(−XTB) (IS(T)/IS)^(1/NC)
    VJ(T)는 `spice_junction_potential_V`, CJ(T) = CJ (1 + MJ (400e-6 (T − TMEAS) − (VJ(T) − VJ)/VJ)) (B-E, B-C)

접합 용량을 켜면 CJE, CJC, XCJC는 양수여야 한다. RB = RBM = 0이면 바깥 B-C 전하는 안쪽에 합친다 (XCJC = 1).
`initial_condition`이 true면 처음 u_be = ICVBE, u_bc = u_bx = ICVBE − ICVCE이고, 아니면 0이다. u_cs는 0에서 시작한다.
잡음, 열 포트는 없다.
"""
function SpiceNPN(; area=1, scale=1, IS=1e-16, BF=100, NF=1, VAF=Inf, IKF=Inf, ISE=0, NE=1.5, BR=1, NR=1, VAR=Inf,
                  IKR=Inf, ISC=0, NC=2, RB=1, IRB=Inf, RBM=0, RE=1e-4, RC=0.01, junction_capacitance=false, FC=0.5,
                  initial_condition=false, ICVBE=0, ICVCE=0, CJE=0, VJE=0.75, MJE=0.33, TF=0, XTF=0, VTF=Inf,
                  ITF=0, CJC=0, VJC=0.75, MJC=0.33, XCJC=1, TR=0, CJS=0, VJS=0.75, MJS=0, temperature=:device,
                  XTB=0, EG=1.11, XTI=3, TOFFSET=0, TFIXED=300.15, TMEAS=300.15, circuit_temperature_K=300.15,
                  GMIN=1e-12, polarity=:n)
    p = ee_polarity_sign(polarity)
    factor = positive_electrical_parameter(area, :area) * positive_electrical_parameter(scale, :scale)
    if temperature === :device
        device_K = positive_electrical_parameter(circuit_temperature_K, :circuit_temperature_K) +
            finite_electrical_parameter(TOFFSET, :TOFFSET)
    elseif temperature === :fixed
        device_K = positive_electrical_parameter(TFIXED, :TFIXED)
    else
        throw(ArgumentError("temperature must be :device or :fixed"))
    end
    measurement_K = positive_electrical_parameter(TMEAS, :TMEAS)
    ratio = device_K / measurement_K
    thermal_V = ee_spice_thermal_voltage_V(device_K)
    # 포화 전류와 β의 온도 보정.
    saturation_scale = ratio^finite_electrical_parameter(XTI, :XTI) *
        exp((ratio - 1) * positive_electrical_parameter(EG, :EG) / thermal_V)
    saturation_A = positive_electrical_parameter(IS, :IS) * factor * saturation_scale
    beta_scale = ratio^finite_electrical_parameter(XTB, :XTB)
    NE = positive_electrical_parameter(NE, :NE)
    NC = positive_electrical_parameter(NC, :NC)
    leakage_be_A = ee_nonnegative_parameter(ISE, :ISE) * factor / beta_scale * saturation_scale^(1 / NE)
    leakage_bc_A = ee_nonnegative_parameter(ISC, :ISC) * factor / beta_scale * saturation_scale^(1 / NC)
    forward_knee_A = ee_positive_or_infinite_parameter(IKF, :IKF) * factor
    reverse_knee_A = ee_positive_or_infinite_parameter(IKR, :IKR) * factor
    base_Ohm = ee_nonnegative_parameter(RB, :RB) / factor
    minimum_base_Ohm = ee_nonnegative_parameter(RBM, :RBM) / factor
    if minimum_base_Ohm > base_Ohm
        throw(ArgumentError("RBM must not exceed RB"))
    end
    capacitance = Bool(junction_capacitance)
    FC = finite_electrical_parameter(FC, :FC)
    if FC < 0 || FC >= 0.95
        throw(ArgumentError("FC must be in [0, 0.95)"))
    end
    XCJC = finite_electrical_parameter(XCJC, :XCJC)
    if XCJC < 0 || XCJC > 1
        throw(ArgumentError("XCJC must be in [0, 1]"))
    end
    delta_K = device_K - measurement_K
    VJE = positive_electrical_parameter(VJE, :VJE)
    VJC = positive_electrical_parameter(VJC, :VJC)
    MJE = finite_electrical_parameter(MJE, :MJE)
    MJC = finite_electrical_parameter(MJC, :MJC)
    MJS = finite_electrical_parameter(MJS, :MJS)
    spice_grading_check(MJE, :MJE)
    spice_grading_check(MJC, :MJC)
    spice_grading_check(MJS, :MJS)
    be_potential_V = spice_junction_potential_V(VJE, device_K, measurement_K)
    bc_potential_V = spice_junction_potential_V(VJC, device_K, measurement_K)
    be_F = ee_nonnegative_parameter(CJE, :CJE) * factor * (1 + MJE * (400e-6 * delta_K - (be_potential_V - VJE) / VJE))
    bc_F = ee_nonnegative_parameter(CJC, :CJC) * factor * (1 + MJC * (400e-6 * delta_K - (bc_potential_V - VJC) / VJC))
    substrate_F = ee_nonnegative_parameter(CJS, :CJS) * factor
    if capacitance && (be_F <= 0 || bc_F <= 0 || XCJC <= 0)
        throw(ArgumentError("junction capacitance needs positive CJE, CJC and XCJC"))
    end
    has_external_bc = capacitance && XCJC < 1 && base_Ohm > 0
    if base_Ohm == 0
        XCJC = 1.0
    end
    has_substrate = capacitance && substrate_F > 0
    states = Float64[]
    if capacitance
        if Bool(initial_condition)
            be_V = finite_electrical_parameter(ICVBE, :ICVBE)
            bc_V = be_V - finite_electrical_parameter(ICVCE, :ICVCE)
        else
            be_V = 0.0
            bc_V = 0.0
        end
        push!(states, be_V)
        push!(states, bc_V)
        if has_external_bc
            push!(states, bc_V)
        end
        if has_substrate
            push!(states, 0.0)
        end
    end
    core = SpiceBipolarCore(p, saturation_A, positive_electrical_parameter(BF, :BF) * beta_scale,
        positive_electrical_parameter(BR, :BR) * beta_scale, positive_electrical_parameter(NF, :NF) * thermal_V,
        positive_electrical_parameter(NR, :NR) * thermal_V, leakage_be_A, NE * thermal_V, leakage_bc_A,
        NC * thermal_V, ee_positive_or_infinite_parameter(VAF, :VAF), ee_positive_or_infinite_parameter(VAR, :VAR),
        forward_knee_A, reverse_knee_A, base_Ohm, minimum_base_Ohm,
        ee_positive_or_infinite_parameter(IRB, :IRB) * factor, ee_nonnegative_parameter(GMIN, :GMIN), capacitance,
        has_external_bc, has_substrate, be_F, be_potential_V, MJE, bc_F, bc_potential_V, MJC, XCJC, substrate_F,
        positive_electrical_parameter(VJS, :VJS), MJS, FC, ee_nonnegative_parameter(TF, :TF),
        ee_nonnegative_parameter(XTF, :XTF), ee_positive_or_infinite_parameter(VTF, :VTF),
        ee_nonnegative_parameter(ITF, :ITF) * factor, ee_nonnegative_parameter(TR, :TR), states)
    return SpiceBipolarTransistor(core, ee_nonnegative_parameter(RC, :RC) / factor,
        ee_nonnegative_parameter(RE, :RE) / factor)
end

"""
    SpicePNP(; kwargs...)

SPICE PNP다. `SpiceNPN(; polarity=:p, kwargs...)`와 같다 (극성 전압 u = −v, 단자 전류 −I).
"""
SpicePNP(; kwargs...) = SpiceNPN(; polarity=:p, kwargs...)

port_domains(::SpiceBipolarCore) = (Electrical, Electrical, Electrical, Electrical, Electrical)
# 상태: u_be, u_bc, [u_bx], [u_cs]. 내부 미지수: i_rb, 그리고 상태마다 전하 전류.
component_states(component::SpiceBipolarCore) = length(component.initial_states)
component_internals(component::SpiceBipolarCore) = 1 + length(component.initial_states)
initial_states(component::SpiceBipolarCore) = copy(component.initial_states)
has_state_dependent_coefficients(component::SpiceBipolarCore) = component.capacitance
is_linear(::SpiceBipolarCore) = false

# 접선 연장 지수: x ≤ 80이면 (eˣ, eˣ), 넘으면 ((x − 79) e⁸⁰, e⁸⁰).
@inline function spice_bjt_exponential(x)
    if x > EE_SPICE_BJT_EXPONENT_LIMIT
        slope = exp(EE_SPICE_BJT_EXPONENT_LIMIT)
        return (x - 79) * slope, slope
    end
    value = exp(x)
    return value, value
end

# 누설 전류 I = I_s (exp(u/U) − 1). u > 80 U_main이면 그 점의 접선으로 잇는다 (문서 규칙).
@inline function spice_bjt_leakage_A(current_A, emission_V, main_emission_V, voltage_V)
    if current_A == 0
        return 0.0, 0.0
    end
    limit_V = EE_SPICE_BJT_EXPONENT_LIMIT * main_emission_V
    if voltage_V > limit_V
        slope = exp(limit_V / emission_V) / emission_V
        return current_A * ((voltage_V - limit_V + emission_V) * slope - 1), current_A * slope
    end
    value = exp(voltage_V / emission_V)
    return current_A * (value - 1), current_A * value / emission_V
end

"""
    spice_bjt_static(component::SpiceBipolarCore, base_emitter_V, base_collector_V)

극성 전압 (u_be, u_bc)에서 정적 전류와 미분을 담은 NamedTuple을 돌려준다:
I_C, I_B, I_bef, I_bcr, q_b와 각 (∂/∂u_be, ∂/∂u_bc). 식은 `SpiceBipolarCore`를 본다.
"""
function spice_bjt_static(component::SpiceBipolarCore, base_emitter_V, base_collector_V)
    gmin = component.minimum_conductance_S
    forward_value, forward_slope = spice_bjt_exponential(base_emitter_V / component.forward_emission_V)
    bef_A = component.saturation_current_A * (forward_value - 1) + gmin * base_emitter_V
    bef_S = component.saturation_current_A * forward_slope / component.forward_emission_V + gmin
    reverse_value, reverse_slope = spice_bjt_exponential(base_collector_V / component.reverse_emission_V)
    bcr_A = component.saturation_current_A * (reverse_value - 1) + gmin * base_collector_V
    bcr_S = component.saturation_current_A * reverse_slope / component.reverse_emission_V + gmin
    bee_A, bee_S = spice_bjt_leakage_A(component.leakage_be_current_A, component.leakage_be_emission_V,
        component.forward_emission_V, base_emitter_V)
    bcc_A, bcc_S = spice_bjt_leakage_A(component.leakage_bc_current_A, component.leakage_bc_emission_V,
        component.reverse_emission_V, base_collector_V)
    # q_1 (Early 효과)와 q_2 (고준위 주입).
    early = 1 - base_collector_V / component.forward_early_V - base_emitter_V / component.reverse_early_V
    q1 = 1 / early
    q1_be = q1^2 / component.reverse_early_V
    q1_bc = q1^2 / component.forward_early_V
    q2 = bef_A / component.forward_knee_A + bcr_A / component.reverse_knee_A
    q2_be = bef_S / component.forward_knee_A
    q2_bc = bcr_S / component.reverse_knee_A
    # q_b = (q_1/2)(1 + √(m + ε)), m = ½(√(s² + ε²) + s), s = 1 + 4 q_2 − ε.
    epsilon = EE_SPICE_BJT_EPSILON
    shifted = 1 + 4 * q2 - epsilon
    root = sqrt(shifted^2 + epsilon^2)
    smooth_max = 0.5 * (root + shifted)
    smooth_slope = 0.5 * (shifted / root + 1)
    inner = sqrt(smooth_max + epsilon)
    qb = q1 / 2 * (1 + inner)
    qb_q2 = q1 / 2 * (0.5 / inner) * smooth_slope * 4
    qb_be = (1 + inner) / 2 * q1_be + qb_q2 * q2_be
    qb_bc = (1 + inner) / 2 * q1_bc + qb_q2 * q2_bc
    transport_A = (bef_A - bcr_A) / qb
    transport_be = bef_S / qb - transport_A / qb * qb_be
    transport_bc = -bcr_S / qb - transport_A / qb * qb_bc
    collector_A = transport_A - bcr_A / component.reverse_beta - bcc_A
    collector_be = transport_be
    collector_bc = transport_bc - bcr_S / component.reverse_beta - bcc_S
    base_A = bef_A / component.forward_beta + bee_A + bcr_A / component.reverse_beta + bcc_A
    base_be = bef_S / component.forward_beta + bee_S
    base_bc = bcr_S / component.reverse_beta + bcc_S
    return (; collector_A, collector_be, collector_bc, base_A, base_be, base_bc, bef_A, bef_S, bcr_A, bcr_S, qb,
        qb_be, qb_bc)
end

# r_bb = 3 (tan z − z)/(z tan² z)의 몫 (작은 z에서는 1 − 4z²/15).
@inline function spice_bjt_base_fraction(base_A, half_A)
    x = max(base_A, 0.0) / half_A
    if x < 1e-20
        return 1.0
    end
    angle = (sqrt(1 + 144 * x / pi^2) - 1) / (24 / pi^2 * sqrt(x))
    if angle < 1e-4
        return 1 - 4 * angle^2 / 15
    end
    return 3 * (tan(angle) - angle) / (angle * tan(angle)^2)
end

"""
    spice_bjt_base_resistance_Ohm(component::SpiceBipolarCore, static)

베이스 저항 r_bb [Ω]와 (∂r_bb/∂u_be, ∂r_bb/∂u_bc)를 돌려준다. `static`은 `spice_bjt_static`의 결과다.
"""
function spice_bjt_base_resistance_Ohm(component::SpiceBipolarCore, static)
    minimum_Ohm = component.minimum_base_resistance_Ohm
    span_Ohm = component.base_resistance_Ohm - minimum_Ohm
    if isinf(component.base_half_current_A)
        resistance = minimum_Ohm + span_Ohm / static.qb
        slope_qb = -span_Ohm / static.qb^2
        return resistance, slope_qb * static.qb_be, slope_qb * static.qb_bc
    end
    half_A = component.base_half_current_A
    fraction = spice_bjt_base_fraction(static.base_A, half_A)
    # ∂몫/∂I_B는 야코비안에만 쓰므로 중심 차분으로 구한다.
    step_A = 1e-6 * max(abs(static.base_A), 1e-12 * half_A)
    slope = (spice_bjt_base_fraction(static.base_A + step_A, half_A) -
        spice_bjt_base_fraction(static.base_A - step_A, half_A)) / (2 * step_A)
    resistance = minimum_Ohm + span_Ohm * fraction
    return resistance, span_Ohm * slope * static.base_be, span_Ohm * slope * static.base_bc
end

@inline function evaluate!(residual, jacobian, component::SpiceBipolarCore, view, point, mode)
    p = component.polarity
    base_emitter_V = p * (across(point, view, 2) - across(point, view, 4))
    base_collector_V = p * (across(point, view, 2) - across(point, view, 3))
    static = spice_bjt_static(component, base_emitter_V, base_collector_V)
    # 정적 단자 전류 (b, c, e). ∂/∂(e_b, e_c, e_e): u_be → (1, 0, −1), u_bc → (1, −1, 0).
    ports = (2, 3, 4)
    c_be = static.collector_be
    c_bc = static.collector_bc
    b_be = static.base_be
    b_bc = static.base_bc
    ee_add_port_current!(residual, jacobian, view, 3, p * static.collector_A, ports, (c_be + c_bc, -c_bc, -c_be))
    ee_add_port_current!(residual, jacobian, view, 2, p * static.base_A, ports, (b_be + b_bc, -b_bc, -b_be))
    emitter_gradients = (-(c_be + c_bc + b_be + b_bc), c_bc + b_bc, c_be + b_be)
    ee_add_port_current!(residual, jacobian, view, 4, -p * (static.collector_A + static.base_A), ports,
        emitter_gradients)
    # 베이스 저항: i_rb는 B에서 b로 흐른다. 식 V_B − V_b − r_bb i_rb = 0.
    base_current_A = internal(point, view, 1)
    add_flow!(residual, view, 1, base_current_A)
    add_flow!(residual, view, 2, -base_current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    resistance, resistance_be, resistance_bc = spice_bjt_base_resistance_Ohm(component, static)
    add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 2) - resistance * base_current_A)
    row = view.internals[1]
    add_jacobian!(jacobian, row, port_node(view, 1), 1.0)
    add_jacobian!(jacobian, row, port_node(view, 2), -1.0 - p * base_current_A * (resistance_be + resistance_bc))
    add_jacobian!(jacobian, row, port_node(view, 3), p * base_current_A * resistance_bc)
    add_jacobian!(jacobian, row, port_node(view, 4), p * base_current_A * resistance_be)
    add_jacobian!(jacobian, row, row, -resistance)
    if component.capacitance
        # 전하 전류 (극성): 상태 k의 접합 (양극 포트, 음극 포트)으로 흐른다. 식 p (V_+ − V_−) − u_k = 0.
        for (k, (positive, negative)) in enumerate(spice_bjt_charge_ports(component))
            charge_A = internal(point, view, k + 1)
            add_flow!(residual, view, positive, p * charge_A)
            add_flow!(residual, view, negative, -p * charge_A)
            stamp_internal_flow!(jacobian, view, positive, negative, k + 1, p)
            add_equation!(residual, view, k + 1,
                p * (across(point, view, positive) - across(point, view, negative)) - state(point, view, k))
            charge_row = view.internals[k + 1]
            add_jacobian!(jacobian, charge_row, port_node(view, positive), p)
            add_jacobian!(jacobian, charge_row, port_node(view, negative), -p)
        end
    end
    return nothing
end

# 전하 상태의 (양극, 음극) 포트: Q_be (b, e), Q_bc (b, c), [Q_bx (B, c)], [Q_cs (S, c)].
function spice_bjt_charge_ports(component::SpiceBipolarCore)
    ports = [(2, 4), (2, 3)]
    if component.has_external_bc
        push!(ports, (1, 3))
    end
    if component.has_substrate
        push!(ports, (5, 3))
    end
    return ports
end

"""
    spice_depletion_charge_C(capacitance_F, potential_V, grading, coefficient, voltage_V)

SPICE 공핍 전하 Q_dep [C]와 용량 dQ_dep/dv [F]. v < FC VJ이면 C VJ (1 − (1 − v/VJ)^(1−M))/(1 − M),
아니면 C (F1 + (F3 (v − FC VJ) + M (v² − (FC VJ)²)/(2 VJ))/F2), F1 = VJ (1 − (1 − FC)^(1−M))/(1 − M),
F2 = (1 − FC)^(1+M), F3 = 1 − FC (1 + M)다.
"""
function spice_depletion_charge_C(capacitance_F, potential_V, grading, coefficient, voltage_V)
    threshold_V = coefficient * potential_V
    if voltage_V < threshold_V
        base = 1 - voltage_V / potential_V
        charge = capacitance_F * potential_V * (1 - base^(1 - grading)) / (1 - grading)
        return charge, capacitance_F * base^(-grading)
    end
    factor1 = potential_V * (1 - (1 - coefficient)^(1 - grading)) / (1 - grading)
    factor2 = (1 - coefficient)^(1 + grading)
    factor3 = 1 - coefficient * (1 + grading)
    charge = capacitance_F * (factor1 + (factor3 * (voltage_V - threshold_V) +
        grading * (voltage_V^2 - threshold_V^2) / (2 * potential_V)) / factor2)
    return charge, capacitance_F / factor2 * (factor3 + grading * voltage_V / potential_V)
end

# B-E 확산 전하 τ_F I_bef의 (∂/∂u_be, ∂/∂u_bc).
function spice_bjt_diffusion_capacitance(component::SpiceBipolarCore, static, base_collector_V)
    transit_s = component.forward_transit_s
    if transit_s == 0
        return 0.0, 0.0
    end
    bef_A = static.bef_A
    bef_S = static.bef_S
    if component.transit_current_A > 0
        ratio = bef_A / (bef_A + component.transit_current_A)
        ratio_be = component.transit_current_A * bef_S / (bef_A + component.transit_current_A)^2
    else
        ratio = 1.0
        ratio_be = 0.0
    end
    exponential = exp(base_collector_V / (1.44 * component.transit_voltage_V))
    bias = 1 + component.transit_bias * exponential * ratio^2
    bias_be = component.transit_bias * exponential * 2 * ratio * ratio_be
    bias_bc = component.transit_bias * exponential * ratio^2 / (1.44 * component.transit_voltage_V)
    modified_s = transit_s * bias / static.qb
    modified_be = transit_s * (bias_be * static.qb - bias * static.qb_be) / static.qb^2
    modified_bc = transit_s * (bias_bc * static.qb - bias * static.qb_bc) / static.qb^2
    return modified_be * bef_A + modified_s * bef_S, modified_bc * bef_A
end

@inline function state_derivatives!(dx, component::SpiceBipolarCore, view, point, mode)
    if !component.capacitance
        return nothing
    end
    base_emitter_V = state(point, view, 1)
    base_collector_V = state(point, view, 2)
    static = spice_bjt_static(component, base_emitter_V, base_collector_V)
    coefficient = component.depletion_coefficient
    # Q_bc (안쪽): TR I_bcr + XCJC Q_dep. 용량 C_22.
    _, bc_depletion_F = spice_depletion_charge_C(component.bc_capacitance_F, component.bc_potential_V,
        component.bc_grading, coefficient, base_collector_V)
    bc_F = component.reverse_transit_s * static.bcr_S + component.bc_fraction * bc_depletion_F
    bc_rate = internal(point, view, 3) / bc_F
    # Q_be: C_11 u̇_be + C_12 u̇_bc = i_be.
    _, be_depletion_F = spice_depletion_charge_C(component.be_capacitance_F, component.be_potential_V,
        component.be_grading, coefficient, base_emitter_V)
    diffusion_be, diffusion_bc = spice_bjt_diffusion_capacitance(component, static, base_collector_V)
    be_rate = (internal(point, view, 2) - diffusion_bc * bc_rate) / (diffusion_be + be_depletion_F)
    dx[view.states[1]] = be_rate
    dx[view.states[2]] = bc_rate
    k = 3
    if component.has_external_bc
        external_V = state(point, view, k)
        _, external_F = spice_depletion_charge_C(component.bc_capacitance_F, component.bc_potential_V,
            component.bc_grading, coefficient, external_V)
        dx[view.states[k]] = internal(point, view, k + 1) / ((1 - component.bc_fraction) * external_F)
        k += 1
    end
    if component.has_substrate
        substrate_V = state(point, view, k)
        dx[view.states[k]] = internal(point, view, k + 1) / spice_bjt_substrate_capacitance_F(component, substrate_V)
    end
    return nothing
end

"""
    spice_bjt_substrate_capacitance_F(component::SpiceBipolarCore, voltage_V)

기판 접합 용량 dQ_cs/du_cs [F]: u < 0이면 CJS (1 − u/VJS)^(−MJS), 아니면 CJS (1 + MJS u/VJS)다.
"""
function spice_bjt_substrate_capacitance_F(component::SpiceBipolarCore, voltage_V)
    if voltage_V < 0
        return component.substrate_capacitance_F * (1 - voltage_V / component.substrate_potential_V)^(-component.substrate_grading)
    end
    return component.substrate_capacitance_F * (1 + component.substrate_grading * voltage_V / component.substrate_potential_V)
end

@inline function newton_step_scale(component::SpiceBipolarCore, view, point, step)
    # 접합 용량이 있으면 접합 전압은 상태라서 대수 풀이에서 제한하지 않는다 (`SpiceDiode`와 같음).
    if component.capacitance
        return 1.0
    end
    p = component.polarity
    forward_V = component.forward_emission_V
    reverse_V = component.reverse_emission_V
    saturation_A = max(component.saturation_current_A, 1e-300)
    forward_critical_V = forward_V * log(forward_V / (sqrt(2) * saturation_A))
    reverse_critical_V = reverse_V * log(reverse_V / (sqrt(2) * saturation_A))
    base_emitter_V = p * (across(point, view, 2) - across(point, view, 4))
    base_collector_V = p * (across(point, view, 2) - across(point, view, 3))
    emitter_scale = ee_pnjlim_scale(base_emitter_V, ee_polarized_change(p, step, view, 2, 4), forward_V,
        forward_critical_V)
    collector_scale = ee_pnjlim_scale(base_collector_V, ee_polarized_change(p, step, view, 2, 3), reverse_V,
        reverse_critical_V)
    return min(emitter_scale, collector_scale)
end
