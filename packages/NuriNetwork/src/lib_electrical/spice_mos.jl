# 작업 310r: SPICE NMOS, SPICE PMOS (Level 1, Level 3).
#
# 식 출처는 MathWorks 문서 (SPICE NMOS)다. ee_lib 원본은 암호화 .sscp다. 블록은 합성 부품이다: 드레인·소스 직렬
# 저항은 Foundation `Resistor` (rd, rs)이고, 핵심 부품 `SpiceMOSCore`가 채널 전류, 벌크 접합 전류, 겹침·접합 전하를
# 맡는다. 극성 p는 N 채널 +1, P 채널 −1이다 (극성 전압 v = p e, 단자 전류 p I).
#
# 전하 상태: 용량 가지 (G–s, G–d, G–B 겹침, B–d, B–s 접합)는 고리를 만들 수 있다 (예: G–s, G–B, B–s). 그래서 가지
# 전압 대신 용량으로 이어진 마디 묶음마다 뿌리 마디를 정하고, 뿌리가 아닌 마디의 전압 u = p (V_n − V_root)를 상태로
# 둔다. 내부 미지수 w = du/dt이고 가지 전류는 i = C(v) (w_+ − w_−)다. 제약 p (V_n − V_root) − u = 0.

const EE_SPICE_MOS_VACUUM_F_M = 8.854214871e-12
const EE_SPICE_MOS_OXIDE_F_M = 3.9 * EE_SPICE_MOS_VACUUM_F_M
const EE_SPICE_MOS_SILICON_F_M = 11.7 * EE_SPICE_MOS_VACUUM_F_M
const EE_SPICE_MOS_CHARGE_C = EE_SPICE_CHARGE_C

"""
    SpiceMOSCapacitor

SPICE MOS 용량 가지 하나다. 포트 번호 (plus, minus)는 핵심 부품 포트 (G = 1, d = 2, s = 3, B = 4)다. 겹침 용량은
선형 C v, 접합 용량은 바닥 + 측벽 SPICE 공핍 전하 (`spice_depletion_charge_C`)다.
"""
struct SpiceMOSCapacitor
    plus::Int
    minus::Int
    linear_F::Float64
    bottom_F::Float64
    sidewall_F::Float64
    potential_V::Float64
    bottom_grading::Float64
    sidewall_grading::Float64
    depletion_coefficient::Float64
end

"""
    SpiceMOSCore

SPICE NMOS·PMOS의 핵심 부품이다. 포트 (G, d, s, B): 게이트, 안쪽 드레인, 안쪽 소스, 벌크. 극성 전압 v_gs, v_ds,
v_bs에서 채널 전류 I_ds (d → s)는 `spice_mos_channel_A`, 벌크 접합 전류는

    I_bd = IS_bd (exp(v_bd/U) − 1) + GMIN v_bd,   I_bs = IS_bs (exp(v_bs/U) − 1) + GMIN v_bs   (v > 80 U에서 접선)

이다 (U = N k T/q). 용량 가지가 있으면 마디 묶음의 상대 전압이 상태이고 i = C(v) dv/dt다.
"""
struct SpiceMOSCore <: Component
    polarity::Float64
    level::Int
    beta_A_V2::Float64
    builtin_V::Float64
    gamma_sqrtV::Float64
    phi_V::Float64
    modulation_1_V::Float64
    thermal_V::Float64
    effective_length_m::Float64
    width_m::Float64
    lateral_diffusion_m::Float64
    junction_depth_m::Float64
    theta_1_V::Float64
    eta_term_V_V::Float64
    kappa_1_V::Float64
    vmax_m_s::Float64
    mobility_m2_V_s::Float64
    fast_states::Float64
    narrow_V::Float64
    depletion_m2_V::Float64
    bulk_drain_A::Float64
    bulk_source_A::Float64
    emission_V::Float64
    minimum_conductance_S::Float64
    capacitors::Vector{SpiceMOSCapacitor}
    roots::NTuple{4, Int}
    state_of_port::NTuple{4, Int}
    initial_states::Vector{Float64}
    # 사용자가 준 키워드 (회로 환경 `EnvironmentParameters`를 받을 때 다시 만드는 데 쓴다).
    keywords::Dict{Symbol, Any}
end

"""
    SpiceMOS

SPICE NMOS·PMOS 합성 부품이다. 바깥 포트 (G, D, S, B). 하위 부품:

    rd (D, d), rs (S, s)            Foundation `Resistor`, 저항이 0이면 없다
    core = SpiceMOSCore (G, d, s, B)

`SpiceNMOS`, `SpicePMOS`로 만든다.
"""
struct SpiceMOS <: CompositeComponent
    core::SpiceMOSCore
    drain_resistance_Ohm::Float64
    source_resistance_Ohm::Float64
end

composite_port_domains(::SpiceMOS) = (Electrical, Electrical, Electrical, Electrical)

function composite_parts(composite::SpiceMOS)
    parts = Tuple{String, Component, Tuple}[]
    drain = ee_terminal_node!(parts, "rd", 2, "d", composite.drain_resistance_Ohm)
    source = ee_terminal_node!(parts, "rs", 3, "s", composite.source_resistance_Ohm)
    push!(parts, ("core", composite.core, (1, drain, source, 4)))
    return parts
end

"""
    SpiceNMOS(; level=1, area=1, scale=1, L=1e-4, W=1e-4, LD=0, KP=2e-5, VTO=0, GAMMA=0, PHI=0.6, LAMBDA=0,
              IS=1e-14, JS=0, N=1, AD=0, AS=0, PD=0, PS=0, RD=0, RS=0, RSH=0, NRD=1, NRS=1, TOX=1e-7, NSUB=0,
              U0=600, THETA=0, ETA=0, KAPPA=0.2, VMAX=0, NFS=0, XJ=0, DELTA=0, junction_capacitance=false,
              CBD=0, CBS=0, CJ=0, MJ=0.5, CJSW=0, MJSW=0.33, PB=0.8, FC=0.5, CGSO=0, CGDO=0, CGBO=0,
              intrinsic_capacitance=:none, initial_condition=false, ICVDS=0, ICVGS=0, ICVBS=0,
              temperature=:device, TFIXED=300.15, TOFFSET=0, circuit_temperature_K=300.15, GMIN=1e-12,
              TMEAS=300.15, polarity=:n)

SPICE NMOS다. 포트 (G, D, S, B). 식은 `spice_mos_channel_A`를 본다. 단위는 SPICE 관례다: 길이 m, KP A/V²,
U0 cm²/(V s), NSUB cm⁻³, NFS cm⁻², TOX m, CJ F/m², CJSW F/m, CGxO F/m.

- 면적: KP, IS, JS, CBD, CBS, CJ, CJSW, CGSO, CGDO, CGBO ×AREA·SCALE, 저항 ÷AREA·SCALE.
- β = KP W/(L − 2 LD), VBI = VTO − GAMMA √PHI.
- 벌크 접합: IS_bd = JS AD (JS ≠ 0, AD ≠ 0) 아니면 IS (IS_bs는 AS). 바닥 용량 CBD (> 0) 아니면 CJ AD, 측벽 CJSW PD.
- 겹침 전하: Q_gs = CGSO W v_gs, Q_gd = CGDO W v_gd, Q_gb = CGBO (L − 2 LD) v_gb.
- 저항: RD > 0이면 RD, 아니면 RSH NRD (소스도 같음).
- 온도 T = T_C + TOFFSET (`:device`) 또는 TFIXED (`:fixed`)는 열 전압 (접합, 약반전)에 쓴다. T ≠ TMEAS이면
  SPICE3 온도 보정을 한다 (PC 측정 docs/problems/313c-pc-probe.md 7절, 옛 상수 k, q): KP(T) = KP (T/T_m)^−1.5
  (U0도 같다), E_g(T) = 1.16 − 7.02e-4 T²/(T + 1108), IS(T) = IS exp(−E_g(T)/V_t(T) + E_g(T_m)/V_t(T_m)) (JS도 같다),
  pb(T) = −2 V_t (1.5 ln(T/300.15) − E_g(T)/(2 V_t) + 1.1150877/(2 V_t(300.15))), φ(T) = (T/T_m)(PHI − pb(T_m)) + pb(T),
  VBI(T) = VTO − GAMMA √PHI + p (E_g(T_m) − E_g(T))/2 + (φ(T) − PHI)/2 (p는 극성 부호), 채널 식의 PHI 자리에 φ(T).
  접합 용량의 PB 온도 보정은 하지 않는다 (측정 없음).

`junction_capacitance`가 true면 벌크 접합 전하를 둔다. `intrinsic_capacitance`는 `:none`만 된다 (Meyer, 전하 보존
모델은 아직 없다). 처음 조건을 켜면 처음 상태는 v_gs = ICVGS, v_ds = ICVDS, v_bs = ICVBS에서 정하고 아니면 0이다.
"""
SpiceNMOS(; keywords...) = spice_nmos(values(keywords); keywords...)

# `SpiceNMOS`의 본체다. `given`은 사용자가 준 키워드 모음이다.
function spice_nmos(::NamedTuple; level=1, area=1, scale=1, L=1e-4, W=1e-4, LD=0, KP=2e-5, VTO=0, GAMMA=0,
                   PHI=0.6, LAMBDA=0,
                   IS=1e-14, JS=0, N=1, AD=0, AS=0, PD=0, PS=0, RD=0, RS=0, RSH=0, NRD=1, NRS=1, TOX=1e-7, NSUB=0,
                   U0=600, THETA=0, ETA=0, KAPPA=0.2, VMAX=0, NFS=0, XJ=0, DELTA=0, junction_capacitance=false,
                   CBD=0, CBS=0, CJ=0, MJ=0.5, CJSW=0, MJSW=0.33, PB=0.8, FC=0.5, CGSO=0, CGDO=0, CGBO=0,
                   intrinsic_capacitance=:none, initial_condition=false, ICVDS=0, ICVGS=0, ICVBS=0,
                   temperature=:device, TFIXED=300.15, TOFFSET=0, circuit_temperature_K=300.15, GMIN=1e-12,
                   TMEAS=300.15, polarity=:n)
    given = ee_resolved_keywords((; level, area, scale, L, W, LD, KP, VTO, GAMMA, PHI, LAMBDA, IS, JS, N, AD, AS, PD,
        PS, RD, RS, RSH, NRD, NRS, TOX, NSUB, U0, THETA, ETA, KAPPA, VMAX, NFS, XJ, DELTA, junction_capacitance, CBD,
        CBS, CJ, MJ, CJSW, MJSW, PB, FC, CGSO, CGDO, CGBO, intrinsic_capacitance, initial_condition, ICVDS, ICVGS,
        ICVBS, temperature, TFIXED, TOFFSET, circuit_temperature_K, GMIN, TMEAS, polarity))
    p = ee_polarity_sign(polarity)
    if level != 1 && level != 3
        throw(ArgumentError("level must be 1 or 3"))
    end
    if intrinsic_capacitance !== :none
        throw(ArgumentError("intrinsic_capacitance supports only :none (Meyer and charge conservation are not implemented)"))
    end
    factor = positive_electrical_parameter(area, :area) * positive_electrical_parameter(scale, :scale)
    if temperature === :device
        device_K = positive_electrical_parameter(circuit_temperature_K, :circuit_temperature_K) +
            finite_electrical_parameter(TOFFSET, :TOFFSET)
    elseif temperature === :fixed
        device_K = positive_electrical_parameter(TFIXED, :TFIXED)
    else
        throw(ArgumentError("temperature must be :device or :fixed"))
    end
    thermal_V = ee_spice_thermal_voltage_V(device_K)
    L = positive_electrical_parameter(L, :L)
    W = positive_electrical_parameter(W, :W)
    LD = ee_nonnegative_parameter(LD, :LD)
    effective_length_m = L - 2 * LD
    if effective_length_m <= 0
        throw(ArgumentError("L - 2 LD must be positive"))
    end
    PHI = positive_electrical_parameter(PHI, :PHI)
    GAMMA = ee_nonnegative_parameter(GAMMA, :GAMMA)
    beta = positive_electrical_parameter(KP, :KP) * factor * W / effective_length_m
    builtin_V = finite_electrical_parameter(VTO, :VTO) - GAMMA * sqrt(PHI)
    measured_K = positive_electrical_parameter(TMEAS, :TMEAS)
    # SPICE3 온도 보정 (T = T_m이면 하지 않아 예전 값과 비트까지 같다).
    mobility_factor = 1.0
    saturation_factor = 1.0
    channel_phi_V = PHI
    if device_K != measured_K
        mobility_factor = (device_K / measured_K)^-1.5
        measured_gap_V = spice_mos_energy_gap_V(measured_K)
        device_gap_V = spice_mos_energy_gap_V(device_K)
        saturation_factor = exp(-device_gap_V / thermal_V + measured_gap_V / ee_spice_thermal_voltage_V(measured_K))
        channel_phi_V = (device_K / measured_K) * (PHI - spice_mos_built_in_potential_V(measured_K)) +
            spice_mos_built_in_potential_V(device_K)
        if channel_phi_V <= 0
            throw(ArgumentError("PHI at the device temperature must be positive"))
        end
        builtin_V += p * (measured_gap_V - device_gap_V) / 2 + (channel_phi_V - PHI) / 2
        beta *= mobility_factor
    end
    # Level 3 상수: COX = ε_ox/TOX, Fn = DELTA π ε_si/(2 COX W), α = 2 ε_si/(q NSUB), q NFS/COX.
    oxide_F_m2 = EE_SPICE_MOS_OXIDE_F_M / positive_electrical_parameter(TOX, :TOX)
    substrate_m3 = ee_nonnegative_parameter(NSUB, :NSUB) * 1e6
    depletion_m2_V = substrate_m3 > 0 ? 2 * EE_SPICE_MOS_SILICON_F_M / (EE_SPICE_MOS_CHARGE_C * substrate_m3) : 0.0
    narrow_V = ee_nonnegative_parameter(DELTA, :DELTA) * pi * EE_SPICE_MOS_SILICON_F_M / (2 * oxide_F_m2 * W)
    fast_states = EE_SPICE_MOS_CHARGE_C * ee_nonnegative_parameter(NFS, :NFS) * 1e4 / oxide_F_m2
    eta_term = 8.15e-22 * ee_nonnegative_parameter(ETA, :ETA) / (oxide_F_m2 * effective_length_m^3)
    emission_V = positive_electrical_parameter(N, :N) * thermal_V
    saturation_A = ee_nonnegative_parameter(IS, :IS) * factor * saturation_factor
    current_density = ee_nonnegative_parameter(JS, :JS) * factor * saturation_factor
    AD = ee_nonnegative_parameter(AD, :AD)
    AS = ee_nonnegative_parameter(AS, :AS)
    bulk_drain_A = current_density != 0 && AD != 0 ? current_density * AD : saturation_A
    bulk_source_A = current_density != 0 && AS != 0 ? current_density * AS : saturation_A
    PB = positive_electrical_parameter(PB, :PB)
    MJ = spice_grading_check(finite_electrical_parameter(MJ, :MJ), :MJ)
    MJSW = spice_grading_check(finite_electrical_parameter(MJSW, :MJSW), :MJSW)
    FC = finite_electrical_parameter(FC, :FC)
    if FC < 0 || FC >= 0.95
        throw(ArgumentError("FC must be in [0, 0.95)"))
    end
    capacitors = SpiceMOSCapacitor[]
    overlaps = ((1, 3, ee_nonnegative_parameter(CGSO, :CGSO) * factor * W),
        (1, 2, ee_nonnegative_parameter(CGDO, :CGDO) * factor * W),
        (1, 4, ee_nonnegative_parameter(CGBO, :CGBO) * factor * effective_length_m))
    for (plus, minus, capacitance_F) in overlaps
        if capacitance_F > 0
            push!(capacitors, SpiceMOSCapacitor(plus, minus, capacitance_F, 0.0, 0.0, PB, MJ, MJSW, FC))
        end
    end
    if Bool(junction_capacitance)
        CJ = ee_nonnegative_parameter(CJ, :CJ) * factor
        sidewall = ee_nonnegative_parameter(CJSW, :CJSW) * factor
        junctions = ((2, ee_nonnegative_parameter(CBD, :CBD) * factor, AD, ee_nonnegative_parameter(PD, :PD)),
            (3, ee_nonnegative_parameter(CBS, :CBS) * factor, AS, ee_nonnegative_parameter(PS, :PS)))
        for (minus, given_F, area_m2, perimeter_m) in junctions
            bottom_F = given_F > 0 ? given_F : CJ * area_m2
            sidewall_F = sidewall * perimeter_m
            if bottom_F + sidewall_F <= 0
                throw(ArgumentError("junction capacitance needs CBD/CBS or CJ·AD/AS or CJSW·PD/PS"))
            end
            push!(capacitors, SpiceMOSCapacitor(4, minus, 0.0, bottom_F, sidewall_F, PB, MJ, MJSW, FC))
        end
    end
    roots, state_of_port = spice_mos_charge_nodes(capacitors)
    states = zeros(count(!iszero, state_of_port))
    if Bool(initial_condition)
        # 소스 기준 마디 전압 (극성): G = ICVGS, d = ICVDS, s = 0, B = ICVBS.
        relative = (finite_electrical_parameter(ICVGS, :ICVGS), finite_electrical_parameter(ICVDS, :ICVDS), 0.0,
            finite_electrical_parameter(ICVBS, :ICVBS))
        for port in 1:4
            if state_of_port[port] != 0
                states[state_of_port[port]] = relative[port] - relative[roots[port]]
            end
        end
    end
    core = SpiceMOSCore(p, Int(level), beta, builtin_V, GAMMA, channel_phi_V, finite_electrical_parameter(LAMBDA, :LAMBDA),
        thermal_V, effective_length_m, W, LD, ee_nonnegative_parameter(XJ, :XJ), ee_nonnegative_parameter(THETA, :THETA),
        eta_term, ee_nonnegative_parameter(KAPPA, :KAPPA), ee_nonnegative_parameter(VMAX, :VMAX),
        positive_electrical_parameter(U0, :U0) * 1e-4 * mobility_factor, fast_states, narrow_V, depletion_m2_V,
        bulk_drain_A, bulk_source_A, emission_V, ee_nonnegative_parameter(GMIN, :GMIN), capacitors, roots,
        state_of_port, states, given)
    drain_Ohm = RD > 0 ? Float64(RD) : ee_nonnegative_parameter(RSH, :RSH) * ee_nonnegative_parameter(NRD, :NRD)
    source_Ohm = RS > 0 ? Float64(RS) : ee_nonnegative_parameter(RSH, :RSH) * ee_nonnegative_parameter(NRS, :NRS)
    return SpiceMOS(core, ee_nonnegative_parameter(drain_Ohm, :RD) / factor,
        ee_nonnegative_parameter(source_Ohm, :RS) / factor)
end

"""
    SpicePMOS(; kwargs...)

SPICE PMOS다. `SpiceNMOS(; polarity=:p, kwargs...)`와 같다 (극성 전압 v = −e에서 같은 식).
"""
SpicePMOS(; kwargs...) = SpiceNMOS(; polarity=:p, kwargs...)

# SPICE3 띠 간격 E_g(T) = 1.16 − 7.02e-4 T²/(T + 1108) [V].
spice_mos_energy_gap_V(temperature_K) = 1.16 - 7.02e-4 * temperature_K^2 / (temperature_K + 1108)

# SPICE3 pbfact(T) = −2 V_t (1.5 ln(T/300.15) − E_g(T)/(2 V_t) + 1.1150877/(2 V_t(300.15))) [V].
function spice_mos_built_in_potential_V(temperature_K)
    thermal_V = ee_spice_thermal_voltage_V(temperature_K)
    reference_V = ee_spice_thermal_voltage_V(300.15)
    return -2 * thermal_V * (1.5 * log(temperature_K / 300.15) - spice_mos_energy_gap_V(temperature_K) / (2 * thermal_V) +
        1.1150877 / (2 * reference_V))
end

# 용량 가지로 이어진 마디 묶음과 뿌리 (묶음의 가장 작은 포트), 뿌리가 아닌 포트의 상태 번호.
function spice_mos_charge_nodes(capacitors)
    group = collect(1:4)
    find(port) = group[port] == port ? port : find(group[port])
    for capacitor in capacitors
        first_root = find(capacitor.plus)
        second_root = find(capacitor.minus)
        group[max(first_root, second_root)] = min(first_root, second_root)
    end
    roots = ntuple(port -> find(port), 4)
    numbers = zeros(Int, 4)
    count = 0
    for port in 1:4
        if roots[port] != port
            count += 1
            numbers[port] = count
        end
    end
    return roots, Tuple(numbers)
end

port_domains(::SpiceMOSCore) = (Electrical, Electrical, Electrical, Electrical)
component_states(component::SpiceMOSCore) = length(component.initial_states)
component_internals(component::SpiceMOSCore) = length(component.initial_states)
initial_states(component::SpiceMOSCore) = copy(component.initial_states)
has_state_dependent_coefficients(component::SpiceMOSCore) = !isempty(component.capacitors)
is_linear(::SpiceMOSCore) = false

# Level 1 문턱 전압 Von(v_bs).
function spice_mos_level1_threshold(component::SpiceMOSCore, bulk_source)
    phi = component.phi_V
    if bulk_source <= 0
        return component.builtin_V + component.gamma_sqrtV * sqrt(phi - bulk_source)
    elseif bulk_source <= 2 * phi
        return component.builtin_V + component.gamma_sqrtV * (sqrt(phi) - bulk_source / (2 * sqrt(phi)))
    end
    return component.builtin_V + 0 * bulk_source
end

# 정방향 (v_ds ≥ 0) Level 1 전류.
function spice_mos_level1_forward(component::SpiceMOSCore, gate_source, drain_source, bulk_source)
    overdrive = gate_source - spice_mos_level1_threshold(component, bulk_source)
    if overdrive <= 0
        return 0 * overdrive
    end
    length_factor = 1 + component.modulation_1_V * drain_source
    if drain_source < overdrive
        return component.beta_A_V2 * drain_source * (overdrive - drain_source / 2) * length_factor
    end
    return component.beta_A_V2 / 2 * overdrive^2 * length_factor
end

# 정방향 (v_ds ≥ 0) Level 3 전류 (문서 식, Fs는 SPICE3 접합 깊이 식).
function spice_mos_level3_forward(component::SpiceMOSCore, gate_source, drain_source, bulk_source)
    phi = component.phi_V
    if bulk_source <= 0
        bulk = phi - bulk_source
    else
        bulk = phi / (1 + bulk_source / (2 * phi))^2
    end
    sqrt_bulk = sqrt(bulk)
    effective_m = component.effective_length_m
    short = 1 + 0 * bulk
    if component.junction_depth_m > 0 && component.depletion_m2_V > 0
        depth = component.junction_depth_m
        width_ratio = sqrt(component.depletion_m2_V) * sqrt_bulk / depth
        corner = 0.0631353 + 0.8013292 * width_ratio - 0.01110777 * width_ratio^2
        diffusion = component.lateral_diffusion_m / depth
        fraction = width_ratio / (1 + width_ratio)
        short = 1 - depth / effective_m * ((corner + diffusion) * sqrt(1 - fraction^2) - diffusion)
    end
    narrow = component.narrow_V
    gamma = component.gamma_sqrtV
    threshold = component.builtin_V - component.eta_term_V_V * drain_source + gamma * short * sqrt_bulk + narrow * bulk
    body = gamma * short / (4 * sqrt_bulk) + narrow
    if component.fast_states > 0
        slope = 1 + component.fast_states + (gamma * short * sqrt_bulk + narrow * bulk) / (2 * bulk)
        turn_on = threshold + slope * component.thermal_V
    else
        if gate_source <= threshold
            return 0 * gate_source
        end
        slope = 1 + 0 * bulk
        turn_on = threshold
    end
    gate_x = gate_source < turn_on ? turn_on : gate_source
    gate_factor = 1 / (1 + component.theta_1_V * (gate_x - threshold))
    saturation = (gate_x - threshold) / (1 + body)
    velocity = component.vmax_m_s
    if velocity > 0
        critical = effective_m * velocity / (component.mobility_m2_V_s * gate_factor)
        saturation = saturation + critical - sqrt(saturation^2 + critical^2)
    end
    drain_x = drain_source < saturation ? drain_source : saturation
    current0 = component.beta_A_V2 * gate_factor * (gate_x - threshold - (1 + body) / 2 * drain_x) * drain_x
    current = current0
    velocity_scale = 1 + 0 * current
    if velocity > 0
        gdsat_scale = component.mobility_m2_V_s * gate_factor / (effective_m * velocity)
        velocity_scale = 1 / (1 + gdsat_scale * drain_x)
        current = current0 * velocity_scale
    end
    kappa_area = component.kappa_1_V * component.depletion_m2_V
    if drain_source > saturation && (velocity <= 0 || component.depletion_m2_V != 0)
        if velocity > 0
            gdsat_scale = component.mobility_m2_V_s * gate_factor / (effective_m * velocity)
            # 포화 컨덕턴스는 속도 포화를 반영한 뒤의 전류로 계산한다 (SPICE3, docs/problems/171 9번).
            gdsat = current * (1 - 1 / (1 + gdsat_scale * drain_x)) * gdsat_scale
            gdsat = gdsat < 1e-12 ? 1e-12 + 0 * gdsat : gdsat
            field = kappa_area * current / (2 * effective_m * gdsat)
            shortening = sqrt(field^2 + kappa_area * (drain_source - saturation)) - field
            if shortening > effective_m / 2
                shortening = (1 - effective_m / (4 * shortening)) * effective_m
            end
        else
            shortening = sqrt(kappa_area * (drain_source - saturation))
        end
        current = current / (1 - shortening / effective_m)
    end
    if component.fast_states > 0 && gate_source < turn_on
        current = current * exp((gate_source - turn_on) / (slope * component.thermal_V))
    end
    return current
end

"""
    spice_mos_channel_A(component::SpiceMOSCore, gate_source, drain_source, bulk_source)

극성 전압 (v_gs, v_ds, v_bs)에서 채널 전류 I_ds [A] (d → s)다. 실수와 `LocalDual` 모두 받는다.

Level 1 (v_ds ≥ 0), Von = VBI + γ √(PHI − v_bs) (v_bs ≤ 0), VBI + γ (√PHI − v_bs/(2√PHI)) (0 < v_bs ≤ 2 PHI), VBI:

    v_gs ≤ Von: 0,   v_ds < v_gs − Von: β v_ds (v_gs − Von − v_ds/2)(1 + λ v_ds),   그 밖: (β/2)(v_gs − Von)² (1 + λ v_ds)

Level 3: I = IDS0 · ScaleVMAX · ScaleLChan · ScaleINV, IDS0 = β Fgate (V_gsx − VTH − (1 + FB)/2 V_dsx) V_dsx,
Fgate = 1/(1 + θ (V_gsx − VTH)), VTH = VBI − 8.15e-22 η/(COX L_eff³) v_ds + γ Fs √V_b + Fn V_b,
FB = γ Fs/(4 √V_b) + Fn, V_b = PHI − v_bs (v_bs ≤ 0) 또는 PHI/(1 + v_bs/(2 PHI))², V_dsx = min(v_ds, V_dsat).
V_dsat = (V_gsx − VTH)/(1 + FB) (VMAX > 0이면 속도 포화 식). 약반전 (NFS > 0): Von = VTH + x_n U_T,
ScaleINV = exp((v_gs − Von)/(x_n U_T)). NFS = 0이고 v_gs ≤ VTH이면 0이다.

v_ds < 0이면 I(v_gs, v_ds, v_bs) = −I(v_gd, −v_ds, v_bd)다.
"""
function spice_mos_channel_A(component::SpiceMOSCore, gate_source, drain_source, bulk_source)
    forward = component.level == 1 ? spice_mos_level1_forward : spice_mos_level3_forward
    if drain_source >= 0
        return forward(component, gate_source, drain_source, bulk_source)
    end
    return -forward(component, gate_source - drain_source, -drain_source, bulk_source - drain_source)
end

# 벌크 접합 전류 I = IS (exp(v/U) − 1) + GMIN v와 기울기 (v > 80 U에서 접선).
@inline function spice_mos_bulk_A(component::SpiceMOSCore, saturation_A, voltage_V)
    value, slope = spice_bjt_exponential(voltage_V / component.emission_V)
    current = saturation_A * (value - 1) + component.minimum_conductance_S * voltage_V
    conductance = saturation_A * slope / component.emission_V + component.minimum_conductance_S
    return current, conductance
end

# 용량 가지의 용량 dQ/dv (선형 + 바닥 + 측벽).
function spice_mos_capacitance_F(capacitor::SpiceMOSCapacitor, voltage_V)
    capacitance = capacitor.linear_F
    if capacitor.bottom_F > 0
        capacitance += spice_depletion_charge_C(capacitor.bottom_F, capacitor.potential_V, capacitor.bottom_grading,
            capacitor.depletion_coefficient, voltage_V)[2]
    end
    if capacitor.sidewall_F > 0
        capacitance += spice_depletion_charge_C(capacitor.sidewall_F, capacitor.potential_V,
            capacitor.sidewall_grading, capacitor.depletion_coefficient, voltage_V)[2]
    end
    return capacitance
end

# 포트의 상대 전압 상태 (뿌리면 0)와 dv/dt 내부 미지수 (뿌리면 0).
@inline spice_mos_node_state(component, view, point, port) =
    component.state_of_port[port] == 0 ? 0.0 : state(point, view, component.state_of_port[port])
@inline spice_mos_node_rate(component, view, point, port) =
    component.state_of_port[port] == 0 ? 0.0 : internal(point, view, component.state_of_port[port])

# 가지 전류 p i의 포트 rate_port의 w에 대한 미분 factor를 plus 행 (+), minus 행 (−)에 더한다.
@inline function spice_mos_stamp_rate!(jacobian, component, view, capacitor, rate_port, factor)
    number = component.state_of_port[rate_port]
    if number == 0
        return nothing
    end
    column = view.internals[number]
    add_jacobian!(jacobian, port_node(view, capacitor.plus), column, factor)
    add_jacobian!(jacobian, port_node(view, capacitor.minus), column, -factor)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::SpiceMOSCore, view, point, mode)
    p = component.polarity
    source_e = across(point, view, 3)
    gate_source_V = p * (across(point, view, 1) - source_e)
    drain_source_V = p * (across(point, view, 2) - source_e)
    bulk_source_V = p * (across(point, view, 4) - source_e)
    variables = seed_duals((gate_source_V, drain_source_V, bulk_source_V))
    channel = spice_mos_channel_A(component, variables[1], variables[2], variables[3])
    channel = convert(LocalDual{3}, channel)
    channel_A = channel.value
    slope_gs = channel.partials[1]
    slope_ds = channel.partials[2]
    slope_bs = channel.partials[3]
    drain_A, drain_S = spice_mos_bulk_A(component, component.bulk_drain_A, bulk_source_V - drain_source_V)
    source_A, source_S = spice_mos_bulk_A(component, component.bulk_source_A, bulk_source_V)
    # 포트 (G, d, s, B) 미분. v_gs → (1, 0, −1, 0), v_ds → (0, 1, −1, 0), v_bs → (0, 0, −1, 1), v_bd → (0, −1, 0, 1).
    ports = (1, 2, 3, 4)
    drain_gradients = (slope_gs, slope_ds + drain_S, -slope_gs - slope_ds - slope_bs, slope_bs - drain_S)
    ee_add_port_current!(residual, jacobian, view, 2, p * (channel_A - drain_A), ports, drain_gradients)
    source_gradients = (-slope_gs, -slope_ds, slope_gs + slope_ds + slope_bs + source_S, -slope_bs - source_S)
    ee_add_port_current!(residual, jacobian, view, 3, -p * (channel_A + source_A), ports, source_gradients)
    bulk_gradients = (0.0, -drain_S, -source_S, drain_S + source_S)
    ee_add_port_current!(residual, jacobian, view, 4, p * (drain_A + source_A), ports, bulk_gradients)
    if isempty(component.capacitors)
        return nothing
    end
    # 용량 가지 전류 i = C(v) (w_+ − w_−), 포트 흐름 +p i (plus), −p i (minus).
    for capacitor in component.capacitors
        voltage_V = spice_mos_node_state(component, view, point, capacitor.plus) -
            spice_mos_node_state(component, view, point, capacitor.minus)
        capacitance_F = spice_mos_capacitance_F(capacitor, voltage_V)
        current_A = capacitance_F * (spice_mos_node_rate(component, view, point, capacitor.plus) -
            spice_mos_node_rate(component, view, point, capacitor.minus))
        add_flow!(residual, view, capacitor.plus, p * current_A)
        add_flow!(residual, view, capacitor.minus, -p * current_A)
        # ∂i/∂w_+ = C, ∂i/∂w_− = −C (뿌리 포트는 w가 없다).
        spice_mos_stamp_rate!(jacobian, component, view, capacitor, capacitor.plus, p * capacitance_F)
        spice_mos_stamp_rate!(jacobian, component, view, capacitor, capacitor.minus, -p * capacitance_F)
    end
    # 제약 p (V_n − V_root) − u = 0.
    for port in 1:4
        number = component.state_of_port[port]
        if number != 0
            root = component.roots[port]
            add_equation!(residual, view, number, p * (across(point, view, port) - across(point, view, root)) -
                state(point, view, number))
            row = view.internals[number]
            add_jacobian!(jacobian, row, port_node(view, port), p)
            add_jacobian!(jacobian, row, port_node(view, root), -p)
        end
    end
    return nothing
end

@inline function state_derivatives!(dx, component::SpiceMOSCore, view, point, mode)
    for number in eachindex(component.initial_states)
        dx[view.states[number]] = internal(point, view, number)
    end
    return nothing
end

@inline function newton_step_scale(component::SpiceMOSCore, view, point, step)
    if !isempty(component.capacitors)
        return 1.0
    end
    p = component.polarity
    emission_V = component.emission_V
    saturation_A = max(component.bulk_drain_A, component.bulk_source_A, 1e-300)
    critical_V = emission_V * log(emission_V / (sqrt(2) * saturation_A))
    drain_V = p * (across(point, view, 4) - across(point, view, 2))
    source_V = p * (across(point, view, 4) - across(point, view, 3))
    drain_scale = ee_pnjlim_scale(drain_V, ee_polarized_change(p, step, view, 4, 2), emission_V, critical_V)
    source_scale = ee_pnjlim_scale(source_V, ee_polarized_change(p, step, view, 4, 3), emission_V, critical_V)
    return min(drain_scale, source_scale)
end
