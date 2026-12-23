# 작업 310q: SPICE NJFET, SPICE PJFET.
#
# 식 출처는 MathWorks 문서 (SPICE NJFET)다. ee_lib 원본은 암호화 .sscp다. 블록은 합성 부품이다:
# 드레인·소스 직렬 저항은 Foundation `Resistor` (rd, rs)이고, 핵심 부품 `SpiceJFETCore`가 채널 전류, 게이트 접합
# 전류, 게이트 접합 전하를 맡는다. 극성 p는 N 채널 +1, P 채널 −1이다 (극성 전압 v = p e, 단자 전류 p I).

"""
    SpiceJFETCore

SPICE NJFET·PJFET의 핵심 부품이다. 포트 (G, d, s): 게이트, 안쪽 드레인, 안쪽 소스. 극성 전압 v_gs, v_gd,
v_ds = v_gs − v_gd에서 채널 전류 (d → s):

    v_ds ≥ 0:  v_gs − VTO ≤ 0이면 0, 0 < v_gs − VTO ≤ v_ds이면 β (v_gs − VTO)² (1 + λ v_ds),
               그 밖에는 β v_ds (2 (v_gs − VTO) − v_ds) (1 + λ v_ds)
    v_ds < 0:  v_gd − VTO ≤ 0이면 0, 0 < v_gd − VTO ≤ −v_ds이면 −β (v_gd − VTO)² (1 − λ v_ds),
               그 밖에는 β v_ds (2 (v_gd − VTO) + v_ds) (1 − λ v_ds)

게이트 접합 전류 I_gs = IS (exp(v_gs/U) − 1) + GMIN v_gs (U = N k T/q, v > 80 U에서 접선), I_gd도 같다.
접합 용량을 켜면 상태 (v_gs, v_gd)와 전하 전류 내부 미지수 둘을 두고 dQ_gs/dt = i_gs, dQ_gd/dt = i_gd다.
Q는 SPICE 공핍 전하 (`spice_depletion_charge_C`, CGS, CGD, VJ, M, FC)다.
"""
struct SpiceJFETCore <: Component
    polarity::Float64
    beta_A_V2::Float64
    threshold_V::Float64
    modulation_1_V::Float64
    saturation_current_A::Float64
    emission_V::Float64
    minimum_conductance_S::Float64
    capacitance::Bool
    gate_source_F::Float64
    gate_drain_F::Float64
    potential_V::Float64
    grading::Float64
    depletion_coefficient::Float64
    initial_states::Vector{Float64}
end

"""
    SpiceJFET

SPICE NJFET·PJFET 합성 부품이다. 바깥 포트 (G, D, S). 하위 부품:

    rd (D, d), rs (S, s)            Foundation `Resistor`, 저항이 0이면 없다
    core = SpiceJFETCore (G, d, s)

`SpiceNJFET`, `SpicePJFET`으로 만든다.
"""
struct SpiceJFET <: CompositeComponent
    core::SpiceJFETCore
    drain_resistance_Ohm::Float64
    source_resistance_Ohm::Float64
end

composite_port_domains(::SpiceJFET) = (Electrical, Electrical, Electrical)

function composite_parts(composite::SpiceJFET)
    parts = Tuple{String, Component, Tuple}[]
    drain = ee_terminal_node!(parts, "rd", 2, "d", composite.drain_resistance_Ohm)
    source = ee_terminal_node!(parts, "rs", 3, "s", composite.source_resistance_Ohm)
    push!(parts, ("core", composite.core, (1, drain, source)))
    return parts
end

"""
    SpiceNJFET(; area=1, scale=1, VTO=-2, BETA=1e-4, LAMBDA=0, IS=1e-14, RD=0.01, RS=1e-4, N=1,
               junction_capacitance=false, CGS=0, CGD=0, VJ=1, M=0.5, FC=0.5, initial_condition=false, ICVDS=0,
               ICVGS=0, temperature=:device, XTI=0, EG=1.11, TFIXED=300.15, TMEAS=300.15, TOFFSET=0,
               circuit_temperature_K=300.15, GMIN=1e-12, polarity=:n, beta_temperature_scaling=false)

SPICE NJFET이다. 포트 (G, D, S). 식은 `SpiceJFETCore`를 본다. 면적: BETA, IS, CGS, CGD는 ×AREA·SCALE, RD, RS는
÷AREA·SCALE. 온도 T = T_C + TOFFSET (`:device`) 또는 TFIXED (`:fixed`), r = T/TMEAS:

    IS(T) = IS r^(XTI/N) exp((r − 1) EG/U),   β(T) = β,   VJ(T)는 `spice_junction_potential_V`,
    C(T) = C (1 + M (400e-6 (T − TMEAS) − (VJ(T) − VJ)/VJ))

β에는 온도 보정이 없다 (Simscape, PC 측정 docs/problems/171 8번). `beta_temperature_scaling=true`면 문서 식 β r을 쓴다.
U는 옛 SPICE 상수로 계산한다 (같은 문서 10번). 접합 용량을 켜면 CGS, CGD가 양수여야 한다. `initial_condition`이 true면 처음 v_gs = ICVGS, v_gd = ICVGS − ICVDS이고
아니면 0이다. 잡음, 열 포트는 없다.
"""
function SpiceNJFET(; area=1, scale=1, VTO=-2, BETA=1e-4, LAMBDA=0, IS=1e-14, RD=0.01, RS=1e-4, N=1,
                    junction_capacitance=false, CGS=0, CGD=0, VJ=1, M=0.5, FC=0.5, initial_condition=false, ICVDS=0,
                    ICVGS=0, temperature=:device, XTI=0, EG=1.11, TFIXED=300.15, TMEAS=300.15, TOFFSET=0,
                    circuit_temperature_K=300.15, GMIN=1e-12, polarity=:n, beta_temperature_scaling=false)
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
    N = positive_electrical_parameter(N, :N)
    emission_V = N * ee_spice_thermal_voltage_V(device_K)
    saturation_A = ee_nonnegative_parameter(IS, :IS) * factor * ratio^(finite_electrical_parameter(XTI, :XTI) / N) *
        exp((ratio - 1) * positive_electrical_parameter(EG, :EG) / emission_V)
    beta = positive_electrical_parameter(BETA, :BETA) * factor * (beta_temperature_scaling ? ratio : 1.0)
    VJ = positive_electrical_parameter(VJ, :VJ)
    M = spice_grading_check(finite_electrical_parameter(M, :M), :M)
    FC = finite_electrical_parameter(FC, :FC)
    if FC < 0 || FC >= 0.95
        throw(ArgumentError("FC must be in [0, 0.95)"))
    end
    potential_V = spice_junction_potential_V(VJ, device_K, measurement_K)
    capacitance_scale = factor * (1 + M * (400e-6 * (device_K - measurement_K) - (potential_V - VJ) / VJ))
    gate_source_F = ee_nonnegative_parameter(CGS, :CGS) * capacitance_scale
    gate_drain_F = ee_nonnegative_parameter(CGD, :CGD) * capacitance_scale
    capacitance = Bool(junction_capacitance)
    if capacitance && (gate_source_F <= 0 || gate_drain_F <= 0)
        throw(ArgumentError("junction capacitance needs positive CGS and CGD"))
    end
    states = Float64[]
    if capacitance
        if Bool(initial_condition)
            gate_source_V = finite_electrical_parameter(ICVGS, :ICVGS)
            gate_drain_V = gate_source_V - finite_electrical_parameter(ICVDS, :ICVDS)
        else
            gate_source_V = 0.0
            gate_drain_V = 0.0
        end
        push!(states, gate_source_V)
        push!(states, gate_drain_V)
    end
    core = SpiceJFETCore(p, beta, finite_electrical_parameter(VTO, :VTO), finite_electrical_parameter(LAMBDA, :LAMBDA),
        saturation_A, emission_V, ee_nonnegative_parameter(GMIN, :GMIN), capacitance, gate_source_F, gate_drain_F,
        potential_V, M, FC, states)
    return SpiceJFET(core, ee_nonnegative_parameter(RD, :RD) / factor, ee_nonnegative_parameter(RS, :RS) / factor)
end

"""
    SpicePJFET(; kwargs...)

SPICE PJFET이다. `SpiceNJFET(; polarity=:p, kwargs...)`와 같다. 문서 식은 v_sg, v_sd, I_sd로 쓰고 VTO 기본값은
NJFET과 같은 −2 V다 (극성 전압 v = −e이므로 같은 식).
"""
SpicePJFET(; kwargs...) = SpiceNJFET(; polarity=:p, kwargs...)

port_domains(::SpiceJFETCore) = (Electrical, Electrical, Electrical)
component_states(component::SpiceJFETCore) = length(component.initial_states)
component_internals(component::SpiceJFETCore) = length(component.initial_states)
initial_states(component::SpiceJFETCore) = copy(component.initial_states)
has_state_dependent_coefficients(component::SpiceJFETCore) = component.capacitance
is_linear(::SpiceJFETCore) = false

"""
    spice_jfet_channel_A(component::SpiceJFETCore, gate_source_V, drain_source_V)

극성 전압 (v_gs, v_ds)에서 채널 전류 I_ds [A]와 (∂I/∂v_gs, ∂I/∂v_ds)를 돌려준다.
"""
function spice_jfet_channel_A(component::SpiceJFETCore, gate_source_V, drain_source_V)
    beta = component.beta_A_V2
    modulation = component.modulation_1_V
    if drain_source_V >= 0
        overdrive_V = gate_source_V - component.threshold_V
        if overdrive_V <= 0
            return 0.0, 0.0, 0.0
        end
        length_factor = 1 + modulation * drain_source_V
        if overdrive_V <= drain_source_V
            current = beta * overdrive_V^2 * length_factor
            return current, 2 * beta * overdrive_V * length_factor, beta * overdrive_V^2 * modulation
        end
        shape = drain_source_V * (2 * overdrive_V - drain_source_V)
        current = beta * shape * length_factor
        slope_gs = 2 * beta * drain_source_V * length_factor
        slope_ds = beta * (2 * overdrive_V - 2 * drain_source_V) * length_factor + beta * shape * modulation
        return current, slope_gs, slope_ds
    end
    # 역방향: 드레인과 소스의 역할이 바뀐다 (v_gd = v_gs − v_ds).
    overdrive_V = gate_source_V - drain_source_V - component.threshold_V
    if overdrive_V <= 0
        return 0.0, 0.0, 0.0
    end
    length_factor = 1 - modulation * drain_source_V
    if overdrive_V <= -drain_source_V
        current = -beta * overdrive_V^2 * length_factor
        slope_gs = -2 * beta * overdrive_V * length_factor
        slope_ds = 2 * beta * overdrive_V * length_factor + beta * modulation * overdrive_V^2
        return current, slope_gs, slope_ds
    end
    shape = drain_source_V * (2 * overdrive_V + drain_source_V)
    current = beta * shape * length_factor
    slope_gs = 2 * beta * drain_source_V * length_factor
    slope_ds = 2 * beta * overdrive_V * length_factor - beta * modulation * shape
    return current, slope_gs, slope_ds
end

# 게이트 접합 전류 I = IS (exp(v/U) − 1) + GMIN v와 기울기 (v > 80 U에서 접선).
@inline function spice_jfet_gate_A(component::SpiceJFETCore, voltage_V)
    value, slope = spice_bjt_exponential(voltage_V / component.emission_V)
    current = component.saturation_current_A * (value - 1) + component.minimum_conductance_S * voltage_V
    conductance = component.saturation_current_A * slope / component.emission_V + component.minimum_conductance_S
    return current, conductance
end

@inline function evaluate!(residual, jacobian, component::SpiceJFETCore, view, point, mode)
    p = component.polarity
    gate_source_V = p * (across(point, view, 1) - across(point, view, 3))
    drain_source_V = p * (across(point, view, 2) - across(point, view, 3))
    gate_drain_V = gate_source_V - drain_source_V
    channel_A, channel_gs, channel_ds = spice_jfet_channel_A(component, gate_source_V, drain_source_V)
    gs_A, gs_S = spice_jfet_gate_A(component, gate_source_V)
    gd_A, gd_S = spice_jfet_gate_A(component, gate_drain_V)
    # ∂/∂(e_G, e_d, e_s): v_gs → (1, 0, −1), v_ds → (0, 1, −1), v_gd → (1, −1, 0) (극성은 지워진다).
    ports = (1, 2, 3)
    ee_add_port_current!(residual, jacobian, view, 1, p * (gs_A + gd_A), ports, (gs_S + gd_S, -gd_S, -gs_S))
    drain_gradients = (channel_gs - gd_S, channel_ds + gd_S, -channel_gs - channel_ds)
    ee_add_port_current!(residual, jacobian, view, 2, p * (channel_A - gd_A), ports, drain_gradients)
    source_gradients = (-channel_gs - gs_S, -channel_ds, channel_gs + channel_ds + gs_S)
    ee_add_port_current!(residual, jacobian, view, 3, -p * (channel_A + gs_A), ports, source_gradients)
    if component.capacitance
        # 전하 전류 (극성): G → s (k = 1), G → d (k = 2). 식 p (V_G − V_x) − u_k = 0.
        for (k, other) in ((1, 3), (2, 2))
            charge_A = internal(point, view, k)
            add_flow!(residual, view, 1, p * charge_A)
            add_flow!(residual, view, other, -p * charge_A)
            stamp_internal_flow!(jacobian, view, 1, other, k, p)
            add_equation!(residual, view, k, p * (across(point, view, 1) - across(point, view, other)) -
                state(point, view, k))
            row = view.internals[k]
            add_jacobian!(jacobian, row, port_node(view, 1), p)
            add_jacobian!(jacobian, row, port_node(view, other), -p)
        end
    end
    return nothing
end

@inline function state_derivatives!(dx, component::SpiceJFETCore, view, point, mode)
    if !component.capacitance
        return nothing
    end
    _, gate_source_F = spice_depletion_charge_C(component.gate_source_F, component.potential_V, component.grading,
        component.depletion_coefficient, state(point, view, 1))
    _, gate_drain_F = spice_depletion_charge_C(component.gate_drain_F, component.potential_V, component.grading,
        component.depletion_coefficient, state(point, view, 2))
    dx[view.states[1]] = internal(point, view, 1) / gate_source_F
    dx[view.states[2]] = internal(point, view, 2) / gate_drain_F
    return nothing
end

@inline function newton_step_scale(component::SpiceJFETCore, view, point, step)
    if component.capacitance
        return 1.0
    end
    p = component.polarity
    emission_V = component.emission_V
    critical_V = emission_V * log(emission_V / (sqrt(2) * max(component.saturation_current_A, 1e-300)))
    gate_source_V = p * (across(point, view, 1) - across(point, view, 3))
    gate_drain_V = p * (across(point, view, 1) - across(point, view, 2))
    source_scale = ee_pnjlim_scale(gate_source_V, ee_polarized_change(p, step, view, 1, 3), emission_V, critical_V)
    drain_scale = ee_pnjlim_scale(gate_drain_V, ee_polarized_change(p, step, view, 1, 2), emission_V, critical_V)
    return min(source_scale, drain_scale)
end
