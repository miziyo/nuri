# 구형 회전 작동기는 하우징이 고정되어 외부 축 S 하나만 노출한다.
struct HydraulicRotaryActuator{N} <: CompositeComponent
    chambers::NTuple{N,RotationalHydroMechanicalConverter}
    stop::RotationalHardStop
    leakage_m3_Pa_s::Float64
end

"""
    SingleActingRotaryActuatorH(; displacement_m3_rad=4.5e-5, stroke_rad=5.1, ...)

유압 A와 축 S의 단동 회전 작동기다. 회전각 θ [rad]를 적분하고 축에 ε D p_A [N·m]를 가한다.
하우징으로 빠지는 누설 유량은 k p_A [m³/s]다. 압축성은 변환기에서 계산한다.
"""
const SingleActingRotaryActuatorH = HydraulicRotaryActuator{1}

"""
    DoubleActingRotaryActuatorH(; displacement_m3_rad=4.5e-5, stroke_rad=5.1, ...)

유압 A, B와 축 S의 복동 회전 작동기다. 두 챔버는 같은 각변위당 체적 D를 쓴다.
압력 토크는 ε D (p_A − p_B) [N·m]이고 A에서 B로 k (p_A − p_B) [m³/s]가 누설된다.
"""
const DoubleActingRotaryActuatorH = HydraulicRotaryActuator{2}

function SingleActingRotaryActuatorH(; dead_volume_m3=1e-4, settings...)
    return hydraulic_rotary_actuator((dead_volume_m3,); settings...)
end

function DoubleActingRotaryActuatorH(; dead_volume_a_m3=1e-4, dead_volume_b_m3=1e-4, settings...)
    return hydraulic_rotary_actuator((dead_volume_a_m3, dead_volume_b_m3); settings...)
end

function hydraulic_rotary_actuator(dead; displacement_m3_rad=4.5e-5, stroke_rad=5.1,
        initial_distance_rad=0, orientation=:positive, leakage_m3_Pa_s=1e-14,
        specific_heat_ratio=1.4, stop_model=:smooth, stiffness_N_m_rad=1e6,
        damping_N_m_s_rad=150, transition_rad=0.001)
    direction = cushion_direction(orientation)
    distance = nonnegative_valve_parameter(initial_distance_rad, :initial_distance_rad)
    bounds = actuator_travel_bounds(orientation, stroke_rad, direction * distance)
    opposite = bounds.direction === :positive ? :negative : :positive
    leakage = nonnegative_valve_parameter(leakage_m3_Pa_s, :leakage_m3_Pa_s)
    stop = rotary_actuator_stop(bounds; stop_model, stiffness_N_m_rad, damping_N_m_s_rad, transition_rad)
    chambers = ntuple(length(dead)) do k
        initial = k == 1 ? distance : abs(bounds.endpoint) - distance
        return RotationalHydroMechanicalConverter(; displacement_m3_rad, compressibility=true,
            orientation=k == 1 ? bounds.direction : opposite, initial_angle_rad=initial,
            dead_volume_m3=dead[k], specific_heat_ratio)
    end
    return HydraulicRotaryActuator(chambers, stop, leakage)
end

# 단동은 기준 압력으로, 복동은 다른 챔버로 연결한다. 누설이 0이어도 두 챔버의 유체 물성을 공유한다.
struct HydraulicRotaryLeak{N} <: Component
    coefficient_m3_Pa_s::Float64
end

port_domains(::HydraulicRotaryLeak{1}) = (Hydraulic,)
port_domains(::HydraulicRotaryLeak{2}) = (Hydraulic, Hydraulic)

@inline function evaluate!(residual, jacobian, part::HydraulicRotaryLeak{1}, view, point, mode)
    gain = part.coefficient_m3_Pa_s
    inlet = port_node(view, 1)
    add_flow!(residual, view, 1, gain * across(point, view, 1))
    add_jacobian!(jacobian, inlet, inlet, gain)
    return nothing
end

@inline function evaluate!(residual, jacobian, part::HydraulicRotaryLeak{2}, view, point, mode)
    gain = part.coefficient_m3_Pa_s
    return evaluate_liquid_flow!(residual, jacobian, view, gain * across_difference(point, view), gain, -gain)
end

composite_port_domains(::SingleActingRotaryActuatorH) = (Hydraulic, MechanicalRotational)
composite_port_domains(::DoubleActingRotaryActuatorH) = (Hydraulic, Hydraulic, MechanicalRotational)

function composite_parts(component::HydraulicRotaryActuator{N}) where {N}
    shaft = N + 1
    parts = Tuple{String,Component,Tuple}[]
    push!(parts, ("chamber_a", component.chambers[1], (1, shaft, "case")))
    if N == 2
        push!(parts, ("chamber_b", component.chambers[2], (2, shaft, "case")))
    end
    leak = HydraulicRotaryLeak{N}(component.leakage_m3_Pa_s)
    push!(parts, ("leakage", leak, ntuple(identity, N)))
    push!(parts, ("stop", component.stop, (shaft, "case")))
    push!(parts, ("housing", CaseReference(), ("case",)))
    return parts
end

const HYDRAULIC_ROTARY_KEYS = (displ=:displacement_m3_rad, or=:orientation, stroke=:stroke_rad,
    init_ang=:initial_distance_rad, leak_coeff=:leakage_m3_Pa_s, k_sh=:specific_heat_ratio,
    hardstop_model=:stop_model, stiff=:stiffness_N_m_rad, damp=:damping_N_m_s_rad, transition=:transition_rad)
register_network_component!("single_acting_rotary_actuator_h", SingleActingRotaryActuatorH,
    merge(HYDRAULIC_ROTARY_KEYS, (dead_vol=:dead_volume_m3,)); symbol_keywords=(:orientation, :stop_model))
register_network_component!("double_acting_rotary_actuator_h", DoubleActingRotaryActuatorH,
    merge(HYDRAULIC_ROTARY_KEYS, (dead_vol_A=:dead_volume_a_m3, dead_vol_B=:dead_volume_b_m3));
    symbol_keywords=(:orientation, :stop_model))
