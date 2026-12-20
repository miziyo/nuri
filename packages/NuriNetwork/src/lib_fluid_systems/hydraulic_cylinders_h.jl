# 구형 유압 실린더. 압축성 유압 변환기와 병진 끝단, 단동의 위치 센서를 조립한다.
struct HydraulicCylinder{N} <: CompositeComponent
    chambers::NTuple{N,TranslationalHydroMechanicalConverter}
    stop::TranslationalHardStop
end

"""
    SingleActingHydraulicCylinder(; area_m2=1e-3, stroke_m=0.1, initial_distance_m=0, ...)

단동 유압 실린더의 포트는 A, R, C다. 위치 x [m]는 R과 C의 상대 속도 적분이다.
초기 거리를 d, 방향을 ε라 하면 x(0) = ε d, 압력이 만드는 힘은 ε A p_A [N]이다.
"""
const SingleActingHydraulicCylinder = HydraulicCylinder{1}

"""
    DoubleActingHydraulicCylinder(; area_a_m2=1e-3, area_b_m2=5e-4, stroke_m=0.1, ...)

복동 유압 실린더의 포트는 A, B, R, C다. 반대쪽 챔버의 시작 길이는 L − d다.
압축성과 압력에 따른 밀도 변화를 두 챔버에서 각각 계산한다. 내부 누설은 없다.
"""
const DoubleActingHydraulicCylinder = HydraulicCylinder{2}

function SingleActingHydraulicCylinder(; area_m2=1e-3, initial_pressure_Pa=0, dead_volume_m3=1e-4, settings...)
    return hydraulic_cylinder((area_m2,), (initial_pressure_Pa,), (dead_volume_m3,); settings...)
end

function DoubleActingHydraulicCylinder(; area_a_m2=1e-3, area_b_m2=5e-4, initial_pressure_a_Pa=0,
        initial_pressure_b_Pa=0, dead_volume_a_m3=1e-4, dead_volume_b_m3=1e-4, settings...)
    return hydraulic_cylinder((area_a_m2, area_b_m2), (initial_pressure_a_Pa, initial_pressure_b_Pa),
        (dead_volume_a_m3, dead_volume_b_m3); settings...)
end

function hydraulic_cylinder(areas, pressures, dead; orientation=:positive, stroke_m=0.1,
        initial_distance_m=0, specific_heat_ratio=1.4, stop_model=:smooth,
        stiffness_N_m=1e6, damping_N_s_m=150, transition_m=1e-4)
    direction = cushion_direction(orientation)
    distance = nonnegative_valve_parameter(initial_distance_m, :initial_distance_m)
    bounds = actuator_travel_bounds(orientation, stroke_m, direction * distance)
    opposite = bounds.direction === :positive ? :negative : :positive
    stop = linear_actuator_stop(bounds; stop_model, stiffness_N_m, damping_N_s_m, transition_m)
    chambers = ntuple(length(areas)) do k
        initial = k == 1 ? distance : abs(bounds.endpoint) - distance
        return TranslationalHydroMechanicalConverter(; piston_area_m2=areas[k], compressibility=true,
            orientation=k == 1 ? bounds.direction : opposite, initial_position_m=initial,
            dead_volume_m3=dead[k], specific_heat_ratio, initial_pressure_Pa=pressures[k])
    end
    return HydraulicCylinder(chambers, stop)
end

composite_port_domains(::SingleActingHydraulicCylinder) =
    (Hydraulic, MechanicalTranslational, MechanicalTranslational)
composite_port_domains(::DoubleActingHydraulicCylinder) =
    (Hydraulic, Hydraulic, MechanicalTranslational, MechanicalTranslational)

function composite_parts(component::HydraulicCylinder{N}) where {N}
    rod = N + 1
    housing = N + 2
    parts = Tuple{String,Component,Tuple}[]
    push!(parts, ("chamber_a", component.chambers[1], (1, rod, housing)))
    if N == 2
        push!(parts, ("chamber_b", component.chambers[2], (2, rod, housing)))
        push!(parts, ("properties", InfiniteHydraulicResistance(), (1, 2)))
    end
    push!(parts, ("stop", component.stop, (rod, housing)))
    if N == 1
        sensor = ActuatorTravel{MechanicalTranslational}(component.stop.initial_position)
        push!(parts, ("position", sensor, (rod, housing)))
    end
    return parts
end

const HYDRAULIC_CYLINDER_KEYS = (or=:orientation, stroke=:stroke_m, init_pos=:initial_distance_m,
    k_sh=:specific_heat_ratio, hardstop_model=:stop_model, stiff=:stiffness_N_m, D=:damping_N_s_m,
    transition=:transition_m)
register_network_component!("single_acting_hydraulic_cylinder", SingleActingHydraulicCylinder,
    merge(HYDRAULIC_CYLINDER_KEYS, (area=:area_m2, init_pressure=:initial_pressure_Pa, dead_vol=:dead_volume_m3));
    symbol_keywords=(:orientation, :stop_model))
register_network_component!("double_acting_hydraulic_cylinder", DoubleActingHydraulicCylinder,
    merge(HYDRAULIC_CYLINDER_KEYS, (area_A=:area_a_m2, area_B=:area_b_m2, dead_vol_A=:dead_volume_a_m3,
        dead_vol_B=:dead_volume_b_m3, init_pressure_A=:initial_pressure_a_Pa, init_pressure_B=:initial_pressure_b_Pa));
    symbol_keywords=(:orientation, :stop_model))
