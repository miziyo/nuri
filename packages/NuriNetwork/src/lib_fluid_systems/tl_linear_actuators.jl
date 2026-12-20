# 502i 열액체 직선 작동기. 위치에 따라 변하는 체적과 열 포트를 챔버별로 둔다.
struct LinearActuatorTL{N} <: FluidAssembly
    parts::Vector{Tuple{String,Component,Tuple}}
end

"""
    SingleActingActuatorTL(; piston_area_m2=0.01, stroke_m=0.1, initial_temperature_K=293.15, ...)

포트 (A, R, C, H), 출력 x [m]. V = V₀ + ε S x인 열액체 챔버와 병진 끝단을 연결한다.
압축성을 끄면 ṁ = ρ_nom ε S dx/dt이고 초기 압력은 보조 압력의 시작값으로 사용한다.
"""
const SingleActingActuatorTL = LinearActuatorTL{1}

"""
    DoubleActingActuatorTL(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, stroke_m=0.1, ...)

포트 (A, B, R, C, HA, HB), 출력 x [m]. V_A = V₀A + ε S_A x, V_B = V₀B + S_B(L − ε x)다.
두 열 포트는 각 챔버와 열을 교환한다. 압축성을 끄면 유량은 각 면의 공칭 밀도로 계산한다.
"""
const DoubleActingActuatorTL = LinearActuatorTL{2}

composite_parts(component::LinearActuatorTL) = component.parts
composite_port_domains(::SingleActingActuatorTL) = (TL_PORT..., MechanicalTranslational, MechanicalTranslational, Thermal)
composite_port_domains(::DoubleActingActuatorTL) =
    (TL_TWO_PORTS..., MechanicalTranslational, MechanicalTranslational, Thermal, Thermal)
port_node_suffixes(::SingleActingActuatorTL) = (TL_PORT_SUFFIXES..., "", "", "")
port_node_suffixes(::DoubleActingActuatorTL) = (TL_TWO_PORT_SUFFIXES..., "", "", "", "")

function thermal_actuator_chamber(; dynamic_compressibility, nominal_pressure_Pa, nominal_temperature_K, parameters...)
    chamber = TranslationalMechanicalConverterTL(; parameters...)
    if liquid_flag(dynamic_compressibility, :dynamic_compressibility)
        return chamber
    end
    return VolumeDrivenChamberTL(chamber, nominal_pressure_Pa, nominal_temperature_K)
end

function LinearActuatorTL{1}(; piston_area_m2=0.01, dead_volume_m3=1e-5, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, nominal_pressure_Pa=101325, nominal_temperature_K=293.15, cushion=false,
        parameters...)
    chamber = (; interface_area_m2=piston_area_m2, dead_volume_m3, initial_pressure_Pa, initial_temperature_K,
        nominal_pressure_Pa, nominal_temperature_K)
    return SingleActingActuatorTL(thermal_actuator_parts((chamber,), (cushion,); parameters...))
end

function LinearActuatorTL{2}(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, dead_volume_a_m3=1e-5,
        dead_volume_b_m3=1e-5, initial_pressure_a_Pa=101325, initial_pressure_b_Pa=101325,
        initial_temperature_a_K=293.15, initial_temperature_b_K=293.15, nominal_pressure_a_Pa=101325,
        nominal_pressure_b_Pa=101325, nominal_temperature_a_K=293.15, nominal_temperature_b_K=293.15,
        cushion_a=false, cushion_b=false, same_fluid=true, parameters...)
    chamber_a = (; interface_area_m2=piston_area_a_m2, dead_volume_m3=dead_volume_a_m3,
        initial_pressure_Pa=initial_pressure_a_Pa, nominal_pressure_Pa=nominal_pressure_a_Pa,
        initial_temperature_K=initial_temperature_a_K, nominal_temperature_K=nominal_temperature_a_K)
    chamber_b = (; interface_area_m2=piston_area_b_m2, dead_volume_m3=dead_volume_b_m3,
        initial_pressure_Pa=initial_pressure_b_Pa, nominal_pressure_Pa=nominal_pressure_b_Pa,
        initial_temperature_K=initial_temperature_b_K, nominal_temperature_K=nominal_temperature_b_K)
    parts = thermal_actuator_parts((chamber_a, chamber_b), (cushion_a, cushion_b); same_fluid, parameters...)
    return DoubleActingActuatorTL(parts)
end

thermal_actuator_nodes(name) = (name, name * THERMAL_LIQUID_ENERGY_SUFFIX)

function thermal_actuator_parts(chambers, cushions; orientation=:positive, stroke_m=0.1, initial_position_m=0,
        dynamic_compressibility=true, environment_spec=:atmospheric, environment_pressure_Pa=101325,
        same_fluid=true, friction=false, breakaway_ratio=1.2, breakaway_velocity_m_s=0.1,
        preload_force_N=20, coulomb_coefficient_N_Pa=1e-6, viscous_N_s_m=100, stop_model=:smooth,
        stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7,
        velocity_tolerance_m_s=0.001, force_tolerance_N=0.001, geometry...)
    bounds = actuator_travel_bounds(orientation, stroke_m, initial_position_m)
    count = length(chambers)
    rod = 2 * count + 1
    housing = rod + 1
    common = liquid_flag(same_fluid, :same_fluid)
    validate_actuator_options(geometry, count == 1 ? CUSHION_GEOMETRY_KEYS : ACTUATOR_CUSHION_KEYS)
    other = bounds.direction === :positive ? :negative : :positive
    parts = Tuple{String,Component,Tuple}[]
    ports = Tuple[(1, 2), (3, 4)]
    for i in 1:count
        direction = i == 1 ? bounds.direction : other
        start = i == 1 ? bounds.start : bounds.start - bounds.endpoint
        side = i == 1 ? "a" : "b"
        chamber = thermal_actuator_chamber(; chambers[i]..., orientation=direction,
            initial_displacement_m=start, dynamic_compressibility, environment_spec, environment_pressure_Pa)
        if liquid_flag(cushions[i], :cushion)
            options = actuator_cushion_options(geometry, count == 1 ? "" : side * "_")
            cushion = CylinderCushionTL(; piston_area_m2=chambers[i].interface_area_m2,
                orientation=direction, initial_position_m=start, options...)
            inner = thermal_actuator_nodes("fluid_" * side)
            push!(parts, ("cushion_" * side, cushion, (ports[i]..., inner..., rod, housing)))
            ports[i] = inner
        end
        push!(parts, ("chamber_" * side, chamber, (ports[i]..., rod, housing, housing + i)))
    end
    if count == 2 && common
        push!(parts, ("properties", InfiniteFlowResistanceTL(), (1, 2, 3, 4)))
    end
    if liquid_flag(friction, :friction)
        if count == 1
            ports[2] = thermal_actuator_nodes("ambient")
            reservoir = ReservoirTL(; pressure_spec=environment_spec, reservoir_pressure_Pa=environment_pressure_Pa)
            push!(parts, ("ambient_pressure", reservoir, ports[2]))
        end
        seal = CylinderFrictionTL(; breakaway_ratio, breakaway_velocity_m_s, preload_force_N,
            coulomb_coefficient_N_Pa, viscous_N_s_m, environment_spec, environment_pressure_Pa)
        push!(parts, ("friction", seal, (ports[1]..., ports[2]..., rod, housing)))
    end
    stop = linear_actuator_stop(bounds; stop_model, stiffness_N_m, damping_N_s_m, transition_m,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    push!(parts, ("stop", stop, (rod, housing)))
    sensor = ActuatorTravel{MechanicalTranslational}(bounds.start)
    push!(parts, ("position", sensor, (rod, housing)))
    return parts
end

# 열액체는 주변 압력 설정 이름이 다르며 내장 누설 옵션이 없다.
const THERMAL_ACTUATOR_KEYS = merge((; (name => key for (name, key) in pairs(LINEAR_ACTUATOR_KEYS)
    if name ∉ (:pressure_spec, :leakage_spec, :clearance, :piston_length))...), (environment_spec=:environment_spec,))
register_network_component!("single_acting_actuator_tl", SingleActingActuatorTL,
    merge(THERMAL_ACTUATOR_KEYS, SINGLE_ACTUATOR_KEYS, (T0=:initial_temperature_K, T_nominal=:nominal_temperature_K));
    symbol_keywords=(:orientation, :environment_spec, :stop_model))
register_network_component!("double_acting_actuator_tl", DoubleActingActuatorTL,
    merge(THERMAL_ACTUATOR_KEYS, DOUBLE_ACTUATOR_KEYS, (T0_A=:initial_temperature_a_K,
        T0_B=:initial_temperature_b_K, T_nominal_A=:nominal_temperature_a_K, T_nominal_B=:nominal_temperature_b_K));
    symbol_keywords=(:orientation, :environment_spec, :stop_model))
