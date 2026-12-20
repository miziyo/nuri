# 502e 등온 액체 직선 작동기. 쿠션은 유체 포트와 챔버 사이, 마찰·누설은 챔버 쪽에 연결한다.
struct LinearActuatorIL{N} <: CompositeComponent
    parts::Vector{Tuple{String,Component,Tuple}}
end

"""
    SingleActingActuatorIL(; piston_area_m2=0.01, stroke_m=0.1, initial_position_m=0, ...)

단동 직선 작동기. 포트 (A, R, C), 출력 x [m]는 v_R − v_C의 적분이다.
ε는 기계 방향 부호다. V = V₀ + ε S x, 구동력은 ε S(p_A − p_env) [N]이다.
쿠션·마찰·누설을 선택할 수 있다. 마찰과 누설의 반대편 압력은 주변 압력이다.
"""
const SingleActingActuatorIL = LinearActuatorIL{1}

"""
    DoubleActingActuatorIL(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, stroke_m=0.1, ...)

복동 직선 작동기. 포트 (A, B, R, C), 출력 x [m]. 반대편 체적은 V_B = V₀B + S_B(L − ε x)다.
구동력은 ε[S_A(p_A − p_env) − S_B(p_B − p_env)] [N]이다. 양쪽 쿠션은 독립적으로 설정한다.
"""
const DoubleActingActuatorIL = LinearActuatorIL{2}

composite_parts(component::LinearActuatorIL) = component.parts
composite_port_domains(::SingleActingActuatorIL) =
    (IsothermalLiquid, MechanicalTranslational, MechanicalTranslational)
composite_port_domains(::DoubleActingActuatorIL) =
    (IsothermalLiquid, IsothermalLiquid, MechanicalTranslational, MechanicalTranslational)

function linear_actuator_stop(bounds; stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150,
        transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001)
    return TranslationalHardStop(; upper_bound_m=bounds.upper, lower_bound_m=bounds.lower, model=stop_model,
        upper_stiffness_N_m=stiffness_N_m, lower_stiffness_N_m=stiffness_N_m,
        upper_damping_N_s_m=damping_N_s_m, lower_damping_N_s_m=damping_N_s_m,
        transition_m, initial_position_m=bounds.start, restitution, velocity_tolerance_m_s, force_tolerance_N)
end

# 피스톤과 벽 사이의 환형 간극을 흐르는 층류다. 복동에서는 두 면적의 평균으로 지름을 정한다.
function actuator_leakage(area_m2, clearance_m, piston_length_m)
    gap = positive_liquid_parameter(clearance_m, :clearance_m)
    diameter = sqrt(4 * area_m2 / π)
    return LaminarLeakageIL(; cross_section_geometry=:annular, inner_diameter_m=diameter,
        outer_diameter_m=diameter + 2 * gap, length_m=piston_length_m)
end

# 단동은 쿠션 이름 그대로, 복동은 양 끝의 매개변수에 a_ 또는 b_를 붙인다.
function actuator_cushion_options(options, prefix)
    geometry = Pair{Symbol,Any}[]
    for key in values(CUSHION_GEOMETRY_KEYS)
        keyword = Symbol(prefix, key)
        if haskey(options, keyword)
            push!(geometry, key => options[keyword])
        end
    end
    return (; geometry...)
end

function actuator_cushion_keys(suffix, prefix)
    return (; (Symbol(name, suffix) => Symbol(prefix, key) for (name, key) in pairs(CUSHION_GEOMETRY_KEYS))...)
end

const ACTUATOR_CUSHION_KEYS = merge(actuator_cushion_keys("_A", "a_"), actuator_cushion_keys("_B", "b_"))

function validate_actuator_options(options, mapping)
    for key in keys(options)
        if key ∉ values(mapping)
            throw(ArgumentError("unknown cushion parameter: $key"))
        end
    end
end

function LinearActuatorIL{1}(; piston_area_m2=0.01, dead_volume_m3=1e-5, initial_pressure_Pa=101325,
        nominal_pressure_Pa=101325, cushion=false, parameters...)
    chamber = (; interface_area_m2=piston_area_m2, dead_volume_m3, initial_pressure_Pa, nominal_pressure_Pa)
    parts = linear_actuator_parts((chamber,), (cushion,); parameters...)
    return SingleActingActuatorIL(parts)
end

function LinearActuatorIL{2}(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, dead_volume_a_m3=1e-5,
        dead_volume_b_m3=1e-5, initial_pressure_a_Pa=101325, initial_pressure_b_Pa=101325,
        nominal_pressure_a_Pa=101325, nominal_pressure_b_Pa=101325, cushion_a=false, cushion_b=false,
        same_fluid=true, parameters...)
    chamber_a = (; interface_area_m2=piston_area_a_m2, dead_volume_m3=dead_volume_a_m3,
        initial_pressure_Pa=initial_pressure_a_Pa, nominal_pressure_Pa=nominal_pressure_a_Pa)
    chamber_b = (; interface_area_m2=piston_area_b_m2, dead_volume_m3=dead_volume_b_m3,
        initial_pressure_Pa=initial_pressure_b_Pa, nominal_pressure_Pa=nominal_pressure_b_Pa)
    parts = linear_actuator_parts((chamber_a, chamber_b), (cushion_a, cushion_b); same_fluid, parameters...)
    return DoubleActingActuatorIL(parts)
end

function linear_actuator_parts(chambers, cushions; orientation=:positive, stroke_m=0.1, initial_position_m=0,
        dynamic_compressibility=true, environment_spec=:atmospheric, environment_pressure_Pa=101325,
        same_fluid=true, friction=false, leakage=false, clearance_m=1e-4, piston_length_m=0.01,
        breakaway_ratio=1.2, breakaway_velocity_m_s=0.1, preload_force_N=20, coulomb_coefficient_N_Pa=1e-6,
        viscous_N_s_m=100, stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4,
        restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001, geometry...)
    bounds = actuator_travel_bounds(orientation, stroke_m, initial_position_m)
    count = length(chambers)
    rod = count + 1
    housing = count + 2
    common = liquid_flag(same_fluid, :same_fluid)
    rubbing = liquid_flag(friction, :friction)
    leaking = liquid_flag(leakage, :leakage)
    if leaking && !common
        throw(ArgumentError("leakage needs the same liquid on both sides"))
    end
    validate_actuator_options(geometry, count == 1 ? CUSHION_GEOMETRY_KEYS : ACTUATOR_CUSHION_KEYS)
    other = bounds.direction === :positive ? :negative : :positive
    parts = Tuple{String,Component,Tuple}[]
    ports = Union{String,Int}[1, 2]
    for i in 1:count
        direction = i == 1 ? bounds.direction : other
        start = i == 1 ? bounds.start : bounds.start - bounds.endpoint
        side = i == 1 ? "a" : "b"
        chamber = TranslationalMechanicalConverterIL(; chambers[i]..., orientation=direction,
            initial_displacement_m=start, dynamic_compressibility, environment_spec, environment_pressure_Pa)
        if liquid_flag(cushions[i], :cushion)
            options = actuator_cushion_options(geometry, count == 1 ? "" : side * "_")
            cushion = CylinderCushionIL(; orientation=direction, initial_position_m=start, options...)
            ports[i] = "fluid_" * side
            push!(parts, ("cushion_" * side, cushion, (i, ports[i], rod, housing)))
        end
        push!(parts, ("chamber_" * side, chamber, (ports[i], rod, housing)))
    end

    if count == 2 && common
        push!(parts, ("properties", InfiniteFlowResistanceIL(), (1, 2)))
    elseif count == 1 && (rubbing || leaking)
        # 단동에서 피스톤 뒷면은 주변 압력에 노출된다.
        ports[2] = "ambient"
        reservoir = ReservoirIL(; pressure_spec=environment_spec, reservoir_pressure_Pa=environment_pressure_Pa)
        push!(parts, ("ambient_pressure", reservoir, (ports[2],)))
    end
    if rubbing
        seal = CylinderFrictionIL(; breakaway_ratio, breakaway_velocity_m_s, preload_force_N,
            coulomb_coefficient_N_Pa, viscous_N_s_m, environment_spec, environment_pressure_Pa)
        push!(parts, ("friction", seal, (ports[1], ports[2], rod, housing)))
    end
    if leaking
        area = sum(chamber.interface_area_m2 for chamber in chambers) / count
        leak = actuator_leakage(area, clearance_m, piston_length_m)
        push!(parts, ("leakage", leak, (ports[1], ports[2])))
    end
    stop = linear_actuator_stop(bounds; stop_model, stiffness_N_m, damping_N_s_m, transition_m,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    push!(parts, ("stop", stop, (rod, housing)))
    sensor = ActuatorTravel{MechanicalTranslational}(bounds.start)
    push!(parts, ("position", sensor, (rod, housing)))
    return parts
end

const LINEAR_ACTUATOR_KEYS = merge(CYLINDER_FRICTION_KEYS, (mech_orientation=:orientation, stroke=:stroke_m,
    x0=:initial_position_m, dynamic_compressibility=:dynamic_compressibility, hardstop_model=:stop_model,
    stiff_coeff=:stiffness_N_m, damping_coeff=:damping_N_s_m, transition=:transition_m, coeff_rest=:restitution,
    v_tol=:velocity_tolerance_m_s, f_tol=:force_tolerance_N, friction_spec=:friction, leakage_spec=:leakage,
    clearance=:clearance_m, piston_length=:piston_length_m))
const SINGLE_ACTUATOR_KEYS = merge(CUSHION_GEOMETRY_KEYS, (piston_area=:piston_area_m2, dead_volume=:dead_volume_m3,
    p0=:initial_pressure_Pa, p_nominal=:nominal_pressure_Pa, cushion_spec=:cushion))
const DOUBLE_ACTUATOR_KEYS = merge(ACTUATOR_CUSHION_KEYS, (single_fluid=:same_fluid, piston_area_A=:piston_area_a_m2,
    piston_area_B=:piston_area_b_m2, dead_volume_A=:dead_volume_a_m3, dead_volume_B=:dead_volume_b_m3,
    p0_A=:initial_pressure_a_Pa, p0_B=:initial_pressure_b_Pa, p_nominal_A=:nominal_pressure_a_Pa,
    p_nominal_B=:nominal_pressure_b_Pa, cushion_A_spec=:cushion_a, cushion_B_spec=:cushion_b))

register_network_component!("single_acting_actuator_il", SingleActingActuatorIL,
    merge(LINEAR_ACTUATOR_KEYS, SINGLE_ACTUATOR_KEYS); symbol_keywords=(:orientation, :environment_spec, :stop_model))
register_network_component!("double_acting_actuator_il", DoubleActingActuatorIL,
    merge(LINEAR_ACTUATOR_KEYS, DOUBLE_ACTUATOR_KEYS); symbol_keywords=(:orientation, :environment_spec, :stop_model))
