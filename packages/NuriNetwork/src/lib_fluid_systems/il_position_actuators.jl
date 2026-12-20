# 502f 위치 기반 직선 작동기. 양 끝의 기준점은 몸체 B에서 서로 다른 거리만큼 떨어져 있다.
struct PositionActuatorIL{N} <: CompositeComponent
    parts::Vector{Tuple{String,Component,Tuple}}
end

"""
    SingleActingActuatorILPB(; piston_area_m2=0.01, rod_length_m=0.1, stroke_m=0.1, ...)

포트 (Af, B, F). 두 기계 포트의 거리 L = x_F − x_B [m]다. 신장형에서 챔버 변위는
x = L − L_rod, 수축형에서는 x = L_rod + S − L이다. 체적은 V₀ + A x [m³]다.
position_output을 켜면 x가 나온다. 외부에서 시작 길이를 지정할 때 initial_length_m=nothing을 쓴다.
"""
const SingleActingActuatorILPB = PositionActuatorIL{1}

"""
    DoubleActingActuatorILPB(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, rod_length_m=0.1, ...)

포트 (Af, Bf, B, F). 로드 길이 L_rod와 행정 S [m]에서 x = x_F − x_B − L_rod다.
V_A = V₀A + A_A x, V_B = V₀B + A_B(S − x) [m³]다. 선택 출력은 x [m]다.
"""
const DoubleActingActuatorILPB = PositionActuatorIL{2}

composite_parts(component::PositionActuatorIL) = component.parts
composite_port_domains(::SingleActingActuatorILPB) =
    (IsothermalLiquid, MechanicalTranslationalPB, MechanicalTranslationalPB)
composite_port_domains(::DoubleActingActuatorILPB) =
    (IsothermalLiquid, IsothermalLiquid, MechanicalTranslationalPB, MechanicalTranslationalPB)

function PositionActuatorIL{1}(; piston_area_m2=0.01, dead_volume_m3=1e-5, initial_pressure_Pa=101325,
        nominal_pressure_Pa=101325, cushion=false, orientation=:extension, parameters...)
    chamber = (; interface_area_m2=piston_area_m2, dead_volume_m3, initial_pressure_Pa, nominal_pressure_Pa)
    parts = position_actuator_parts((chamber,), (cushion,); orientation, parameters...)
    return SingleActingActuatorILPB(parts)
end

function PositionActuatorIL{2}(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, dead_volume_a_m3=1e-5,
        dead_volume_b_m3=1e-5, initial_pressure_a_Pa=101325, initial_pressure_b_Pa=101325,
        nominal_pressure_a_Pa=101325, nominal_pressure_b_Pa=101325, cushion_a=false, cushion_b=false,
        same_fluid=true, parameters...)
    chamber_a = (; interface_area_m2=piston_area_a_m2, dead_volume_m3=dead_volume_a_m3,
        initial_pressure_Pa=initial_pressure_a_Pa, nominal_pressure_Pa=nominal_pressure_a_Pa)
    chamber_b = (; interface_area_m2=piston_area_b_m2, dead_volume_m3=dead_volume_b_m3,
        initial_pressure_Pa=initial_pressure_b_Pa, nominal_pressure_Pa=nominal_pressure_b_Pa)
    parts = position_actuator_parts((chamber_a, chamber_b), (cushion_a, cushion_b); orientation=:extension,
        same_fluid, parameters...)
    return DoubleActingActuatorILPB(parts)
end

function position_actuator_parts(chambers, cushions; orientation, stroke_m=0.1, rod_length_m=0.1,
        initial_length_m=rod_length_m, position_output=false, dynamic_compressibility=true,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, same_fluid=true, friction=false,
        breakaway_ratio=1.2, breakaway_velocity_m_s=0.1, preload_force_N=20, coulomb_coefficient_N_Pa=1e-6,
        viscous_N_s_m=100, stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4,
        geometry...)
    stroke = positive_liquid_parameter(stroke_m, :stroke_m)
    rod = positive_liquid_parameter(rod_length_m, :rod_length_m)
    if rod < stroke
        throw(ArgumentError("rod_length_m must be at least stroke_m"))
    end
    direction = liquid_choice(orientation, :orientation, (:extension, :retraction))
    common = liquid_flag(same_fluid, :same_fluid)
    output = liquid_flag(position_output, :position_output)
    count = length(chambers)
    base = count + 1
    follower = count + 2
    validate_actuator_options(geometry, count == 1 ? CUSHION_GEOMETRY_KEYS : ACTUATOR_CUSHION_KEYS)
    parts = Tuple{String,Component,Tuple}[]
    # 두 기준점은 B와 같은 속도로 움직인다. F에서 본 양쪽 간극의 합은 행정과 같다.
    push!(parts, ("rod", TranslationalSpacerPB(; length_m=rod), (base, "lower")))
    push!(parts, ("barrel", TranslationalSpacerPB(; length_m=rod + stroke), (base, "upper")))
    if initial_length_m !== nothing
        span = pb_parameter(initial_length_m, :initial_length_m)
        if span < rod || span > rod + stroke
            throw(ArgumentError("initial_length_m is outside the piston stroke"))
        end
        push!(parts, ("length", InitialLengthPB(; length_m=span), (base, follower)))
    end
    lower = ("lower", follower)
    upper = (follower, "upper")
    for (side, nodes) in (("lower_stop", lower), ("upper_stop", upper))
        stop = TranslationalHardStopPB(; model=stop_model, stiffness_N_m, damping_N_s_m, transition_m,
            initial_length_m=nothing)
        push!(parts, (side, stop, nodes))
    end

    ports = Union{String,Int}[1, 2]
    active = direction === :extension ? lower : upper
    for i in 1:count
        side = i == 1 ? "a" : "b"
        nodes = i == 1 ? active : upper
        chamber = TranslationalMechanicalConverterILPB(; chambers[i]..., dynamic_compressibility,
            environment_spec, environment_pressure_Pa)
        if liquid_flag(cushions[i], :cushion)
            options = actuator_cushion_options(geometry, count == 1 ? "" : side * "_")
            ports[i] = "fluid_" * side
            push!(parts, ("cushion_" * side, CylinderCushionILPB(; options...), (i, ports[i], nodes...)))
        end
        push!(parts, ("chamber_" * side, chamber, (nodes..., ports[i])))
    end
    if count == 2 && common
        push!(parts, ("properties", InfiniteFlowResistanceIL(), (1, 2)))
    end
    if liquid_flag(friction, :friction)
        if count == 1
            ports[2] = "ambient"
            reservoir = ReservoirIL(; pressure_spec=environment_spec, reservoir_pressure_Pa=environment_pressure_Pa)
            push!(parts, ("ambient_pressure", reservoir, (ports[2],)))
        end
        seal = CylinderFrictionILPB(; breakaway_ratio, breakaway_velocity_m_s, preload_force_N,
            coulomb_coefficient_N_Pa, viscous_N_s_m, environment_spec, environment_pressure_Pa)
        push!(parts, ("friction", seal, (ports[1], ports[2], base, follower)))
    end
    if output
        sensor = TranslationalMotionSensorPB(; velocity=false, position=true)
        push!(parts, ("position", sensor, active))
    end
    return parts
end

const POSITION_ACTUATOR_KEYS = merge(CYLINDER_FRICTION_KEYS, (stroke=:stroke_m, rod_length=:rod_length_m,
    length=:initial_length_m, dynamic_compressibility=:dynamic_compressibility, hardstop_model=:stop_model,
    stiff_coeff=:stiffness_N_m, damping_coeff=:damping_N_s_m, transition=:transition_m, friction_spec=:friction,
    position_output=:position_output))
const POSITION_SINGLE_KEYS = merge(CUSHION_GEOMETRY_KEYS, (piston_area=:piston_area_m2, dead_volume=:dead_volume_m3,
    p_init=:initial_pressure_Pa, p_nominal=:nominal_pressure_Pa, cushion_spec=:cushion, mech_orientation=:orientation))
const POSITION_DOUBLE_KEYS = merge(actuator_cushion_keys("_Af", "a_"), actuator_cushion_keys("_Bf", "b_"),
    (single_fluid=:same_fluid, piston_area_Af=:piston_area_a_m2, piston_area_Bf=:piston_area_b_m2,
        dead_volume_Af=:dead_volume_a_m3, dead_volume_Bf=:dead_volume_b_m3, p_init_Af=:initial_pressure_a_Pa,
        p_init_Bf=:initial_pressure_b_Pa, p_nominal_Af=:nominal_pressure_a_Pa, p_nominal_Bf=:nominal_pressure_b_Pa,
        cushion_Af_spec=:cushion_a, cushion_Bf_spec=:cushion_b))

register_network_component!("single_acting_actuator_il_pb", SingleActingActuatorILPB,
    merge(POSITION_ACTUATOR_KEYS, POSITION_SINGLE_KEYS); symbol_keywords=(:orientation, :environment_spec, :stop_model))
register_network_component!("double_acting_actuator_il_pb", DoubleActingActuatorILPB,
    merge(POSITION_ACTUATOR_KEYS, POSITION_DOUBLE_KEYS); symbol_keywords=(:environment_spec, :stop_model))
