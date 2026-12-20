# 502k 단동·복동 기체 및 습공기 작동기. 내부의 응축 진단값은 외부 변위 신호에 섞지 않는다.
struct ActuatorChamberMA <: Component
    chamber::TranslationalMechanicalConverterMA
end

function with_domain_parameters(component::ActuatorChamberMA, parameters)
    return ActuatorChamberMA(with_domain_parameters(component.chamber, parameters))
end

port_domains(component::ActuatorChamberMA) = port_domains(component.chamber)
port_node_suffixes(component::ActuatorChamberMA) = port_node_suffixes(component.chamber)
component_internals(component::ActuatorChamberMA) = component_internals(component.chamber)
component_states(component::ActuatorChamberMA) = component_states(component.chamber)
initial_states(component::ActuatorChamberMA) = initial_states(component.chamber)
initial_internals(component::ActuatorChamberMA) = initial_internals(component.chamber)
has_state_dependent_coefficients(::ActuatorChamberMA) = true
is_linear(::ActuatorChamberMA) = false

function limit_newton_step!(component::ActuatorChamberMA, view, point, step)
    return limit_newton_step!(component.chamber, view, point, step)
end

@inline function evaluate!(residual, jacobian, component::ActuatorChamberMA, view, point, mode)
    return evaluate!(residual, jacobian, component.chamber, view, point, mode)
end

@inline function state_derivatives!(derivative, component::ActuatorChamberMA, view, point, mode)
    return state_derivatives!(derivative, component.chamber, view, point, mode)
end

struct PneumaticActuator{D,N} <: FluidAssembly
    parts::Vector{Tuple{String,Component,Tuple}}
end

"""
    SingleActingActuatorG(; piston_area_m2=0.01, stroke_m=0.1, initial_position_m=0, ...)

포트 (A, R, C, H), 출력 x [m]. 방향 부호 ε에 따라 챔버 체적 V = V₀ + ε S x [m³]이다.
피스톤이 기체에 하는 일률은 −p dV/dt [W]이고 열 포트는 기체 온도와 연결된다.
"""
const SingleActingActuatorG = PneumaticActuator{Gas,1}

"""
    DoubleActingActuatorG(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, stroke_m=0.1, ...)

포트 (A, B, R, C, HA, HB), 출력 x [m]. V_A = V₀A + ε S_A x, V_B = V₀B + S_B(L − ε x) [m³].
피스톤 구동력은 ε[S_A(p_A − p_env) − S_B(p_B − p_env)] [N]이다. 두 열 포트는 독립이다.
"""
const DoubleActingActuatorG = PneumaticActuator{Gas,2}

"""
    SingleActingActuatorMA(; piston_area_m2=0.01, stroke_m=0.1, initial_humidity=0.5, ...)

포트 (A, R, C, H), 출력 x [m]. 체적 V = V₀ + ε S x [m³]인 습공기 챔버에서
수증기 질량은 d(mx_w)/dt = ṁ_w − ṁ_cond [kg/s]를 따른다.
"""
const SingleActingActuatorMA = PneumaticActuator{MoistAir,1}

"""
    DoubleActingActuatorMA(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, stroke_m=0.1, ...)

포트 (A, B, R, C, HA, HB), 출력 x [m]. V_A = V₀A + ε S_A x, V_B = V₀B + S_B(L − ε x) [m³].
각 챔버의 수증기 유입과 응축, 열 유량을 따로 계산한다.
"""
const DoubleActingActuatorMA = PneumaticActuator{MoistAir,2}

composite_parts(component::PneumaticActuator) = component.parts
pneumatic_domains(::Type{Gas}) = GAS_PORT
pneumatic_domains(::Type{MoistAir}) = MOIST_AIR_PORT
pneumatic_suffixes(::Type{Gas}) = GAS_PORT_SUFFIXES
pneumatic_suffixes(::Type{MoistAir}) = MOIST_AIR_PORT_SUFFIXES
pneumatic_separator(::Type{Gas}) = InfiniteFlowResistanceG()
pneumatic_separator(::Type{MoistAir}) = InfiniteFlowResistanceMA()
pneumatic_chamber(::Type{Gas}; parameters...) = TranslationalMechanicalConverterG(; parameters...)

function pneumatic_chamber(::Type{MoistAir}; parameters...)
    return ActuatorChamberMA(TranslationalMechanicalConverterMA(; parameters...))
end

function composite_port_domains(::PneumaticActuator{D,1}) where {D}
    return (pneumatic_domains(D)..., MechanicalTranslational, MechanicalTranslational, Thermal)
end

function composite_port_domains(::PneumaticActuator{D,2}) where {D}
    domains = pneumatic_domains(D)
    return (domains..., domains..., MechanicalTranslational, MechanicalTranslational, Thermal, Thermal)
end

function port_node_suffixes(::PneumaticActuator{D,1}) where {D}
    return (pneumatic_suffixes(D)..., "", "", "")
end

function port_node_suffixes(::PneumaticActuator{D,2}) where {D}
    suffixes = pneumatic_suffixes(D)
    return (suffixes..., suffixes..., "", "", "", "")
end

function PneumaticActuator{Gas,1}(; parameters...)
    return SingleActingActuatorG(pneumatic_single(Gas, (;); parameters...))
end

function PneumaticActuator{Gas,2}(; parameters...)
    return DoubleActingActuatorG(pneumatic_double(Gas, (;), (;); parameters...))
end

function PneumaticActuator{MoistAir,1}(; saturation_humidity=1, condensation_time_constant_s=1e-3,
        humidity_spec=:relative_humidity, initial_humidity=0.5, parameters...)
    moisture = (; saturation_humidity, condensation_time_constant_s, humidity_spec, initial_humidity)
    return SingleActingActuatorMA(pneumatic_single(MoistAir, moisture; parameters...))
end

function PneumaticActuator{MoistAir,2}(; saturation_humidity_a=1, condensation_time_constant_a_s=1e-3,
        humidity_spec_a=:relative_humidity, initial_humidity_a=0.5, saturation_humidity_b=1,
        condensation_time_constant_b_s=1e-3, humidity_spec_b=:relative_humidity, initial_humidity_b=0.5,
        parameters...)
    left = (; saturation_humidity=saturation_humidity_a, condensation_time_constant_s=condensation_time_constant_a_s,
        humidity_spec=humidity_spec_a, initial_humidity=initial_humidity_a)
    right = (; saturation_humidity=saturation_humidity_b, condensation_time_constant_s=condensation_time_constant_b_s,
        humidity_spec=humidity_spec_b, initial_humidity=initial_humidity_b)
    return DoubleActingActuatorMA(pneumatic_double(MoistAir, left, right; parameters...))
end

function pneumatic_single(domain, moisture; piston_area_m2=0.01, dead_volume_m3=1e-5, port_area_a_m2=0.01,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, parameters...)
    chamber = (; interface_area_m2=piston_area_m2, area_A_m2=port_area_a_m2, dead_volume_m3,
        initial_pressure_Pa, initial_temperature_K, moisture...)
    return pneumatic_parts(domain, (chamber,), false; parameters...)
end

function pneumatic_double(domain, left, right; piston_area_a_m2=0.01, piston_area_b_m2=0.01,
        port_area_a_m2=0.01, port_area_b_m2=0.01, dead_volume_a_m3=1e-5, dead_volume_b_m3=1e-5,
        initial_pressure_a_Pa=101325, initial_pressure_b_Pa=101325, initial_temperature_a_K=293.15,
        initial_temperature_b_K=293.15, same_fluid=true, parameters...)
    chamber_a = (; interface_area_m2=piston_area_a_m2, area_A_m2=port_area_a_m2, dead_volume_m3=dead_volume_a_m3,
        initial_pressure_Pa=initial_pressure_a_Pa, initial_temperature_K=initial_temperature_a_K, left...)
    chamber_b = (; interface_area_m2=piston_area_b_m2, area_A_m2=port_area_b_m2, dead_volume_m3=dead_volume_b_m3,
        initial_pressure_Pa=initial_pressure_b_Pa, initial_temperature_K=initial_temperature_b_K, right...)
    common = liquid_flag(same_fluid, :same_fluid)
    return pneumatic_parts(domain, (chamber_a, chamber_b), common; parameters...)
end

function pneumatic_parts(domain, chambers, common; orientation=:positive, stroke_m=0.1, initial_position_m=0,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, stop...)
    bounds = actuator_travel_bounds(orientation, stroke_m, initial_position_m)
    other = bounds.direction === :positive ? :negative : :positive
    # 기체 포트는 두 마디, 습공기 포트는 수증기를 포함한 세 마디로 확장된다.
    width = length(pneumatic_domains(domain))
    rod = width * length(chambers) + 1
    housing = rod + 1
    parts = Tuple{String,Component,Tuple}[]
    for i in eachindex(chambers)
        side = i == 1 ? "a" : "b"
        direction = i == 1 ? bounds.direction : other
        start = i == 1 ? bounds.start : bounds.start - bounds.endpoint
        chamber = pneumatic_chamber(domain; chambers[i]..., orientation=direction,
            initial_displacement_m=start, environment_spec, environment_pressure_Pa)
        fluid = ((i - 1) * width + 1):(i * width)
        push!(parts, ("chamber_" * side, chamber, (fluid..., rod, housing, housing + i)))
    end
    if common
        # 물성 설정만 공유한다. 두 챔버 사이에 유체나 에너지의 교환은 없다.
        push!(parts, ("properties", pneumatic_separator(domain), Tuple(1:(rod - 1))))
    end
    push!(parts, ("stop", linear_actuator_stop(bounds; stop...), (rod, housing)))
    sensor = ActuatorTravel{MechanicalTranslational}(bounds.start)
    push!(parts, ("position", sensor, (rod, housing)))
    return parts
end

const PNEUMATIC_KEYS = (mech_orientation=:orientation, stroke=:stroke_m, x0=:initial_position_m,
    environment_spec=:environment_spec, environment_pressure=:environment_pressure_Pa, hardstop_model=:stop_model,
    stiff_coeff=:stiffness_N_m, damping_coeff=:damping_N_s_m, transition=:transition_m, coeff_rest=:restitution,
    v_tol=:velocity_tolerance_m_s, f_tol=:force_tolerance_N, area_A=:port_area_a_m2)
const PNEUMATIC_SINGLE_KEYS = merge(PNEUMATIC_KEYS, (piston_area=:piston_area_m2, dead_volume=:dead_volume_m3))
const PNEUMATIC_DOUBLE_KEYS = merge(PNEUMATIC_KEYS, (single_fluid=:same_fluid, area_B=:port_area_b_m2,
    piston_area_A=:piston_area_a_m2, piston_area_B=:piston_area_b_m2, dead_volume_A=:dead_volume_a_m3,
    dead_volume_B=:dead_volume_b_m3))
const PNEUMATIC_SYMBOLS = (:orientation, :environment_spec, :stop_model)
register_network_component!("single_acting_actuator_g", SingleActingActuatorG,
    merge(PNEUMATIC_SINGLE_KEYS, (p0=:initial_pressure_Pa, T0=:initial_temperature_K));
    symbol_keywords=PNEUMATIC_SYMBOLS)
register_network_component!("double_acting_actuator_g", DoubleActingActuatorG,
    merge(PNEUMATIC_DOUBLE_KEYS, (p0_A=:initial_pressure_a_Pa, p0_B=:initial_pressure_b_Pa,
        T0_A=:initial_temperature_a_K, T0_B=:initial_temperature_b_K)); symbol_keywords=PNEUMATIC_SYMBOLS)
register_network_component!("single_acting_actuator_ma", SingleActingActuatorMA,
    merge(PNEUMATIC_SINGLE_KEYS, (p_init=:initial_pressure_Pa, T_init=:initial_temperature_K,
        humidity_spec=:humidity_spec, humidity_init=:initial_humidity, RH_ws=:saturation_humidity,
        time_constant_cond=:condensation_time_constant_s)); symbol_keywords=(PNEUMATIC_SYMBOLS..., :humidity_spec))
register_network_component!("double_acting_actuator_ma", DoubleActingActuatorMA,
    merge(PNEUMATIC_DOUBLE_KEYS, (p_init_A=:initial_pressure_a_Pa, p_init_B=:initial_pressure_b_Pa,
        T_init_A=:initial_temperature_a_K, T_init_B=:initial_temperature_b_K,
        humidity_spec_A=:humidity_spec_a, humidity_spec_B=:humidity_spec_b,
        humidity_init_A=:initial_humidity_a, humidity_init_B=:initial_humidity_b,
        RH_ws_A=:saturation_humidity_a, RH_ws_B=:saturation_humidity_b,
        time_constant_cond_A=:condensation_time_constant_a_s, time_constant_cond_B=:condensation_time_constant_b_s));
    symbol_keywords=(PNEUMATIC_SYMBOLS..., :humidity_spec_a, :humidity_spec_b))
