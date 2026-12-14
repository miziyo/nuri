# 등온 액체와 기계 운동 사이의 변환기: 액체 체적이 기계 변위에 따라 바뀐다.
#
# 세 변환기는 같은 식을 쓴다. 기계 포트 (양, 음) 사이의 변위 d는 dd/dt = e₊ − e₋다.
# 액체 체적 V = V_dead + G d, 체적 변화율 dV/dt = G (e₊ − e₋), 양에서 음으로 흐르는 힘 (토크)은 G (p_env − p_I)다.
# 이득 G는 병진 (IL) S s [m²], 회전 (IL) D s [m³/rad], 병진 (IL-PB) −S [m²]다 (s = ±1은 방향).
# 압축성이 있으면 상태 p_I로 (dρ/dp) V dp_I/dt + ρ dV/dt = ṁ_A, 없으면 ρ(p_nom) dV/dt = ṁ_A이고 p_I = p_A다.

# 환경 압력과 시작·공칭 압력을 물성과 비교하고 환경 압력 [Pa]을 반환한다.
function converter_environment_pressure(fluid, environment_spec, environment_pressure_Pa, dynamic_compressibility,
        liquid_pressure_Pa)
    if liquid_pressure_Pa < fluid.minimum_pressure_Pa
        if dynamic_compressibility
            throw(ArgumentError("initial_pressure_Pa must be at least the minimum valid pressure"))
        end
        throw(ArgumentError("nominal_pressure_Pa must be at least the minimum valid pressure"))
    end
    if environment_spec === :atmospheric
        return fluid.atmospheric_pressure_Pa
    end
    return environment_pressure_Pa
end

function converter_environment_spec(environment_spec, environment_pressure_Pa)
    environment_spec = liquid_choice(environment_spec, :environment_spec, (:atmospheric, :specified))
    environment_pressure_Pa = liquid_parameter(environment_pressure_Pa, :environment_pressure_Pa)
    if environment_pressure_Pa < 0
        throw(ArgumentError("environment_pressure_Pa must be nonnegative"))
    end
    return environment_spec, environment_pressure_Pa
end

# 변환기 식의 공통 매개변수다. gain은 G, liquid_pressure_Pa는 압축성이면 시작 압력, 아니면 공칭 압력이다.
struct LiquidInterface
    gain::Float64
    dead_volume_m3::Float64
    environment_pressure_Pa::Float64
    dynamic_compressibility::Bool
    liquid_pressure_Pa::Float64
    nominal_density_kg_m3::Float64
end

function liquid_interface(fluid, gain, dead_volume_m3, environment_pressure_Pa, dynamic_compressibility, liquid_pressure_Pa)
    nominal_density_kg_m3 = liquid_density(fluid, liquid_pressure_Pa)
    return LiquidInterface(gain, dead_volume_m3, environment_pressure_Pa, dynamic_compressibility, liquid_pressure_Pa,
        nominal_density_kg_m3)
end

# 물성을 받기 전의 자리 표시 값이다. with_domain_parameters가 바로 바꾼다.
const PLACEHOLDER_LIQUID_INTERFACE = LiquidInterface(1.0, 1.0, 0.0, false, 101325.0, 1.0)

# 상태 순서: 압축성이면 p_I가 먼저, 변위 d는 그다음이다.
interface_displacement_state(interface::LiquidInterface) = interface.dynamic_compressibility ? 2 : 1

"""
    evaluate_liquid_interface!(residual, jacobian, interface, view, point, liquid_port, positive_port, negative_port)

내부 미지수 ṁ_A (액체 포트로 들어가는 질량 유량)와 식 하나를 조립한다.
압축성이 있으면 식은 p_A − p_I = 0이고, 없으면 ṁ_A − ρ(p_nom) G (e₊ − e₋) = 0이다.
양 포트에서 음 포트로 흐르는 힘 G (p_env − p)를 두 기계 포트에 더한다 (압축성이 없으면 p = p_A).
"""
@inline function evaluate_liquid_interface!(residual, jacobian, interface::LiquidInterface, view, point,
        liquid_port, positive_port, negative_port)
    liquid_node = port_node(view, liquid_port)
    positive_node = port_node(view, positive_port)
    negative_node = port_node(view, negative_port)
    row = view.internals[1]
    mass_flow_kg_s = internal(point, view, 1)
    add_flow!(residual, view, liquid_port, mass_flow_kg_s)
    add_jacobian!(jacobian, liquid_node, row, 1.0)

    gain = interface.gain
    if interface.dynamic_compressibility
        pressure_Pa = state(point, view, 1)
        add_equation!(residual, view, 1, across(point, view, liquid_port) - pressure_Pa)
        add_jacobian!(jacobian, row, liquid_node, 1.0)
    else
        pressure_Pa = across(point, view, liquid_port)
        velocity = across(point, view, positive_port) - across(point, view, negative_port)
        flow_factor = interface.nominal_density_kg_m3 * gain
        add_equation!(residual, view, 1, mass_flow_kg_s - flow_factor * velocity)
        add_jacobian!(jacobian, row, row, 1.0)
        add_jacobian!(jacobian, row, positive_node, -flow_factor)
        add_jacobian!(jacobian, row, negative_node, flow_factor)
        # 힘 G (p_env − p_A)의 p_A 편미분.
        add_jacobian!(jacobian, positive_node, liquid_node, -gain)
        add_jacobian!(jacobian, negative_node, liquid_node, gain)
    end
    force = gain * (interface.environment_pressure_Pa - pressure_Pa)
    add_flow!(residual, view, positive_port, force)
    add_flow!(residual, view, negative_port, -force)
    return nothing
end

"""
    liquid_interface_derivatives!(dx, interface, fluid, view, point, positive_port, negative_port, displacement,
        has_displacement_state)

has_displacement_state가 true이면 dd/dt = e₊ − e₋를 쓴다. 압축성이 있으면 V = V_dead + G d에서
dp_I/dt = (ṁ_A − ρ(p_I) G (e₊ − e₋))/((dρ/dp)(p_I) V)를 쓴다. displacement는 지금의 변위 d다.
"""
@inline function liquid_interface_derivatives!(dx, interface::LiquidInterface, fluid, view, point,
        positive_port, negative_port, displacement, has_displacement_state)
    velocity = across(point, view, positive_port) - across(point, view, negative_port)
    if has_displacement_state
        dx[view.states[interface_displacement_state(interface)]] = velocity
    end
    if !interface.dynamic_compressibility
        return nothing
    end
    pressure_Pa = state(point, view, 1)
    volume_m3 = interface.dead_volume_m3 + interface.gain * displacement
    volume_rate_m3_s = interface.gain * velocity
    density_kg_m3 = liquid_density(fluid, pressure_Pa)
    capacity = liquid_density_derivative(fluid, pressure_Pa) * volume_m3
    dx[view.states[1]] = (internal(point, view, 1) - density_kg_m3 * volume_rate_m3_s) / capacity
    return nothing
end

"""
    MechanicalConverterIL

`TranslationalMechanicalConverterIL` (D = MechanicalTranslational)와 `RotationalMechanicalConverterIL`
(D = MechanicalRotational)의 공통 타입이다. 포트 순서는 (A, R, C)다.
"""
struct MechanicalConverterIL{D} <: Component
    displacement_factor::Float64
    dead_volume_m3::Float64
    orientation::Float64
    displacement_input::Bool
    initial_displacement::Float64
    environment_spec::Symbol
    environment_pressure_Pa::Float64
    dynamic_compressibility::Bool
    liquid_pressure_Pa::Float64
    fluid::IsothermalLiquidFluid
    interface::LiquidInterface
end

"""
    TranslationalMechanicalConverterIL(; interface_area_m2=0.01, dead_volume_m3=1e-5, orientation=:positive,
        displacement_spec=:calculate, initial_displacement_m=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, dynamic_compressibility=true, initial_pressure_Pa=101325,
        nominal_pressure_Pa=101325)

포트 순서는 (A, R, C)다. 접면 변위 x [m]는 `:calculate`이면 dx/dt = v_R − v_C (상태),
`:input_signal`이면 입력 신호다. 환경 압력 p_env는 `:atmospheric` (p_atm) 또는 `:specified`다.
액체 체적 V = V_dead + S s x, s는 방향 (+1, −1)이다. R에서 C로 흐르는 힘은 f = S s (p_env − p_I) [N]다.
압축성이 있으면 (dρ/dp) V dp_I/dt + ρ S s (v_R − v_C) = ṁ_A, 없으면 ρ(p_nom) S s (v_R − v_C) = ṁ_A이고 p_I = p_A다.
검사: S, V_dead > 0, 상태 변위이면 s x(0) ≥ 0, 지정 환경 압력 ≥ 0, 시작·공칭 압력 ≥ p_min.
"""
const TranslationalMechanicalConverterIL = MechanicalConverterIL{MechanicalTranslational}

"""
    RotationalMechanicalConverterIL(; volume_displacement_m3_rad=0.001, dead_volume_m3=1e-5, orientation=:positive,
        rotation_spec=:calculate, initial_angle_rad=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, dynamic_compressibility=true, initial_pressure_Pa=101325,
        nominal_pressure_Pa=101325)

포트 순서는 (A, R, C)다. 접면 각도 θ [rad]는 `:calculate`이면 dθ/dt = ω_R − ω_C (상태),
`:input_signal`이면 입력 신호다.
액체 체적 V = V_dead + D s θ, D [m³/rad]는 체적 변위다. R에서 C로 흐르는 토크는 τ = D s (p_env − p_I) [N·m]다.
압축성이 있으면 (dρ/dp) V dp_I/dt + ρ D s (ω_R − ω_C) = ṁ_A, 없으면 ρ(p_nom) D s (ω_R − ω_C) = ṁ_A이고 p_I = p_A다.
검사는 병진 변환기와 같다.
"""
const RotationalMechanicalConverterIL = MechanicalConverterIL{MechanicalRotational}

function mechanical_converter_il(domain, displacement_factor, factor_name, dead_volume_m3, orientation,
        displacement_input, initial_displacement, environment_spec, environment_pressure_Pa,
        dynamic_compressibility, initial_pressure_Pa, nominal_pressure_Pa)
    displacement_factor = positive_liquid_parameter(displacement_factor, factor_name)
    dead_volume_m3 = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    orientation = liquid_choice(orientation, :orientation, (:positive, :negative))
    orientation_sign = orientation === :positive ? 1.0 : -1.0
    initial_displacement = liquid_parameter(initial_displacement, :initial_displacement)
    if !displacement_input && orientation_sign * initial_displacement < 0
        throw(ArgumentError("initial_displacement must have the sign of the mechanical orientation"))
    end
    environment_spec, environment_pressure_Pa = converter_environment_spec(environment_spec, environment_pressure_Pa)
    dynamic_compressibility = liquid_flag(dynamic_compressibility, :dynamic_compressibility)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    nominal_pressure_Pa = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    liquid_pressure_Pa = dynamic_compressibility ? initial_pressure_Pa : nominal_pressure_Pa
    component = MechanicalConverterIL{domain}(displacement_factor, dead_volume_m3, orientation_sign, displacement_input,
        initial_displacement, environment_spec, environment_pressure_Pa, dynamic_compressibility, liquid_pressure_Pa,
        DEFAULT_ISOTHERMAL_LIQUID, PLACEHOLDER_LIQUID_INTERFACE)
    return with_domain_parameters(component, (DEFAULT_ISOTHERMAL_LIQUID, nothing, nothing))
end

function MechanicalConverterIL{MechanicalTranslational}(; interface_area_m2=0.01, dead_volume_m3=1e-5,
        orientation=:positive, displacement_spec=:calculate, initial_displacement_m=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, dynamic_compressibility=true, initial_pressure_Pa=101325,
        nominal_pressure_Pa=101325)
    displacement_spec = liquid_choice(displacement_spec, :displacement_spec, (:calculate, :input_signal))
    return mechanical_converter_il(MechanicalTranslational, interface_area_m2, :interface_area_m2, dead_volume_m3,
        orientation, displacement_spec === :input_signal, initial_displacement_m, environment_spec, environment_pressure_Pa,
        dynamic_compressibility, initial_pressure_Pa, nominal_pressure_Pa)
end

function MechanicalConverterIL{MechanicalRotational}(; volume_displacement_m3_rad=0.001, dead_volume_m3=1e-5,
        orientation=:positive, rotation_spec=:calculate, initial_angle_rad=0, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, dynamic_compressibility=true, initial_pressure_Pa=101325,
        nominal_pressure_Pa=101325)
    rotation_spec = liquid_choice(rotation_spec, :rotation_spec, (:calculate, :input_signal))
    return mechanical_converter_il(MechanicalRotational, volume_displacement_m3_rad, :volume_displacement_m3_rad,
        dead_volume_m3, orientation, rotation_spec === :input_signal, initial_angle_rad, environment_spec, environment_pressure_Pa,
        dynamic_compressibility, initial_pressure_Pa, nominal_pressure_Pa)
end

function with_domain_parameters(component::MechanicalConverterIL{D}, port_parameters) where {D}
    fluid = port_parameters[1]
    environment_pressure_Pa = converter_environment_pressure(fluid, component.environment_spec,
        component.environment_pressure_Pa, component.dynamic_compressibility, component.liquid_pressure_Pa)
    gain = component.displacement_factor * component.orientation
    interface = liquid_interface(fluid, gain, component.dead_volume_m3, environment_pressure_Pa,
        component.dynamic_compressibility, component.liquid_pressure_Pa)
    return MechanicalConverterIL{D}(component.displacement_factor, component.dead_volume_m3, component.orientation,
        component.displacement_input, component.initial_displacement, component.environment_spec,
        component.environment_pressure_Pa, component.dynamic_compressibility, component.liquid_pressure_Pa, fluid,
        interface)
end

port_domains(::MechanicalConverterIL{D}) where {D} = (IsothermalLiquid, D, D)
component_internals(::MechanicalConverterIL) = 1
component_inputs(component::MechanicalConverterIL) = component.displacement_input ? 1 : 0
has_state_dependent_coefficients(component::MechanicalConverterIL) = component.dynamic_compressibility

function component_states(component::MechanicalConverterIL)
    count = component.dynamic_compressibility ? 1 : 0
    if !component.displacement_input
        count += 1
    end
    return count
end

function initial_states(component::MechanicalConverterIL)
    states = Float64[]
    if component.dynamic_compressibility
        push!(states, component.liquid_pressure_Pa)
    end
    if !component.displacement_input
        push!(states, component.initial_displacement)
    end
    return states
end

@inline function evaluate!(residual, jacobian, component::MechanicalConverterIL, view, point, mode)
    return evaluate_liquid_interface!(residual, jacobian, component.interface, view, point, 1, 2, 3)
end

@inline function state_derivatives!(dx, component::MechanicalConverterIL, view, point, mode)
    interface = component.interface
    if component.displacement_input
        displacement = input(point, view, 1)
    else
        displacement = state(point, view, interface_displacement_state(interface))
    end
    return liquid_interface_derivatives!(dx, interface, component.fluid, view, point, 2, 3, displacement,
        !component.displacement_input)
end

"""
    TranslationalMechanicalConverterILPB(; interface_area_m2=0.01, dead_volume_m3=1e-5, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, dynamic_compressibility=true, initial_pressure_Pa=101325,
        nominal_pressure_Pa=101325)

포트 순서는 위치 기반 병진 (B, F)와 액체 Af다. 길이 L = x_F − x_B [m]는 dL/dt = v_F − v_B (상태)이고
시작값은 두 포트의 시작 변위 차 s_F − s_B다. 액체 체적 V = V_dead + S L이다.
B에서 F로 흐르는 힘은 f = S (p_I − p_env) [N]다.
압축성이 있으면 (dρ/dp) V dp_I/dt + ρ S (v_F − v_B) = ṁ_Af, 없으면 ρ(p_nom) S (v_F − v_B) = ṁ_Af이고 p_I = p_Af다.
검사: S, V_dead > 0, 지정 환경 압력 ≥ 0, 시작·공칭 압력 ≥ p_min.
"""
struct TranslationalMechanicalConverterILPB <: Component
    interface_area_m2::Float64
    dead_volume_m3::Float64
    environment_spec::Symbol
    environment_pressure_Pa::Float64
    dynamic_compressibility::Bool
    liquid_pressure_Pa::Float64
    fluid::IsothermalLiquidFluid
    interface::LiquidInterface
end

function TranslationalMechanicalConverterILPB(; interface_area_m2=0.01, dead_volume_m3=1e-5,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, dynamic_compressibility=true,
        initial_pressure_Pa=101325, nominal_pressure_Pa=101325)
    interface_area_m2 = positive_liquid_parameter(interface_area_m2, :interface_area_m2)
    dead_volume_m3 = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    environment_spec, environment_pressure_Pa = converter_environment_spec(environment_spec, environment_pressure_Pa)
    dynamic_compressibility = liquid_flag(dynamic_compressibility, :dynamic_compressibility)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    nominal_pressure_Pa = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    liquid_pressure_Pa = dynamic_compressibility ? initial_pressure_Pa : nominal_pressure_Pa
    component = TranslationalMechanicalConverterILPB(interface_area_m2, dead_volume_m3, environment_spec,
        environment_pressure_Pa, dynamic_compressibility, liquid_pressure_Pa, DEFAULT_ISOTHERMAL_LIQUID,
        PLACEHOLDER_LIQUID_INTERFACE)
    return with_domain_parameters(component, (nothing, nothing, DEFAULT_ISOTHERMAL_LIQUID))
end

function with_domain_parameters(component::TranslationalMechanicalConverterILPB, port_parameters)
    fluid = port_parameters[3]
    environment_pressure_Pa = converter_environment_pressure(fluid, component.environment_spec,
        component.environment_pressure_Pa, component.dynamic_compressibility, component.liquid_pressure_Pa)
    # 양 포트 B, 음 포트 F에서 G = −S이면 힘 G (p_env − p) = S (p − p_env)가 B에서 F로 흐르고,
    # 변위 d = x_B − x_F = −L이므로 V = V_dead + G d = V_dead + S L이다.
    interface = liquid_interface(fluid, -component.interface_area_m2, component.dead_volume_m3, environment_pressure_Pa,
        component.dynamic_compressibility, component.liquid_pressure_Pa)
    return TranslationalMechanicalConverterILPB(component.interface_area_m2, component.dead_volume_m3,
        component.environment_spec, component.environment_pressure_Pa, component.dynamic_compressibility,
        component.liquid_pressure_Pa, fluid, interface)
end

port_domains(::TranslationalMechanicalConverterILPB) =
    (MechanicalTranslationalPB, MechanicalTranslationalPB, IsothermalLiquid)
component_internals(::TranslationalMechanicalConverterILPB) = 1
component_states(component::TranslationalMechanicalConverterILPB) = component.dynamic_compressibility ? 2 : 1
has_state_dependent_coefficients(component::TranslationalMechanicalConverterILPB) = component.dynamic_compressibility

function initial_states(component::TranslationalMechanicalConverterILPB, port_displacements)
    # 저장하는 변위는 d = x_B − x_F다.
    displacement = port_displacements[1] - port_displacements[2]
    if component.dynamic_compressibility
        return [component.liquid_pressure_Pa, displacement]
    end
    return [displacement]
end

@inline function evaluate!(residual, jacobian, component::TranslationalMechanicalConverterILPB, view, point, mode)
    return evaluate_liquid_interface!(residual, jacobian, component.interface, view, point, 3, 1, 2)
end

@inline function state_derivatives!(dx, component::TranslationalMechanicalConverterILPB, view, point, mode)
    interface = component.interface
    displacement = state(point, view, interface_displacement_state(interface))
    return liquid_interface_derivatives!(dx, interface, component.fluid, view, point, 1, 2, displacement, true)
end
