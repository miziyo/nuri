# 유압-기계 변환기: 피스톤 (병진)과 체적 변위 기계 (회전)가 유압 에너지를 기계 운동으로 바꾼다.
#
# 두 변환기는 같은 식을 쓴다. 이득 G는 병진 S s [m²], 회전 D s [m³/rad]다 (s = ±1은 방향).
# 기계 포트 (양 R 또는 S, 음 C)의 상대 속도 v = e₊ − e₋다. 포트 A로 들어가는 부피 유량은 내부 미지수 q다.
# 음에서 양으로 흐르는 힘 (토크)은 G p다 (양에서 음으로는 −G p).
# 압축성이 없으면 q = G v이고 p = p_A다.
# 압축성이 있으면 체적실 압력 p (상태)를 p_A에 두고 q = (ρ/ρ₀) G v + d(ρ/ρ₀)/dp V dp/dt를 쓴다.
# 체적 V = max(V_dead + F z, V_dead)이고 z는 변위 (위치 또는 각도), F는 S 또는 D다.

# 공기 기체 상수 [J/(kg·K)]와 기준 온도 [K]다. 변환기의 기준 기체 밀도 ρ_g0를 정한다.
const HYDRAULIC_GAS_CONSTANT_J_KG_K = 287.04
const HYDRAULIC_GAS_TEMPERATURE_K = 293.15

"""
    hydraulic_density_ratio(fluid, pressure_Pa, initial_pressure_Pa, specific_heat_ratio) -> (ratio, slope)

유압-기계 변환기의 혼합 밀도 비 ρ/ρ₀와 그 압력 미분 d(ρ/ρ₀)/dp [1/Pa]를 반환한다.

    r = α/(1 − α),  ρ_g0 = (p₀ + p_atm)/(R_air T_ref),  p_abs = p + p_atm
    N = r ρ_g0/ρ_l + 1,  M = r (p_atm/p_abs)^(1/k) + exp(−p/β)
    ρ/ρ₀ = N/M
    d(ρ/ρ₀)/dp = N (r/(k p_atm) (p_atm/p_abs)^(1/k + 1) + exp(−p/β)/β)/M²

p₀는 변환기의 시작 압력, R_air = 287.04 J/(kg·K), T_ref = 293.15 K다. p_abs가 1 Pa 아래이면 1 Pa에서 계산한다.
"""
function hydraulic_density_ratio(fluid::HydraulicFluid, pressure_Pa, initial_pressure_Pa, specific_heat_ratio)
    gas_ratio = fluid.air_fraction / (1 - fluid.air_fraction)
    # 시작 압력의 기체 밀도 ρ_g0 [kg/m³].
    gas_density_kg_m3 = (initial_pressure_Pa + HYDRAULIC_ATMOSPHERIC_PRESSURE_PA) /
        (HYDRAULIC_GAS_CONSTANT_J_KG_K * HYDRAULIC_GAS_TEMPERATURE_K)
    absolute_Pa = max(pressure_Pa + HYDRAULIC_ATMOSPHERIC_PRESSURE_PA, 1.0)
    pressure_ratio = HYDRAULIC_ATMOSPHERIC_PRESSURE_PA / absolute_Pa
    liquid_factor = exp(-pressure_Pa / fluid.bulk_modulus_Pa)
    numerator = gas_ratio * gas_density_kg_m3 / fluid.density_kg_m3 + 1
    denominator = gas_ratio * pressure_ratio^(1 / specific_heat_ratio) + liquid_factor
    ratio = numerator / denominator
    # M의 압력 미분의 음수: 기체 항과 액체 항.
    gas_term = gas_ratio / (specific_heat_ratio * HYDRAULIC_ATMOSPHERIC_PRESSURE_PA) *
        pressure_ratio^(1 / specific_heat_ratio + 1)
    liquid_term = liquid_factor / fluid.bulk_modulus_Pa
    slope = numerator * (gas_term + liquid_term) / denominator^2
    return ratio, slope
end

"""
    HydroMechanicalConverter

`TranslationalHydroMechanicalConverter` (D = MechanicalTranslational)와 `RotationalHydroMechanicalConverter`
(D = MechanicalRotational)의 공통 타입이다. 포트 순서는 (A, 양, C)이고 양 포트는 병진 R, 회전 S다.
"""
struct HydroMechanicalConverter{D} <: Component
    displacement_factor::Float64
    orientation::Float64
    compressibility::Bool
    displacement_input::Bool
    initial_displacement::Float64
    dead_volume_m3::Float64
    specific_heat_ratio::Float64
    initial_pressure_Pa::Float64
    fluid::HydraulicFluid
end

"""
    TranslationalHydroMechanicalConverter(; piston_area_m2=5e-4, orientation=:positive, compressibility=false,
        displacement_spec=:calculate, initial_position_m=0, dead_volume_m3=1e-4, specific_heat_ratio=1.4,
        initial_pressure_Pa=0)

포트 순서는 (A, R, C)다. s = ±1은 방향, v = v_R − v_C다. C에서 R로 흐르는 힘은 f = S s p [N]다.
압축성이 없으면 A로 들어가는 유량은 q = S s v [m³/s]이고 p = p_A다.
압축성이 있으면 피스톤 위치 x [m]는 `:calculate`이면 dx/dt = s v (상태, x(0) = x₀), `:input_signal`이면 x = s u다.
V = max(V_dead + S x, V_dead), q = (ρ/ρ₀)(p) S s v + d(ρ/ρ₀)/dp V dp/dt, p_A = p (상태)다.
ρ/ρ₀는 `hydraulic_density_ratio`다.
검사: S > 0. 압축성이면 V_dead > 0, k ≥ 1, p(0) > −p_atm, `:calculate`이면 x₀ ≥ 0.
"""
const TranslationalHydroMechanicalConverter = HydroMechanicalConverter{MechanicalTranslational}

"""
    RotationalHydroMechanicalConverter(; displacement_m3_rad=1.2e-4, orientation=:positive, compressibility=false,
        rotation_spec=:calculate, initial_angle_rad=0, dead_volume_m3=1e-4, specific_heat_ratio=1.4,
        initial_pressure_Pa=0)

포트 순서는 (A, S, C)다. s = ±1은 방향, ω = ω_S − ω_C다. C에서 S로 흐르는 토크는 τ = D s p [N·m]다.
압축성이 없으면 A로 들어가는 유량은 q = D s ω [m³/s]이고 p = p_A다.
압축성이 있으면 축 각도 θ [rad]는 `:calculate`이면 dθ/dt = s ω (상태, θ(0) = θ₀), `:input_signal`이면 θ = s u다.
V = max(V_dead + D θ, V_dead), q = (ρ/ρ₀)(p) D s ω + d(ρ/ρ₀)/dp V dp/dt, p_A = p (상태)다.
검사는 병진 변환기와 같다 (D > 0, `:calculate`이면 θ₀ ≥ 0).
"""
const RotationalHydroMechanicalConverter = HydroMechanicalConverter{MechanicalRotational}

function hydro_mechanical_converter(domain, displacement_factor, factor_name, orientation, compressibility,
        displacement_input, initial_displacement, dead_volume_m3, specific_heat_ratio, initial_pressure_Pa)
    displacement_factor = positive_liquid_parameter(displacement_factor, factor_name)
    orientation = liquid_choice(orientation, :orientation, (:positive, :negative))
    orientation_sign = orientation === :positive ? 1.0 : -1.0
    compressibility = liquid_flag(compressibility, :compressibility)
    initial_displacement = liquid_parameter(initial_displacement, :initial_displacement)
    dead_volume_m3 = liquid_parameter(dead_volume_m3, :dead_volume_m3)
    initial_pressure_Pa = liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    specific_heat_ratio = liquid_parameter(specific_heat_ratio, :specific_heat_ratio)
    # 압축성이 없으면 체적실 매개변수와 변위 입력을 쓰지 않는다.
    if !compressibility
        displacement_input = false
    end
    if compressibility
        if dead_volume_m3 <= 0
            throw(ArgumentError("dead_volume_m3 must be positive"))
        end
        specific_heat_ratio = specific_heat_ratio_parameter(specific_heat_ratio, Inf)
        if initial_pressure_Pa <= -HYDRAULIC_ATMOSPHERIC_PRESSURE_PA
            throw(ArgumentError("initial_pressure_Pa must be above -1 atm"))
        end
        if !displacement_input && initial_displacement < 0
            throw(ArgumentError("initial_displacement must be nonnegative"))
        end
    end
    return HydroMechanicalConverter{domain}(displacement_factor, orientation_sign, compressibility, displacement_input,
        initial_displacement, dead_volume_m3, specific_heat_ratio, initial_pressure_Pa, DEFAULT_HYDRAULIC_FLUID)
end

function HydroMechanicalConverter{MechanicalTranslational}(; piston_area_m2=5e-4, orientation=:positive,
        compressibility=false, displacement_spec=:calculate, initial_position_m=0, dead_volume_m3=1e-4,
        specific_heat_ratio=1.4, initial_pressure_Pa=0)
    displacement_spec = liquid_choice(displacement_spec, :displacement_spec, (:calculate, :input_signal))
    return hydro_mechanical_converter(MechanicalTranslational, piston_area_m2, :piston_area_m2, orientation,
        compressibility, displacement_spec === :input_signal, initial_position_m, dead_volume_m3, specific_heat_ratio,
        initial_pressure_Pa)
end

function HydroMechanicalConverter{MechanicalRotational}(; displacement_m3_rad=1.2e-4, orientation=:positive,
        compressibility=false, rotation_spec=:calculate, initial_angle_rad=0, dead_volume_m3=1e-4,
        specific_heat_ratio=1.4, initial_pressure_Pa=0)
    rotation_spec = liquid_choice(rotation_spec, :rotation_spec, (:calculate, :input_signal))
    return hydro_mechanical_converter(MechanicalRotational, displacement_m3_rad, :displacement_m3_rad, orientation,
        compressibility, rotation_spec === :input_signal, initial_angle_rad, dead_volume_m3, specific_heat_ratio,
        initial_pressure_Pa)
end

function with_domain_parameters(component::HydroMechanicalConverter{D}, port_parameters) where {D}
    return HydroMechanicalConverter{D}(component.displacement_factor, component.orientation, component.compressibility,
        component.displacement_input, component.initial_displacement, component.dead_volume_m3,
        component.specific_heat_ratio, component.initial_pressure_Pa, port_parameters[1])
end

port_domains(::HydroMechanicalConverter{D}) where {D} = (Hydraulic, D, D)
component_internals(::HydroMechanicalConverter) = 1
component_inputs(component::HydroMechanicalConverter) = component.displacement_input ? 1 : 0
has_state_dependent_coefficients(component::HydroMechanicalConverter) = component.compressibility

# 상태 순서: 압축성이면 체적실 압력 p가 먼저, 상태 변위 z는 그다음이다.
function component_states(component::HydroMechanicalConverter)
    if !component.compressibility
        return 0
    end
    if component.displacement_input
        return 1
    end
    return 2
end

function initial_states(component::HydroMechanicalConverter)
    if !component.compressibility
        return Float64[]
    end
    if component.displacement_input
        return [component.initial_pressure_Pa]
    end
    return [component.initial_pressure_Pa, component.initial_displacement]
end

# 변환기 이득 G = F s다 (F는 S 또는 D).
converter_gain(component::HydroMechanicalConverter) = component.displacement_factor * component.orientation

@inline function evaluate!(residual, jacobian, component::HydroMechanicalConverter, view, point, mode)
    liquid_node = port_node(view, 1)
    positive_node = port_node(view, 2)
    negative_node = port_node(view, 3)
    row = view.internals[1]
    flow_m3_s = internal(point, view, 1)
    add_flow!(residual, view, 1, flow_m3_s)
    add_jacobian!(jacobian, liquid_node, row, 1.0)

    gain = converter_gain(component)
    if component.compressibility
        # 체적실 압력 (상태)을 포트 A에 둔다: p_A − p = 0.
        pressure_Pa = state(point, view, 1)
        add_equation!(residual, view, 1, across(point, view, 1) - pressure_Pa)
        add_jacobian!(jacobian, row, liquid_node, 1.0)
    else
        # 압축성이 없으면 q − G v = 0이다.
        pressure_Pa = across(point, view, 1)
        velocity = across(point, view, 2) - across(point, view, 3)
        add_equation!(residual, view, 1, flow_m3_s - gain * velocity)
        add_jacobian!(jacobian, row, row, 1.0)
        add_jacobian!(jacobian, row, positive_node, -gain)
        add_jacobian!(jacobian, row, negative_node, gain)
        # 양에서 음으로 흐르는 힘 −G p_A의 p_A 편미분.
        add_jacobian!(jacobian, positive_node, liquid_node, -gain)
        add_jacobian!(jacobian, negative_node, liquid_node, gain)
    end
    # 양 포트에서 음 포트로 흐르는 힘 (토크)은 −G p다.
    force = -gain * pressure_Pa
    add_flow!(residual, view, 2, force)
    add_flow!(residual, view, 3, -force)
    return nothing
end

@inline function state_derivatives!(dx, component::HydroMechanicalConverter, view, point, mode)
    if !component.compressibility
        return nothing
    end
    velocity = across(point, view, 2) - across(point, view, 3)
    if component.displacement_input
        displacement = component.orientation * input(point, view, 1)
    else
        displacement = state(point, view, 2)
        # dz/dt = s v.
        dx[view.states[2]] = component.orientation * velocity
    end
    volume_m3 = max(component.dead_volume_m3 + component.displacement_factor * displacement, component.dead_volume_m3)
    pressure_Pa = state(point, view, 1)
    ratio, slope = hydraulic_density_ratio(component.fluid, pressure_Pa, component.initial_pressure_Pa,
        component.specific_heat_ratio)
    # 체적 변화 유량 (ρ/ρ₀) G v를 빼고 남은 유량이 밀도를 바꾼다.
    volume_change_flow_m3_s = ratio * converter_gain(component) * velocity
    dx[view.states[1]] = (internal(point, view, 1) - volume_change_flow_m3_s) / (slope * volume_m3)
    return nothing
end
