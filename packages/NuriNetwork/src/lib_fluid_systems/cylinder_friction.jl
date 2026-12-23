# 작업 502e (lib_fluid_systems): Cylinder Friction (IL), (TL), (IL-PB). 피스톤 밀봉의 마찰이 두 방의 압력에 따라 커진다.
# 식은 Foundation Translational Friction과 같고, 쿨롱 힘 F_c만 압력으로 정한다.

"""
    cylinder_friction_force(relative_velocity, coulomb_N, breakaway_ratio, breakaway_velocity_m_s, viscous_N_s_m)

마찰력 f [N]과 ∂f/∂v, ∂f/∂F_c를 반환한다. v는 상대 속도 [m/s], F_c는 쿨롱 힘 [N]이다.

    f = c_v v + √(2e) (R − 1) F_c (v/v_s) exp(−(v/v_s)²) + F_c tanh(v/v_C)

R = F_brk/F_c (정지·쿨롱 힘 비), v_s = √2 v_brk, v_C = v_brk/10.
"""
function cylinder_friction_force(relative_velocity, coulomb_N, breakaway_ratio, breakaway_velocity_m_s, viscous_N_s_m)
    stribeck_velocity = sqrt(2) * breakaway_velocity_m_s
    coulomb_velocity = breakaway_velocity_m_s / 10
    ratio = relative_velocity / stribeck_velocity
    gaussian = exp(-ratio^2)
    coulomb_factor = tanh(relative_velocity / coulomb_velocity)
    stribeck_gain = sqrt(2 * exp(1)) * (breakaway_ratio - 1)
    # F_c에 비례하는 부분 (Stribeck + 쿨롱)의 계수.
    per_coulomb = stribeck_gain * ratio * gaussian + coulomb_factor
    force = viscous_N_s_m * relative_velocity + coulomb_N * per_coulomb
    velocity_slope = viscous_N_s_m + coulomb_N * (stribeck_gain / stribeck_velocity * (1 - 2 * ratio^2) * gaussian +
        (1 - coulomb_factor^2) / coulomb_velocity)
    return force, velocity_slope, per_coulomb
end

"""
    CylinderFrictionParameters

Cylinder Friction 블록들이 함께 쓰는 매개변수다. 쿨롱 힘 F_c = F_pre + f_c (p_A,g + p_B,g) [N],
p_g = max(p − p_env, 0) (게이지 압력을 포트마다 0에서 자른다, Simscape 원본으로 확인). p_env는 `:atmospheric`이면 포트 유체의 대기압, `:specified`이면 지정값이다.
"""
struct CylinderFrictionParameters
    breakaway_ratio::Float64
    breakaway_velocity_m_s::Float64
    preload_N::Float64
    coulomb_coefficient_N_Pa::Float64
    viscous_N_s_m::Float64
    environment_spec::Symbol
    environment_pressure_Pa::Float64
end

function friction_environment_pressure(parameters::CylinderFrictionParameters, atmospheric_pressure_Pa)
    if parameters.environment_spec === :atmospheric
        return atmospheric_pressure_Pa
    end
    return parameters.environment_pressure_Pa
end

# 압력 슬롯 (pressure_a, pressure_b)과 기계 슬롯 (positive, negative)에 마찰을 더한다.
# positive에서 negative로 흐르는 힘은 f(v_positive − v_negative)다 (f는 v의 홀함수).
@inline function add_cylinder_friction!(residual, jacobian, parameters, environment_a, environment_b, view, point,
        pressure_a, pressure_b, positive, negative)
    # 게이지 압력은 포트마다 0에서 자른다. 잘린 포트의 압력 기울기는 0이다.
    gauge_a = across(point, view, pressure_a) - environment_a
    gauge_b = across(point, view, pressure_b) - environment_b
    gauge_sum = max(gauge_a, 0.0) + max(gauge_b, 0.0)
    coulomb_N = parameters.preload_N + parameters.coulomb_coefficient_N_Pa * gauge_sum
    relative_velocity = across(point, view, positive) - across(point, view, negative)
    force, velocity_slope, per_coulomb = cylinder_friction_force(relative_velocity, coulomb_N,
        parameters.breakaway_ratio, parameters.breakaway_velocity_m_s, parameters.viscous_N_s_m)
    add_flow!(residual, view, positive, force)
    add_flow!(residual, view, negative, -force)
    stamp_conductance!(jacobian, view, positive, negative, velocity_slope)
    pressure_slope = per_coulomb * parameters.coulomb_coefficient_N_Pa
    for (slot, gauge) in ((pressure_a, gauge_a), (pressure_b, gauge_b))
        if gauge > 0
            column = port_node(view, slot)
            add_jacobian!(jacobian, port_node(view, positive), column, pressure_slope)
            add_jacobian!(jacobian, port_node(view, negative), column, -pressure_slope)
        end
    end
    return nothing
end

"""
    cylinder_friction_parameters(; breakaway_ratio=1.2, breakaway_velocity_m_s=0.1, preload_N=20,
        coulomb_coefficient_N_Pa=1e-6, viscous_N_s_m=100, environment_spec=:atmospheric, environment_pressure_Pa=101325)

매개변수를 검사해 `CylinderFrictionParameters`를 만든다. 기본값은 Simscape 대화 상자 값이다.
검사: R ≥ 1, v_brk > 0, F_pre, f_c, f_v ≥ 0, 환경 압력 > 0.
"""
function cylinder_friction_parameters(; breakaway_ratio=1.2, breakaway_velocity_m_s=0.1, preload_N=20,
        coulomb_coefficient_N_Pa=1e-6, viscous_N_s_m=100, environment_spec=:atmospheric, environment_pressure_Pa=101325)
    breakaway_ratio = positive_liquid_parameter(breakaway_ratio, :breakaway_ratio)
    if breakaway_ratio < 1
        throw(ArgumentError("breakaway_ratio must be at least 1"))
    end
    breakaway_velocity_m_s = positive_liquid_parameter(breakaway_velocity_m_s, :breakaway_velocity_m_s)
    preload_N = finite_mechanical_parameter(preload_N, :preload_N)
    if preload_N < 0
        throw(ArgumentError("preload_N must be nonnegative"))
    end
    coulomb_coefficient_N_Pa = finite_mechanical_parameter(coulomb_coefficient_N_Pa, :coulomb_coefficient_N_Pa)
    if coulomb_coefficient_N_Pa < 0
        throw(ArgumentError("coulomb_coefficient_N_Pa must be nonnegative"))
    end
    viscous_N_s_m = finite_mechanical_parameter(viscous_N_s_m, :viscous_N_s_m)
    if viscous_N_s_m < 0
        throw(ArgumentError("viscous_N_s_m must be nonnegative"))
    end
    if environment_spec !== :atmospheric && environment_spec !== :specified
        throw(ArgumentError("environment_spec must be :atmospheric or :specified"))
    end
    environment_pressure_Pa = positive_liquid_parameter(environment_pressure_Pa, :environment_pressure_Pa)
    return CylinderFrictionParameters(breakaway_ratio, breakaway_velocity_m_s, preload_N, coulomb_coefficient_N_Pa,
        viscous_N_s_m, environment_spec, environment_pressure_Pa)
end

"""
    CylinderFrictionIL(; breakaway_ratio=1.2, breakaway_velocity_m_s=0.1, preload_N=20, coulomb_coefficient_N_Pa=1e-6,
        viscous_N_s_m=100, environment_spec=:atmospheric, environment_pressure_Pa=101325)

Simscape Cylinder Friction (IL)이다. 포트 순서 (A, B, C, R). A, B로는 유량이 흐르지 않고 압력만 읽는다.
v = v_R − v_C, R에서 C로 흐르는 힘은 `cylinder_friction_force`의 f이고 F_c = F_pre + f_c (p_A,g + p_B,g)다.
A와 B가 서로 다른 유체 회로망이어도 된다 (Same fluid on both sides 끔과 같다).
"""
struct CylinderFrictionIL <: Component
    parameters::CylinderFrictionParameters
    environment_A_Pa::Float64
    environment_B_Pa::Float64
end

CylinderFrictionIL(; keywords...) = CylinderFrictionIL(cylinder_friction_parameters(; keywords...), 101325.0, 101325.0)

function with_domain_parameters(component::CylinderFrictionIL, port_parameters)
    parameters = component.parameters
    return CylinderFrictionIL(parameters,
        friction_environment_pressure(parameters, port_parameters[1].atmospheric_pressure_Pa),
        friction_environment_pressure(parameters, port_parameters[2].atmospheric_pressure_Pa))
end

port_domains(::CylinderFrictionIL) =
    (IsothermalLiquid, IsothermalLiquid, MechanicalTranslational, MechanicalTranslational)
is_linear(::CylinderFrictionIL) = false

@inline function evaluate!(residual, jacobian, component::CylinderFrictionIL, view, point, mode)
    return add_cylinder_friction!(residual, jacobian, component.parameters, component.environment_A_Pa,
        component.environment_B_Pa, view, point, 1, 2, 4, 3)
end

"""
    CylinderFrictionTL(; breakaway_ratio=1.2, breakaway_velocity_m_s=0.1, preload_N=20, coulomb_coefficient_N_Pa=1e-6,
        viscous_N_s_m=100, environment_spec=:atmospheric, environment_pressure_Pa=101325)

Simscape Cylinder Friction (TL)이다. 포트 순서 (A, B, C, R). 식은 `CylinderFrictionIL`과 같고 열 흐름은 없다.
대기압은 열액체 물성 (Thermal Liquid Settings)의 대기압이다.
"""
struct CylinderFrictionTL <: Component
    parameters::CylinderFrictionParameters
    environment_A_Pa::Float64
    environment_B_Pa::Float64
end

CylinderFrictionTL(; keywords...) = CylinderFrictionTL(cylinder_friction_parameters(; keywords...), 101325.0, 101325.0)

function with_domain_parameters(component::CylinderFrictionTL, port_parameters)
    parameters = component.parameters
    return CylinderFrictionTL(parameters,
        friction_environment_pressure(parameters, port_parameters[1].atmospheric_pressure_Pa),
        friction_environment_pressure(parameters, port_parameters[3].atmospheric_pressure_Pa))
end

# 열액체 포트는 압력 마디와 에너지 마디 (이름 끝 #T) 두 칸이다. 사용자는 A, B, C, R 네 마디를 준다.
port_domains(::CylinderFrictionTL) = (TL_TWO_PORTS..., MechanicalTranslational, MechanicalTranslational)
port_node_suffixes(::CylinderFrictionTL) = (TL_TWO_PORT_SUFFIXES..., "", "")
is_linear(::CylinderFrictionTL) = false

@inline function evaluate!(residual, jacobian, component::CylinderFrictionTL, view, point, mode)
    # 열액체 포트는 슬롯 두 개 (압력, 온도)를 차지한다: p_A 1, p_B 3, C 5, R 6.
    return add_cylinder_friction!(residual, jacobian, component.parameters, component.environment_A_Pa,
        component.environment_B_Pa, view, point, 1, 3, 6, 5)
end

"""
    CylinderFrictionILPB(; breakaway_ratio=1.2, breakaway_velocity_m_s=0.1, preload_N=20,
        coulomb_coefficient_N_Pa=1e-6, viscous_N_s_m=100, environment_spec=:atmospheric, environment_pressure_Pa=101325)

Simscape Cylinder Friction (IL-PB)이다. 포트 순서 (Af, Bf, B, F). B는 케이스, F는 피스톤 (위치 기반).
v = v_F − v_B, B에서 F로 흐르는 힘은 f(v_B − v_F) = −f(v)다 (마찰이 F의 움직임을 막는다).
"""
struct CylinderFrictionILPB <: Component
    parameters::CylinderFrictionParameters
    environment_A_Pa::Float64
    environment_B_Pa::Float64
end

CylinderFrictionILPB(; keywords...) =
    CylinderFrictionILPB(cylinder_friction_parameters(; keywords...), 101325.0, 101325.0)

function with_domain_parameters(component::CylinderFrictionILPB, port_parameters)
    parameters = component.parameters
    return CylinderFrictionILPB(parameters,
        friction_environment_pressure(parameters, port_parameters[1].atmospheric_pressure_Pa),
        friction_environment_pressure(parameters, port_parameters[2].atmospheric_pressure_Pa))
end

port_domains(::CylinderFrictionILPB) =
    (IsothermalLiquid, IsothermalLiquid, MechanicalTranslationalPB, MechanicalTranslationalPB)
is_linear(::CylinderFrictionILPB) = false

@inline function evaluate!(residual, jacobian, component::CylinderFrictionILPB, view, point, mode)
    return add_cylinder_friction!(residual, jacobian, component.parameters, component.environment_A_Pa,
        component.environment_B_Pa, view, point, 1, 2, 3, 4)
end
