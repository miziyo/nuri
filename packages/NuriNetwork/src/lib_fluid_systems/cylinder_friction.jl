# 502b 실린더 벽의 마찰. 액체 포트는 압력만 읽고 유량과 에너지 유량은 0이다.
struct CylinderFriction{F,M} <: Component
    breakaway_ratio::Float64
    breakaway_velocity_m_s::Float64
    preload_force_N::Float64
    coulomb_coefficient_N_Pa::Float64
    viscous_N_s_m::Float64
    environment_spec::Symbol
    environment_pressure_Pa::Float64
end

function CylinderFriction{F,M}(; breakaway_ratio=1.2, breakaway_velocity_m_s=0.1, preload_force_N=20,
        coulomb_coefficient_N_Pa=1e-6, viscous_N_s_m=100, environment_spec=:atmospheric,
        environment_pressure_Pa=101325) where {F,M}
    ratio = liquid_parameter(breakaway_ratio, :breakaway_ratio)
    velocity = positive_liquid_parameter(breakaway_velocity_m_s, :breakaway_velocity_m_s)
    preload = liquid_parameter(preload_force_N, :preload_force_N)
    coefficient = liquid_parameter(coulomb_coefficient_N_Pa, :coulomb_coefficient_N_Pa)
    viscous = liquid_parameter(viscous_N_s_m, :viscous_N_s_m)
    if ratio < 1
        throw(ArgumentError("breakaway_ratio must be at least one"))
    end
    if preload < 0 || coefficient < 0 || viscous < 0
        throw(ArgumentError("preload and friction coefficients must be nonnegative"))
    end
    spec, pressure = converter_environment_spec(environment_spec, environment_pressure_Pa)
    return CylinderFriction{F,M}(ratio, velocity, preload, coefficient, viscous, spec, pressure)
end

"""
    CylinderFrictionIL(; breakaway_ratio=1.2, breakaway_velocity_m_s=0.1, preload_force_N=20, ...)

등온 액체 포트 A, B의 압력으로 F_C = F₀ + k Σ max(pᵢ − p_env, 0)을 구한다.
병진 포트 R, C에는 v = v_R − v_C에 따른 쿨롱·스트리벡 마찰과 점성력 b v가 작용한다.
"""
const CylinderFrictionIL = CylinderFriction{IsothermalLiquid,MechanicalTranslational}

"""
    CylinderFrictionILPB(; 매개변수는 CylinderFrictionIL과 같다)

포트 (Af, Bf, B, F)의 위치 기반 실린더 마찰이다. v = v_F − v_B이고
B에서 F로 흐르는 힘은 −F_C g(v) − b v다. 시작 위치를 구속하지 않는다.
"""
const CylinderFrictionILPB = CylinderFriction{IsothermalLiquid,MechanicalTranslationalPB}

"""
    CylinderFrictionTL(; 매개변수는 CylinderFrictionIL과 같다)

열액체 포트 A, B와 병진 포트 R, C를 사용한다. F_C = F₀ + k Σ max(pᵢ − p_env, 0).
온도는 마찰식에 들어가지 않으며 마찰열을 액체로 돌려보내지 않는다.
"""
const CylinderFrictionTL = CylinderFriction{ThermalLiquid,MechanicalTranslational}

port_domains(::CylinderFriction{IsothermalLiquid,M}) where {M} = (IsothermalLiquid, IsothermalLiquid, M, M)
port_domains(::CylinderFrictionTL) = (TL_TWO_PORTS..., MechanicalTranslational, MechanicalTranslational)
port_node_suffixes(::CylinderFrictionTL) = (TL_TWO_PORT_SUFFIXES..., "", "")
is_linear(::CylinderFriction) = false

function with_domain_parameters(component::CylinderFriction{F,M}, parameters) where {F,M}
    if component.environment_spec === :specified
        return component
    end
    return CylinderFriction{F,M}(component.breakaway_ratio, component.breakaway_velocity_m_s,
        component.preload_force_N, component.coulomb_coefficient_N_Pa, component.viscous_N_s_m,
        component.environment_spec, parameters[1].atmospheric_pressure_Pa)
end

@inline function evaluate!(residual, jacobian, component::CylinderFriction{F,M}, view, point, mode) where {F,M}
    # 열액체 포트 하나는 압력과 온도 두 절점이다. 기계 포트 순서는 (R,C) 또는 (B,F)다.
    second = F === ThermalLiquid ? 3 : 2
    first_mechanical = F === ThermalLiquid ? 5 : 3
    last_mechanical = first_mechanical + 1
    velocity = across(point, view, first_mechanical) - across(point, view, last_mechanical)
    # 한쪽이 환경 압력보다 낮아도 반대쪽의 밀봉 하중을 줄이지 않는다.
    gauge_a = across(point, view, 1) - component.environment_pressure_Pa
    gauge_b = across(point, view, second) - component.environment_pressure_Pa
    gauge_sum = max(gauge_a, 0.0) + max(gauge_b, 0.0)
    coulomb = component.preload_force_N + component.coulomb_coefficient_N_Pa * gauge_sum
    # 단위 쿨롱 힘에 대한 무차원 응답 g(v)와 기울기. 홀함수여서 PB의 부호도 같은 식으로 처리한다.
    factor, derivative = stribeck_flow_and_slope(velocity, component.breakaway_ratio,
        component.breakaway_velocity_m_s, 1.0, 0.0)
    force = coulomb * factor + component.viscous_N_s_m * velocity
    slope = coulomb * derivative + component.viscous_N_s_m
    add_flow!(residual, view, first_mechanical, force)
    add_flow!(residual, view, last_mechanical, -force)
    stamp_conductance!(jacobian, view, first_mechanical, last_mechanical, slope)
    pressure_slope = component.coulomb_coefficient_N_Pa * factor
    for (k, gauge) in ((1, gauge_a), (second, gauge_b))
        if gauge > 0
            add_jacobian!(jacobian, port_node(view, first_mechanical), port_node(view, k), pressure_slope)
            add_jacobian!(jacobian, port_node(view, last_mechanical), port_node(view, k), -pressure_slope)
        end
    end
    return nothing
end

const CYLINDER_FRICTION_KEYS = (breakaway_Coulomb_ratio=:breakaway_ratio,
    breakaway_velocity=:breakaway_velocity_m_s, preload_force=:preload_force_N,
    Coulomb_coeff=:coulomb_coefficient_N_Pa, viscous_coeff=:viscous_N_s_m,
    pressure_spec=:environment_spec, environment_pressure=:environment_pressure_Pa)
register_network_component!("cylinder_friction_il", CylinderFrictionIL, CYLINDER_FRICTION_KEYS;
    symbol_keywords=(:environment_spec,))
register_network_component!("cylinder_friction_il_pb", CylinderFrictionILPB, CYLINDER_FRICTION_KEYS;
    symbol_keywords=(:environment_spec,))
register_network_component!("cylinder_friction_tl", CylinderFrictionTL, CYLINDER_FRICTION_KEYS;
    symbol_keywords=(:environment_spec,))
