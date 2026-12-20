# 502g 하나의 각속도 신호를 유체의 원심 압력 상승과 축력 계산에 함께 사용한다.
struct RotatingSupplyIL <: Component
    channel::RotatingChannelIL
    thrust::RotatingCylinderForceIL
    flow_unknown::Bool
end

port_domains(::RotatingSupplyIL) = (IsothermalLiquid, IsothermalLiquid, MechanicalTranslational, MechanicalTranslational)
component_inputs(::RotatingSupplyIL) = 1
component_internals(component::RotatingSupplyIL) = Int(component.flow_unknown)
is_linear(::RotatingSupplyIL) = false

function with_domain_parameters(component::RotatingSupplyIL, parameters)
    channel = with_domain_parameters(component.channel, parameters)
    thrust = with_domain_parameters(component.thrust, (parameters[2],))
    return RotatingSupplyIL(channel, thrust, component.flow_unknown)
end

# 비압축 챔버는 피스톤 속도로 유량을 정한다. 이때 압력에서 유량을 구하는 제곱근 식은
# 압력차가 작은 구간에서 뉴턴 반복이 양쪽으로 튈 수 있어 같은 식을 압력차에 대해 푼다.
# u = ṁ/(M ρ), d = Δp/ρ, u = d/(d² + c²)^(1/4)에서 d = u √((u² + √(u⁴ + 4c²))/2)다.
@inline function rotating_pressure_drop(channel, flow, density)
    area = channel.area_m2
    coefficient = channel.discharge_coefficient
    factor = sqrt(2.0) * coefficient * area
    speed = channel.critical_reynolds * channel.fluid.kinematic_viscosity_m2_s / coefficient
    critical = π * speed^2 / (8 * area)
    reduced = flow / (factor * density)
    root = hypot(reduced^2, 2 * critical)
    gain = sqrt((reduced^2 + root) / 2) / factor
    drop = flow * gain
    ratio = reduced^2 / root
    return drop, gain * (1 + ratio), -drop * ratio / density
end

@inline function evaluate_rotating_drop!(residual, jacobian, channel, view, point)
    fluid = channel.fluid
    pressure_a = across(point, view, 1)
    pressure_b = across(point, view, 2)
    head = (input(point, view, 1) * channel.radius_m)^2 / 2
    inlet = pressure_a + liquid_density(fluid, pressure_a) * head
    density = (liquid_density(fluid, inlet) + liquid_density(fluid, pressure_b)) / 2
    flow = internal(point, view, 1)
    drop, slope_flow, slope_density = rotating_pressure_drop(channel, flow, density)
    slope_a = (1 - slope_density * liquid_density_slope(fluid, inlet) / 2) *
        (1 + liquid_density_slope(fluid, pressure_a) * head)
    slope_b = -1 - slope_density * liquid_density_slope(fluid, pressure_b) / 2
    evaluate_through_source!(residual, view, flow)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    add_equation!(residual, view, 1, inlet - pressure_b - drop)
    row = view.internals[1]
    add_jacobian!(jacobian, row, port_node(view, 1), slope_a)
    add_jacobian!(jacobian, row, port_node(view, 2), slope_b)
    add_jacobian!(jacobian, row, row, -slope_flow)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::RotatingSupplyIL, view, point, mode)
    # 1번 포트는 공급선, 2번 포트는 챔버다. 축력은 챔버 쪽 밀도에 비례한다.
    if component.flow_unknown
        evaluate_rotating_drop!(residual, jacobian, component.channel, view, point)
    else
        evaluate!(residual, jacobian, component.channel, view, point, mode)
    end
    return evaluate_rotating_force!(residual, jacobian, component.thrust, view, point, 2, 3, 4)
end

"""
    RotatingSingleActingActuatorIL(; outer_radius_m=0.1, inner_radius_m=0.05, entry_radius_m=0.06, ...)

회전 단동 실린더의 포트는 (A, R, C), 입력은 각속도 ω [rad/s], 출력은 변위 x [m]이다.
환형 피스톤의 면적 S = π(r_o² − r_i²)이다. 통로 입구에는 ρ_A(ω r_p)²/2의 압력 상승이 있고,
챔버의 정압 구동력 외에 ε S ρ ω² (r_o² + r_i² − 2 r_p²)/4 [N]이 작용한다.
"""
struct RotatingSingleActingActuatorIL <: CompositeComponent
    supply::RotatingSupplyIL
    chamber::TranslationalMechanicalConverterIL
    stop::TranslationalHardStop
end

function RotatingSingleActingActuatorIL(; outer_radius_m=0.1, inner_radius_m=0.05, entry_radius_m=0.06,
        channel_area_m2=1e-3, discharge_coefficient=0.64, critical_reynolds=150, orientation=:positive,
        stroke_m=0.1, initial_position_m=0, dead_volume_m3=1e-5, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, dynamic_compressibility=true, initial_pressure_Pa=101325,
        nominal_pressure_Pa=101325, stop...)
    bounds = actuator_travel_bounds(orientation, stroke_m, initial_position_m)
    channel = RotatingChannelIL(; area_m2=channel_area_m2, radius_m=entry_radius_m, discharge_coefficient,
        critical_reynolds)
    thrust = RotatingCylinderForceIL(; outer_radius_m, inner_radius_m, entry_radius_m, orientation)
    area = π * (outer_radius_m^2 - inner_radius_m^2)
    chamber = TranslationalMechanicalConverterIL(; interface_area_m2=area, dead_volume_m3, orientation,
        initial_displacement_m=initial_position_m, environment_spec, environment_pressure_Pa,
        dynamic_compressibility, initial_pressure_Pa, nominal_pressure_Pa)
    return RotatingSingleActingActuatorIL(RotatingSupplyIL(channel, thrust, !dynamic_compressibility), chamber,
        linear_actuator_stop(bounds; stop...))
end

composite_port_domains(::RotatingSingleActingActuatorIL) =
    (IsothermalLiquid, MechanicalTranslational, MechanicalTranslational)

function composite_parts(component::RotatingSingleActingActuatorIL)
    position = ActuatorTravel{MechanicalTranslational}(component.stop.initial_position)
    return Tuple{String,Component,Tuple}[
        ("supply", component.supply, (1, "fluid", 2, 3)),
        ("chamber", component.chamber, ("fluid", 2, 3)),
        ("stop", component.stop, (2, 3)),
        ("position", position, (2, 3)),
    ]
end

register_network_component!("rotating_single_acting_actuator_il", RotatingSingleActingActuatorIL,
    (r_outer=:outer_radius_m, r_inner=:inner_radius_m, r_fluid=:entry_radius_m, area_fluid=:channel_area_m2,
        Cd=:discharge_coefficient, Re_c=:critical_reynolds, mech_orientation=:orientation, stroke=:stroke_m,
        x0=:initial_position_m, dead_volume=:dead_volume_m3, pressure_spec=:environment_spec,
        environment_pressure=:environment_pressure_Pa, dynamic_compressibility=:dynamic_compressibility,
        p0=:initial_pressure_Pa, p_nominal=:nominal_pressure_Pa, hardstop_model=:stop_model,
        stiff_coeff=:stiffness_N_m, damping_coeff=:damping_N_s_m, transition=:transition_m, coeff_rest=:restitution,
        v_tol=:velocity_tolerance_m_s, f_tol=:force_tolerance_N);
    symbol_keywords=(:orientation, :environment_spec, :stop_model))
