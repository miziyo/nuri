# 열 포트를 켠 Fundamental Friction Clutch: 마찰열을 열 마디로 보낸다.

"""
    HeatedFrictionClutch(clutch)

마찰열을 열 마디 H로 보내는 `FundamentalFrictionClutch`다. 포트는 (B, F, H)이고 입력과 출력은 `clutch`와 같다.
전달 토크 τ [N·m]와 미끄럼 S [rad/s]에서 열은 Q = τ S [W]다. 잠기면 S = 0이라 열이 없다.
"""
struct HeatedFrictionClutch <: FrictionClutch
    clutch::FundamentalFrictionClutch
end

port_domains(::HeatedFrictionClutch) = (MechanicalRotational, MechanicalRotational, Thermal)
component_inputs(::HeatedFrictionClutch) = 3
component_outputs(::HeatedFrictionClutch) = 2
is_linear(::HeatedFrictionClutch) = false
clutch_unidirectional(component::HeatedFrictionClutch) = component.clutch.unidirectional
clutch_initial_locked(component::HeatedFrictionClutch) = component.clutch.initial_locked
torque_limits(component::HeatedFrictionClutch, point, view) = torque_limits(component.clutch, point, view)
component_outputs!(y, component::HeatedFrictionClutch, view, point, mode) =
    component_outputs!(y, component.clutch, view, point, mode)

@inline function evaluate!(residual, jacobian, component::HeatedFrictionClutch, view, point, mode)
    invoke(evaluate!, Tuple{Any, Any, FrictionClutch, Any, Any, Any}, residual, jacobian, component, view, point, mode)
    if mode == 0
        return nothing
    end
    torque_N_m = internal(point, view, 1)
    slip_rad_s = clutch_slip(component, point, view)
    # H 포트에서 부품으로 들어오는 열 흐름은 발생 열의 음수다.
    heat_node = port_node(view, 3)
    add_flow!(residual, view, 3, -torque_N_m * slip_rad_s)
    add_jacobian!(jacobian, heat_node, view.internals[1], -slip_rad_s)
    add_jacobian!(jacobian, heat_node, port_node(view, clutch_follower_port(component)), -torque_N_m)
    add_jacobian!(jacobian, heat_node, port_node(view, clutch_base_port(component)), torque_N_m)
    return nothing
end

"""
    ThermalFrictionClutch(clutch; heat_capacity_J_K=50e3, initial_temperature_K=300)

열 포트를 켠 Fundamental Friction Clutch다. 마찰열이 클러치의 열용량 C [J/K]를 데운다. 포트는 (B, F, H)다.
"""
struct ThermalFrictionClutch <: CompositeComponent
    friction::HeatedFrictionClutch
    body::ThermalMass

    function ThermalFrictionClutch(clutch::FundamentalFrictionClutch; heat_capacity_J_K=50e3, initial_temperature_K=300)
        body = ThermalMass(; mass_kg=heat_capacity_J_K, specific_heat_J_kg_K=1, initial_temperature_K)
        return new(HeatedFrictionClutch(clutch), body)
    end
end

composite_parts(assembly::ThermalFrictionClutch) = [("friction", assembly.friction, (1, 2, 3)), ("body", assembly.body, (3,))]
composite_port_domains(::ThermalFrictionClutch) = (MechanicalRotational, MechanicalRotational, Thermal)

"케이스의 선택값에 따라 `FundamentalFrictionClutch`나 열 포트가 있는 `ThermalFrictionClutch`를 만든다."
function fundamental_friction_clutch_from_case(; thermal_port=:omit, heat_capacity_J_K=50e3, initial_temperature_K=300,
                                               keywords...)
    if thermal_port ∉ (:omit, :model)
        throw(ArgumentError("thermal_port must be omit or model"))
    end
    clutch = FundamentalFrictionClutch(; keywords...)
    return thermal_port === :model ? ThermalFrictionClutch(clutch; heat_capacity_J_K, initial_temperature_K) : clutch
end
