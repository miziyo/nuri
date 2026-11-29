# 자기 회로와 직선 운동을 잇는 릴럭턴스 힘 구동기와 접촉 모드를 정의한다.

"""
    ReluctanceForceActuator(; initial_gap_m=2e-3, minimum_gap_m=1e-7,
        area_m2=0.01, relative_permeability=1, contact_stiffness_N_m=1e6,
        contact_damping_N_s_m=500)

포트 순서는 자기 (N, S), 직선 운동 (R, C)이다. 내부 자속 φ [Wb]는 N에서 S로
흐르며, 기자력 차는 Δmmf = ℛ φ [A]다. ℛ [1/H]은 열림(모드 0)에서
x/(μ₀ μᵣ A), 접촉(모드 1)에서 xmin/(μ₀ μᵣ A)다.

간격 x [m]는 x0에서 시작하고 dx/dt = u = v_R − v_C [m/s]를 따른다.
힘 f [N]은 C에서 R로 흐르고, 열림에서 f = −φ²/(2 μ₀ μᵣ A),
접촉에서 f = −φ²/(2 μ₀ μᵣ A) + K (xmin − x) − D u다.
x0 > xmin이면 열림, x0 = xmin이면 접촉에서 시작한다. x = xmin을 닫히는 방향으로
지나면 접촉으로, 열리는 방향으로 지나면 열림으로 전환한다.

케이스 키 x0와 xmin은 [m], CSA는 [m²], mur는 무차원, K_contact는 [N/m],
D_contact는 [N·s/m]이다.
"""
struct ReluctanceForceActuator <: Component
    initial_gap_m::Float64
    minimum_gap_m::Float64
    permeability_area_Wb_m_A::Float64
    contact_stiffness_N_m::Float64
    contact_damping_N_s_m::Float64

    function ReluctanceForceActuator(; initial_gap_m=2e-3, minimum_gap_m=1e-7,
            area_m2=0.01, relative_permeability=1, contact_stiffness_N_m=1e6,
            contact_damping_N_s_m=500)
        initial_gap_m = finite_magnetic_parameter(initial_gap_m, "initial_gap_m (x0) [m]")
        minimum_gap_m = positive_magnetic_parameter(minimum_gap_m, "minimum_gap_m (xmin) [m]")
        if initial_gap_m < minimum_gap_m
            throw(ArgumentError("initial_gap_m (x0) [m] must be at least minimum_gap_m (xmin) [m]"))
        end
        area_m2 = positive_magnetic_parameter(area_m2, "area_m2 (CSA) [m²]")
        relative_permeability = positive_magnetic_parameter(relative_permeability,
            "relative_permeability (mur) [dimensionless]")
        contact_stiffness_N_m = positive_magnetic_parameter(contact_stiffness_N_m,
            "contact_stiffness_N_m (K_contact) [N/m]")
        contact_damping_N_s_m = positive_magnetic_parameter(contact_damping_N_s_m,
            "contact_damping_N_s_m (D_contact) [N·s/m]")

        permeability_area_Wb_m_A = MAGNETIC_CONSTANT_WB_M_A * relative_permeability * area_m2
        return new(initial_gap_m, minimum_gap_m, permeability_area_Wb_m_A,
            contact_stiffness_N_m, contact_damping_N_s_m)
    end
end

port_domains(::ReluctanceForceActuator) = (Magnetic, Magnetic, MechanicalTranslational, MechanicalTranslational)
component_internals(::ReluctanceForceActuator) = 1
component_states(::ReluctanceForceActuator) = 1
initial_states(component::ReluctanceForceActuator) = [component.initial_gap_m]
is_linear(::ReluctanceForceActuator) = false
component_guards(::ReluctanceForceActuator) = 1
guard_directions(::ReluctanceForceActuator) = (1,)

function initial_mode(component::ReluctanceForceActuator)
    if component.initial_gap_m > component.minimum_gap_m
        return 0
    end
    return 1
end

next_mode(::ReluctanceForceActuator, mode, guard) = 1 - mode

function guards!(guard_values, component::ReluctanceForceActuator, view, point, mode)
    x = state(point, view, 1)
    if mode == 0
        guard_values[view.guards[1]] = component.minimum_gap_m - x
    else
        guard_values[view.guards[1]] = x - component.minimum_gap_m
    end
    return nothing
end

function evaluate!(residual, jacobian, component::ReluctanceForceActuator, view, point, mode)
    x = state(point, view, 1)
    flux_Wb = internal(point, view, 1)
    # 열린 모드의 시험 단계에서도 간격 상태를 그대로 써서 릴럭턴스 식을 매끄럽게 유지한다.
    reluctance_gap_m = mode == 0 ? x : component.minimum_gap_m
    reluctance_1_H = reluctance_gap_m / component.permeability_area_Wb_m_A

    # 자속은 N으로 들어가 S로 나온다. 내부 식은 Δmmf − ℛ φ = 0이다.
    evaluate_through_source!(residual, view, flux_Wb)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    add_equation!(residual, view, 1, across_difference(point, view) - reluctance_1_H * flux_Wb)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], -reluctance_1_H)

    # 자기 힘의 자속 편미분은 ∂f/∂φ = −φ/(μ₀ μᵣ A)다.
    force_N = -flux_Wb^2 / (2 * component.permeability_area_Wb_m_A)
    force_derivative_N_Wb = -flux_Wb / component.permeability_area_Wb_m_A
    if mode == 1
        velocity_m_s = across(point, view, 3) - across(point, view, 4)
        penetration_m = component.minimum_gap_m - x
        force_N += component.contact_stiffness_N_m * penetration_m - component.contact_damping_N_s_m * velocity_m_s
    end

    # 힘은 C로 들어가 R로 나온다. R의 보존식에서 감쇠 항은 +D(v_R − v_C)다.
    add_flow!(residual, view, 4, force_N)
    add_flow!(residual, view, 3, -force_N)
    stamp_internal_flow!(jacobian, view, 4, 3, 1, force_derivative_N_Wb)
    if mode == 1
        stamp_conductance!(jacobian, view, 3, 4, component.contact_damping_N_s_m)
    end
    return nothing
end

function state_derivatives!(dx, ::ReluctanceForceActuator, view, point, mode)
    dx[view.states[1]] = across(point, view, 3) - across(point, view, 4)
    return nothing
end
