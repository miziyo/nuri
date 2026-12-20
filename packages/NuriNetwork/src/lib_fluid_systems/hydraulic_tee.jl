# 500k 구형 유압 티의 포트 순서는 A, B, A1이다. A1이 분기관이다.
"""
    TJunctionH(; main_diameter_m=0.01, branch_diameter_m=0.01, laminar_spec=:pressure_ratio, ...)

세 포트를 국부 저항으로 서로 연결한 유압 티다. 주관 A→B의 유량은 주관 지름을,
분기 A→A1, A1→B는 분기관 지름 [m]을 쓴다. 여섯 방향의 무차원 손실 계수를 따로 받는다.
세 포트 유입량 [m³/s]은 q_A = q_AB + q_AA1, q_B = −q_AB − q_A1B, q_A1 = q_A1B − q_AA1이다.
"""
struct TJunctionH <: Component
    main::LocalResistanceH
    to_branch::LocalResistanceH
    from_branch::LocalResistanceH
end

function TJunctionH(; main_diameter_m=0.01, branch_diameter_m=0.01, loss_ab=1.12, loss_ba=1.12,
        loss_aa1=1.36, loss_a1a=1.65, loss_a1b=1.6, loss_ba1=1.8,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=120)
    main = positive_liquid_parameter(main_diameter_m, :main_diameter_m)
    branch = positive_liquid_parameter(branch_diameter_m, :branch_diameter_m)
    options = (; laminar_spec, laminar_pressure_ratio, critical_reynolds)
    run = LocalResistanceH(; area_m2=π * main^2 / 4, forward_loss=loss_ab, reverse_loss=loss_ba, options...)
    area_m2 = π * branch^2 / 4
    to_branch = LocalResistanceH(; area_m2, forward_loss=loss_aa1, reverse_loss=loss_a1a, options...)
    from_branch = LocalResistanceH(; area_m2, forward_loss=loss_a1b, reverse_loss=loss_ba1, options...)
    return TJunctionH(run, to_branch, from_branch)
end

port_domains(::TJunctionH) = (Hydraulic, Hydraulic, Hydraulic)
is_linear(::TJunctionH) = false

function with_domain_parameters(c::TJunctionH, ports)
    return TJunctionH(with_domain_parameters(c.main, ports), with_domain_parameters(c.to_branch, ports),
        with_domain_parameters(c.from_branch, ports))
end

@inline function evaluate!(residual, jacobian, c::TJunctionH, view, point, mode)
    pa, pb, branch = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3)))
    through = hydraulic_fitting_flow(c.main, pa, pb)
    entering = hydraulic_fitting_flow(c.to_branch, pa, branch)
    leaving = hydraulic_fitting_flow(c.from_branch, branch, pb)
    flows = (through + entering, -through - leaving, leaving - entering)
    for i in 1:3
        add_flow!(residual, view, i, flows[i].value)
        for j in 1:3
            add_jacobian!(jacobian, port_node(view, i), port_node(view, j), flows[i].partials[j])
        end
    end
    return nothing
end

register_network_component!("t_junction_h", TJunctionH,
    (main_diam=:main_diameter_m, branch_diam=:branch_diameter_m, kp_ab=:loss_ab, kp_ba=:loss_ba,
        kp_aa1=:loss_aa1, kp_a1a=:loss_a1a, kp_a1b=:loss_a1b, kp_ba1=:loss_ba1,
        lam_spec=:laminar_spec, B_lam=:laminar_pressure_ratio, Re_cr=:critical_reynolds);
    symbol_keywords=(:laminar_spec,))
