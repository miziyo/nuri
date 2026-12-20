# 503m 비압축성 유압 제트 펌프. 구동 A, 흡입 S, 토출 P 순이다.
"""
    JetPumpH(; nozzle_area_m2=1e-4, throat_area_m2=4e-4, diffuser_ratio=0.224, model=:checked, ...)

구동 압력 p_A가 토출 압력 p_P와 흡입 압력 p_S보다 큰 액체 제트 펌프다.
동압 Z = ρ(q_A/A_n)²/2 [Pa]와 유량비 M = q_S/q_A를 풀어 체적 유량 [m³/s]을 구한다.
기본값은 목 입구의 절대압이 0 이하이면 오류를 낸다. :simscape_r2026a는 비교용으로
이 검사를 생략하고 노즐 차압에 최소 10 Pa를 쓴다. 캐비테이션은 모델링하지 않는다.
"""
struct JetPumpH <: Component
    geometry::JetPumpGeometry
    model::Symbol
    fluid::HydraulicFluid
end

function JetPumpH(; nozzle_area_m2=1e-4, throat_area_m2=4e-4, diffuser_ratio=0.224, nozzle_loss=0.05,
        suction_loss=0.005, throat_loss=0.1, diffuser_loss=0.1, model=:checked)
    nozzle = positive_area_parameter(nozzle_area_m2, :nozzle_area_m2)
    throat = positive_area_parameter(throat_area_m2, :throat_area_m2)
    geometry = JetPumpGeometry(; nozzle_area_m2=nozzle, nozzle_throat_ratio=nozzle / throat,
        diffuser_ratio, nozzle_loss, suction_loss, throat_loss, diffuser_loss)
    choice = liquid_choice(model, :model, (:checked, :simscape_r2026a))
    return JetPumpH(geometry, choice, DEFAULT_HYDRAULIC_FLUID)
end

port_domains(::JetPumpH) = (Hydraulic, Hydraulic, Hydraulic)
with_domain_parameters(c::JetPumpH, ports) = JetPumpH(c.geometry, c.model, ports[1])
is_linear(::JetPumpH) = false

# Newton 시도점에서는 역구동과 실근이 없는 상태도 유한한 잔차로 평가한다.
# 수렴한 뒤 component_outputs!에서 운전 범위를 검사한다.
@inline function jet_solution_h(c, pa, ps, pp)
    head = pa - pp
    span = pa - ps
    idle = zero(head)
    if dual_value(head) <= 0 || dual_value(span) <= 0
        balanced = dual_value(head) == 0 && dual_value(span) == 0
        return idle, idle, pa, balanced
    end
    g = c.geometry
    b = g.nozzle_m2 / g.throat_m2
    inlet = 1 + g.nozzle_loss
    suction = (1 + g.suction_loss) * (b / (1 - b))^2
    loss = b^2 * (1 + g.delivery_loss + g.diffuser_ratio^2)
    h0 = 2b - loss
    h1 = -2 * loss
    h2 = 2 * b^2 / (1 - b) - loss
    # H(M) = (p_P − p₀)/Z. 압력차를 소거하면 a M² + d M + e = 0이 된다.
    # 흡입부 역류에는 M |M|을 쓰고, M ≈ 0에서도 상쇄되지 않는 작은 근을 택한다.
    e = span * h0 - (pp - ps) * inlet
    d = span * h1
    a = span * h2 - (dual_value(e) < 0 ? -suction : suction) * head
    disc = d^2 - 4 * a * e
    if dual_value(disc) <= 0
        return idle, idle, pa, false
    end
    ratio = 2 * e / (-d + sqrt(disc))
    recovery = h0 + ratio * (h1 + ratio * h2)
    if dual_value(recovery) >= inlet
        return idle, idle, pa, false
    end
    dynamic = head / (inlet - recovery)
    if c.model === :simscape_r2026a && dual_value(dynamic) * inlet < 10
        dynamic = idle + 10 / inlet
    end
    primary = g.nozzle_m2 * sqrt(2 * dynamic / c.fluid.density_kg_m3)
    return primary, primary * ratio, pa - inlet * dynamic, true
end

@inline function evaluate!(residual, jacobian, c::JetPumpH, view, point, mode)
    pressures = seed_duals(ntuple(i -> across(point, view, i), 3))
    primary, secondary, _, _ = jet_solution_h(c, pressures...)
    flows = (primary, secondary, -primary - secondary)
    for i in 1:3
        add_flow!(residual, view, i, flows[i].value)
        for j in 1:3
            # 정지 상태에서 시작해도 운전 중 생길 압력 결합을 모두 예약한다.
            slope = jacobian isa JacobianPatternRecorder ? 1.0 : flows[i].partials[j]
            add_jacobian!(jacobian, port_node(view, i), port_node(view, j), slope)
        end
    end
    return nothing
end

function component_outputs!(outputs, c::JetPumpH, view, point, mode)
    pressures = ntuple(i -> across(point, view, i), 3)
    primary, secondary, throat, valid = jet_solution_h(c, pressures...)
    if !valid || !all(isfinite, (primary, secondary, throat))
        throw(DomainError(pressures, "JetPumpH requires a forward driving head and a real flow solution"))
    end
    if c.model === :checked && min(throat, pressures...) <= -HYDRAULIC_ATMOSPHERIC_PRESSURE_PA
        throw(DomainError(min(throat, pressures...), "JetPumpH requires positive absolute pressure at ports and throat"))
    end
    return nothing
end

register_network_component!("jet_pump_h", JetPumpH,
    (A_n=:nozzle_area_m2, A_th=:throat_area_m2, a=:diffuser_ratio, K_n=:nozzle_loss,
        K_en=:suction_loss, K_th=:throat_loss, K_di=:diffuser_loss, model=:model);
    symbol_keywords=(:model,))
