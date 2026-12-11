# 051 Nuri 시제품: 범용 손실 맞물림 부품 MeshG (models.jl의 Part 하나)와 시험 모델 조립.
# 내부 미지수 2개: t_L (손실 포트의 맞물림 흐름), λ (전달 포트의 흐름 = λ kin_j).
#   내부 식 1: Σ kin_i v_i = 0
#   내부 식 2: t_L c(x) − λ kin_L = 0,  x = 4 t_L (v_L − v_ref)/p_th
#              c(x) = η_d (1 + tanh x)/2 + (1/η_r)(1 − tanh x)/2
# 열: 효율은 열 포트 H의 온도로 정하고 (표 구간 모드), 열 Q = (t_L − λ kin_L) v_rel + 점성 열을 H로 내보낸다.
# 시제품 코드라서 코드 규칙을 따르지 않는다.
using NuriNetwork, NuriSystem, NuriODE, Printf
import NuriNetwork: port_domains, component_internals, is_linear, evaluate!
import NuriNetwork: component_guards, guards!, guard_directions, next_mode, settled_mode
using NuriNetwork: across, internal, add_flow!, add_equation!, add_jacobian!, port_node
if !@isdefined(build_model)
    include(joinpath(@__DIR__, "models.jl"))
end

is_translational(model_name, node) = (model_name in ("RP1", "RP2") && node == "R") || (model_name == "LS1" && node == "N")

struct MeshG <: NuriNetwork.Component
    part::Part
    domains::Vector{DataType}
    tlu::Vector{Float64}       # 비어 있으면 열 포트 없음
end
thermal(m::MeshG) = !isempty(m.tlu)
nports(m::MeshG) = length(m.part.nodes)
port_domains(m::MeshG) = thermal(m) ? (m.domains..., Thermal) : Tuple(m.domains)
component_internals(::MeshG) = 2
lossless(m::MeshG) = m.part.eta_d == 1.0 && m.part.eta_r == 1.0
is_linear(m::MeshG) = !thermal(m) && lossless(m)

# 표 구간 모드 (050과 같다): 모드는 T 이하인 표 점의 개수 0..n.
function eta_mode(values::Float64, tlu, T, mode)
    return values, 0.0
end
function eta_mode(values::Vector{Float64}, tlu, T, mode)
    if mode <= 0
        return values[1], 0.0
    elseif mode >= length(tlu)
        return values[end], 0.0
    end
    i = mode
    slope = (values[i + 1] - values[i]) / (tlu[i + 1] - tlu[i])
    return values[i] + slope * (T - tlu[i]), slope
end

component_guards(m::MeshG) = thermal(m) ? length(m.tlu) : 0
guard_directions(m::MeshG) = ntuple(_ -> 0, component_guards(m))
function guards!(g, m::MeshG, view, p, mode)
    T = across(p, view, nports(m) + 1)
    for k in eachindex(m.tlu)
        g[view.guards[k]] = T - m.tlu[k]
    end
    return nothing
end
function next_mode(m::MeshG, mode, guard)
    if mode == guard - 1
        return guard
    elseif mode == guard
        return guard - 1
    end
    return mode
end
function settled_mode(m::MeshG, view, p, mode)
    if !thermal(m)
        return mode
    end
    T = across(p, view, nports(m) + 1)
    tolerance = 1e-9 * abs(T)
    lower = mode >= 1 ? m.tlu[mode] - tolerance : -Inf
    upper = mode < length(m.tlu) ? m.tlu[mode + 1] + tolerance : Inf
    if lower <= T <= upper
        return mode
    end
    return searchsortedlast(m.tlu, T)
end

function evaluate!(F, Jm, m::MeshG, view, point, mode)
    p = m.part
    n = nports(m)
    nodes = [port_node(view, i) for i in 1:n]
    v = [across(point, view, i) for i in 1:n]
    iL = view.internals[1]
    iλ = view.internals[2]
    tL = internal(point, view, 1)
    λ = internal(point, view, 2)
    # 맞물림 흐름: 포트 i의 값 = dL[i] t_L + dλ[i] λ
    dL = zeros(n)
    dλ = zeros(n)
    dL[p.L] = 1.0
    for j in p.transmit
        dλ[j] = p.kin[j]
    end
    if p.balance !== nothing
        bport, list = p.balance
        dL[bport] = -sum(dL[j] for j in list)
        dλ[bport] = -sum(dλ[j] for j in list)
    end
    # 열 Q = (t_L − λ kin_L) v_rel + Σ μ dv² 와 편미분
    power = 0.0
    dpower_v = zeros(n)
    dpower_tL = 0.0
    dpower_λ = 0.0
    kL = p.kin[p.L]
    vrel = v[p.L] - (p.ref == 0 ? 0.0 : v[p.ref])
    power += (tL - λ * kL) * vrel
    dpower_tL += vrel
    dpower_λ -= kL * vrel
    dpower_v[p.L] += tL - λ * kL
    if p.ref != 0
        dpower_v[p.ref] -= tL - λ * kL
    end
    for i in 1:n
        flow = dL[i] * tL + dλ[i] * λ
        add_flow!(F, view, i, flow)
        add_jacobian!(Jm, nodes[i], iL, dL[i])
        add_jacobian!(Jm, nodes[i], iλ, dλ[i])
    end
    for (i, j, mu) in p.viscous
        if mu == 0
            continue
        end
        dv = v[i] - (j == 0 ? 0.0 : v[j])
        add_flow!(F, view, i, mu * dv)
        add_jacobian!(Jm, nodes[i], nodes[i], mu)
        if j != 0
            add_jacobian!(Jm, nodes[i], nodes[j], -mu)
            add_flow!(F, view, j, -mu * dv)
            add_jacobian!(Jm, nodes[j], nodes[i], -mu)
            add_jacobian!(Jm, nodes[j], nodes[j], mu)
        end
        power += mu * dv^2
        dpower_v[i] += 2mu * dv
        if j != 0
            dpower_v[j] -= 2mu * dv
        end
    end
    # 내부 식 1: 운동학 제약
    add_equation!(F, view, 1, sum(p.kin[i] * v[i] for i in 1:n))
    for i in 1:n
        add_jacobian!(Jm, iL, nodes[i], p.kin[i])
    end
    # 내부 식 2: 손실 식
    if lossless(m)
        add_equation!(F, view, 2, tL - λ * kL)
        add_jacobian!(Jm, iλ, iL, 1.0)
        add_jacobian!(Jm, iλ, iλ, -kL)
    else
        T = thermal(m) ? across(point, view, n + 1) : 300.0
        ed, ded = eta_mode(p.eta_d, m.tlu, T, mode)
        er, der = eta_mode(p.eta_r, m.tlu, T, mode)
        x = 4tL * vrel / p.pth
        th = tanh(x)
        c = ed * (1 + th) / 2 + (1 / er) * (1 - th) / 2
        dc_dx = (ed - 1 / er) / 2 * (1 - th^2)
        add_equation!(F, view, 2, tL * c - λ * kL)
        add_jacobian!(Jm, iλ, iL, c + tL * dc_dx * 4vrel / p.pth)
        add_jacobian!(Jm, iλ, iλ, -kL)
        dres_dv = tL * dc_dx * 4tL / p.pth
        add_jacobian!(Jm, iλ, nodes[p.L], dres_dv)
        if p.ref != 0
            add_jacobian!(Jm, iλ, nodes[p.ref], -dres_dv)
        end
        if thermal(m)
            dc_dT = ded * (1 + th) / 2 - der / er^2 * (1 - th) / 2
            add_jacobian!(Jm, iλ, port_node(view, n + 1), tL * dc_dT)
        end
    end
    if thermal(m)
        # H로 들어가는 흐름은 −Q.
        h = port_node(view, n + 1)
        add_flow!(F, view, n + 1, -power)
        for i in 1:n
            add_jacobian!(Jm, h, nodes[i], -dpower_v[i])
        end
        add_jacobian!(Jm, h, iL, -dpower_tL)
        add_jacobian!(Jm, h, iλ, -dpower_λ)
    end
    return nothing
end

function nuri_system(name; linear_solver=:auto, model=build_model(name))
    net = PhysicalNetwork()
    tlu = model.thermal === nothing ? Float64[] : model.thermal.tlu
    domain(node) = is_translational(name, node) ? MechanicalTranslational : MechanicalRotational
    for e in model.ext
        sensor = domain(e.node) === MechanicalTranslational ? TranslationalMotionSensor() : RotationalMotionSensor()
        add_component!(net, "w_" * e.node, sensor, e.node, "ground")
    end
    for (k, p) in enumerate(model.parts)
        # 손실 없는 부품 (Differential의 오른쪽 bevel)은 H가 없다.
        part_lossless = p.eta_d == 1.0 && p.eta_r == 1.0
        nodes = copy(p.nodes)
        if model.thermal !== nothing && !part_lossless
            push!(nodes, "H")
        end
        part_tlu = part_lossless ? Float64[] : tlu
        add_component!(net, "mesh$k", MeshG(p, [domain(nd) for nd in p.nodes], part_tlu), nodes...)
    end
    for (n, v) in sort(collect(model.inertia))
        add_component!(net, "gj_" * n, Inertia(; inertia_kg_m2=v), n)
    end
    sources = String[]
    for e in model.ext
        if domain(e.node) === MechanicalTranslational
            add_component!(net, "j_" * e.node, Mass(; mass_kg=e.J), e.node)
            if e.b > 0
                add_component!(net, "b_" * e.node, TranslationalDamper(; damping_N_s_m=e.b), e.node, "ground")
            end
            if e.bias != 0 || e.amp != 0
                add_component!(net, "tau_" * e.node, ControlledForceSource(), e.node, "ground")
                push!(sources, e.node)
            end
        else
            add_component!(net, "j_" * e.node, Inertia(; inertia_kg_m2=e.J), e.node)
            if e.b > 0
                add_component!(net, "b_" * e.node, RotationalDamper(; damping_N_m_s_rad=e.b), e.node, "ground")
            end
            if e.bias != 0 || e.amp != 0
                add_component!(net, "tau_" * e.node, ControlledTorqueSource(), e.node, "ground")
                push!(sources, e.node)
            end
        end
    end
    if model.thermal !== nothing
        th = model.thermal
        add_component!(net, "heat", ThermalMass(; mass_kg=th.mass, specific_heat_J_kg_K=1.0, initial_temperature_K=th.T0), "H")
        add_component!(net, "rth", ThermalResistance(; resistance_K_W=th.Rth), "H", "amb")
        add_component!(net, "tamb", TemperatureSource(; temperature_K=th.Tamb), "amb")
        add_component!(net, "t_H", TemperatureSensor(), "H", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    for (k, node) in enumerate(sources)
        e = model.ext[findfirst(x -> x.node == node, model.ext)]
        add_block!(system, "sig_" * node, SineWave(; amplitude=e.amp, bias=e.bias, angular_frequency_rad_s=e.w))
        connect!(system, ("sig_" * node, 1), ("net", k))
    end
    return system, model
end

function nuri_columns(name, method; n_steps=200, linear_solver=:auto)
    system, model = nuri_system(name; linear_solver)
    result = simulate(system, method; t_end=4.0, n_steps)
    y = result.outputs["net"]
    n = length(model.ext)
    rows = [2k - 1 for k in 1:n]
    if model.thermal !== nothing
        push!(rows, 2n + 1)
    end
    return hcat(result.t, permutedims(y[rows, :])), result
end
