# 050 Nuri 시제품: 유성 맞물림 부품 MeshP (Sun-Planet, Ring-Planet, Planet-Planet 공용)와 시험 모델 조립.
# 열 질량은 부품 안에 두지 않는다. 온도 의존 부품은 열 포트 H의 온도로 효율을 정하고 손실 열을 H로 내보낸다.
# 열 질량은 별도 ThermalMass로 H에 붙인다 (종속 상태 처리가 ẋ = D z + d의 선형을 가정하기 때문).
# 시제품 코드라서 코드 규칙을 따르지 않는다.
using NuriNetwork, NuriSystem, NuriODE, Printf
import NuriNetwork: port_domains, component_internals, is_linear, evaluate!
using NuriNetwork: across, internal, add_flow!, add_equation!, add_jacobian!, port_node
if !@isdefined(build_model)
    include(joinpath(@__DIR__, "models.jl"))
end

struct MeshP <: NuriNetwork.Component
    kind::Symbol            # :SP (C, P, S), :RP (C, P, R), :PP (C, Po, Pi)
    ratio::Float64
    eff::Float64            # 일정 효율 (온도표가 있으면 쓰지 않음). 1이면 손실 없음.
    tlu::Vector{Float64}    # 비어 있으면 일정 효율
    eff_tlu::Vector{Float64}
    pth::Float64
    mu::Float64
end
thermal(m::MeshP) = !isempty(m.tlu)
port_domains(m::MeshP) = thermal(m) ? (MechanicalRotational, MechanicalRotational, MechanicalRotational, Thermal) :
                                     (MechanicalRotational, MechanicalRotational, MechanicalRotational)
component_internals(::MeshP) = 2
is_linear(m::MeshP) = !thermal(m) && m.eff == 1.0

# 온도표 모드: 모드 m은 T보다 작거나 같은 표 점의 개수 (0..n)다. 모드마다 η(T)는 한 구간의 직선을
# 구간 밖까지 늘린 것이라 매끄럽다 (모드 0과 n은 끝값). 표 점 T_k마다 감시 함수 g_k = T − T_k를 둔다.
const TABLE_MODES = get(ENV, "NURI_TABLE_MODES", "1") == "1"
uses_table_modes(m::MeshP) = TABLE_MODES && thermal(m)

function eta_and_slope(m::MeshP, T, mode)
    if !thermal(m)
        return m.eff, 0.0
    end
    tlu = m.tlu
    v = m.eff_tlu
    if uses_table_modes(m)
        if mode <= 0
            return v[1], 0.0
        elseif mode >= length(tlu)
            return v[end], 0.0
        end
        i = mode
        slope = (v[i + 1] - v[i]) / (tlu[i + 1] - tlu[i])
        return v[i] + slope * (T - tlu[i]), slope
    end
    if T <= tlu[1]
        return v[1], 0.0
    elseif T >= tlu[end]
        return v[end], 0.0
    end
    i = searchsortedlast(tlu, T)
    slope = (v[i + 1] - v[i]) / (tlu[i + 1] - tlu[i])
    return v[i] + slope * (T - tlu[i]), slope
end

import NuriNetwork: component_guards, guards!, guard_directions, next_mode, settled_mode
# 시험: 동력 부호 감시 함수 (NURI_POWER_GUARD = 1). 법칙은 바꾸지 않고 동력 P = t_l w_l = 0에서 걸음만 자른다.
const POWER_GUARD = get(ENV, "NURI_POWER_GUARD", "0") == "1"
uses_power_guard(m::MeshP) = POWER_GUARD && m.eff_tlu != [1.0] && !(m.eff == 1.0 && !thermal(m))
table_guard_count(m::MeshP) = uses_table_modes(m) ? length(m.tlu) : 0
component_guards(m::MeshP) = table_guard_count(m) + (uses_power_guard(m) ? 1 : 0)
guard_directions(m::MeshP) = ntuple(_ -> 0, component_guards(m))
function guards!(g, m::MeshP, view, p, mode)
    if uses_table_modes(m)
        T = across(p, view, 4)
        for k in eachindex(m.tlu)
            g[view.guards[k]] = T - m.tlu[k]
        end
    end
    if uses_power_guard(m)
        loss_on_y = m.kind != :RP
        tl = loss_on_y ? internal(p, view, 2) : internal(p, view, 1)
        wl = (loss_on_y ? across(p, view, 3) : across(p, view, 2)) - across(p, view, 1)
        g[view.guards[table_guard_count(m) + 1]] = tl * wl
    end
    return nothing
end
function next_mode(m::MeshP, mode, guard)
    if guard > table_guard_count(m)
        return mode
    elseif mode == guard - 1
        return guard
    elseif mode == guard
        return guard - 1
    end
    return mode
end
function settled_mode(m::MeshP, view, p, mode)
    if !uses_table_modes(m)
        return mode
    end
    T = across(p, view, 4)
    tolerance = 1e-9 * abs(T)
    lower = mode >= 1 ? m.tlu[mode] - tolerance : -Inf
    upper = mode < length(m.tlu) ? m.tlu[mode + 1] + tolerance : Inf
    if lower <= T <= upper
        return mode
    end
    return searchsortedlast(m.tlu, T)
end

# Trq(t, w, η)와 편미분.
function loss_parts(t, w, eta, p)
    if eta == 1.0
        return 0.0, 0.0, 0.0, 0.0
    end
    x = 4t * w / p
    th = tanh(x)
    k = ((1 - eta^2) * th + 2eta - eta^2 - 1) / (2eta)
    kx = (1 - eta^2) / (2eta) * (1 - th^2)
    keta = th * (-1 / (2eta^2) - 0.5) + (-0.5 + 1 / (2eta^2))
    L = t * k
    return L, k + t * kx * 4w / p, t * kx * 4t / p, t * keta
end

function evaluate!(F, Jm, m::MeshP, view, point, mode)
    c = port_node(view, 1)
    nx = port_node(view, 2)
    ny = port_node(view, 3)
    ix = view.internals[1]
    iy = view.internals[2]
    wc = across(point, view, 1)
    wx = across(point, view, 2)
    wy = across(point, view, 3)
    tx = internal(point, view, 1)
    ty = internal(point, view, 2)
    g = m.ratio
    T = thermal(m) ? across(point, view, 4) : 300.0
    eta, deta = eta_and_slope(m, T, mode)
    # 손실 쪽 (토크 미지수, 상대 속도 마디): SP (t_S, S), RP (t_P, P), PP (t_Pi, Pi). 점성도 같은 마디와 C 사이.
    loss_on_y = m.kind != :RP
    tl = loss_on_y ? ty : tx
    nl = loss_on_y ? ny : nx
    wl = (loss_on_y ? wy : wx) - wc
    L, Lt, Lw, Leta = loss_parts(tl, wl, eta, m.pth)
    damp = m.mu * wl
    # 흐름: X에 t_X, Y에 t_Y, C에 −t_X − t_Y, 점성은 손실 마디와 C 사이.
    add_flow!(F, view, 2, tx + (loss_on_y ? 0.0 : damp))
    add_flow!(F, view, 3, ty + (loss_on_y ? damp : 0.0))
    add_flow!(F, view, 1, -tx - ty - damp)
    add_jacobian!(Jm, nx, ix, 1.0)
    add_jacobian!(Jm, ny, iy, 1.0)
    add_jacobian!(Jm, c, ix, -1.0)
    add_jacobian!(Jm, c, iy, -1.0)
    add_jacobian!(Jm, nl, nl, m.mu)
    add_jacobian!(Jm, nl, c, -m.mu)
    add_jacobian!(Jm, c, nl, -m.mu)
    add_jacobian!(Jm, c, c, m.mu)
    # 운동학 제약 (내부 식 1)
    if m.kind == :SP      # ω_S + g ω_P − (1 + g) ω_C
        add_equation!(F, view, 1, wy + g * wx - (1 + g) * wc)
        add_jacobian!(Jm, ix, ny, 1.0); add_jacobian!(Jm, ix, nx, g); add_jacobian!(Jm, ix, c, -(1 + g))
    elseif m.kind == :RP  # g ω_R − ω_P − (g − 1) ω_C
        add_equation!(F, view, 1, g * wy - wx - (g - 1) * wc)
        add_jacobian!(Jm, ix, ny, g); add_jacobian!(Jm, ix, nx, -1.0); add_jacobian!(Jm, ix, c, -(g - 1))
    else                  # ω_Po + ω_Pi/r − (1 + r)/r ω_C
        add_equation!(F, view, 1, wx + wy / g - (1 + g) / g * wc)
        add_jacobian!(Jm, ix, nx, 1.0); add_jacobian!(Jm, ix, ny, 1 / g); add_jacobian!(Jm, ix, c, -(1 + g) / g)
    end
    # 손실 식 (내부 식 2): SP t_S − t_P/g − L, RP t_P + t_R/g − L, PP t_Pi − t_Po/r − L
    other_coeff = m.kind == :RP ? 1 / g : -1 / g
    lossrow_t = loss_on_y ? iy : ix
    other_t = loss_on_y ? ix : iy
    add_equation!(F, view, 2, tl + other_coeff * (loss_on_y ? tx : ty) - L)
    add_jacobian!(Jm, iy, lossrow_t, 1.0 - Lt)
    add_jacobian!(Jm, iy, other_t, other_coeff)
    add_jacobian!(Jm, iy, nl, -Lw)
    add_jacobian!(Jm, iy, c, Lw)
    if thermal(m)
        h = port_node(view, 4)
        add_jacobian!(Jm, iy, h, -Leta * deta)
        # 손실 열 Q = L w + μ w²는 부품에서 H로 나간다: H로 들어가는 흐름은 −Q.
        add_flow!(F, view, 4, -(L * wl + m.mu * wl^2))
        add_jacobian!(Jm, h, lossrow_t, -Lt * wl)
        dQdw = Lw * wl + L + 2m.mu * wl
        add_jacobian!(Jm, h, nl, -dQdw)
        add_jacobian!(Jm, h, c, dQdw)
        add_jacobian!(Jm, h, h, -Leta * deta * wl)
    end
    return nothing
end

function mesh_of(p::Part, tlu)
    if p.eff isa Float64
        return MeshP(p.kind, p.ratio, p.eff, Float64[], Float64[], p.pth, p.mu)
    end
    return MeshP(p.kind, p.ratio, 1.0, tlu, p.eff, p.pth, p.mu)
end

# 시험 모델의 회로망과 블록 시스템. 출력: 바깥 포트마다 [ω, θ], 온도 모델은 끝에 T_H.
function nuri_system(name; linear_solver=:auto, model=build_model(name))
    net = PhysicalNetwork()
    tlu = model.thermal === nothing ? Float64[] : model.thermal.tlu
    for e in model.ext
        add_component!(net, "w_" * e.node, RotationalMotionSensor(), e.node, "ground")
    end
    for (k, p) in enumerate(model.parts)
        nodes = collect(p.nodes)
        if model.thermal !== nothing
            push!(nodes, "H")
        end
        add_component!(net, "mesh$k", mesh_of(p, tlu), nodes...)
    end
    for (n, v) in sort(collect(model.inertia))
        add_component!(net, "gj_" * n, Inertia(; inertia_kg_m2=v), n)
    end
    sources = String[]
    for e in model.ext
        add_component!(net, "j_" * e.node, Inertia(; inertia_kg_m2=e.J), e.node)
        if e.b > 0
            add_component!(net, "b_" * e.node, RotationalDamper(; damping_N_m_s_rad=e.b), e.node, "ground")
        end
        if e.bias != 0 || e.amp != 0
            add_component!(net, "tau_" * e.node, ControlledTorqueSource(), e.node, "ground")
            push!(sources, e.node)
        end
    end
    if model.thermal !== nothing
        th = model.thermal
        # ST1은 부품마다 열 질량 (1, 1.5, 2 J/K), 조합 기어는 한 개 (합).
        masses = name == "ST1" ? [1.0, 1.5, 2.0] : [th.mass]
        for (k, m) in enumerate(masses)
            add_component!(net, "heat$k", ThermalMass(; mass_kg=m, specific_heat_J_kg_K=1.0, initial_temperature_K=th.T0), "H")
        end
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

# 기준해와 같은 열 [ω_ext..., (T)]을 기록 201개로 돌려준다.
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
