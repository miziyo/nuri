# 051a Nuri 시제품: 부하 의존 효율 기어 LoadGearP (:load, :table)와 가변 효율 기어 VarGearP.
# 포트 B, F (열 모델이면 H). 내부 미지수 t_B (B의 맞물림 토크), λ (F의 흐름 = −s g λ).
#   내부 식 1: ω_B − s g ω_F = 0
#   내부 식 2 (:load):  t_B − c λ − s τ_i th = 0
#              (:table): t_B − c λ = 0,  η = η(T, t_B)
#              (가변):   t_B c(x) − λ = 0, x = 4 t_B ω_B / p_th, η = clamp(E, η_min, 1)
#   th = tanh(4 ω_F/ω_th), a = σ_ω th, F 출력 (σ_ω σ_t < 0): c = 1/(1 − a(1 − η_o)), F 입력: c = 1/(1 + a(1/η_i − 1)).
# 모드 (LoadGearP): bit 0 = (σ_ω > 0), bit 1 = (σ_t > 0), 그 위 4 × (i_T + (n_T + 1) i_L).
# 감시 함수 (LoadGearP): [ω_F, t_F, T − T_k..., t_B − L_k...]. VarGearP: [E − η_min, E − 1], 모드 0 (아래 자름), 1, 2 (위 자름).
# 시제품 코드라서 코드 규칙을 따르지 않는다.
using NuriNetwork, NuriSystem, NuriODE, Printf
import NuriNetwork: port_domains, component_internals, component_inputs, is_linear, evaluate!
import NuriNetwork: component_guards, guards!, guard_directions, next_mode, settled_mode, initial_mode
using NuriNetwork: across, internal, input, add_flow!, add_equation!, add_jacobian!, port_node
if !@isdefined(build_model)
    include(joinpath(@__DIR__, "models.jl"))
end

struct LoadGearP <: NuriNetwork.Component
    m::GearModel
end
struct VarGearP <: NuriNetwork.Component
    m::GearModel
end
const GearP = Union{LoadGearP, VarGearP}

thermal(c::GearP) = c.m.thermal !== nothing
port_domains(c::GearP) = thermal(c) ? (MechanicalRotational, MechanicalRotational, Thermal) : (MechanicalRotational, MechanicalRotational)
component_internals(::GearP) = 2
component_inputs(::LoadGearP) = 0
component_inputs(::VarGearP) = 1
is_linear(::GearP) = false

# ---- 모드 ----
nT(c::LoadGearP) = c.m.kind === :table ? length(c.m.temps) : 0
nL(c::LoadGearP) = c.m.kind === :table ? length(c.m.loads) : 0
decode(c::LoadGearP, mode) = (sw = isodd(mode) ? 1 : -1, st = isodd(mode ÷ 2) ? 1 : -1,
    iT = (mode ÷ 4) % (nT(c) + 1), iL = (mode ÷ 4) ÷ (nT(c) + 1))
encode(c::LoadGearP, sw, st, iT, iL) = (sw > 0 ? 1 : 0) + 2 * (st > 0 ? 1 : 0) + 4 * (iT + (nT(c) + 1) * iL)
initial_mode(c::LoadGearP) = encode(c, 1, 1, 0, 0)
initial_mode(::VarGearP) = 1

component_guards(c::LoadGearP) = 2 + nT(c) + nL(c)
component_guards(::VarGearP) = 2
guard_directions(c::GearP) = ntuple(_ -> 0, component_guards(c))

temperature(c::GearP, p, view) = thermal(c) ? across(p, view, 3) : 300.0

function guards!(g, c::LoadGearP, view, p, mode)
    sr = c.m.s * c.m.g
    g[view.guards[1]] = across(p, view, 2)
    g[view.guards[2]] = -sr * internal(p, view, 2)
    T = temperature(c, p, view)
    tB = internal(p, view, 1)
    for k in 1:nT(c)
        g[view.guards[2 + k]] = T - c.m.temps[k]
    end
    for k in 1:nL(c)
        g[view.guards[2 + nT(c) + k]] = tB - c.m.loads[k]
    end
    return nothing
end

function guards!(g, c::VarGearP, view, p, mode)
    E = input(p, view, 1)
    g[view.guards[1]] = E - c.m.emin
    g[view.guards[2]] = E - 1.0
    return nothing
end

step_interval(i, k) = i == k - 1 ? k : (i == k ? k - 1 : i)

function next_mode(c::LoadGearP, mode, guard)
    d = decode(c, mode)
    if guard == 1
        return encode(c, -d.sw, d.st, d.iT, d.iL)
    elseif guard == 2
        return encode(c, d.sw, -d.st, d.iT, d.iL)
    elseif guard <= 2 + nT(c)
        return encode(c, d.sw, d.st, step_interval(d.iT, guard - 2), d.iL)
    end
    return encode(c, d.sw, d.st, d.iT, step_interval(d.iL, guard - 2 - nT(c)))
end

function next_mode(::VarGearP, mode, guard)
    if guard == 1
        return mode == 0 ? 1 : (mode == 1 ? 0 : mode)
    end
    return mode == 1 ? 2 : (mode == 2 ? 1 : mode)
end

# 구간 모드: 허용 오차 안이면 그대로, 아니면 값으로 다시 찾는다 (051과 같다).
function settled_interval(points, value, i)
    tol = 1e-9 * max(1.0, abs(value))
    lower = i >= 1 ? points[i] - tol : -Inf
    upper = i < length(points) ? points[i + 1] + tol : Inf
    return lower <= value <= upper ? i : searchsortedlast(points, value)
end

function settled_mode(c::LoadGearP, view, p, mode)
    d = decode(c, mode)
    w = across(p, view, 2)
    tF = -c.m.s * c.m.g * internal(p, view, 2)
    sw = w > 0 ? 1 : (w < 0 ? -1 : d.sw)
    st = tF > 0 ? 1 : (tF < 0 ? -1 : d.st)
    iT = d.iT
    iL = d.iL
    if c.m.kind === :table
        iT = settled_interval(c.m.temps, temperature(c, p, view), d.iT)
        iL = settled_interval(c.m.loads, internal(p, view, 1), d.iL)
    end
    return encode(c, sw, st, iT, iL)
end

function settled_mode(c::VarGearP, view, p, mode)
    E = input(p, view, 1)
    if E < c.m.emin
        return 0
    elseif E > 1
        return 2
    elseif E > c.m.emin && E < 1
        return 1
    end
    return mode
end

# ---- 표 효율 (구간 모드 안에서는 직선 연장) ----
function weights(points, x, i)
    n = length(points)
    if i <= 0
        return 1, 1, 0.0, 0.0
    elseif i >= n
        return n, n, 0.0, 0.0
    end
    span = points[i + 1] - points[i]
    return i, i + 1, (x - points[i]) / span, 1 / span
end

function table_eta(m::GearModel, T, L, iT, iL)
    a1, a2, wa, da = weights(m.temps, T, iT)
    b1, b2, wb, db = weights(m.loads, L, iL)
    M = m.matrix
    low = M[a1, b1] + wa * (M[a2, b1] - M[a1, b1])
    high = M[a1, b2] + wa * (M[a2, b2] - M[a1, b2])
    eta = low + wb * (high - low)
    dlow_dT = da * (M[a2, b1] - M[a1, b1])
    dhigh_dT = da * (M[a2, b2] - M[a1, b2])
    deta_dT = dlow_dT + wb * (dhigh_dT - dlow_dT)
    deta_dL = db * (high - low)
    return eta, deta_dT, deta_dL
end

# ---- 공통 흐름과 열 ----
function stamp_ports!(F, Jm, c::GearP, view, p, tB, λ)
    m = c.m
    sr = m.s * m.g
    nB = port_node(view, 1)
    nF = port_node(view, 2)
    iB = view.internals[1]
    iλ = view.internals[2]
    wB = across(p, view, 1)
    wF = across(p, view, 2)
    add_flow!(F, view, 1, tB + m.muB * wB)
    add_flow!(F, view, 2, -sr * λ + m.muF * wF)
    add_jacobian!(Jm, nB, iB, 1.0)
    add_jacobian!(Jm, nF, iλ, -sr)
    add_jacobian!(Jm, nB, nB, m.muB)
    add_jacobian!(Jm, nF, nF, m.muF)
    add_equation!(F, view, 1, wB - sr * wF)
    add_jacobian!(Jm, iB, nB, 1.0)
    add_jacobian!(Jm, iB, nF, -sr)
    if thermal(c)
        nH = port_node(view, 3)
        heat = (tB - λ) * wB + m.muB * wB^2 + m.muF * wF^2
        add_flow!(F, view, 3, -heat)
        add_jacobian!(Jm, nH, iB, -wB)
        add_jacobian!(Jm, nH, iλ, wB)
        add_jacobian!(Jm, nH, nB, -((tB - λ) + 2m.muB * wB))
        add_jacobian!(Jm, nH, nF, -2m.muF * wF)
    end
    return nothing
end

function evaluate!(F, Jm, c::LoadGearP, view, p, mode)
    m = c.m
    tB = internal(p, view, 1)
    λ = internal(p, view, 2)
    stamp_ports!(F, Jm, c, view, p, tB, λ)
    d = decode(c, mode)
    wF = across(p, view, 2)
    th = tanh(4wF / m.wthr)
    dth = (1 - th^2) * 4 / m.wthr
    a = d.sw * th
    T = temperature(c, p, view)
    if m.kind === :load
        eta_o = 1 / (1 / m.eta - m.g * m.Ti / m.Tn)
        eta_i = m.eta + m.g * m.Ti / m.Tn
        deta_dT = 0.0
        deta_dL = 0.0
        idle = m.s * m.Ti
    else
        eta, deta_dT, deta_dL = table_eta(m, T, tB, d.iT, d.iL)
        eta_o = eta
        eta_i = eta
        idle = 0.0
    end
    if d.sw * d.st < 0
        cc = 1 / (1 - a * (1 - eta_o))
        dc_da = (1 - eta_o) * cc^2
        dc_deta = -a * cc^2
    else
        cc = 1 / (1 + a * (1 / eta_i - 1))
        dc_da = -(1 / eta_i - 1) * cc^2
        dc_deta = a * cc^2 / eta_i^2
    end
    iB = view.internals[1]
    iλ = view.internals[2]
    add_equation!(F, view, 2, tB - cc * λ - idle * th)
    add_jacobian!(Jm, iλ, iB, 1.0 - λ * dc_deta * deta_dL)
    add_jacobian!(Jm, iλ, iλ, -cc)
    add_jacobian!(Jm, iλ, port_node(view, 2), -λ * dc_da * d.sw * dth - idle * dth)
    if thermal(c)
        add_jacobian!(Jm, iλ, port_node(view, 3), -λ * dc_deta * deta_dT)
    end
    return nothing
end

function evaluate!(F, Jm, c::VarGearP, view, p, mode)
    m = c.m
    tB = internal(p, view, 1)
    λ = internal(p, view, 2)
    stamp_ports!(F, Jm, c, view, p, tB, λ)
    E = input(p, view, 1)
    eta = mode == 0 ? m.emin : (mode == 2 ? 1.0 : E)
    wB = across(p, view, 1)
    x = 4tB * wB / m.pth
    th = tanh(x)
    cc = eta * (1 + th) / 2 + (1 / eta) * (1 - th) / 2
    dc_dx = (eta - 1 / eta) / 2 * (1 - th^2)
    iB = view.internals[1]
    iλ = view.internals[2]
    add_equation!(F, view, 2, tB * cc - λ)
    add_jacobian!(Jm, iλ, iB, cc + tB * dc_dx * 4wB / m.pth)
    add_jacobian!(Jm, iλ, iλ, -1.0)
    add_jacobian!(Jm, iλ, port_node(view, 1), tB * dc_dx * 4tB / m.pth)
    return nothing
end

function nuri_system(name; linear_solver=:auto, model=build_model(name))
    net = PhysicalNetwork()
    for e in model.ext
        add_component!(net, "w_" * e.node, RotationalMotionSensor(), e.node, "ground")
    end
    gear = model.kind === :variable ? VarGearP(model) : LoadGearP(model)
    nodes = model.thermal === nothing ? ("B", "F") : ("B", "F", "H")
    add_component!(net, "gear", gear, nodes...)
    # 패키지의 ThermalGear, HarmonicDrive는 열 질량을 기어 바로 뒤에 더한다. 같은 순서를 쓴다.
    if model.thermal !== nothing
        th = model.thermal
        add_component!(net, "heat", ThermalMass(; mass_kg=th.mass, specific_heat_J_kg_K=1.0, initial_temperature_K=th.T0), "H")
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
        add_component!(net, "rth", ThermalResistance(; resistance_K_W=th.Rth), "H", "amb")
        add_component!(net, "tamb", TemperatureSource(; temperature_K=th.Tamb), "amb")
        add_component!(net, "t_H", TemperatureSensor(), "H", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    k = 0
    if model.kind === :variable
        k += 1
        add_block!(system, "eff", SineWave(; amplitude=model.signal[2], bias=model.signal[1], angular_frequency_rad_s=model.signal[3]))
        connect!(system, ("eff", 1), ("net", k))
    end
    for node in sources
        k += 1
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
    rows = [1, 3]
    if model.thermal !== nothing
        push!(rows, 5)
    end
    return hcat(result.t, permutedims(y[rows, :])), result
end
