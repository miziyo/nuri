# 051b Nuri 시제품: 백래시 Simple Gear 부품 BacklashGearP.
# 포트 B, F (열 모델이면 H). 상태 x (백래시 위치 [m]), 충돌 + 열 모델이면 E (충돌 열 저장소 [J]).
# 내부 미지수: 충돌 모델 (:impact)만 f (Hard Stop 힘 [N]) 하나. 연속 모델은 f = f(x, v, 모드)가 명시식이다.
#   v = ẋ = r (ω_B − s g ω_F), t_B = r f
#   B 흐름: r f + idle + μ_B ω_B,  idle = s τ_i tanh(4 ω_F/ω_th) (부하 의존만)
#   F 흐름: −s g λ + μ_F ω_F,       λ = 손실 식 (reference.jl mesh_law)
#   H 흐름: −Q, Q = (t_B − λ) s g ω_F + μ_B ω_B² + μ_F ω_F² + Hard Stop 열 + E/τ
#   Ė = −E/τ (+ 시험 모드의 충돌 소산 항)
# 충돌 되맞춤 (impulse_reset.jl): 시험 모드 (f = 1)에서 손실 식을 충돌 직전 상태의 접선 λ = κ t_B로 바꾼다.
#   그러면 S = ẋ_probe − ẋ_free가 정확히 선형이고, 열 질량 온도는 j S로 기어 충격 손실 P r s g (1 − κ) ω_F⁻ / C만큼,
#   E는 P (v⁻ + v⁺)/2만큼 뛴다. 이것을 위해 ThermalMass와 E를 충격량 상태 (momentum_states)로 둔다.
# 시제품 코드라서 코드 규칙을 따르지 않는다.
using NuriNetwork, NuriSystem, NuriODE, Printf
import NuriNetwork: port_domains, component_internals, component_states, initial_states, is_linear, evaluate!
import NuriNetwork: component_guards, guards!, guard_directions, next_mode, settled_mode, initial_mode
import NuriNetwork: state_derivatives!, velocity_reset, reset_channel_velocity, reset_channel_state
import NuriNetwork: reset_free_mode, reset_probe_mode, momentum_states, mode_after_reset, resolves_after_reset
using NuriNetwork: across, internal, state, add_flow!, add_equation!, add_jacobian!, port_node, ThermalMass
if !@isdefined(build_model)
    include(joinpath(@__DIR__, "models.jl"))
end

# 열 질량 온도를 충격량 상태로 둔다 (명세의 제안: 충돌 열이 열 질량으로 바로 간다).
NuriNetwork.momentum_states(::ThermalMass) = (1,)

struct BacklashGearP <: NuriNetwork.Component
    m::BacklashModel
end

thermal(c::BacklashGearP) = c.m.thermal !== nothing
impact(c::BacklashGearP) = c.m.stop === :impact
has_reservoir(c::BacklashGearP) = impact(c) && thermal(c)
quadrant(c::BacklashGearP) = c.m.loss === :load || c.m.loss === :table
nT(c::BacklashGearP) = (c.m.loss === :temperature || c.m.loss === :table) ? length(c.m.temps) : 0
nL(c::BacklashGearP) = c.m.loss === :table ? length(c.m.loads) : 0
nstop(c::BacklashGearP) = c.m.stop === :smooth ? 3 : 2
ub(c) = c.m.d / 2
lb(c) = -c.m.d / 2

port_domains(c::BacklashGearP) = thermal(c) ? (MechanicalRotational, MechanicalRotational, Thermal) : (MechanicalRotational, MechanicalRotational)
component_states(c::BacklashGearP) = has_reservoir(c) ? 2 : 1
initial_states(c::BacklashGearP) = has_reservoir(c) ? [0.0, 0.0] : [0.0]
component_internals(c::BacklashGearP) = impact(c) ? 1 : 0
is_linear(::BacklashGearP) = false
momentum_states(c::BacklashGearP) = has_reservoir(c) ? (2,) : ()

# ---- 모드: mode = hs 부호 + 16 × 기어 부호 ----
# hs 부호 0..15: 4 + hs (hs ∈ −4..4, 충돌 모델은 0 자유, ±1 붙음), 9..14 시험 모드.
const HS0 = 4
const PROBE_BOUNCE_UP, PROBE_BOUNCE_DOWN, PROBE_CONTACT_UP, PROBE_CONTACT_DOWN, PROBE_RELEASE_UP, PROBE_RELEASE_DOWN = 9, 10, 11, 12, 13, 14
hs_code(mode) = mode % 16
gear_code(mode) = mode ÷ 16
hs_of(mode) = hs_code(mode) - HS0                       # 시험 모드에서는 의미 없음
is_probe(mode) = hs_code(mode) >= 9
gear_decode(c, g) = (sw = isodd(g) ? 1 : -1, st = isodd(g ÷ 2) ? 1 : -1, iT = (g ÷ 4) % (nT(c) + 1), iL = (g ÷ 4) ÷ (nT(c) + 1))
gear_encode(c, sw, st, iT, iL) = (sw > 0 ? 1 : 0) + 2 * (st > 0 ? 1 : 0) + 4 * (iT + (nT(c) + 1) * iL)
compose(hs, g) = (hs + HS0) + 16 * g
compose_code(code, g) = code + 16 * g

initial_mode(c::BacklashGearP) = compose(0, gear_encode(c, 1, 1, 0, 0))
component_guards(c::BacklashGearP) = nstop(c) + (quadrant(c) ? 2 : 0) + nT(c) + nL(c)
guard_directions(c::BacklashGearP) = (ntuple(_ -> 1, nstop(c))..., ntuple(_ -> 0, component_guards(c) - nstop(c))...)

# 힘이 0인 모드 (자유, smooth의 잘린 모드 ±2, ±4): 토크 부호 감시를 끈다.
function zero_force(c, hs)
    if hs == 0
        return true
    end
    return c.m.stop === :smooth && iseven(abs(hs))
end

# ---- 손실 식 ----
function interval_weights(points, x, i)
    n = length(points)
    if i <= 0
        return 1, 1, 0.0
    elseif i >= n
        return n, n, 0.0
    end
    return i, i + 1, (x - points[i]) / (points[i + 1] - points[i])
end
function temperature_eta(m, T, iT)
    a1, a2, w = interval_weights(m.temps, T, iT)
    return m.etas[a1] + w * (m.etas[a2] - m.etas[a1])
end
function table_eta(m, T, L, iT, iL)
    a1, a2, wa = interval_weights(m.temps, T, iT)
    b1, b2, wb = interval_weights(m.loads, L, iL)
    low = m.matrix[a1, b1] + wa * (m.matrix[a2, b1] - m.matrix[a1, b1])
    high = m.matrix[a1, b2] + wa * (m.matrix[a2, b2] - m.matrix[a1, b2])
    return low + wb * (high - low)
end
smooth_c(eta, x) = eta * (1 + tanh(x)) / 2 + (1 / eta) * (1 - tanh(x)) / 2
function quadrant_c(m, wF, T, tB, sw, st, iT, iL)
    a = sw * tanh(4 * wF / m.wthr)
    if m.loss === :load
        eta_i = m.eta + m.g * m.Ti / m.Tn
        eta_o = 1 / (1 / m.eta - m.g * m.Ti / m.Tn)
    else
        eta_i = table_eta(m, T, tB, iT, iL)
        eta_o = eta_i
    end
    return sw * st < 0 ? 1 / (1 - a * (1 - eta_o)) : 1 / (1 + a * (1 / eta_i - 1))
end
# λ (맞물림 F 쪽 미지수)와 B 축 무부하 토크.
function mesh_law(c, f, wB, wF, T, gd)
    m = c.m
    tB = m.r * f
    if m.loss === :none
        return tB, 0.0
    elseif m.loss === :constant || m.loss === :temperature
        eta = m.loss === :constant ? m.eta : temperature_eta(m, T, gd.iT)
        return smooth_c(eta, 4 * tB * wB / m.pth) * tB, 0.0
    end
    idle = m.loss === :load ? m.s * m.Ti * tanh(4 * wF / m.wthr) : 0.0
    return tB / quadrant_c(m, wF, T, tB, gd.sw, gd.st, gd.iT, gd.iL), idle
end

# 손실 식과 해석적 편미분: λ, ∂λ/∂t_B, ∂λ/∂ω_B, ∂λ/∂ω_F, ∂λ/∂T, idle, ∂idle/∂ω_F.
function interval_slope(points, values, x, i)
    n = length(points)
    if i <= 0 || i >= n
        return 0.0
    end
    return (values[i + 1] - values[i]) / (points[i + 1] - points[i])
end
function table_eta_partials(m, T, L, iT, iL)
    a1, a2, wa = interval_weights(m.temps, T, iT)
    b1, b2, wb = interval_weights(m.loads, L, iL)
    dT = (iT <= 0 || iT >= length(m.temps)) ? 0.0 : 1 / (m.temps[iT + 1] - m.temps[iT])
    dL = (iL <= 0 || iL >= length(m.loads)) ? 0.0 : 1 / (m.loads[iL + 1] - m.loads[iL])
    M = m.matrix
    low = M[a1, b1] + wa * (M[a2, b1] - M[a1, b1])
    high = M[a1, b2] + wa * (M[a2, b2] - M[a1, b2])
    eta = low + wb * (high - low)
    dlow = dT * (M[a2, b1] - M[a1, b1])
    dhigh = dT * (M[a2, b2] - M[a1, b2])
    return eta, dlow + wb * (dhigh - dlow), dL * (high - low)
end
function mesh_partials(c, tB, wB, wF, T, gd)
    m = c.m
    if m.loss === :none
        return tB, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0
    elseif m.loss === :constant || m.loss === :temperature
        if m.loss === :constant
            eta = m.eta
            deta_dT = 0.0
        else
            eta = temperature_eta(m, T, gd.iT)
            deta_dT = interval_slope(m.temps, m.etas, T, gd.iT)
        end
        x = 4 * tB * wB / m.pth
        th = tanh(x)
        cc = eta * (1 + th) / 2 + (1 / eta) * (1 - th) / 2
        dc_dx = (eta - 1 / eta) * (1 - th^2) / 2
        dc_deta = (1 + th) / 2 - (1 - th) / (2 * eta^2)
        λ = cc * tB
        return λ, cc + dc_dx * x, dc_dx * 4 * tB^2 / m.pth, 0.0, tB * dc_deta * deta_dT, 0.0, 0.0
    end
    th = tanh(4 * wF / m.wthr)
    dth = (1 - th^2) * 4 / m.wthr
    a = gd.sw * th
    if m.loss === :load
        eta_i = m.eta + m.g * m.Ti / m.Tn
        eta_o = 1 / (1 / m.eta - m.g * m.Ti / m.Tn)
        deta_dT = 0.0
        deta_dL = 0.0
        idle = m.s * m.Ti * th
        idle_wF = m.s * m.Ti * dth
    else
        eta, deta_dT, deta_dL = table_eta_partials(m, T, tB, gd.iT, gd.iL)
        eta_i = eta
        eta_o = eta
        idle = 0.0
        idle_wF = 0.0
    end
    if gd.sw * gd.st < 0
        # F 출력: λ = t_B (1 − a (1 − η_o))
        k = 1 - a * (1 - eta_o)
        return tB * k, k + tB * a * deta_dL, 0.0, -tB * (1 - eta_o) * gd.sw * dth, tB * a * deta_dT, idle, idle_wF
    end
    # F 입력: λ = t_B (1 + a (1/η_i − 1))
    k = 1 + a * (1 / eta_i - 1)
    return tB * k, k - tB * a * deta_dL / eta_i^2, 0.0, tB * (1 / eta_i - 1) * gd.sw * dth, -tB * a * deta_dT / eta_i^2, idle, idle_wF
end

# 시험 모드의 접선 κ = dλ/dt_B.
#   자유에서 오는 충격량 (튐, 붙음 진입): t_B = 0에서. 부하 의존·표는 토크 부호를 벽 방향으로 (st = sign(−s 벽)).
#   붙음에서 떨어짐: f = ∓f_tol (위 벽 −f_tol)에서 현재 모드 그대로.
function probe_kappa(c, code, wB, wF, T, gd)
    m = c.m
    if m.loss === :none
        return 1.0
    end
    if code == PROBE_RELEASE_UP || code == PROBE_RELEASE_DOWN
        f0 = code == PROBE_RELEASE_UP ? -m.ftol : m.ftol
        trial = gd
    else
        f0 = 0.0
        wall = (code == PROBE_BOUNCE_UP || code == PROBE_CONTACT_UP) ? 1 : -1
        trial = (sw = gd.sw, st = Int(sign(-m.s * wall)), iT = gd.iT, iL = gd.iL)
    end
    return mesh_partials(c, m.r * f0, wB, wF, T, trial)[2]
end

blend(d) = 3 * clamp(d, 0.0, 1.0)^2 - 2 * clamp(d, 0.0, 1.0)^3

function stop_force(c, x, v, hs)
    m = c.m
    if hs == 0
        return 0.0
    end
    if m.stop === :smooth
        if hs == 1
            p = x - ub(c)
            return blend(p / m.delta) * (m.k * p + m.c * v)
        elseif hs == 3
            return m.k * (x - ub(c)) + m.c * v
        elseif hs == -1
            return blend((lb(c) - x) / m.delta) * (m.k * (x - lb(c)) + m.c * v)
        elseif hs == -3
            return m.k * (x - lb(c)) + m.c * v
        end
        return 0.0
    end
    if hs == 1
        return m.k * (x - ub(c)) + m.c * v
    elseif hs == -1
        return m.k * (x - lb(c)) + m.c * v
    elseif hs == 2
        return m.k * (x - ub(c))
    end
    return m.k * (x - lb(c))
end

function stop_heat(c, x, v, hs)
    m = c.m
    if m.stop === :impact || hs == 0
        return 0.0
    end
    bound = hs > 0 ? ub(c) : lb(c)
    if m.stop === :smooth
        weight = abs(hs) <= 2 ? blend(abs(x - bound) / m.delta) : 1.0
        if isodd(abs(hs))
            return weight * m.c * v^2
        end
        return -weight * m.k * (x - bound) * v
    end
    if m.stop === :full_undamped && abs(hs) == 2
        return 0.0
    end
    return m.c * v^2
end

# ∂f/∂v (Hard Stop 힘의 속도 기울기)와 ∂(Hard Stop 열)/∂v.
function stop_force_dv(c, x, hs)
    m = c.m
    if hs == 0 || m.stop === :impact
        return 0.0
    end
    if m.stop === :smooth
        if hs == 1
            return blend((x - ub(c)) / m.delta) * m.c
        elseif hs == -1
            return blend((lb(c) - x) / m.delta) * m.c
        elseif abs(hs) == 3
            return m.c
        end
        return 0.0
    end
    return abs(hs) == 1 ? m.c : 0.0
end
function stop_heat_dv(c, x, v, hs)
    m = c.m
    if m.stop === :impact || hs == 0
        return 0.0
    end
    bound = hs > 0 ? ub(c) : lb(c)
    if m.stop === :smooth
        weight = abs(hs) <= 2 ? blend(abs(x - bound) / m.delta) : 1.0
        return isodd(abs(hs)) ? 2 * weight * m.c * v : -weight * m.k * (x - bound)
    end
    if m.stop === :full_undamped && abs(hs) == 2
        return 0.0
    end
    return 2 * m.c * v
end

function local_values(c, view, p)
    wB = across(p, view, 1)
    wF = across(p, view, 2)
    T = thermal(c) ? across(p, view, 3) : 300.0
    fint = impact(c) ? internal(p, view, 1) : 0.0
    x = state(p, view, 1)
    E = has_reservoir(c) ? state(p, view, 2) : 0.0
    return wB, wF, T, fint, x, E
end

# 잔차와 해석적 Jacobian. 국소 미지수 순서 (ω_B, ω_F, T, f).
function evaluate!(F, Jm, c::BacklashGearP, view, p, mode)
    m = c.m
    sg = m.s * m.g
    wB, wF, T, fint, x, E = local_values(c, view, p)
    v = m.r * (wB - sg * wF)
    gd = gear_decode(c, gear_code(mode))
    code = hs_code(mode)
    hs = hs_of(mode)
    # f와 그 편미분 (ω_B, ω_F, f_int)
    if impact(c)
        f = fint
        f_wB, f_wF, f_f = 0.0, 0.0, 1.0
    else
        f = stop_force(c, x, v, hs)
        fv = stop_force_dv(c, x, hs)
        f_wB, f_wF, f_f = fv * m.r, -fv * m.r * sg, 0.0
    end
    tB = m.r * f
    if is_probe(mode)
        kappa = probe_kappa(c, code, wB, wF, T, gd)
        λ, λ_tB, λ_wB, λ_wF, λ_T = kappa * tB, kappa, 0.0, 0.0, 0.0
        _, _, _, _, _, idle, idle_wF = mesh_partials(c, 0.0, wB, wF, T, gd)
    else
        λ, λ_tB, λ_wB, λ_wF, λ_T, idle, idle_wF = mesh_partials(c, tB, wB, wF, T, gd)
    end
    # λ의 전미분 (ω_B, ω_F, T, f)
    dλ = (λ_wB + λ_tB * m.r * f_wB, λ_wF + λ_tB * m.r * f_wF, λ_T, λ_tB * m.r * f_f)
    dtB = (m.r * f_wB, m.r * f_wF, 0.0, m.r * f_f)
    nodes = (port_node(view, 1), port_node(view, 2), thermal(c) ? port_node(view, 3) : 0, impact(c) ? view.internals[1] : 0)
    # B 흐름
    add_flow!(F, view, 1, tB + idle + m.muB * wB)
    dB = (dtB[1] + m.muB, dtB[2] + idle_wF, 0.0, dtB[4])
    # F 흐름
    add_flow!(F, view, 2, -sg * λ + m.muF * wF)
    dF = (-sg * dλ[1], -sg * dλ[2] + m.muF, -sg * dλ[3], -sg * dλ[4])
    for j in 1:4
        add_jacobian!(Jm, nodes[1], nodes[j], dB[j])
        add_jacobian!(Jm, nodes[2], nodes[j], dF[j])
    end
    if thermal(c)
        heat = (tB - λ) * sg * wF + m.muB * wB^2 + m.muF * wF^2
        heat_v = 0.0
        if !is_probe(mode)
            heat += stop_heat(c, x, v, hs)
            heat_v = stop_heat_dv(c, x, v, hs)
        end
        if has_reservoir(c)
            heat += E / m.tau
        end
        add_flow!(F, view, 3, -heat)
        dQ = ((dtB[1] - dλ[1]) * sg * wF + 2 * m.muB * wB + heat_v * m.r,
            (dtB[2] - dλ[2]) * sg * wF + (tB - λ) * sg + 2 * m.muF * wF - heat_v * m.r * sg,
            -dλ[3] * sg * wF,
            (dtB[4] - dλ[4]) * sg * wF)
        for j in 1:4
            add_jacobian!(Jm, nodes[3], nodes[j], -dQ[j])
        end
    end
    if impact(c)
        row = view.internals[1]
        if code == HS0
            add_equation!(F, view, 1, fint)
            add_jacobian!(Jm, row, row, 1.0)
        elseif is_probe(mode)
            add_equation!(F, view, 1, fint - 1.0)
            add_jacobian!(Jm, row, row, 1.0)
        else
            add_equation!(F, view, 1, v)
            add_jacobian!(Jm, row, nodes[1], m.r)
            add_jacobian!(Jm, row, nodes[2], -m.r * sg)
        end
    end
    return nothing
end

function state_derivatives!(dx, c::BacklashGearP, view, p, mode)
    m = c.m
    wB, wF, T, fint, x, E = local_values(c, view, p)
    v = m.r * (wB - m.s * m.g * wF)
    dx[view.states[1]] = v
    if has_reservoir(c)
        rate = -E / m.tau
        code = hs_code(mode)
        # 시험 모드: 단위 충격량의 Hard Stop 자리 소산 (v⁻ + v⁺)/2.
        if code == PROBE_BOUNCE_UP || code == PROBE_BOUNCE_DOWN
            rate += (1 - m.e) * v / 2
        elseif code == PROBE_CONTACT_UP || code == PROBE_CONTACT_DOWN
            rate += v / 2
        end
        dx[view.states[2]] = rate
    end
    return nothing
end

# ---- 감시 함수 ----
function stop_guards(c, x, v, hs, fint)
    m = c.m
    if impact(c)
        if hs == 0
            return (x - ub(c), lb(c) - x, -1.0)
        elseif hs == 1
            return (-fint - m.ftol, -1.0, -1.0)
        end
        return (fint - m.ftol, -1.0, -1.0)
    end
    if hs == 0
        return (x - ub(c), lb(c) - x, -1.0)
    end
    if m.stop === :smooth
        ue = ub(c) + m.delta
        le = lb(c) - m.delta
        if hs > 0
            fu = m.k * (x - ub(c)) + m.c * v
            hs == 1 && return (ub(c) - x, x - ue, -fu)
            hs == 2 && return (ub(c) - x, x - ue, fu)
            hs == 3 && return (ue - x, -1.0, -fu)
            return (ue - x, -1.0, fu)
        end
        fl = m.k * (x - lb(c)) + m.c * v
        hs == -1 && return (x - lb(c), le - x, fl)
        hs == -2 && return (x - lb(c), le - x, -fl)
        hs == -3 && return (x - le, -1.0, fl)
        return (x - le, -1.0, -fl)
    end
    boundary = hs > 0 ? ub(c) - x : x - lb(c)
    if m.stop === :full_damped
        return (boundary, -1.0, -1.0)
    end
    if hs == 1 || hs == -2
        return (boundary, -v, -1.0)
    end
    return (boundary, v, -1.0)
end

function guards!(g, c::BacklashGearP, view, p, mode)
    m = c.m
    wB, wF, T, fint, x, E = local_values(c, view, p)
    sg = m.s * m.g
    v = m.r * (wB - sg * wF)
    hs = hs_of(mode)
    sv = stop_guards(c, x, v, hs, fint)
    for i in 1:nstop(c)
        g[view.guards[i]] = sv[i]
    end
    k = nstop(c)
    gd = gear_decode(c, gear_code(mode))
    f = impact(c) ? fint : stop_force(c, x, v, hs)
    if quadrant(c)
        g[view.guards[k + 1]] = wB / sg
        if zero_force(c, hs)
            g[view.guards[k + 2]] = Float64(gd.st)
        else
            λ, _ = mesh_law(c, f, wB, wF, T, gd)
            g[view.guards[k + 2]] = -sg * λ
        end
        k += 2
    end
    for i in 1:nT(c)
        g[view.guards[k + i]] = T - m.temps[i]
    end
    k += nT(c)
    for i in 1:nL(c)
        g[view.guards[k + i]] = m.r * f - m.loads[i]
    end
    return nothing
end

step_interval(i, k) = i == k - 1 ? k : (i == k ? k - 1 : i)

function stop_next(c, hs, guard)
    m = c.m
    if hs == 0
        guard == 1 && return 1
        guard == 2 && return -1
        return hs
    end
    if m.stop === :smooth
        contact = abs(hs)
        side = sign(hs)
        if guard == 1
            return contact <= 2 ? 0 : hs - 2 * side
        elseif guard == 2 && contact <= 2
            return hs + 2 * side
        elseif guard == 3
            return isodd(contact) ? hs + side : hs - side
        end
        return hs
    end
    guard == 1 && return 0
    if m.stop === :full_undamped && guard == 2
        return 3 * sign(hs) - hs
    end
    return hs
end

function next_mode(c::BacklashGearP, mode, guard)
    hs = hs_of(mode)
    gd = gear_decode(c, gear_code(mode))
    if guard <= nstop(c)
        if impact(c)
            return mode
        end
        new_hs = stop_next(c, hs, guard)
        st = gd.st
        # 힘이 0인 모드에서 미는 모드로 들어가면 토크 부호를 벽 방향으로 정한다.
        if zero_force(c, hs) && !zero_force(c, new_hs)
            st = Int(sign(-c.m.s * sign(new_hs)))
        end
        return compose(new_hs, gear_encode(c, gd.sw, st, gd.iT, gd.iL))
    end
    k = guard - nstop(c)
    sw, st, iT, iL = gd.sw, gd.st, gd.iT, gd.iL
    if quadrant(c)
        if k == 1
            sw = -sw
        elseif k == 2
            st = -st
        end
        k -= 2
    end
    if 1 <= k <= nT(c)
        iT = step_interval(iT, k)
    elseif k > nT(c)
        iL = step_interval(iL, k - nT(c))
    end
    return compose_code(hs_code(mode), gear_encode(c, sw, st, iT, iL))
end

function settled_interval(points, value, i)
    tol = 1e-9 * max(1.0, abs(value))
    lower = i >= 1 ? points[i] - tol : -Inf
    upper = i < length(points) ? points[i + 1] + tol : Inf
    return lower <= value <= upper ? i : searchsortedlast(points, value)
end

function settled_gear(c, mode, wB, wF, T, f)
    m = c.m
    gd = gear_decode(c, gear_code(mode))
    sw, st, iT, iL = gd.sw, gd.st, gd.iT, gd.iL
    hs = hs_of(mode)
    if quadrant(c)
        q = wB / (m.s * m.g)
        sw = q > 0 ? 1 : (q < 0 ? -1 : sw)
        if !zero_force(c, hs)
            λ, _ = mesh_law(c, f, wB, wF, T, gd)
            tF = -m.s * m.g * λ
            st = tF > 0 ? 1 : (tF < 0 ? -1 : st)
        end
    end
    if nT(c) > 0
        iT = settled_interval(m.temps, T, iT)
    end
    if nL(c) > 0
        iL = settled_interval(m.loads, m.r * f, iL)
    end
    return compose_code(hs_code(mode), gear_encode(c, sw, st, iT, iL))
end

function settled_mode(c::BacklashGearP, view, p, mode)
    if is_probe(mode)
        return mode
    end
    wB, wF, T, fint, x, E = local_values(c, view, p)
    v = c.m.r * (wB - c.m.s * c.m.g * wF)
    f = impact(c) ? fint : stop_force(c, x, v, hs_of(mode))
    return settled_gear(c, mode, wB, wF, T, f)
end

# ---- 충돌 되맞춤 ----
reset_channel_velocity(c::BacklashGearP, channel, view, p) = c.m.r * (across(p, view, 1) - c.m.s * c.m.g * across(p, view, 2))
reset_channel_state(::BacklashGearP, channel) = 1
reset_free_mode(c::BacklashGearP, mode, channel) = compose(0, gear_code(mode))
reset_probe_mode(c::BacklashGearP, mode, channel) = compose_code(channel, gear_code(mode))
resolves_after_reset(::BacklashGearP) = true

function mode_after_reset(c::BacklashGearP, old_mode, new_mode, view, p)
    return settled_mode(c, view, p, new_mode)
end

function velocity_reset(c::BacklashGearP, mode, guard, view, p)
    m = c.m
    if !impact(c) || guard > 2
        return nothing
    end
    hs = hs_of(mode)
    gd = gear_decode(c, gear_code(mode))
    v = reset_channel_velocity(c, 1, view, p)
    if hs == 0
        side = guard == 1 ? 1 : -1
        bound = side > 0 ? ub(c) : lb(c)
        if side * v > m.vtol && m.e > 0
            channel = side > 0 ? PROBE_BOUNCE_UP : PROBE_BOUNCE_DOWN
            return compose(0, gear_code(mode)), -m.e * v, bound, channel
        end
        channel = side > 0 ? PROBE_CONTACT_UP : PROBE_CONTACT_DOWN
        st = Int(sign(-m.s * side))
        return compose(side, gear_encode(c, gd.sw, st, gd.iT, gd.iL)), 0.0, bound, channel
    elseif guard == 1
        channel = hs > 0 ? PROBE_RELEASE_UP : PROBE_RELEASE_DOWN
        return compose(0, gear_code(mode)), -hs * m.vtol, nothing, channel
    end
    return nothing
end

# ---- 시험 모델 조립 (051a nuri_system과 같은 순서) ----
function nuri_system(name; linear_solver=:auto, model=build_model(name))
    net = PhysicalNetwork()
    add_component!(net, "w_B", RotationalMotionSensor(), "B", "ground")
    add_component!(net, "w_F", RotationalMotionSensor(), "F", "ground")
    nodes = model.thermal === nothing ? ("B", "F") : ("B", "F", "H")
    add_component!(net, "gear", BacklashGearP(model), nodes...)
    if model.thermal !== nothing
        th = model.thermal
        add_component!(net, "heat", ThermalMass(; mass_kg=th.mass, specific_heat_J_kg_K=1.0, initial_temperature_K=th.T0), "H")
    end
    sources = String[]
    for (node, e) in (("B", model.B), ("F", model.F))
        add_component!(net, "j_" * node, Inertia(; inertia_kg_m2=e.J), node)
        if e.b > 0
            add_component!(net, "b_" * node, RotationalDamper(; damping_N_m_s_rad=e.b), node, "ground")
        end
        if e.bias != 0 || e.amp != 0
            add_component!(net, "tau_" * node, ControlledTorqueSource(), node, "ground")
            push!(sources, node)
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
    for node in sources
        k += 1
        e = node == "B" ? model.B : model.F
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
