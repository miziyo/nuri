# 051b 독립 기준해: 회로망을 쓰지 않고 상태 [ω_B, ω_F, x, T, E, t]의 상미분방정식을 직접 푼다.
#   x: 백래시 위치 [m] (경계 ±d/2), v = ẋ = r (ω_B − s g ω_F), f: Hard Stop 힘 [N] (위 벽에서 양수가 B를 되민다)
#   B: J_B ω̇_B = τ_B − (b_B + μ_B) ω_B − r f − idle,   idle = s τ_i tanh(4 ω_F/ω_th) (부하 의존만)
#   F: J_F ω̇_F = τ_F − (b_F + μ_F) ω_F + s g λ,        λ: 손실 식 (notes.md 3, 4절, t_B = r f)
#   열: C Ṫ = Q − (T − T_amb)/R_th, Q = (t_B − λ) s g ω_F + μ_B ω_B² + μ_F ω_F² + Hard Stop 감쇠 소산 + E/τ
#   충돌 열 저장소: Ė = −E/τ, 충돌마다 E += P (v⁻ + v⁺)/2 (notes.md 6절)
# 반발 계수 모델 (:impact)의 충돌은 충격량 P로 속도를 되맞춘다: Δω_B = −r P/J_B, Δω_F = s g κ r P/J_F,
#   κ = dλ/dt_B (충돌 직전 상태, 부하 의존은 충격량 방향으로 토크 부호를 정한다).
# 접촉 (붙음) 모드는 v = 0 제약의 힘 f를 Newton으로 푼다. f가 반대쪽으로 f_tol을 넘으면 속도 ∓v_tol로 떨어진다.
# 꺾임마다 모드를 두고, 모드를 고정해 기록 간격을 적분한 뒤 감시 함수의 부호가 바뀌었으면 이분법으로 가장 이른 교차를 찾는다.
# 적분: NuriODE DormandPrince. 실행: julia --project=<저장소> reference.jl <출력 폴더> [rtol] [모델...]
# 시제품 코드라서 코드 규칙을 따르지 않는다.
using NuriODE, Printf
include(joinpath(@__DIR__, "models.jl"))

mutable struct Mode
    hs::Int     # Hard Stop 모드 (hard_stops.jl과 같은 번호), :impact는 0 자유, ±1 붙음
    sw::Int     # 부호 ω_B/(s g) (B 축 속도로 본 F 속도)
    st::Int     # 부호 −s g λ
    iT::Int     # 온도 구간
    iL::Int     # 부하 구간
end
Base.copy(m::Mode) = Mode(m.hs, m.sw, m.st, m.iT, m.iL)
Base.:(==)(a::Mode, b::Mode) = (a.hs, a.sw, a.st, a.iT, a.iL) == (b.hs, b.sw, b.st, b.iT, b.iL)

# IFI: 마지막 충돌 뒤 Hard Stop 힘의 시간 적분 [N s] (Simscape 결함 재현에만 쓴다).
const IB, IF, IX, IT, IE, ITIME, IFI = 1, 2, 3, 4, 5, 6, 7
upper(m) = m.d / 2
lower(m) = -m.d / 2
thermal(m) = m.thermal !== nothing

function interval_weights(points, x, i)
    n = length(points)
    if i <= 0
        return 1, 1, 0.0
    elseif i >= n
        return n, n, 0.0
    end
    return i, i + 1, (x - points[i]) / (points[i + 1] - points[i])
end

function temperature_eta(m, T, mode)
    a1, a2, w = interval_weights(m.temps, T, mode.iT)
    return m.etas[a1] + w * (m.etas[a2] - m.etas[a1])
end

function table_eta(m, T, L, mode)
    a1, a2, wa = interval_weights(m.temps, T, mode.iT)
    b1, b2, wb = interval_weights(m.loads, L, mode.iL)
    low = m.matrix[a1, b1] + wa * (m.matrix[a2, b1] - m.matrix[a1, b1])
    high = m.matrix[a1, b2] + wa * (m.matrix[a2, b2] - m.matrix[a1, b2])
    return low + wb * (high - low)
end

smooth_c(eta, x) = eta * (1 + tanh(x)) / 2 + (1 / eta) * (1 - tanh(x)) / 2

# 부하 의존·표 손실의 계수 c (t_B = c λ), 사분면은 모드로 정한다.
function quadrant_c(m, wF, T, tB, mode)
    th = tanh(4 * wF / m.wthr)
    a = mode.sw * th
    if m.loss === :load
        eta_i = m.eta + m.g * m.Ti / m.Tn
        eta_o = 1 / (1 / m.eta - m.g * m.Ti / m.Tn)
    else
        eta = table_eta(m, T, tB, mode)
        eta_i = eta
        eta_o = eta
    end
    out = mode.sw * mode.st < 0
    return out ? 1 / (1 - a * (1 - eta_o)) : 1 / (1 + a * (1 / eta_i - 1))
end

# 맞물림 힘 t_B = r f에서 λ와 B 축 무부하 토크를 구한다.
function mesh_law(m, f, wB, wF, T, mode)
    tB = m.r * f
    if m.loss === :none
        return tB, 0.0
    elseif m.loss === :constant || m.loss === :temperature
        eta = m.loss === :constant ? m.eta : temperature_eta(m, T, mode)
        return smooth_c(eta, 4 * tB * wB / m.pth) * tB, 0.0
    end
    idle = m.loss === :load ? m.s * m.Ti * tanh(4 * wF / m.wthr) : 0.0
    return tB / quadrant_c(m, wF, T, tB, mode), idle
end

# 고정 모드로 경계 너머까지 적분할 때 다항식이 뒤집히지 않게 [0, 1]로 자른다 (감시 함수가 교차를 잡는다).
blend(d) = 3 * clamp(d, 0.0, 1.0)^2 - 2 * clamp(d, 0.0, 1.0)^3

# 연속 Hard Stop 모델의 힘 f와 감쇠 계수 (소산 = 감쇠 v²). hard_stops.jl의 hard_stop_law와 같은 모드 뜻.
function stop_force(m, x, v, mode)
    hs = mode.hs
    if hs == 0
        return 0.0, 0.0
    end
    if m.stop === :smooth
        if hs == 1
            p = x - upper(m)
            bl = blend(p / m.delta)
            return bl * (m.k * p + m.c * v), bl * m.c
        elseif hs == 3
            return m.k * (x - upper(m)) + m.c * v, m.c
        elseif hs == -1
            bl = blend((lower(m) - x) / m.delta)
            return bl * (m.k * (x - lower(m)) + m.c * v), bl * m.c
        elseif hs == -3
            return m.k * (x - lower(m)) + m.c * v, m.c
        end
        return 0.0, 0.0
    end
    if hs == 1
        return m.k * (x - upper(m)) + m.c * v, m.c
    elseif hs == -1
        return m.k * (x - lower(m)) + m.c * v, m.c
    elseif hs == 2
        return m.k * (x - upper(m)), 0.0
    end
    return m.k * (x - lower(m)), 0.0
end

# Hard Stop의 열 [W] (Foundation hardstop.ssc의 powerExternalThermal과 같은 정의).
#   힘이 미는 모드 (smooth ±1, ±3, full ±1): 감쇠 소산 c_eff v² (smooth 전이 구간 c_eff = 블렌드 · c).
#   smooth의 잘린 모드 (±2, ±4, 접촉력 0): 탄성 에너지가 열로 나간다: −F_spring v, F_spring = 블렌드 · k (x − 경계).
#   fullundamped 반발 (±2): 0. fulldamped: c v².
function stop_heat(m, x, v, mode)
    hs = mode.hs
    if m.stop === :impact || hs == 0
        return 0.0
    end
    bound = hs > 0 ? upper(m) : lower(m)
    if m.stop === :smooth
        depth = abs(x - bound) / m.delta
        weight = abs(hs) <= 2 ? blend(depth) : 1.0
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

# 붙음 모드의 제약 힘: (τ_B' − r f − idle)/J_B = s g (τ_F' + s g λ(f))/J_F.
function contact_force(m, X, t, mode)
    wB, wF, T = X[IB], X[IF], X[IT]
    tauB = source(m.B, t) - (m.B.b + m.muB) * wB
    tauF = source(m.F, t) - (m.F.b + m.muF) * wF
    sg = m.s * m.g
    function R(f)
        λ, idle = mesh_law(m, f, wB, wF, T, mode)
        return (tauB - m.r * f - idle) / m.B.J - sg * (tauF + sg * λ) / m.F.J
    end
    f = 0.0
    previous = Inf
    for iteration in 1:100
        r = R(f)
        h = 1e-6 * (1 + abs(f))
        d = (R(f + h) - R(f - h)) / (2h)
        step = r / d
        f -= step
        if abs(step) <= 1e-15 * max(1.0, abs(f)) || (iteration > 5 && abs(step) >= 0.5 * previous)
            break
        end
        previous = abs(step)
    end
    return f
end

function point(m, X, t, mode)
    wB, wF, x, T = X[IB], X[IF], X[IX], X[IT]
    v = m.r * (wB - m.s * m.g * wF)
    if m.stop === :impact
        f = mode.hs == 0 ? 0.0 : contact_force(m, X, t, mode)
        damping = 0.0
    else
        f, damping = stop_force(m, x, v, mode)
    end
    λ, idle = mesh_law(m, f, wB, wF, T, mode)
    return (; wB, wF, x, T, v, f, damping, λ, idle, tB=m.r * f)
end

function rhs!(dX, X, t, m, mode)
    p = point(m, X, t, mode)
    sg = m.s * m.g
    dX[IB] = (source(m.B, t) - (m.B.b + m.muB) * p.wB - m.r * p.f - p.idle) / m.B.J
    dX[IF] = (source(m.F, t) - (m.F.b + m.muF) * p.wF + sg * p.λ) / m.F.J
    dX[IX] = (m.stop === :impact && mode.hs != 0) ? 0.0 : p.v
    dX[IE] = m.stop === :impact ? -X[IE] / m.tau : 0.0
    if thermal(m)
        heat = (p.tB - p.λ) * sg * p.wF + m.muB * p.wB^2 + m.muF * p.wF^2 + stop_heat(m, p.x, p.v, mode)
        if m.stop === :impact
            heat += X[IE] / m.tau
        end
        dX[IT] = (heat + (m.thermal.Tamb - p.T) / m.thermal.Rth) / m.thermal.mass
    else
        dX[IT] = 0.0
    end
    dX[ITIME] = 1.0
    dX[IFI] = (m.stop === :impact && mode.hs != 0) ? p.f : 0.0
    return nothing
end

# hard_stops.jl의 hard_stop_guards와 같은 뜻 (연속 모델).
function stop_guards(m, x, v, hs)
    ub = upper(m)
    lb = lower(m)
    if hs == 0
        return [x - ub, lb - x, -1.0]
    end
    if m.stop === :smooth
        ue = ub + m.delta
        le = lb - m.delta
        if hs > 0
            fu = m.k * (x - ub) + m.c * v
            hs == 1 && return [ub - x, x - ue, -fu]
            hs == 2 && return [ub - x, x - ue, fu]
            hs == 3 && return [ue - x, -1.0, -fu]
            return [ue - x, -1.0, fu]
        end
        fl = m.k * (x - lb) + m.c * v
        hs == -1 && return [x - lb, le - x, fl]
        hs == -2 && return [x - lb, le - x, -fl]
        hs == -3 && return [x - le, -1.0, fl]
        return [x - le, -1.0, -fl]
    end
    boundary = hs > 0 ? ub - x : x - lb
    if m.stop === :full_damped
        return [boundary, -1.0, -1.0]
    end
    if hs == 1 || hs == -2
        return [boundary, -v, -1.0]
    end
    return [boundary, v, -1.0]
end

# hard_stops.jl의 next_mode와 같은 전환 (연속 모델).
function stop_next(m, hs, guard)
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

# 감시 함수: [Hard Stop 3개 (충돌 모델은 2개), ω_F, −s g λ, T − T_k..., t_B − L_k...].
function guard_values(m, X, t, mode)
    p = point(m, X, t, mode)
    if m.stop === :impact
        if mode.hs == 0
            g = [p.x - upper(m), lower(m) - p.x]
        elseif mode.hs == 1
            g = [-p.f - m.ftol, -1.0]
        else
            g = [p.f - m.ftol, -1.0]
        end
    else
        g = stop_guards(m, p.x, p.v, mode.hs)
    end
    if m.loss === :load || m.loss === :table
        # 사분면 부호는 B 축 속도 ω_B/(s g)로 정한다 (tanh 안은 ω_F). 백래시가 없으면 둘이 같다.
        # BL6, BL9에서 ω_F 부호로 정하면 붙음 중 ω_F = 0을 지날 때 8e-6 rad/s 차이가 생긴다; B 축 부호는 4e-10.
        push!(g, p.wB / (m.s * m.g))
        # 자유 구간에서는 λ ≡ 0이라 토크 부호를 바꾸지 않는다 (지난 부호를 유지).
        push!(g, p.f == 0.0 ? Float64(mode.st) : -m.s * m.g * p.λ)
    end
    if m.loss === :temperature || m.loss === :table
        append!(g, p.T .- m.temps)
    end
    if m.loss === :table
        append!(g, p.tB .- m.loads)
    end
    return g
end

stop_guard_count(m) = m.stop === :impact ? 2 : 3

function sign_modes(m, g, probe, mode)
    new = copy(mode)
    pick(v, p) = v > 0 ? 1 : v < 0 ? -1 : (p > 0 ? 1 : -1)
    k = stop_guard_count(m)
    if m.loss === :load || m.loss === :table
        new.sw = pick(g[k + 1], probe[k + 1])
        new.st = pick(g[k + 2], probe[k + 2])
        k += 2
    end
    if m.loss === :temperature || m.loss === :table
        nT = length(m.temps)
        new.iT = count(i -> g[k + i] > 0 || (g[k + i] == 0 && probe[k + i] > 0), 1:nT)
        k += nT
    end
    if m.loss === :table
        new.iL = count(i -> g[k + i] > 0 || (g[k + i] == 0 && probe[k + i] > 0), 1:length(m.loads))
    end
    return new
end

function advance(m, X, ta, tb, mode, rtol, atol)
    if tb <= ta
        return copy(X)
    end
    method = DormandPrince(; relative_tolerance=rtol, absolute_tolerance=atol)
    problem = ODEProblem((dX, X, t) -> rhs!(dX, X, t, m, mode), copy(X), (ta, tb))
    return solve_ode(problem, method).x[:, end]
end

function settle(m, X, t, mode, rtol, atol)
    for _ in 1:20
        g = guard_values(m, X, t, mode)
        probe = g
        if any(==(0), g)
            δ = 1e-9
            probe = guard_values(m, advance(m, X, t, t + δ, mode, rtol, atol), t + δ, mode)
        end
        new = sign_modes(m, g, probe, mode)
        if new == mode
            return mode
        end
        mode = new
    end
    error("mode did not settle at t = $t")
end

# 충격량 P로 상대 속도를 v⁺로 맞춘다. 반환: 새 상태, P.
# 검증용 재생 (BL8): 자유 상태에서 오는 충격량 (튐 충돌, 붙음 진입)의 κ를 Simscape 기록에서 순서대로 가져온다.
# nothing이면 쓰지 않는다. 판정 기준해는 재생을 쓰지 않는다.
const KAPPA_REPLAY = Ref{Union{Nothing, Vector{Float64}}}(nothing)
const KAPPA_INDEX = Ref(0)
const VTOL_MARGIN = Ref(Inf)

# κ = dλ/dt_B는 충격량 직전 상태에서 선형화한다 (t_B = r f).
#   붙음 상태에서 떨어질 때 (mode.hs ≠ 0, f = ∓f_tol): 그 상태의 모드 (사분면 포함) 그대로 미분한다 (BL4 1.02588, BL8 1/η_i).
#   자유 상태에서 올 때 (f = 0): 일정·온도 효율은 c(0). 부하 의존·표는 토크 부호를 충격량 방향 (벽)으로 정한다:
#   st = sign(−s · 벽), sw = sign(ω_B/(s g)). Simscape는 여기서 λ = 0 ± 반올림으로 비물리 분기 (a = −1)를 고른다 (notes.md 5절, 14절).
function apply_impulse(m, X, t, mode, v_after, direction)
    p = point(m, X, t, mode)
    sg = m.s * m.g
    if m.loss === :none
        kappa = 1.0
    elseif m.loss === :constant || m.loss === :temperature || mode.hs != 0
        h = 1e-7
        λp, _ = mesh_law(m, p.f + h, p.wB, p.wF, p.T, mode)
        λm, _ = mesh_law(m, p.f - h, p.wB, p.wF, p.T, mode)
        kappa = (λp - λm) / (2h * m.r)
    else
        trial = copy(mode)
        trial.st = Int(sign(-m.s * direction))
        trial.sw = p.wB / (m.s * m.g) >= 0 ? 1 : -1
        kappa = 1 / quadrant_c(m, p.wF, p.T, p.tB, trial)
    end
    if KAPPA_REPLAY[] !== nothing && mode.hs == 0 && m.loss !== :none
        KAPPA_INDEX[] += 1
        kappa = KAPPA_REPLAY[][KAPPA_INDEX[]]
    end
    P = (p.v - v_after) / (m.r^2 * (1 / m.B.J + m.g^2 * kappa / m.F.J))
    Y = copy(X)
    Y[IB] -= m.r * P / m.B.J
    Y[IF] += sg * kappa * m.r * P / m.F.J
    return Y, P, kappa
end

# 충돌 열 (heat_probe.m, notes.md 6절).
#   튐 충돌: Hard Stop 자리 소산 P (v⁻ + v⁺)/2는 저장소 E로 간다 (Q = E/τ).
#   붙음 진입 (|v⁻| ≤ v_tol): 소산 P v⁻/2도 저장소로 간다.
#   떨어짐 (속도 ∓v_tol을 주는 인위적 충격량): 열 없음.
#   모든 충격량: 기어를 지날 때의 손실 P r s g (1 − κ) ω_F⁻ (충돌 직전 F 속도)는 바로 열 질량으로 간다.
# simscape_defect = true면 Simscape modechart의 에너지 계산을 그대로 따른다 (hardstop.ssc의 FREE entry 식):
#   충돌 에너지 = (P + F_I)(v⁻ + v⁺)/2, F_I = 마지막 튐 충돌 뒤 Hard Stop 힘의 적분 (붙음 중 접촉력, 붙음 진입·떨어짐 충격량 포함).
#   붙음 진입과 떨어짐은 저장소에 더하지 않고 F_I에 충격량을 더한다. 붙음 중 접촉력은 일을 하지 않으므로 이것은 결함이다.
function add_gear_impulse_heat!(Y, m, P, kappa, wF_before)
    if thermal(m)
        Y[IT] += P * m.r * m.s * m.g * (1 - kappa) * wF_before / m.thermal.mass
    end
    return Y
end

function impact_event(m, X, t, mode, crossing; simscape_defect=false)
    p = point(m, X, t, mode)
    Y = copy(X)
    if mode.hs == 0
        side = crossing == 1 ? 1 : -1
        Y[IX] = side > 0 ? upper(m) : lower(m)
        rebounds = m.e > 0 && side * p.v > m.vtol
        # v_tol 여유: 튐/붙음 판정이 허용 오차에 흔들리지 않는지 본다 (|v⁻|/v_tol이 1에 가까우면 위험).
        VTOL_MARGIN[] = min(VTOL_MARGIN[], abs(abs(p.v) / m.vtol - 1))
        v_after = rebounds ? -m.e * p.v : 0.0
        Y, P, kappa = apply_impulse(m, Y, t, mode, v_after, side)
        add_gear_impulse_heat!(Y, m, P, kappa, p.wF)
        if thermal(m)
            if !simscape_defect
                Y[IE] += P * (p.v + v_after) / 2
            elseif rebounds
                Y[IE] += (P + Y[IFI]) * (p.v + v_after) / 2
                Y[IFI] = 0.0
            else
                Y[IFI] += P
            end
        end
        if get(ENV, "REF_DEBUG", "0") == "1"
            @printf("impact t %.10f wB %.8f->%.8f wF %.8f->%.8f T %.9f->%.9f E %.6e->%.6e kappa %.8f\n", t, X[IB], Y[IB], X[IF], Y[IF], X[IT], Y[IT], X[IE], Y[IE], kappa)
        end
        new = copy(mode)
        new.hs = rebounds ? 0 : side
        return Y, new
    end
    # 붙음에서 떨어짐: 상대 속도 ∓v_tol.
    side = mode.hs
    new = copy(mode)
    new.hs = 0
    # 충격량 비 κ는 떨어지기 직전 붙음 상태 (f = ∓f_tol)에서 선형화한다 (Simscape: κ = c(x) + x c'(x), BL4 해제 1.02588).
    Y, P, kappa = apply_impulse(m, Y, t, mode, -side * m.vtol, side)
    add_gear_impulse_heat!(Y, m, P, kappa, p.wF)
    if simscape_defect
        Y[IFI] += P
    end
    return Y, new
end

# check_step: 감시 함수 부호를 보는 간격 [s]. 한 간격 안에서 경계를 두 번 지나는 짧은 이탈을 놓치지 않게 짧게 둔다.
function reference_solution(name; rtol=1e-12, atol=1e-14, records=200, t_end=4.0, check_step=1e-4, simscape_defect=false)
    m = build_model(name)
    X = zeros(7)
    X[IT] = thermal(m) ? m.thermal.T0 : 300.0
    nout = 2 + (thermal(m) ? 1 : 0)
    out = zeros(records + 1, 1 + nout)
    record!(k, t, X) = (out[k, :] = thermal(m) ? [t, X[IB], X[IF], X[IT]] : [t, X[IB], X[IF]])
    record!(1, 0.0, X)
    mode = settle(m, X, 0.0, Mode(0, 1, 1, 0, 0), rtol, atol)
    events = 0
    impacts = 0
    dt = t_end / records
    t = 0.0
    nstop = stop_guard_count(m)
    for k in 1:records
        t_record = k * dt
        while t < t_record
        t1 = min(t + check_step, t_record)
        if t_record - t1 < 1e-3 * check_step
            t1 = t_record
        end
        while true
            g0 = guard_values(m, X, t, mode)
            X1 = advance(m, X, t, t1, mode, rtol, atol)
            g1 = guard_values(m, X1, t1, mode)
            if any(==(0), g0)
                δ = 1e-9
                g0 = guard_values(m, advance(m, X, t, t + δ, mode, rtol, atol), t + δ, mode)
            end
            crossing = [i for i in eachindex(g0) if g0[i] * g1[i] < 0]
            if isempty(crossing)
                X = X1
                t = t1
                break
            end
            ta = t
            tb = t1
            for _ in 1:80
                tm = (ta + tb) / 2
                gm = guard_values(m, advance(m, X, t, tm, mode, rtol, atol), tm, mode)
                if any(i -> g0[i] * gm[i] < 0, crossing)
                    tb = tm
                else
                    ta = tm
                end
                if tb - ta <= 4 * eps(tb)
                    break
                end
            end
            Xb = advance(m, X, t, tb, mode, rtol, atol)
            gb = guard_values(m, Xb, tb, mode)
            hit = [i for i in crossing if g0[i] * gb[i] <= 0]
            stop_hit = [i for i in hit if i <= nstop]
            old = copy(mode)
            if !isempty(stop_hit)
                guard = first(stop_hit)
                if m.stop === :impact
                    Xb, mode = impact_event(m, Xb, tb, mode, guard; simscape_defect)
                    impacts += 1
                else
                    mode.hs = stop_next(m, mode.hs, guard)
                end
            end
            X = Xb
            t = tb
            mode = settle(m, X, t, mode, rtol, atol)
            events += 1
            if get(ENV, "REF_DEBUG", "0") == "1"
                println("event t=", t, " ", old, " -> ", mode, " hit=", hit)
            end
        end
        end
        record!(k + 1, t_record, X)
    end
    return out, events, impacts
end

function write_reference(folder, name, out; suffix="")
    m = build_model(name)
    header = "t_s,w_b,w_f" * (thermal(m) ? ",temperature_k" : "")
    open(joinpath(folder, "gears_backlash_reference_$name$suffix.csv"), "w") do io
        println(io, header)
        for k in axes(out, 1)
            println(io, join([@sprintf("%.17g", v) for v in out[k, :]], ","))
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    folder = ARGS[1]
    rtol = length(ARGS) >= 2 ? parse(Float64, ARGS[2]) : 1e-12
    names = length(ARGS) >= 3 ? ARGS[3:end] : MODEL_NAMES
    for name in names
        elapsed = @elapsed (out, events, impacts) = reference_solution(name; rtol, atol=rtol * 1e-2)
        write_reference(folder, name, out)
        @printf("%s %.1f s, events %d, impacts %d, end %s\n", name, elapsed, events, impacts,
            join([@sprintf("%.10g", v) for v in out[end, 2:end]], " "))
        flush(stdout)
        m = build_model(name)
        if m.stop === :impact && thermal(m)
            # Simscape 결함 재현판: 진단 확인용 (Simscape와 비교한다). 판정 기준은 위의 물리판이다.
            out_defect, _, _ = reference_solution(name; rtol, atol=rtol * 1e-2, simscape_defect=true)
            write_reference(folder, name, out_defect; suffix="_simscape_defect")
            @printf("%s simscape_defect end %s\n", name, join([@sprintf("%.10g", v) for v in out_defect[end, 2:end]], " "))
        end
    end
end
