# 051a 독립 기준해: 회로망을 쓰지 않고 ω_F (와 온도 T)로 줄인 상미분방정식을 푼다.
# 기어는 강체이므로 ω_B = s g ω_F다. 우변마다 가속도 a_F 하나에 대한 손실 식을 Newton으로 푼다.
#   B 마디: J_B s g a_F + (b_B + μ_B) ω_B + t_B = τ_B(t)      → t_B(a_F)
#   F 마디: J_F a_F + (b_F + μ_F) ω_F − s g λ = τ_F(t)        → λ(a_F)
#   손실 식 (notes.md 1~3절): 부하 의존 t_B = c λ + s τ_i th, 표 t_B = c λ, 가변 효율 t_B c(x) = λ
# 꺾임마다 모드를 둔다 (부호 ω_F, 부호 t_F, 온도 구간, 부하 구간, 효율 신호 구간). 모드를 고정하고 기록 간격을 적분한 뒤
# 감시 함수의 부호가 바뀌었으면 이분법으로 가장 이른 교차를 찾아 그 뒤에서 모드를 다시 정하고 새로 시작한다.
# 적분: NuriODE DormandPrince rtol 1e-13, atol 1e-15. 실행: julia --project=<저장소> reference.jl <출력 폴더> [rtol] [모델...]
# 시제품 코드라서 코드 규칙을 따르지 않는다.
using NuriODE, Printf
include(joinpath(@__DIR__, "models.jl"))

mutable struct Mode
    sw::Int     # 부호 ω_F (±1)
    st::Int     # 부호 t_F (±1)
    iT::Int     # 온도 구간: T 이하인 표 온도 수
    iL::Int     # 부하 구간: t_B 이하인 표 부하 수
    iE::Int     # 효율 신호 구간: 0 (E < η_min), 1 (안), 2 (E > 1)
end
Base.copy(m::Mode) = Mode(m.sw, m.st, m.iT, m.iL, m.iE)
Base.:(==)(a::Mode, b::Mode) = (a.sw, a.st, a.iT, a.iL, a.iE) == (b.sw, b.st, b.iT, b.iL, b.iE)

# 구간 i의 가중치: 0이면 첫 점, n이면 끝 점, 그 사이는 직선 (구간 밖으로 연장).
function interval_weights(points, x, i)
    n = length(points)
    if i <= 0
        return 1, 1, 0.0
    elseif i >= n
        return n, n, 0.0
    end
    return i, i + 1, (x - points[i]) / (points[i + 1] - points[i])
end

function table_eta(m::GearModel, T, L, mode::Mode)
    a1, a2, wa = interval_weights(m.temps, T, mode.iT)
    b1, b2, wb = interval_weights(m.loads, L, mode.iL)
    low = m.matrix[a1, b1] + wa * (m.matrix[a2, b1] - m.matrix[a1, b1])
    high = m.matrix[a1, b2] + wa * (m.matrix[a2, b2] - m.matrix[a1, b2])
    return low + wb * (high - low)
end

function clipped_eta(m::GearModel, t, mode::Mode)
    if mode.iE == 0
        return m.emin
    elseif mode.iE == 2
        return 1.0
    end
    return efficiency_signal(m, t)
end

source(e::Ext, t) = e.bias + e.amp * sin(e.w * t)

# 손실 식의 잔차. 부하 의존과 표: 방향은 모드의 부호로 정한다 (F 출력 ⇔ sw st < 0).
function law_residual(m::GearModel, tB, λ, wF, T, t, mode::Mode)
    sr = m.s * m.g
    if m.kind === :variable
        eta = clipped_eta(m, t, mode)
        wB = sr * wF
        x = 4 * tB * wB / m.pth
        th = tanh(x)
        c = eta * (1 + th) / 2 + (1 / eta) * (1 - th) / 2
        return tB * c - λ
    end
    th = tanh(4 * wF / m.wthr)
    a = mode.sw * th
    if m.kind === :load
        eta_i = m.eta + m.g * m.Ti / m.Tn
        eta_o = 1 / (1 / m.eta - m.g * m.Ti / m.Tn)
        idle = m.s * m.Ti * th
    else
        eta = table_eta(m, T, tB, mode)
        eta_i = eta
        eta_o = eta
        idle = 0.0
    end
    out = mode.sw * mode.st < 0
    c = out ? 1 / (1 - a * (1 - eta_o)) : 1 / (1 + a * (1 / eta_i - 1))
    return tB - c * λ - idle
end

function solve_point(m::GearModel, wF, T, t, mode::Mode)
    sr = m.s * m.g
    B = m.ext[1]
    F = m.ext[2]
    wB = sr * wF
    tB_of(a) = source(B, t) - (B.b + m.muB) * wB - B.J * sr * a
    λ_of(a) = (F.J * a + (F.b + m.muF) * wF - source(F, t)) / sr
    R(a) = law_residual(m, tB_of(a), λ_of(a), wF, T, t, mode)
    a = 0.0
    previous = Inf
    for iteration in 1:100
        r = R(a)
        h = 1e-6 * (1 + abs(a))
        d = (R(a + h) - R(a - h)) / (2h)
        step = r / d
        a -= step
        if abs(step) <= 1e-15 * max(1.0, abs(a)) || (iteration > 5 && abs(step) >= 0.5 * previous)
            break
        end
        previous = abs(step)
    end
    return a, tB_of(a), λ_of(a)
end

function rhs!(dx, x, t, m::GearModel, mode::Mode)
    wF = x[1]
    T = m.thermal === nothing ? 300.0 : x[2]
    a, tB, λ = solve_point(m, wF, T, t, mode)
    dx[1] = a
    if m.thermal !== nothing
        wB = m.s * m.g * wF
        heat = (tB - λ) * wB + m.muB * wB^2 + m.muF * wF^2
        dx[2] = (heat + (m.thermal.Tamb - T) / m.thermal.Rth) / m.thermal.mass
    end
    # 마지막 상태는 시각이다. 속도 0에서 다시 시작할 때 DOPRI5의 첫 걸음 추정이 상태 크기 0으로 무너지지 않게 한다.
    dx[end] = 1.0
    return nothing
end

# 감시 함수: [ω_F, t_F, T − T_k..., t_B − L_k..., E − η_min, E − 1] (모델 종류에 있는 것만).
function guard_values(m::GearModel, x, t, mode::Mode)
    wF = x[1]
    T = m.thermal === nothing ? 300.0 : x[2]
    a, tB, λ = solve_point(m, wF, T, t, mode)
    if m.kind === :variable
        E = efficiency_signal(m, t)
        return [E - m.emin, E - 1.0]
    end
    g = [wF, -m.s * m.g * λ]
    if m.kind === :table
        append!(g, T .- m.temps)
        append!(g, tB .- m.loads)
    end
    return g
end

# 감시 함수 값의 부호로 모드를 정한다. 0인 값은 probe (조금 뒤 시각의 값)로 정한다.
function mode_from(m::GearModel, g, probe, mode::Mode)
    new = copy(mode)
    pick(v, p) = v > 0 ? 1 : v < 0 ? -1 : (p > 0 ? 1 : -1)
    if m.kind === :variable
        new.iE = (g[1] < 0 || (g[1] == 0 && probe[1] < 0)) ? 0 : ((g[2] > 0 || (g[2] == 0 && probe[2] > 0)) ? 2 : 1)
        return new
    end
    new.sw = pick(g[1], probe[1])
    new.st = pick(g[2], probe[2])
    if m.kind === :table
        nT = length(m.temps)
        new.iT = count(k -> g[2 + k] > 0 || (g[2 + k] == 0 && probe[2 + k] > 0), 1:nT)
        new.iL = count(k -> g[2 + nT + k] > 0 || (g[2 + nT + k] == 0 && probe[2 + nT + k] > 0), 1:length(m.loads))
    end
    return new
end

function advance(m, x, ta, tb, mode, rtol, atol)
    if tb <= ta
        return copy(x)
    end
    method = DormandPrince(; relative_tolerance=rtol, absolute_tolerance=atol)
    problem = ODEProblem((dx, x, t) -> rhs!(dx, x, t, m, mode), copy(x), (ta, tb))
    return solve_ode(problem, method).x[:, end]
end

# t에서 모드를 정한다 (모드 → 대수 해 → 부호 → 모드를 고정점까지 되풀이).
function settle(m, x, t, mode, rtol, atol)
    for _ in 1:20
        g = guard_values(m, x, t, mode)
        probe = g
        if any(==(0), g)
            δ = 1e-7
            probe = guard_values(m, advance(m, x, t, t + δ, mode, rtol, atol), t + δ, mode)
        end
        new = mode_from(m, g, probe, mode)
        if new == mode
            return mode
        end
        mode = new
    end
    error("mode did not settle at t = $t")
end

function reference_solution(name; rtol=1e-13, atol=1e-15, records=200, t_end=4.0)
    m = build_model(name)
    x = m.thermal === nothing ? [0.0, 0.0] : [0.0, m.thermal.T0, 0.0]
    nout = 2 + (m.thermal === nothing ? 0 : 1)
    out = zeros(records + 1, 1 + nout)
    sr = m.s * m.g
    record!(k, t, x) = (out[k, :] = m.thermal === nothing ? [t, sr * x[1], x[1]] : [t, sr * x[1], x[1], x[2]])
    record!(1, 0.0, x)
    mode = settle(m, x, 0.0, Mode(1, 1, 0, 0, 1), rtol, atol)
    events = 0
    dt = t_end / records
    t = 0.0
    for k in 1:records
        t1 = k * dt
        while true
            g0 = guard_values(m, x, t, mode)
            x1 = advance(m, x, t, t1, mode, rtol, atol)
            g1 = guard_values(m, x1, t1, mode)
            # 부호가 바뀐 감시 함수 (시작 값 0은 아주 조금 뒤 값으로 본다).
            if any(==(0), g0)
                δ = 1e-9
                g0 = guard_values(m, advance(m, x, t, t + δ, mode, rtol, atol), t + δ, mode)
            end
            crossing = [i for i in eachindex(g0) if g0[i] * g1[i] < 0]
            if isempty(crossing)
                x = x1
                t = t1
                break
            end
            # 가장 이른 교차를 이분법으로 찾는다.
            ta = t
            tb = t1
            for _ in 1:80
                tm = (ta + tb) / 2
                gm = guard_values(m, advance(m, x, t, tm, mode, rtol, atol), tm, mode)
                if any(i -> g0[i] * gm[i] < 0, crossing)
                    tb = tm
                else
                    ta = tm
                end
                if tb - ta <= 4 * eps(tb)
                    break
                end
            end
            x = advance(m, x, t, tb, mode, rtol, atol)
            t = tb
            old = copy(mode)
            mode = settle(m, x, t, mode, rtol, atol)
            events += 1
            if get(ENV, "REF_DEBUG", "0") == "1"
                println("event t=", t, " x=", x, " ", old, " -> ", mode, " crossing=", crossing)
            end
        end
        record!(k + 1, t1, x)
    end
    return out, events
end

function write_reference(folder, name, out)
    m = build_model(name)
    header = "t_s,w_b,w_f" * (m.thermal === nothing ? "" : ",temperature_k")
    open(joinpath(folder, "gears_load_reference_$name.csv"), "w") do io
        println(io, header)
        for k in axes(out, 1)
            println(io, join([@sprintf("%.17g", v) for v in out[k, :]], ","))
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    folder = ARGS[1]
    rtol = length(ARGS) >= 2 ? parse(Float64, ARGS[2]) : 1e-13
    names = length(ARGS) >= 3 ? ARGS[3:end] : MODEL_NAMES
    for name in names
        elapsed = @elapsed (out, events) = reference_solution(name; rtol)
        write_reference(folder, name, out)
        @printf("%s %.1f s, events %d, end %s\n", name, elapsed, events, join([@sprintf("%.10g", v) for v in out[end, 2:end]], " "))
        flush(stdout)
    end
end
