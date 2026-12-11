# 050b 진단 (임시, 시제품 코드 규칙 예외): 세 정식화를 같은 DP5 걸음 조절 (Nuri와 같은 PI 조절)로 푼다.
#   :reduced  지금 방식. 단계마다 토크를 Newton으로 푼다 (상태 ω, T).
#   :aug7     토크를 상태로 둔다 (τ̇은 제약과 손실 식의 미분). 받아들인 걸음 끝에서 τ를 투영하고 k₁을 다시 구한다.
#   :aug6     위와 같지만 k₇을 투영한 점에서 구한다 (FSAL 유지, 걸음당 호출 6번).
# 효율표는 Nuri와 같은 구간 모드 (모드 m의 직선을 구간 밖으로 연장)이고, 경계 교차는 할선으로 걸음을 맞춘다.
# 기록 시각에는 걸음을 맞춘다 (세 방법 모두 같음).
include(joinpath(@__DIR__, "..", "reference.jl"))
include(joinpath(@__DIR__, "..", "cmp.jl"))
using LinearAlgebra, Printf
const DATA = joinpath(@__DIR__, "..", "..", "..", "benchmarks", "data")

function eta_mode(p, th, T, m)
    if p.eff isa Float64
        return p.eff, 0.0
    end
    v = p.eff
    L = length(th.tlu)
    if m == 0
        return v[1], 0.0
    elseif m == L
        return v[end], 0.0
    end
    s = (v[m + 1] - v[m]) / (th.tlu[m + 1] - th.tlu[m])
    return v[m] + s * (T - th.tlu[m]), s
end

# Trq, ∂Trq/∂t, ∂Trq/∂w, ∂Trq/∂η
function lossd(t, w, eta, p)
    if eta == 1.0
        return 0.0, 0.0, 0.0, 0.0
    end
    x = 4 * t * w / p
    th = tanh(x)
    k = ((1 - eta^2) * th + 2eta - eta^2 - 1) / (2eta)
    dkdx = (1 - eta^2) / (2eta) * (1 - th^2)
    dkde = th * (-1 / (2eta^2) - 0.5) + (-0.5 + 1 / (2eta^2))
    return t * k, k + t * dkdx * 4 * w / p, t * dkdx * 4 * t / p, t * dkde
end

struct Prob
    model::Model
    r::Reduced
    N::Int
    E::Int
    Mω::Matrix{Float64}
    Mτ::Matrix{Float64}
    thermal::Bool
end

function Prob(name)
    model = build_model(name)
    r = Reduced(model)
    N = length(r.names)
    E = length(model.parts)
    Mω = zeros(N, N); Mτ = zeros(N, 2E)
    for n in 1:N
        Mω[n, n] -= r.b[n]
    end
    for (k, p) in enumerate(model.parts)
        c, x, y = (r.index[nm] for nm in p.nodes)
        Mτ[x, 2k - 1] -= 1; Mτ[y, 2k] -= 1; Mτ[c, 2k - 1] += 1; Mτ[c, 2k] += 1
        d = p.kind == :RP ? x : y
        Mω[d, d] -= p.mu; Mω[d, c] += p.mu; Mω[c, d] += p.mu; Mω[c, c] -= p.mu
    end
    for n in 1:N
        Mω[n, :] ./= r.J[n]; Mτ[n, :] ./= r.J[n]
    end
    return Prob(model, r, N, E, Mω, Mτ, model.thermal !== nothing)
end

function forcing(P, t)
    s = zeros(P.N); ds = zeros(P.N)
    for n in 1:P.N
        e = P.r.ext[n]
        if e !== nothing
            s[n] = (e.bias + e.amp * sin(e.w * t)) / P.r.J[n]
            ds[n] = e.amp * e.w * cos(e.w * t) / P.r.J[n]
        end
    end
    return s, ds
end

# 부품 k의 손실 쪽 토크 번호, 다른 토크 번호, 다른 토크 계수, 손실 쪽 마디
function loss_layout(P, k, p)
    c, x, y = (P.r.index[nm] for nm in p.nodes)
    if p.kind == :RP
        return 2k - 1, 2k, 1 / p.ratio, x, c
    end
    return 2k, 2k - 1, -1 / p.ratio, y, c
end

# 손실 식 잔차 G = t_l + coef t_o − Trq = 0과 열
function heat_rate(P, ω, τ, T, m)
    heat = 0.0
    for (k, p) in enumerate(P.model.parts)
        il, io, coef, wl, c = loss_layout(P, k, p)
        wr = ω[wl] - ω[c]
        eta, _ = eta_mode(p, P.model.thermal, T, m)
        L, _, _, _ = lossd(τ[il], wr, eta, p.pth)
        heat += p.mu * wr^2 + L * wr
    end
    return heat
end

# 대수 토크: a = Mω ω + Mτ τ + s, K a = 0, G = 0을 Newton으로 푼다.
function solve_tau(P, ω, T, t, m, τ0)
    τ = copy(τ0)
    s, _ = forcing(P, t)
    E = P.E
    for it in 1:50
        a = P.Mω * ω + P.Mτ * τ + s
        F = zeros(2E); A = zeros(2E, 2E)
        F[1:E] = P.r.K * a
        A[1:E, :] = P.r.K * P.Mτ
        for (k, p) in enumerate(P.model.parts)
            il, io, coef, wl, c = loss_layout(P, k, p)
            wr = ω[wl] - ω[c]
            eta, _ = eta_mode(p, P.model.thermal, T, m)
            L, dLt, _, _ = lossd(τ[il], wr, eta, p.pth)
            F[E + k] = τ[il] + coef * τ[io] - L
            A[E + k, il] += 1 - dLt
            A[E + k, io] += coef
        end
        d = A \ F
        τ .-= d
        if maximum(abs, d) <= 1e-12 * max(1.0, maximum(abs, τ))
            break
        end
    end
    return τ
end

const CALLS = Ref(0)

function rhs_reduced!(dx, x, t, P, m, cache)
    CALLS[] += 1
    N = P.N
    ω = x[1:N]
    T = P.thermal ? x[N + 1] : 300.0
    τ = solve_tau(P, ω, T, t, m, cache[])
    cache[] = τ
    s, _ = forcing(P, t)
    dx[1:N] = P.Mω * ω + P.Mτ * τ + s
    if P.thermal
        th = P.model.thermal
        dx[N + 1] = (heat_rate(P, ω, τ, T, m) + (th.Tamb - T) / th.Rth) / th.mass
    end
end

function rhs_aug!(dX, X, t, P, m)
    CALLS[] += 1
    N = P.N; E = P.E
    ω = X[1:N]; τ = X[N+1:N+2E]
    T = P.thermal ? X[end] : 300.0
    s, ds = forcing(P, t)
    a = P.Mω * ω + P.Mτ * τ + s
    Tdot = 0.0
    if P.thermal
        th = P.model.thermal
        Tdot = (heat_rate(P, ω, τ, T, m) + (th.Tamb - T) / th.Rth) / th.mass
    end
    A = zeros(2E, 2E); rhs = zeros(2E)
    A[1:E, :] = P.r.K * P.Mτ
    rhs[1:E] = -(P.r.K * (P.Mω * a + ds))
    for (k, p) in enumerate(P.model.parts)
        il, io, coef, wl, c = loss_layout(P, k, p)
        wr = ω[wl] - ω[c]
        eta, slope = eta_mode(p, P.model.thermal, T, m)
        L, dLt, dLw, dLe = lossd(τ[il], wr, eta, p.pth)
        A[E + k, il] += 1 - dLt
        A[E + k, io] += coef
        rhs[E + k] = dLw * (a[wl] - a[c]) + dLe * slope * Tdot
    end
    dX[1:N] = a
    dX[N+1:N+2E] = A \ rhs
    if P.thermal
        dX[end] = Tdot
    end
end

const C = (1/5, 3/10, 4/5, 8/9, 1.0)
const A2 = 1/5
const A3 = (3/40, 9/40)
const A4 = (44/45, -56/15, 32/9)
const A5 = (19372/6561, -25360/2187, 64448/6561, -212/729)
const A6 = (9017/3168, -355/33, 46732/5247, 49/176, -5103/18656)
const B = (35/384, 0.0, 500/1113, 125/192, -2187/6784, 11/84)
const EC = (71/57600, 0.0, -71/16695, 71/1920, -17253/339200, 22/525, -1/40)

# formulation ∈ (:reduced, :aug7, :aug6)
function solve(name, form, rtol)
    P = Prob(name)
    ref = load(joinpath(DATA, "planetary_reference_$name.csv"))
    N = P.N; E = P.E
    th = P.model.thermal
    T0 = P.thermal ? th.T0 : 300.0
    m = P.thermal ? searchsortedlast(th.tlu, T0) : 0
    τ0 = solve_tau(P, zeros(N), T0, 0.0, m, zeros(2E))
    cache = Ref(τ0)
    if form == :reduced
        y = P.thermal ? vcat(zeros(N), T0) : zeros(N)
        f! = (dx, x, t) -> rhs_reduced!(dx, x, t, P, m, cache)
    else
        y = P.thermal ? vcat(zeros(N), τ0, T0) : vcat(zeros(N), τ0)
        f! = (dx, x, t) -> rhs_aug!(dx, x, t, P, m)
    end
    project!(x, t) = if form != :reduced
        x[N+1:N+2E] = solve_tau(P, x[1:N], P.thermal ? x[end] : 300.0, t, m, x[N+1:N+2E])
    end
    atol = 1e-3 * rtol
    M = length(y)
    k = [zeros(M) for _ in 1:7]
    CALLS[] = 0
    t = 0.0
    f!(k[1], y, t)
    h = 1e-4; facold = 1e-4; rejected = false
    steps = 0; fails = 0; events = 0
    out = copy(ref)
    columns = [P.r.index[e.node] for e in P.model.ext]
    rec = 2
    ys = similar(y); ynew = similar(y)
    function trial(hh)
        ys .= y .+ hh .* A2 .* k[1]; f!(k[2], ys, t + C[1] * hh)
        ys .= y .+ hh .* (A3[1] .* k[1] .+ A3[2] .* k[2]); f!(k[3], ys, t + C[2] * hh)
        ys .= y .+ hh .* (A4[1] .* k[1] .+ A4[2] .* k[2] .+ A4[3] .* k[3]); f!(k[4], ys, t + C[3] * hh)
        ys .= y .+ hh .* (A5[1] .* k[1] .+ A5[2] .* k[2] .+ A5[3] .* k[3] .+ A5[4] .* k[4]); f!(k[5], ys, t + C[4] * hh)
        ys .= y .+ hh .* (A6[1] .* k[1] .+ A6[2] .* k[2] .+ A6[3] .* k[3] .+ A6[4] .* k[4] .+ A6[5] .* k[5]); f!(k[6], ys, t + hh)
        ynew .= y .+ hh .* (B[1] .* k[1] .+ B[3] .* k[3] .+ B[4] .* k[4] .+ B[5] .* k[5] .+ B[6] .* k[6])
        if form == :aug6
            project!(ynew, t + hh)
        end
        f!(k[7], ynew, t + hh)
        err = 0.0
        for i in 1:M
            d = hh * (EC[1] * k[1][i] + EC[3] * k[3][i] + EC[4] * k[4][i] + EC[5] * k[5][i] + EC[6] * k[6][i] + EC[7] * k[7][i])
            sc = atol + rtol * max(abs(y[i]), abs(ynew[i]))
            err += (d / sc)^2
        end
        return sqrt(err / M)
    end
    guard_index(x) = P.thermal ? x[N + 1 + (form == :reduced ? 0 : 2E) - 1 + 1] : 0.0
    Tof(x) = P.thermal ? x[end] : 0.0
    beta = 0.04; expo = 0.2 - 0.75beta
    while t < 4.0 - 1e-12
        stop = ref[rec, 1]
        hh = h; land = false
        if t + 1.01hh > stop
            hh = stop - t; land = true
        end
        err = trial(hh)
        ef = err^expo
        if err > 1
            fails += 1; rejected = true
            h = hh / min(5.0, ef / 0.9)
            continue
        end
        # 표 경계 교차: 할선으로 걸음을 줄여 경계에 맞춘다.
        if P.thermal
            Tn = Tof(ynew); To = Tof(y)
            L = length(th.tlu)
            lower = m >= 1 ? th.tlu[m] : -Inf
            upper = m < L ? th.tlu[m + 1] : Inf
            if Tn > upper || Tn < lower
                bound = Tn > upper ? upper : lower
                ha = 0.0; ga = To - bound; hb = hh; gb = Tn - bound
                for it in 1:30
                    hc = hb - gb * (hb - ha) / (gb - ga)
                    trial(hc)
                    gc = Tof(ynew) - bound
                    ha, ga = hb, gb
                    hb, gb = hc, gc
                    if abs(gc) <= 1e-12 * abs(bound)
                        break
                    end
                end
                hh = hb
                land = true
                events += 1
                m = Tn > upper ? m + 1 : m - 1
                steps += 1
                t += hh
                y .= ynew
                if form != :reduced
                    project!(y, t)
                end
                f!(k[1], y, t)
                if abs(t - stop) <= 1e-12
                    out[rec, 2:1 + length(columns)] .= y[columns]
                    if P.thermal; out[rec, end] = y[end]; end
                    rec += 1
                end
                continue
            end
        end
        fac = clamp(ef / facold^beta / 0.9, 0.1, 5.0)
        hnew = hh / fac
        if rejected
            hnew = min(hnew, hh)
        end
        rejected = false
        facold = max(err, 1e-4)
        steps += 1
        t = land ? stop : t + hh
        y .= ynew
        if form == :aug7
            project!(y, t)
            f!(k[1], y, t)
        else
            k[1] .= k[7]
        end
        h = land ? h : hnew
        if land
            out[rec, 2:1 + length(columns)] .= y[columns]
            if P.thermal; out[rec, end] = y[end]; end
            rec += 1
        end
    end
    return -log10(rel(ref, out)), steps, fails, CALLS[], events
end

name = ARGS[1]
for rtol in (1e-6, 1e-8, 1e-9, 1e-10, 1e-11, 1e-12)
    @printf("%s rtol %.0e", name, rtol)
    for form in (:reduced, :aug7, :aug6)
        scd, st, fl, ca, ev = solve(name, form, rtol)
        @printf(" | %s scd %5.2f st %4d calls %5d ev %d", form, scd, st, ca, ev)
    end
    println()
end
