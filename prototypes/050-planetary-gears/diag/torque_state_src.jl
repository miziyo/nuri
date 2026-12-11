# 050 진단 (임시): 맞물림 토크 τ를 상태에 넣은 지수 줄인 ODE (Simscape 상태 목록과 같은 꼴)를
# ode45 걸음 격자에 강제해 적분하고 scd를 구한다. 열 모델은 다루지 않는다.
#   X = [ω (N); τ (2E)],  ω̇ = a(ω, τ, t)  (마디 식에서 바로 구함, a는 ω, τ에 선형)
#   τ̇: K ȧ = 0 (운동학 제약의 두 번 미분)과 G_τ τ̇ + G_ω ω̇ = 0 (손실 식의 미분)을 푼다.
include(joinpath(@__DIR__, "..", "reference.jl"))
include(joinpath(@__DIR__, "..", "cmp.jl"))
const DATA = joinpath(@__DIR__, "..", "..", "..", "benchmarks", "data")

# 부품 k의 손실 식 G_k = t_l − (다른 토크 항) − Trq(t_l, w_r)의 τ, ω 편미분 (해석식).
function loss_row(r, k, p, τ, ω)
    N = length(r.names)
    c, x, y = (r.index[nm] for nm in p.nodes)
    tx = τ[2k - 1]
    ty = τ[2k]
    g = p.ratio
    eta = p.eff
    if p.kind == :RP
        tl = tx; wr = ω[x] - ω[c]; il = 2k - 1; other = 2k; other_coef = 1 / g; wpos = x
    else
        tl = ty; wr = ω[y] - ω[c]; il = 2k; other = 2k - 1; other_coef = -1 / g; wpos = y
    end
    xarg = 4 * tl * wr / p.pth
    th = tanh(xarg)
    dk_dx = (1 - eta^2) / (2eta) * (1 - th^2)
    kval = ((1 - eta^2) * th + 2eta - eta^2 - 1) / (2eta)
    dL_dt = kval + tl * dk_dx * 4 * wr / p.pth
    dL_dw = tl * dk_dx * 4 * tl / p.pth
    Gτ = zeros(2length(r.model.parts))
    Gτ[il] = 1 - dL_dt
    Gτ[other] = other_coef
    Gω = zeros(N)
    Gω[wpos] -= dL_dw
    Gω[c] += dL_dw
    return Gτ, Gω
end

# 마디 가속도 a = M_ω ω + M_τ τ + s(t)
function accel_maps(r)
    N = length(r.names)
    E = length(r.model.parts)
    Mω = zeros(N, N)
    Mτ = zeros(N, 2E)
    for n in 1:N
        Mω[n, n] -= r.b[n]
    end
    for (k, p) in enumerate(r.model.parts)
        c, x, y = (r.index[nm] for nm in p.nodes)
        Mτ[x, 2k - 1] -= 1; Mτ[y, 2k] -= 1
        Mτ[c, 2k - 1] += 1; Mτ[c, 2k] += 1
        damped = p.kind == :SP ? y : (p.kind == :RP ? x : y)
        Mω[damped, damped] -= p.mu; Mω[damped, c] += p.mu
        Mω[c, damped] += p.mu; Mω[c, c] -= p.mu
    end
    for n in 1:N
        Mω[n, :] ./= r.J[n]
        Mτ[n, :] ./= r.J[n]
    end
    return Mω, Mτ
end

function forcing(r, t)
    N = length(r.names)
    s = zeros(N); ds = zeros(N)
    for n in 1:N
        e = r.ext[n]
        if e !== nothing
            s[n] = (e.bias + e.amp * sin(e.w * t)) / r.J[n]
            ds[n] = e.amp * e.w * cos(e.w * t) / r.J[n]
        end
    end
    return s, ds
end

function augmented_rhs_old!(dX, X, t, r, Mω, Mτ)
    N = length(r.names)
    E = length(r.model.parts)
    ω = X[1:N]
    τ = X[N+1:end]
    s, ds = forcing(r, t)
    a = Mω * ω + Mτ * τ + s
    # τ̇ 식: K (Mω a + Mτ τ̇ + ds) = 0 (E개),  Gτ τ̇ + Gω a = 0 (E개)
    A = zeros(2E, 2E)
    rhs = zeros(2E)
    A[1:E, :] = r.K * Mτ
    rhs[1:E] = -(r.K * (Mω * a + ds))
    for (k, p) in enumerate(r.model.parts)
        Gτ, Gω = loss_row(r, k, p, τ, ω)
        A[E + k, :] = Gτ
        rhs[E + k] = -dot(Gω, a)
    end
    dX[1:N] = a
    dX[N+1:end] = A \ rhs
    return nothing
end

const SOURCE_STATES = get(ENV, "SOURCE_STATES", "1") == "1"
# 입력 토크도 상태 σ (= s(t), 가속도 단위)로 적분한다 (Simscape의 SrcX.t 상태).
function augmented_rhs!(dX, X, t, r, Mω, Mτ)
    N = length(r.names)
    E = length(r.model.parts)
    ω = X[1:N]
    τ = X[N+1:N+2*E]
    s, ds = forcing(r, t)
    if SOURCE_STATES
        s = X[N+2*E+1:end]
    end
    a = Mω * ω + Mτ * τ + s
    A = zeros(2E, 2E)
    rhs = zeros(2E)
    A[1:E, :] = r.K * Mτ
    rhs[1:E] = -(r.K * (Mω * a + ds))
    for (k, p) in enumerate(r.model.parts)
        Gτ, Gω = loss_row(r, k, p, τ, ω)
        A[E + k, :] = Gτ
        rhs[E + k] = -dot(Gω, a)
    end
    dX[1:N] = a
    dX[N+1:N+2*E] = A \ rhs
    dX[N+2*E+1:end] = ds
    return nothing
end

name = ARGS[1]
grid = sort(unique(filter(>(0.0), [parse(Float64, strip(split(l, ",")[1])) for l in eachline(ARGS[2]) if !isempty(strip(l))])))
ref = load(joinpath(DATA, "planetary_reference_$name.csv"))
model = build_model(name)
r = Reduced(model)
N = length(r.names)
E = length(model.parts)
any(==(0.0), r.J) && error("massless node")
Mω, Mτ = accel_maps(r)
# 처음 토크: 처음 ω에서 줄인 식의 z를 쓴다.
ω0 = zeros(N)
z0, _ = solve_z!(r, ω0, 300.0, 0.0)
s0, _ = forcing(r, 0.0)
X = vcat(ω0, z0[N+1:end], s0)
columns = [r.index[e.node] for e in model.ext]
f!(dX, X, t) = augmented_rhs!(dX, X, t, r, Mω, Mτ)
# 고전 DP5 (5차 해)로 격자를 따라 걷고, 기록 시각은 격자에 들어 있다고 본다.
c2, c3, c4, c5 = 1/5, 3/10, 4/5, 8/9
a21 = 1/5
a31, a32 = 3/40, 9/40
a41, a42, a43 = 44/45, -56/15, 32/9
a51, a52, a53, a54 = 19372/6561, -25360/2187, 64448/6561, -212/729
a61, a62, a63, a64, a65 = 9017/3168, -355/33, 46732/5247, 49/176, -5103/18656
b1, b3, b4, b5, b6 = 35/384, 500/1113, 125/192, -2187/6784, 11/84
M = length(X)
k1 = zeros(M); k2 = zeros(M); k3 = zeros(M); k4 = zeros(M); k5 = zeros(M); k6 = zeros(M)
out = copy(ref)
t = 0.0
record = 2
drift = 0.0
for tn in grid
    h = tn - t
    f!(k1, X, t)
    f!(k2, X .+ h .* (a21 .* k1), t + c2 * h)
    f!(k3, X .+ h .* (a31 .* k1 .+ a32 .* k2), t + c3 * h)
    f!(k4, X .+ h .* (a41 .* k1 .+ a42 .* k2 .+ a43 .* k3), t + c4 * h)
    f!(k5, X .+ h .* (a51 .* k1 .+ a52 .* k2 .+ a53 .* k3 .+ a54 .* k4), t + c5 * h)
    f!(k6, X .+ h .* (a61 .* k1 .+ a62 .* k2 .+ a63 .* k3 .+ a64 .* k4 .+ a65 .* k5), t + h)
    global X = X .+ h .* (b1 .* k1 .+ b3 .* k3 .+ b4 .* k4 .+ b5 .* k5 .+ b6 .* k6)
    global t = tn
    if get(ENV, "PROJECT", "0") == "1"
        zp, _ = solve_z!(r, X[1:N], 300.0, t)
        X[N+1:N+2*E] .= zp[N+1:end]
    end
    while record <= size(ref, 1) && abs(ref[record, 1] - t) < 1e-12
        out[record, 2:1 + length(columns)] .= X[columns]
        z, _ = solve_z!(r, X[1:N], 300.0, t)
        global drift = max(drift, maximum(abs, X[N+1:N+2*E] .- z[N+1:end]))
        global record += 1
    end
end
@printf("%s torque-state ODE on %d-step grid: scd %.2f (records %d, max torque drift %.2e)\n", name, length(grid), -log10(rel(ref, out)), record - 1, drift)
