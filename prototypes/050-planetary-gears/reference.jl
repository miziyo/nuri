# 050 독립 기준해: 회로망을 쓰지 않고 마디 각속도 ω (모든 마디)와 온도 T로 줄인 상미분방정식을 푼다.
# 매 우변 계산에서 미지수 z = [가속도 a (마디마다); 부품마다 맞물림 토크 2개]를 Newton으로 구한다.
#   마디 n: J_n a_n + Σ (부품으로 흘러드는 토크) + Σ (점성 토크) = τ_ext,n − b_n ω_n
#   부품마다: 운동학 제약의 시간 미분 (a에 선형) 1개, 손실 토크 식 (맞물림 토크에 비선형) 1개
# 운동학 제약이 선형이라서 Runge-Kutta 적분은 K ω = 0을 반올림 수준으로 지킨다.
# 적분: NuriODE DormandPrince rtol 1e-13, atol 1e-15 (일반 ODE 적분기만 쓴다). 기록 간격 0.02 s마다 새로 시작한다.
# 실행: julia --project=<저장소> reference.jl <출력 폴더> [rtol]
using NuriODE, Printf, LinearAlgebra
include(joinpath(@__DIR__, "models.jl"))

# 손실 토크 Trq(t, w) = t/(2η)((1 − η²) tanh(4 t w/p) + 2η − η² − 1)와 ∂Trq/∂t.
function loss(t, w, eta, p)
    x = 4 * t * w / p
    th = tanh(x)
    k = ((1 - eta^2) * th + 2eta - eta^2 - 1) / (2eta)
    dk = (1 - eta^2) / (2eta) * (1 - th^2) * 4 * w / p
    return t * k, k + t * dk
end

function table_eff(tlu, values, T)
    if T <= tlu[1]
        return values[1]
    elseif T >= tlu[end]
        return values[end]
    end
    i = searchsortedlast(tlu, T)
    s = (T - tlu[i]) / (tlu[i + 1] - tlu[i])
    return values[i] + s * (values[i + 1] - values[i])
end

struct Reduced
    model::Model
    names::Vector{String}
    index::Dict{String, Int}
    J::Vector{Float64}
    b::Vector{Float64}
    ext::Vector{Union{Nothing, Ext}}
    K::Matrix{Float64}    # 운동학 제약 행렬 (부품 × 마디)
    z::Vector{Float64}    # 마지막 Newton 해 (다음 시작값)
end

function Reduced(model::Model)
    names = String[]
    for p in model.parts, n in p.nodes
        n in names || push!(names, n)
    end
    index = Dict(n => i for (i, n) in enumerate(names))
    N = length(names)
    J = zeros(N)
    b = zeros(N)
    ext = Union{Nothing, Ext}[nothing for _ in 1:N]
    for e in model.ext
        J[index[e.node]] += e.J
        b[index[e.node]] += e.b
        ext[index[e.node]] = e
    end
    for (n, v) in model.inertia
        J[index[n]] += v
    end
    E = length(model.parts)
    K = zeros(E, N)
    for (k, p) in enumerate(model.parts)
        c, x, y = (index[n] for n in p.nodes)
        g = p.ratio
        if p.kind == :SP      # ω_S + g ω_P − (1 + g) ω_C = 0
            K[k, y] += 1; K[k, x] += g; K[k, c] -= 1 + g
        elseif p.kind == :RP  # g ω_R − ω_P − (g − 1) ω_C = 0
            K[k, y] += g; K[k, x] -= 1; K[k, c] -= g - 1
        else                  # ω_Po + ω_Pi/r − (1 + r)/r ω_C = 0  (x = Po, y = Pi)
            K[k, x] += 1; K[k, y] += 1 / g; K[k, c] -= (1 + g) / g
        end
    end
    return Reduced(model, names, index, J, b, ext, K, zeros(N + 2E))
end

# 부품 k의 손실 식에서 "손실 쪽" 토크와 상대 각속도: SP (t_S, ω_S − ω_C), RP (t_P, ω_P − ω_C), PP (t_Pi, ω_Pi − ω_C).
# 맞물림 토크 미지수: 부품마다 (t_X, t_Y) = SP (t_P, t_S), RP (t_P, t_R), PP (t_Po, t_Pi). t_C = −t_X − t_Y.
# z를 구하고 (a, 열 발생 [W])를 돌려준다.
function solve_z!(r::Reduced, ω, T, t)
    model = r.model
    N = length(r.names)
    E = length(model.parts)
    M = N + 2E
    z = r.z
    F = zeros(M)
    A = zeros(M, M)
    heat = 0.0
    previous_step = Inf
    for iteration in 1:60
        fill!(F, 0.0)
        fill!(A, 0.0)
        heat = 0.0
        # 마디 식
        for n in 1:N
            F[n] += r.J[n] * z[n] + r.b[n] * ω[n]
            A[n, n] += r.J[n]
            e = r.ext[n]
            if e !== nothing
                F[n] -= e.bias + e.amp * sin(e.w * t)
            end
        end
        for (k, p) in enumerate(model.parts)
            c, x, y = (r.index[nm] for nm in p.nodes)
            ix = N + 2k - 1
            iy = N + 2k
            tx = z[ix]
            ty = z[iy]
            # 부품으로 흘러드는 토크: X에 t_X, Y에 t_Y, C에 −t_X − t_Y
            F[x] += tx; A[x, ix] += 1
            F[y] += ty; A[y, iy] += 1
            F[c] -= tx + ty; A[c, ix] -= 1; A[c, iy] -= 1
            # 점성 (SP: S−C, RP: P−C, PP: Pi−C)
            damped = p.kind == :SP ? y : (p.kind == :RP ? x : y)
            wd = ω[damped] - ω[c]
            F[damped] += p.mu * wd
            F[c] -= p.mu * wd
            heat += p.mu * wd^2
            # 운동학 제약의 시간 미분
            row = N + 2k - 1
            for n in 1:N
                F[row] += r.K[k, n] * z[n]
                A[row, n] += r.K[k, n]
            end
            # 손실 식
            row = N + 2k
            eta = p.eff isa Float64 ? p.eff : table_eff(model.thermal.tlu, p.eff, T)
            g = p.ratio
            if p.kind == :SP      # t_S − t_P/g − Trq(t_S, ω_S − ω_C) = 0
                wr = ω[y] - ω[c]
                L, dL = eta == 1.0 ? (0.0, 0.0) : loss(ty, wr, eta, p.pth)
                F[row] += ty - tx / g - L
                A[row, iy] += 1 - dL; A[row, ix] -= 1 / g
            elseif p.kind == :RP  # t_P + t_R/g − Trq(t_P, ω_P − ω_C) = 0
                wr = ω[x] - ω[c]
                L, dL = eta == 1.0 ? (0.0, 0.0) : loss(tx, wr, eta, p.pth)
                F[row] += tx + ty / g - L
                A[row, ix] += 1 - dL; A[row, iy] += 1 / g
            else                  # t_Pi − t_Po/r − Trq(t_Pi, ω_Pi − ω_C) = 0
                wr = ω[y] - ω[c]
                L, dL = eta == 1.0 ? (0.0, 0.0) : loss(ty, wr, eta, p.pth)
                F[row] += ty - tx / g - L
                A[row, iy] += 1 - dL; A[row, ix] -= 1 / g
            end
            heat += L * wr
        end
        dz = A \ F
        z .-= dz
        step = maximum(abs, dz)
        # 반올림 수준에 닿으면 멈춘다: 매우 작거나, 3회 이후 더 줄지 않을 때.
        if step <= 1e-15 * max(1.0, maximum(abs, z)) || (iteration > 3 && step >= 0.5 * previous_step)
            break
        end
        previous_step = step
        if iteration == 60
            error("Newton did not converge at t = $t")
        end
    end
    return z, heat
end

function rhs!(dx, x, t, r::Reduced)
    N = length(r.names)
    ω = view(x, 1:N)
    th = r.model.thermal
    T = th === nothing ? 300.0 : x[N + 1]
    z, heat = solve_z!(r, ω, T, t)
    dx[1:N] .= z[1:N]
    if th !== nothing
        dx[N + 1] = (heat + (th.Tamb - T) / th.Rth) / th.mass
    end
    return nothing
end

# 기록 시각 201개의 [t, ω_ext..., (T)] 행렬을 돌려준다.
function reference_solution(name; rtol=1e-13, atol=1e-15, records=200, t_end=4.0)
    model = build_model(name)
    r = Reduced(model)
    N = length(r.names)
    x = zeros(N + (model.thermal === nothing ? 0 : 1))
    if model.thermal !== nothing
        x[N + 1] = model.thermal.T0
    end
    columns = [r.index[e.node] for e in model.ext]
    out = zeros(records + 1, 1 + length(columns) + (model.thermal === nothing ? 0 : 1))
    function record!(k, t, x)
        out[k, 1] = t
        out[k, 2:1 + length(columns)] .= x[columns]
        if model.thermal !== nothing
            out[k, end] = x[N + 1]
        end
    end
    record!(1, 0.0, x)
    method = DormandPrince(; relative_tolerance=rtol, absolute_tolerance=atol)
    advance(x, ta, tb) = solve_ode(ODEProblem((dx, x, t) -> rhs!(dx, x, t, r), copy(x), (ta, tb)), method).x[:, end]
    dt = t_end / records
    for k in 1:records
        t0 = (k - 1) * dt
        t1 = k * dt
        x1 = advance(x, t0, t1)
        # 온도가 효율표의 점을 지나면 (η(T)의 꺾임) 그 시각을 이분법으로 찾아 거기서 적분을 다시 시작한다.
        if model.thermal !== nothing
            for Tk in model.thermal.tlu
                if (x[N + 1] - Tk) * (x1[N + 1] - Tk) < 0
                    ta = t0
                    tb = t1
                    for _ in 1:60
                        tm = (ta + tb) / 2
                        xm = advance(x, t0, tm)
                        if (x[N + 1] - Tk) * (xm[N + 1] - Tk) < 0
                            tb = tm
                        else
                            ta = tm
                        end
                    end
                    x_cross = advance(x, t0, tb)
                    x1 = advance(x_cross, tb, t1)
                end
            end
        end
        x = x1
        record!(k + 1, t1, x)
    end
    return out
end

if abspath(PROGRAM_FILE) == @__FILE__
    folder = ARGS[1]
    rtol = length(ARGS) >= 2 ? parse(Float64, ARGS[2]) : 1e-13
    for name in MODEL_NAMES
        elapsed = @elapsed out = reference_solution(name; rtol)
        model = build_model(name)
        header = "t_s," * join(["w_" * lowercase(e.node) for e in model.ext], ",") * (model.thermal === nothing ? "" : ",temperature_k")
        open(joinpath(folder, "planetary_reference_$name.csv"), "w") do io
            println(io, header)
            for k in axes(out, 1)
                println(io, join([@sprintf("%.17g", v) for v in out[k, :]], ","))
            end
        end
        @printf("%s %.1f s, end %s\n", name, elapsed, join([@sprintf("%.6g", v) for v in out[end, 2:end]], " "))
    end
end
