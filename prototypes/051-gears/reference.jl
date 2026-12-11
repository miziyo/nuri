# 051 독립 기준해: 회로망을 쓰지 않고 마디 속도 v (모든 마디)와 온도 T로 줄인 상미분방정식을 푼다.
# 매 우변 계산에서 미지수 z = [가속도 a (마디마다); 부품마다 (t_L, λ)]를 Newton으로 구한다.
#   마디 n: J_n a_n + Σ (부품으로 흘러드는 흐름) + b_n v_n = bias + amp sin(w t)
#   부품마다: Σ kin_i a_i = 0 (운동학 제약의 시간 미분), t_L c(x) − λ kin_L = 0 (손실 식)
# 적분: NuriODE DormandPrince rtol 1e-13, atol 1e-15. 기록 간격마다 새로 시작하고, 온도가 표 점을 지나면
# 그 시각을 이분법으로 찾아 새로 시작한다 (050 reference.jl과 같은 방식).
# 실행: julia --project=<저장소> reference.jl <출력 폴더> [rtol] [모델 이름...]
using NuriODE, Printf, LinearAlgebra
include(joinpath(@__DIR__, "models.jl"))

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
eff_at(e::Float64, tlu, T) = e
eff_at(e::Vector{Float64}, tlu, T) = table_eff(tlu, e, T)

# c(x) = η_d (1 + tanh x)/2 + (1/η_r)(1 − tanh x)/2 와 dc/dx.
function loss_coefficient(x, ed, er)
    th = tanh(x)
    c = ed * (1 + th) / 2 + (1 / er) * (1 - th) / 2
    dc = (ed - 1 / er) / 2 * (1 - th^2)
    return c, dc
end

struct Reduced
    model::Model
    names::Vector{String}
    index::Dict{String, Int}
    J::Vector{Float64}
    b::Vector{Float64}
    ext::Vector{Union{Nothing, Ext}}
    z::Vector{Float64}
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
    return Reduced(model, names, index, J, b, ext, zeros(N + 2length(model.parts)))
end

function solve_z!(r::Reduced, v, T, t)
    model = r.model
    N = length(r.names)
    E = length(model.parts)
    M = N + 2E
    z = r.z
    F = zeros(M)
    A = zeros(M, M)
    heat = 0.0
    previous_step = Inf
    tlu = model.thermal === nothing ? Float64[] : model.thermal.tlu
    for iteration in 1:80
        fill!(F, 0.0)
        fill!(A, 0.0)
        heat = 0.0
        for n in 1:N
            F[n] += r.J[n] * z[n] + r.b[n] * v[n]
            A[n, n] += r.J[n]
            e = r.ext[n]
            if e !== nothing
                F[n] -= e.bias + e.amp * sin(e.w * t)
            end
        end
        for (k, p) in enumerate(model.parts)
            nd = [r.index[nm] for nm in p.nodes]
            iL = N + 2k - 1
            iλ = N + 2k
            tL = z[iL]
            λ = z[iλ]
            # 맞물림 흐름 (포트별 값과 z에 대한 계수)
            mesh_flow = zeros(length(nd))
            mesh_dL = zeros(length(nd))
            mesh_dλ = zeros(length(nd))
            mesh_flow[p.L] = tL
            mesh_dL[p.L] = 1.0
            for j in p.transmit
                mesh_flow[j] = λ * p.kin[j]
                mesh_dλ[j] = p.kin[j]
            end
            if p.balance !== nothing
                bport, list = p.balance
                mesh_flow[bport] = -sum(mesh_flow[j] for j in list)
                mesh_dL[bport] = -sum(mesh_dL[j] for j in list)
                mesh_dλ[bport] = -sum(mesh_dλ[j] for j in list)
            end
            for (i, n) in enumerate(nd)
                F[n] += mesh_flow[i]
                A[n, iL] += mesh_dL[i]
                A[n, iλ] += mesh_dλ[i]
            end
            for (i, j, mu) in p.viscous
                vi = v[nd[i]]
                vj = j == 0 ? 0.0 : v[nd[j]]
                F[nd[i]] += mu * (vi - vj)
                if j != 0
                    F[nd[j]] -= mu * (vi - vj)
                end
                heat += mu * (vi - vj)^2
            end
            # 운동학 제약의 시간 미분
            for (i, n) in enumerate(nd)
                F[iL] += p.kin[i] * z[n]
                A[iL, n] += p.kin[i]
            end
            # 손실 식
            vrel = v[nd[p.L]] - (p.ref == 0 ? 0.0 : v[nd[p.ref]])
            # 맞물림 열 = (t_L − 이상 흐름) × 손실 식 속도 (링 회전 Cycloidal에서는 전체 동력과 다르다, notes.md 5절)
            heat += (tL - λ * p.kin[p.L]) * vrel
            ed = eff_at(p.eta_d, tlu, T)
            er = eff_at(p.eta_r, tlu, T)
            if ed == 1.0 && er == 1.0
                F[iλ] += tL - λ * p.kin[p.L]
                A[iλ, iL] += 1.0
                A[iλ, iλ] -= p.kin[p.L]
            else
                x = 4 * tL * vrel / p.pth
                c, dc = loss_coefficient(x, ed, er)
                F[iλ] += tL * c - λ * p.kin[p.L]
                A[iλ, iL] += c + tL * dc * 4 * vrel / p.pth
                A[iλ, iλ] -= p.kin[p.L]
            end
        end
        dz = A \ F
        z .-= dz
        step = maximum(abs, dz)
        if step <= 1e-15 * max(1.0, maximum(abs, z)) || (iteration > 3 && step >= 0.5 * previous_step)
            break
        end
        previous_step = step
        if iteration == 80
            error("Newton did not converge at t = $t")
        end
    end
    return z, heat
end

function rhs!(dx, x, t, r::Reduced)
    N = length(r.names)
    v = view(x, 1:N)
    th = r.model.thermal
    T = th === nothing ? 300.0 : x[N + 1]
    z, heat = solve_z!(r, v, T, t)
    dx[1:N] .= z[1:N]
    if th !== nothing
        dx[N + 1] = (heat + (th.Tamb - T) / th.Rth) / th.mass
    end
    return nothing
end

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

function write_reference(folder, name, out)
    model = build_model(name)
    header = "t_s," * join(["w_" * lowercase(e.node) for e in model.ext], ",") * (model.thermal === nothing ? "" : ",temperature_k")
    open(joinpath(folder, "gears_reference_$name.csv"), "w") do io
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
        elapsed = @elapsed out = reference_solution(name; rtol)
        write_reference(folder, name, out)
        @printf("%s %.1f s, end %s, range T %s\n", name, elapsed, join([@sprintf("%.6g", v) for v in out[end, 2:end]], " "),
            size(out, 2) > 1 ? @sprintf("%.4g..%.4g", minimum(out[:, end]), maximum(out[:, end])) : "")
    end
end
