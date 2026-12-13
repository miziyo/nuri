# 051c 독립 기준해: Limited-Slip Differential. 회로망을 쓰지 않고 마디 속도로 줄인 상미분방정식을 푼다.
# 차동은 051 reference.jl과 같은 식 (매 우변에서 가속도와 부품마다 (t_L, λ)를 Newton으로 푼다).
# 클러치 (S1 = B, S2 = F, S = ω_S2 − ω_S1):
#   미끄럼 (c = ±1): S1에 τ = c s μ_k(q), S2에 −τ. q = c S (|S|) 또는 S (부호 있는 표).
#   잠김: 미지수 τ와 제약 a_S1 − a_S2 = 0.
# 사건 (기록 간격 안에서 이분법 60회로 시각을 찾고 새로 시작):
#   미끄럼에서 S가 0을 지남 -> 잠긴 상태로 τ를 풀어 |τ| ≤ s μ_s (경계 포함)면 잠김, τ > s μ_s면 c = +1, 그 밖 c = −1.
#   잠김에서 τ − s μ_s 또는 −s μ_s − τ가 0을 올라 지남 -> c = +1 또는 −1.
#   미끄럼에서 q가 표 점을 지남 -> 모드는 그대로, 새로 시작 (꺾임을 적분 걸음 안에 두지 않는다).
# 적분: NuriODE DormandPrince rtol 1e-13, atol 1e-15.
# 실행: julia --project=<저장소> reference.jl <출력 폴더> [모델 이름...]
include(joinpath(@__DIR__, "..", "051-gears", "reference.jl"))
include(joinpath(@__DIR__, "models.jl"))

struct LSDReduced
    r::Reduced
    m::LSDModel
    table::Table1D
    s1::Int
    s2::Int
end

function LSDReduced(m::LSDModel)
    r = Reduced(differential_model(m))
    return LSDReduced(r, m, clutch_table(m.clutch), r.index["S1"], r.index["S2"])
end

slip(L::LSDReduced, v) = v[L.s2] - v[L.s1]
table_speed(L::LSDReduced, v, c) = signed_table(L.m.clutch) ? slip(L, v) : c * slip(L, v)

# 051 solve_z!를 클러치 항과 함께 다시 쓴다. mode: +1, −1 미끄럼, 0 잠김. 반환 (z, τ).
function solve_lsd!(L::LSDReduced, v, t, mode)
    r = L.r
    model = r.model
    N = length(r.names)
    E = length(model.parts)
    M = N + 2E + (mode == 0 ? 1 : 0)
    if length(r.z) != M
        resize!(r.z, M)
        fill!(r.z, 0.0)
    end
    z = r.z
    tau_slip = 0.0
    if mode != 0
        tau_slip = mode * L.m.clutch.scale * evaluate_table(L.table, table_speed(L, v, mode))[1]
    end
    F = zeros(M)
    A = zeros(M, M)
    previous_step = Inf
    for iteration in 1:80
        fill!(F, 0.0)
        fill!(A, 0.0)
        for n in 1:N
            F[n] += r.J[n] * z[n] + r.b[n] * v[n]
            A[n, n] += r.J[n]
            e = r.ext[n]
            if e !== nothing
                F[n] -= e.bias + e.amp * sin(e.w * t)
            end
        end
        # 클러치: S1에서 부품으로 흐르는 흐름 −τ, S2에서 +τ.
        if mode == 0
            itau = M
            F[L.s1] -= z[itau]
            A[L.s1, itau] -= 1.0
            F[L.s2] += z[itau]
            A[L.s2, itau] += 1.0
            F[itau] = z[L.s1] - z[L.s2]
            A[itau, L.s1] = 1.0
            A[itau, L.s2] = -1.0
        else
            F[L.s1] -= tau_slip
            F[L.s2] += tau_slip
        end
        for (k, p) in enumerate(model.parts)
            nd = [r.index[nm] for nm in p.nodes]
            iL = N + 2k - 1
            iλ = N + 2k
            tL = z[iL]
            λ = z[iλ]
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
            end
            for (i, n) in enumerate(nd)
                F[iL] += p.kin[i] * z[n]
                A[iL, n] += p.kin[i]
            end
            vrel = v[nd[p.L]] - (p.ref == 0 ? 0.0 : v[nd[p.ref]])
            ed = p.eta_d
            er = p.eta_r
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
    tau = mode == 0 ? z[M] : tau_slip
    return z, tau
end

function lsd_rhs!(dx, x, t, L::LSDReduced, mode)
    N = length(L.r.names)
    z, _ = solve_lsd!(L, x, t, mode)
    dx[1:N] .= z[1:N]
    return nothing
end

# 모드의 사건 함수 값들 (부호가 바뀌면 사건). 미끄럼: [c S (0 지남은 양 -> 음), q − w_k ...], 잠김: [τ − tP, −tP − τ].
function event_values(L::LSDReduced, x, t, mode)
    c = L.m.clutch
    if mode == 0
        _, tau = solve_lsd!(L, x, t, 0)
        upper = c.scale * c.mu_static
        return [tau - upper, -upper - tau]
    end
    S = slip(L, x)
    q = table_speed(L, x, mode)
    values = [mode * S]
    for w in c.speeds
        if signed_table(c) || w > 0
            push!(values, q - w)
        end
    end
    return values
end

# 잠김 진입 또는 미끄럼 방향 결정 (S = 0인 점에서).
function mode_at_zero_slip(L::LSDReduced, x, t)
    _, tau = solve_lsd!(L, x, t, 0)
    upper = L.m.clutch.scale * L.m.clutch.mu_static
    if tau > upper
        return 1
    elseif tau < -upper
        return -1
    end
    return 0
end

function lsd_reference(name; rtol=1e-13, atol=1e-15, records=200)
    m = build_lsd(name)
    L = LSDReduced(m)
    N = length(L.r.names)
    x = zeros(N)
    # 처음 속도 0: 처음 잠김이든 아니든 미끄럼 0이므로 잠김 판정으로 시작한다 (Nuri의 자유 모드 정착과 같다).
    mode = mode_at_zero_slip(L, x, 0.0)
    columns = [L.r.index[e.node] for e in m.ext]
    out = zeros(records + 1, 1 + length(columns))
    out[1, 1] = 0.0
    out[1, 2:end] .= x[columns]
    method = DormandPrince(; relative_tolerance=rtol, absolute_tolerance=atol)
    advance(x, ta, tb, mode) = tb == ta ? copy(x) :
        solve_ode(ODEProblem((dx, x, t) -> lsd_rhs!(dx, x, t, L, mode), copy(x), (ta, tb)), method).x[:, end]
    dt = m.t_end / records
    events = 0
    for k in 1:records
        t0 = (k - 1) * dt
        t1 = k * dt
        ta_seg = t0
        xa = x
        while true
            xb = advance(xa, ta_seg, t1, mode)
            g0 = event_values(L, xa, ta_seg, mode)
            g1 = event_values(L, xb, t1, mode)
            # 처음 값이 0 (사건 직후)인 함수는 다음 구간부터 본다.
            crossing = [i for i in eachindex(g0) if (g0[i] > 0 && g1[i] <= 0 && i == 1 && mode != 0) ||
                (mode == 0 && g0[i] < 0 && g1[i] >= 0) || (mode != 0 && i > 1 && g0[i] * g1[i] < 0)]
            if isempty(crossing)
                x = xb
                break
            end
            # 가장 이른 사건을 이분법으로 찾는다.
            lo = ta_seg
            hi = t1
            for _ in 1:60
                mid = (lo + hi) / 2
                xm = advance(xa, ta_seg, mid, mode)
                gm = event_values(L, xm, mid, mode)
                hit = any(i -> (i == 1 && mode != 0 && gm[i] <= 0) || (mode == 0 && gm[i] >= 0) ||
                    (mode != 0 && i > 1 && g0[i] * gm[i] < 0), crossing)
                if hit
                    hi = mid
                else
                    lo = mid
                end
            end
            xe = advance(xa, ta_seg, hi, mode)
            ge = event_values(L, xe, hi, mode)
            events += 1
            if mode != 0 && ge[1] <= 0
                # 미끄럼 0: 잠긴 속도로 맞춘다 (S1, S2를 같게: 바뀌는 양은 반올림 수준).
                mode = mode_at_zero_slip(L, xe, hi)
            elseif mode == 0
                _, tau = solve_lsd!(L, xe, hi, 0)
                mode = tau > 0 ? 1 : -1
            end
            if get(ENV, "LSD_TRACE", "0") == "1"
                @printf("event t=%.12f S=%.3e new mode %d g=%s\n", hi, slip(L, xe), mode, string(round.(ge; sigdigits=4)))
            end
            # 표 점 지남은 모드 그대로 새로 시작.
            xa = xe
            ta_seg = hi
        end
        out[k + 1, 1] = t1
        out[k + 1, 2:end] .= x[columns]
    end
    return out, events
end

function write_lsd_reference(folder, name, out)
    m = build_lsd(name)
    header = "t_s," * join(["w_" * lowercase(e.node) for e in m.ext], ",")
    open(joinpath(folder, "lsd_reference_$name.csv"), "w") do io
        println(io, header)
        for k in axes(out, 1)
            println(io, join([@sprintf("%.17g", v) for v in out[k, :]], ","))
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    folder = ARGS[1]
    names = length(ARGS) >= 2 ? ARGS[2:end] : LSD_NAMES
    for name in names
        elapsed = @elapsed (out, events) = lsd_reference(name)
        write_lsd_reference(folder, name, out)
        @printf("%s %.1f s, events %d, end %s\n", name, elapsed, events, join([@sprintf("%.6g", v) for v in out[end, 2:end]], " "))
    end
end
