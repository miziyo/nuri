# E2 기준해: 닫힌 꼴과 BigFloat 이분법 (사건 시각).
BIGPI = big(pi)
function bisect(f, a, b)
    fa = f(a)
    for _ in 1:200
        m = (a + b) / 2
        fm = f(m)
        if sign(fm) == sign(fa)
            a = m
            fa = fm
        else
            b = m
        end
    end
    return (a + b) / 2
end

# 포화 적분기 (I = 2 cos 2πt, 한계 [−0.2, 0.25], x0 0, t = 0.4123에서 x = 0, 자유 모드).
# 자유: x = x_s + (sin 2πt − sin 2πt_s)/π. 위 포화는 x = 0.25 (I > 0)에서 시작해 I < 0 (cos의 하강 0, t = 0.25 + k)에서 끝,
# 아래 포화는 x = −0.2 (I < 0)에서 시작해 I > 0 (t = 0.75 + k)에서 끝.
function saturated_integrator_pieces(stop)
    upper = B(0.25); lower = B(-0.2); reset_s = B(0.4123)
    pieces = Tuple{BigFloat, BigFloat, Int, BigFloat}[]   # (시작, 끝, 모드, 시작 x)
    t = big(0); x = big(0); mode = 0
    free(ts, xs, s) = xs + (sin(2BIGPI * s) - sin(2BIGPI * ts)) / BIGPI
    while t < stop
        if mode == 0
            # 다음 사건: 한계 도달 또는 재설정 (아직 지나지 않았으면).
            candidates = BigFloat[]
            h = big(1) / 4000
            s = t + h
            hit = nothing
            while s <= stop + h
                if t < reset_s && s >= reset_s
                    hit = (reset_s, :reset)
                    break
                end
                if free(t, x, s) > upper
                    hit = (bisect(r -> free(t, x, r) - upper, s - h, s), :upper)
                    break
                elseif free(t, x, s) < lower
                    hit = (bisect(r -> free(t, x, r) - lower, s - h, s), :lower)
                    break
                end
                s += h
            end
            if hit === nothing
                push!(pieces, (t, stop, 0, x))
                break
            end
            te, kind = hit
            push!(pieces, (t, te, 0, x))
            if kind == :reset
                t, x, mode = te, big(0), 0
            elseif kind == :upper
                t, x, mode = te, upper, 1
            else
                t, x, mode = te, lower, -1
            end
        else
            # 포화 끝: 위는 t = 0.25 + k, 아래는 0.75 + k (그 전에 재설정이 오면 재설정).
            base = mode == 1 ? B(0.25) : B(0.75)
            te = base + ceil(t - base + big(1) / 10^30)
            if t < reset_s && reset_s < te
                push!(pieces, (t, reset_s, mode, x))
                t, x, mode = reset_s, big(0), 0
            else
                push!(pieces, (t, min(te, stop), mode, x))
                t, mode = te, 0
            end
        end
    end
    return pieces
end

function saturated_integrator_value(pieces, t)
    for (start, finish, mode, x) in pieces
        if t >= start && t < finish || (t == finish && finish == pieces[end][2])
            if mode != 0
                return x
            end
            return x + (sin(2BIGPI * t) - sin(2BIGPI * start)) / BIGPI
        end
    end
    error("no piece for $t")
end

function reference_e2()
    stop = B(STOP_S["E2"])
    w = 2BIGPI
    # sh1: trig = sin(6πt + 0.5)의 상승 0: t_m = (2πm − 0.5)/(6π).
    rises_sh1 = [(2BIGPI * m - B(0.5)) / (6BIGPI) for m in 1:6]
    # int_rise: R = sin(3πt + 0.3)의 상승 0: (2πm − 0.3)/(3π). IC = 0.5 + 0.2 t.
    rises_int = [(2BIGPI * m - B(0.3)) / (3BIGPI) for m in 1:3]
    # tf_lag: R = sin(2.4πt + 0.2)의 모든 0: (πm − 0.2)/(2.4π).
    crossings_tf = [(BIGPI * m - B(0.2)) / (B(2.4) * BIGPI) for m in 1:4]
    T = B(0.3)
    p(t) = (sin(w * t) - w * T * cos(w * t)) / (1 + w^2 * T^2)
    T1 = B(0.5); T2 = B(0.2)
    U(t) = 1 + sin(w * t) / 2
    q(t) = 1 + (sin(w * t) - w * T2 * cos(w * t)) / (1 + w^2 * T2^2) / 2
    function leadlag(y0, t)
        X0 = (T2 * y0 - T1 * U(big(0))) / (T2 - T1)
        X = q(t) + (X0 - q(big(0))) * exp(-t / T2)
        return X + (T1 / T2) * (U(t) - X)
    end
    pieces = saturated_integrator_pieces(stop)
    rows = Vector{Vector{BigFloat}}()
    for t in record_times("E2")
        last_sh1 = findlast(r -> r <= t, rises_sh1)
        sh1 = last_sh1 === nothing ? B(-2) : sin(w * rises_sh1[last_sh1])
        sh2 = t < B(0.4123) ? B(0.25) : sin(w * B(0.4123))
        last_int = findlast(r -> r <= t, rises_int)
        t_r = last_int === nothing ? big(0) : rises_int[last_int]
        int_rise = B(0.5) + B(0.2) * t_r + (sin(w * t) - sin(w * t_r)) / w
        int_fall = t < B(0.7111) ? B(0.2) + t : B(0.2) + (t - B(0.7111))
        int_sat = saturated_integrator_value(pieces, t)
        last_tf = findlast(r -> r <= t, crossings_tf)
        t_l = last_tf === nothing ? big(0) : crossings_tf[last_tf]
        y_r = B(0.5) + B(0.2) * t_l
        tf_lag = p(t) + (y_r - p(t_l)) * exp(-(t - t_l) / T)
        push!(rows, [sh1, sh2, int_rise, int_fall, int_sat, tf_lag, leadlag(B(0.4), t), leadlag(B(0.3), t)])
    end
    return reduce(hcat, rows)
end
