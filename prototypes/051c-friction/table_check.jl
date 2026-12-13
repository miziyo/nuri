# 051c 시험: Simscape 마찰 표 (V1~V5)와 열 포트 (T1)를 후보 식에 비교한다.
# 실행: julia --project=. prototypes/051c-friction/table_check.jl
using DelimitedFiles

const DATA = joinpath(@__DIR__, "data")
const NORMAL_RADIUS = (100 - 1) * 0.13   # (N − N_min) r_eff [N·m], 문턱 1 N

# MATLAB makima 기울기 (detents.jl과 같은 식).
function makima_slopes(x, y)
    n = length(x)
    delta = [(y[i + 1] - y[i]) / (x[i + 1] - x[i]) for i in 1:(n - 1)]
    # 양 끝에 두 기울기씩 직선 외삽으로 덧붙인다.
    d0 = 2 * delta[1] - delta[2]
    dm1 = 2 * d0 - delta[1]
    dn = 2 * delta[end] - delta[end - 1]
    dn1 = 2 * dn - delta[end]
    ext = [dm1; d0; delta; dn; dn1]
    s = zeros(n)
    for i in 1:n
        # ext 색인: delta_{i-2}..delta_{i+1} ↔ ext[i], ext[i+1], ext[i+2], ext[i+3]
        w1 = abs(ext[i + 3] - ext[i + 2]) + abs(ext[i + 3] + ext[i + 2]) / 2
        w2 = abs(ext[i + 1] - ext[i]) + abs(ext[i + 1] + ext[i]) / 2
        if w1 + w2 == 0
            s[i] = 0.0
        else
            s[i] = (w1 * ext[i + 1] + w2 * ext[i + 2]) / (w1 + w2)
        end
    end
    return s
end

function lookup(x, y, q; smooth, extrap)
    n = length(x)
    if q <= x[1] || q >= x[end]
        if extrap === :nearest
            return q <= x[1] ? y[1] : y[end]
        elseif extrap === :linear_chord
            i = q <= x[1] ? 1 : n - 1
            return y[i] + (y[i + 1] - y[i]) / (x[i + 1] - x[i]) * (q - x[i])
        else  # :linear_slope (끝 기울기)
            s = smooth ? makima_slopes(x, y) : nothing
            if q <= x[1]
                slope = smooth ? s[1] : (y[2] - y[1]) / (x[2] - x[1])
                return y[1] + slope * (q - x[1])
            else
                slope = smooth ? s[end] : (y[end] - y[end - 1]) / (x[end] - x[end - 1])
                return y[end] + slope * (q - x[end])
            end
        end
    end
    i = searchsortedlast(x, q)
    h = x[i + 1] - x[i]
    t = (q - x[i]) / h
    if !smooth
        return y[i] + t * (y[i + 1] - y[i])
    end
    s = makima_slopes(x, y)
    h00 = 2t^3 - 3t^2 + 1
    h10 = t^3 - 2t^2 + t
    h01 = -2t^3 + 3t^2
    h11 = t^3 - t^2
    return h00 * y[i] + h10 * h * s[i] + h01 * y[i + 1] + h11 * h * s[i + 1]
end

function check(name, x, y; smooth, extraps, signed=false)
    for suffix in ("p", "n")
        data = readdlm(joinpath(DATA, "probe_$(name)$(suffix).csv"), ',')
        speed = data[:, 2]
        torque = data[:, 3]
        mu = abs.(torque) ./ NORMAL_RADIUS
        for extrap in extraps
            worst = 0.0
            for i in eachindex(speed)
                q = signed ? speed[i] : abs(speed[i])
                worst = max(worst, abs(mu[i] - lookup(x, y, q; smooth, extrap)))
            end
            println(rpad("$(name)$(suffix) $(extrap)", 26), " max |Δμ| = ", worst)
        end
        println("    torque sign: ", sign(torque[end]), " speed sign: ", sign(speed[end]))
    end
end

x = [0.0, 100, 400, 1000]
y = [0.3, 0.22, 0.2, 0.19]
check("V1", x, y; smooth=false, extraps=(:linear_chord,))
check("V2", x, y; smooth=true, extraps=(:linear_chord, :linear_slope))
check("V3", x, y; smooth=false, extraps=(:nearest,))
check("V4", x, y; smooth=true, extraps=(:nearest,))
check("V5", [-500.0, 0, 300, 500], [0.25, 0.3, 0.22, 0.2]; smooth=true, extraps=(:linear_chord, :linear_slope), signed=true)
check("V5", [-500.0, 0, 300, 500], [0.25, 0.3, 0.22, 0.2]; smooth=true, extraps=(:linear_slope,), signed=false)

# T1: 열 모델. C dT/dt = 열 흐름 후보 (마찰 일률 τ_f ω + 점성 b ω²).
data = readdlm(joinpath(DATA, "probe_T1.csv"), ',')
t = data[:, 1]
speed = data[:, 2]
torque = data[:, 3]
temperature = data[:, 4]
capacity = 50.0   # 0.05 kJ/K
viscous = 0.1
println("T1 T: ", temperature[1], " → ", temperature[end], "   torque ", torque[1], " → ", torque[end])
worst_power = 0.0
worst_mu = 0.0
for i in 2:(length(t) - 1)
    dTdt = (temperature[i + 1] - temperature[i - 1]) / (t[i + 1] - t[i - 1])
    power = abs(torque[i] * speed[i])
    global worst_power = max(worst_power, abs(capacity * dTdt - power) / power)
    friction_torque = abs(torque[i]) - viscous * abs(speed[i])
    mu_model = lookup([280.0, 300, 320], [0.3, 0.28, 0.25], temperature[i]; smooth=false, extrap=:linear_chord)
    global worst_mu = max(worst_mu, abs(friction_torque / NORMAL_RADIUS - mu_model))
end
println("T1 max rel |C dT/dt − |τ ω|| / |τ ω| = ", worst_power)
println("T1 max |μ − μ(T) linear| = ", worst_mu)
