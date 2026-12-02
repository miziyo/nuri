# 036 기준해: Disc Brake 시험 모델 R1, R2의 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다
# (033 reference.jl의 매끄러운 모델과 같은 방법: 간격 h, h/2, h/4의 두 단계 Richardson 외삽).
# 브레이크 토크 (축에는 −τ): τ = k_v ω + P⁺ A R_m N [√(2e)(μ_s − μ_k) r exp(−r²) + μ_k tanh(ω/ω_C)],
# r = ω/ω_St, ω_St = √2 ω_brk, ω_C = ω_brk/10, A = π D_b²/4, P⁺ = max(P, 0) [Pa].
# 모드와 사건이 없다. P = 0 교차 시각 (꺾임)은 걸음 경계로 나눈다.
# 사용 (저장소 최상위): julia prototypes/036-disc-brake/reference.jl [기록 간격당 걸음 수 (기본 800)] [모델 ...]
using Printf

setprecision(BigFloat, 128)

function disc_torque(omega, pressure, r_mean, bore, n_pads, mu_s, mu_k, breakaway, viscous)
    engaged = pressure > 0 ? pressure : zero(pressure)
    scale = engaged * BigFloat(pi) * bore^2 / 4 * r_mean * n_pads
    stribeck_velocity = sqrt(BigFloat(2)) * breakaway
    coulomb_velocity = breakaway / 10
    ratio = omega / stribeck_velocity
    return viscous * omega + sqrt(2 * exp(BigFloat(1))) * (mu_s - mu_k) * scale * ratio * exp(-ratio^2) +
        mu_k * scale * tanh(omega / coulomb_velocity)
end

r1_torque(omega, t) = disc_torque(omega, 2 * big"1e5" + 4 * big"1e5" * sin(big"1.2" * t), big"0.15", big"0.01", 2,
    big"0.9", big"0.7", big"0.1", big"0")
r2_torque(omega, t) = disc_torque(omega, big"0.5e5" + 2 * big"1e5" * sin(big"0.8" * t), big"0.12", big"0.015", 4,
    big"0.5", big"0.4", big"0.25", big"0.3")

# P = 0인 시각: R1은 sin 1.2t = −1/2, R2는 sin 0.8t = −1/4.
const R1_BREAKS = BigFloat[7 * BigFloat(pi) / 6 / big"1.2", 11 * BigFloat(pi) / 6 / big"1.2"]
const R2_BREAKS = BigFloat[(BigFloat(pi) + asin(big"0.25")) / big"0.8"]

const MODELS = Dict(
    # R1: y = [θ, ω]. J 0.2 (8 rad/s), 토크 1 + 0.8 sin 2t.
    "R1" => (stop_s=6, y0=BigFloat[0, 8], breaks=R1_BREAKS,
        rhs=(t, y) -> [y[2], (1 + big"0.8" * sin(2 * t) - r1_torque(y[2], t)) / big"0.2"],
        outputs=y -> [y[2], y[1]]),
    # R2: y = [φ = θ_a − θ_b, ω_a, ω_b]. J_a 0.5, J_b 0.3 (둘 다 6 rad/s), 스프링 3, 토크 0.5 sin 3t (a), 브레이크 (b).
    "R2" => (stop_s=6, y0=BigFloat[0, 6, 6], breaks=R2_BREAKS,
        rhs=(t, y) -> [y[2] - y[3], (big"0.5" * sin(3 * t) - 3 * y[1]) / big"0.5", (3 * y[1] - r2_torque(y[3], t)) / big"0.3"],
        outputs=y -> [y[2], y[3]]),
)

function rk4_step(t, y, h, p)
    k1 = p.rhs(t, y)
    k2 = p.rhs(t + h / 2, y .+ (h / 2) .* k1)
    k3 = p.rhs(t + h / 2, y .+ (h / 2) .* k2)
    k4 = p.rhs(t + h, y .+ h .* k3)
    return y .+ (h / 6) .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
end

function solve_records(p, steps_per_record)
    interval = BigFloat(p.stop_s) / 100
    h = interval / steps_per_record
    y = copy(p.y0)
    records = [p.outputs(y)]
    for record in 1:100
        t0 = (record - 1) * interval
        for step in 0:(steps_per_record - 1)
            t = t0 + step * h
            t_next = t + h
            # 꺾임 시각이 걸음 안에 있으면 그 시각에서 걸음을 나눈다.
            split = findfirst(b -> t < b < t_next, p.breaks)
            if split === nothing
                y = rk4_step(t, y, h, p)
            else
                b = p.breaks[split]
                y = rk4_step(t, y, b - t, p)
                y = rk4_step(b, y, t_next - b, p)
            end
        end
        push!(records, p.outputs(y))
    end
    return records
end

function main(steps_per_record)
    folder = get(ENV, "REFERENCE_FOLDER", joinpath(@__DIR__, "..", "..", "benchmarks", "data"))
    for name in (length(ARGS) >= 2 ? ARGS[2:end] : ["R1", "R2"])
        p = MODELS[name]
        coarse = solve_records(p, steps_per_record)
        middle = solve_records(p, 2 * steps_per_record)
        fine = solve_records(p, 4 * steps_per_record)
        first_middle = [(16 .* middle[i] .- coarse[i]) ./ 15 for i in eachindex(fine)]
        first_fine = [(16 .* fine[i] .- middle[i]) ./ 15 for i in eachindex(fine)]
        extrapolated = [(32 .* first_fine[i] .- first_middle[i]) ./ 31 for i in eachindex(fine)]
        values = reduce(hcat, extrapolated)
        check = reduce(hcat, first_fine)
        change = maximum([maximum(abs.(values[k, :] .- check[k, :])) / maximum(abs, values[k, :]) for k in axes(values, 1)])
        @printf("%s: 외삽 두 단계의 상대 차이 %.2e\n", name, Float64(change))
        header = name == "R1" ? "t_s,w,angle" : "t_s,w_a,w_b"
        open(joinpath(folder, "disc_brake_reference_$name.csv"), "w") do io
            println(io, header)
            for i in 1:101
                println(io, join([@sprintf("%.17e", p.stop_s * (i - 1) / 100); [@sprintf("%.17e", Float64(v)) for v in values[:, i]]], ","))
            end
        end
    end
end

main(isempty(ARGS) ? 800 : parse(Int, ARGS[1]))
