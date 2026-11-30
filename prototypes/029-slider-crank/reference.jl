# 029 기준해: Slider-Crank 시험 모델 SC1, SC2의 손 미분식을 128비트 BigFloat 고정 간격 RK4로 풀고
# 간격 h와 h/2의 Richardson 외삽 (16 y_{h/2} − y_h)/15를 기준해로 쓴다. Simscape 회로망과 독립이다.
# 식 (Simscape slider_crank.ssc와 같은 뜻):
#   ratio(θ) = −r sinθ − r² sinθ cosθ / √(L² − r² sin²θ)
#   f = −b (ratio w − v) − k (x_int − x)        (S에서 부품으로 들어가는 힘 [N])
#   (J + J_extra) dw/dt = τ(t) − d_r w + ratio f,  dθ/dt = w,  dx_int/dt = ratio w
#   m dv/dt = −f − d_t v − k_s x,  dx/dt = v,  τ(t) = 0.05 + 0.1 sin(2π t + φ) [N·m] (SC1 φ = −π/6, SC2 φ = 0)
# 상태 [θ, w, x_int, x, v], 처음 [π/2, 0, 0, 0, 0]. 출력 [w, θ − π/2, v, x], 기록 101개 (0~2 s).
# 사용 (저장소 최상위): julia prototypes/029-slider-crank/reference.jl [걸음 수/기록 간격 (기본 4000)]
using Printf

setprecision(BigFloat, 128)

const CASES = (
    (name="SC1", J_extra=0.0, m=0.5, d_t=2.0, k_s=0.0, phase_over_pi=big"-1" / 6),
    (name="SC2", J_extra=0.02, m=0.3, d_t=0.0, k_s=200.0, phase_over_pi=big"0"),
)

function slider_crank_rhs(t, y, p)
    r = big"0.1"
    L = big"0.25"
    J = big"0.01" + BigFloat(p.J_extra)
    k = big"1e4"
    b = big"100"
    d_r = big"0.01"
    theta, w, x_int, x, v = y
    ratio = -r * sin(theta) - r^2 * sin(theta) * cos(theta) / sqrt(L^2 - r^2 * sin(theta)^2)
    f = -b * (ratio * w - v) - k * (x_int - x)
    tau = big"0.05" + big"0.1" * sinpi(2 * t + p.phase_over_pi)
    return [w, (tau - d_r * w + ratio * f) / J, ratio * w, v,
        (-f - BigFloat(p.d_t) * v - BigFloat(p.k_s) * x) / BigFloat(p.m)]
end

function rk4_records(p, steps_per_record)
    record_interval = big"0.02"
    h = record_interval / steps_per_record
    y = [BigFloat(pi) / 2, big"0", big"0", big"0", big"0"]
    records = [copy(y)]
    for record in 1:100
        t0 = (record - 1) * record_interval
        for step in 0:(steps_per_record - 1)
            t = t0 + step * h
            k1 = slider_crank_rhs(t, y, p)
            k2 = slider_crank_rhs(t + h / 2, y .+ (h / 2) .* k1, p)
            k3 = slider_crank_rhs(t + h / 2, y .+ (h / 2) .* k2, p)
            k4 = slider_crank_rhs(t + h, y .+ h .* k3, p)
            y = y .+ (h / 6) .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
        end
        push!(records, copy(y))
    end
    return records
end

outputs(state) = [state[2], state[1] - BigFloat(pi) / 2, state[5], state[4]]

function main(steps_per_record)
    folder = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
    for p in CASES
        coarse = rk4_records(p, steps_per_record)
        fine = rk4_records(p, 2 * steps_per_record)
        extrapolated = [(16 .* fine[i] .- coarse[i]) ./ 15 for i in eachindex(fine)]
        values = reduce(hcat, [outputs(s) for s in extrapolated])
        fine_values = reduce(hcat, [outputs(s) for s in fine])
        scales = [maximum(abs, values[k, :]) for k in 1:4]
        change = maximum([maximum(abs.(values[k, :] .- fine_values[k, :])) / scales[k] for k in 1:4])
        @printf("%s: 외삽과 h/2 해의 상대 차이 %.2e (걸음 수/기록 %d, %d)\n", p.name, Float64(change),
            steps_per_record, 2 * steps_per_record)
        open(joinpath(folder, "slider_crank_reference_$(p.name).csv"), "w") do io
            println(io, "t_s,w,angle,v,x")
            for i in 1:101
                @printf(io, "%.17e,%.17e,%.17e,%.17e,%.17e\n", 0.02 * (i - 1), Float64.(values[:, i])...)
            end
        end
    end
end

main(isempty(ARGS) ? 4000 : parse(Int, ARGS[1]))
