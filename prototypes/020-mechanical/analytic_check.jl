# 시제품 020: Simscape 기계 모델 M1~M7, R1~R3 (benchmarks/matlab/simscape_mechanical.m)를 선형 ODE의 닫힌 해와 비교한다.
# 닫힌 해: ż = A z + b (상수 입력) → [z(t); 1] = exp([A b; 0 0] t) [z₀; 1].
# 사용: julia --project=. prototypes/020-mechanical/analytic_check.jl <Simscape CSV 폴더>
using LinearAlgebra, Printf
function second_order(mass, damping, stiffness, force, p0=0.0, v0=0.0)
    A = [0.0 1.0; -stiffness/mass -damping/mass]
    b = [0.0, force / mass]
    return A, b, [p0, v0]
end
function solution(A, b, z0, t)
    n = length(z0)
    M = zeros(n + 1, n + 1)
    M[1:n, 1:n] = A
    M[1:n, n + 1] = b
    return (exp(M * t) * vcat(z0, 1.0))[1:n]
end
# 각 모델: (A, b, z0, 속도 성분, 위치 성분, 센서 식)
models = Dict(
    "M1" => (second_order(1.0, 0.0, 0.0, 1.0)..., 2, 1, z -> 0.0),
    "M2" => (second_order(2.0, 8.0, 800.0, 10.0)..., 2, 1, z -> 800 * z[1]),
    # 위치 p는 0에서 시작, 스프링 변형 = p + 0.01: p̈ = −1e4 (p + 0.01) − 10 ṗ
    "M3" => (second_order(1.0, 10.0, 1e4, -1e4 * 0.01)..., 2, 1, z -> 0.0),
    "M4" => (second_order(4.0, 4.0, 400.0, 2.0)..., 2, 1, z -> 0.0),
    "M5" => (second_order(1.0, 2.0, 200.0, 1.0)..., 2, 1, z -> 200 * z[1]),
    "M6" => (second_order(1.5, 0.0, 100.0, 1.0)..., 2, 1, z -> 0.0),
    "R1" => (second_order(0.02, 0.01, 5.0, 0.1)..., 2, 1, z -> 5 * z[1]),
)
# M7, R3: 원천 위치 x_a = u t를 상태로 더한다 (z = [p, v, x_a]). 센서 = k (x_a − p).
let m = 1.0, k = 200.0, d = 5.0, u = 0.5
    models["M7"] = (Float64.([0 1 0; -k/m -d/m k/m; 0 0 0]), [0.0, d * u / m, u], zeros(3), 2, 1, z -> k * (z[3] - z[1]))
end
let J = 0.03, k = 1.0, d = 0.01, u = 2.0
    models["R3"] = (Float64.([0 1 0; -k/J -d/J k/J; 0 0 0]), [0.0, 0.0, u], zeros(3), 2, 1, z -> k * (z[3] - z[1]))
end
let J1 = 0.01, J2 = 0.03, k = 2.0, d = 0.005, T = 0.05
    # z = [θ1, ω1, θ2, ω2]
    A = [0 1 0 0; -k/J1 -d/J1 k/J1 d/J1; 0 0 0 1; k/J2 d/J2 -k/J2 -d/J2]
    models["R2"] = (Float64.(A), [0.0, T / J1, 0.0, 0.0], zeros(4), 4, 3, z -> k * (z[1] - z[3]))
end
for name in sort(collect(keys(models)))
    A, b, z0, iv, ip, sensor = models[name]
    rows = [parse.(Float64, split(line, ",")) for line in readlines(joinpath(ARGS[1], "simscape_mechanical_$name.csv"))[2:end]]
    worst = zeros(3)
    scale = zeros(3)
    for row in rows
        z = solution(A, b, z0, row[1])
        exact = (z[iv], z[ip], sensor(z))
        for k in 1:3
            worst[k] = max(worst[k], abs(row[k + 1] - exact[k]))
            scale[k] = max(scale[k], abs(exact[k]))
        end
    end
    @printf("%s: 상대 차이 속도 %.2e 위치 %.2e 센서 %.2e\n", name, worst[1] / scale[1], worst[2] / scale[2], scale[3] > 0 ? worst[3] / scale[3] : 0.0)
end
