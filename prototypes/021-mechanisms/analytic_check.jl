# 시제품 021: Simscape 기구 모델 (benchmarks/matlab/simscape_mechanisms.m)을 선형 ODE의 닫힌 해와 비교한다.
# 닫힌 해: ż = A z + b (상수 입력) → [z(t); 1] = exp([A b; 0 0] t) [z₀; 1].
# 기어 부호 가설 (Driveline 문서가 부호를 적지 않아서 이 비교로 정한다):
#   Simple Gear: ω_B = s g ω_F (s = −1 반대 방향, +1 같은 방향), 흐름량 q_F = −s g q_B, 점성 마찰은 각 축에서 기준으로 μ ω.
#   Rack & Pinion: v_R = β r ω_P (β = ±1), q_P = −β r q_R, 점성 마찰은 각 포트에서 기준으로.
# 사용: julia --project=. prototypes/021-mechanisms/analytic_check.jl <Simscape CSV 폴더>
using LinearAlgebra, Printf

function solution(A, b, z0, t)
    n = length(z0)
    M = zeros(n + 1, n + 1)
    M[1:n, 1:n] = A
    M[1:n, n + 1] = b
    return (exp(M * t) * vcat(z0, 1.0))[1:n]
end

# 1자유도 모델: m_eq ẍ = f − c ẋ − k x. z = [x, v]. 출력 함수는 (z, ż)에서 [속도, 위치, 센서]를 만든다.
function one_dof(m_eq, c, k, f)
    A = [0.0 1.0; -k/m_eq -c/m_eq]
    b = [0.0, f / m_eq]
    return A, b, zeros(2)
end

models = Dict{String, Any}()

# G1: ω_S = 5 ω_O. (J_O + r² J_S) ω̇_O = r T − d ω_O − k θ_O. 센서 = t_in = T − J_S r ω̇_O.
let r = 5.0, JS = 0.01, JO = 0.2, k = 2.0, d = 0.05, T = 0.1
    A, b, z0 = one_dof(JO + r^2 * JS, d, k, r * T)
    models["G1"] = (A, b, z0, (z, dz) -> [z[2], z[1], T - JS * r * dz[2]], 2.0)
end

# L1: a = arm_BC/(arm_AC+arm_BC) = 0.75, b = 0.25. z = [x_A, x_B, v_A, v_B], v_C = a v_A + b v_B.
let a = 0.75, bb = 0.25, mA = 1.0, mB = 2.0, mC = 0.5, k = 100.0, d = 3.0, F = 1.0
    M = [mA + a^2 * mC a * bb * mC; a * bb * mC mB + bb^2 * mC]
    # 힘: [F − a d v_C, −k x_B − b d v_C]
    K = [0.0 0.0; 0.0 k]
    C = d * [a^2 a * bb; a * bb bb^2]
    A = [zeros(2, 2) I; -(M \ K) -(M \ C)]
    b = vcat(zeros(2), M \ [F, 0.0])
    output(z, dz) = begin
        vC = a * z[3] + bb * z[4]
        xC = a * z[1] + bb * z[2]
        aC = a * dz[3] + bb * dz[4]
        [vC, xC, mC * aC + d * vC]
    end
    models["L1"] = (A, b, zeros(4), output, 1.0)
end

# W1, W2: (m + J/R²) v̇ = o T/R − d v − k x. 센서 = m v̇ + d v + k x.
for (name, o) in (("W1", 1.0), ("W2", -1.0))
    R = 0.05; J = 0.001; m = 2.0; d = 4.0; k = 30.0; T = 0.2
    A, b, z0 = one_dof(m + J / R^2, d, k, o * T / R)
    models[name] = (A, b, z0, (z, dz) -> [z[2], z[1], m * dz[2] + d * z[2] + k * z[1]], 1.0)
end

# S1, S2: (J_F + g² J_B) ω̇_F = s g T − (μ_F + g² μ_B) ω_F − k θ_F. 센서 = J_F ω̇_F + k θ_F.
for (name, s, muB, muF) in (("S1", -1.0, 0.002, 0.003), ("S2", 1.0, 0.0, 0.0))
    g = 2.0; JB = 0.01; JF = 0.05; k = 1.0; T = 0.1
    A, b, z0 = one_dof(JF + g^2 * JB, muF + g^2 * muB, k, s * g * T)
    models[name] = (A, b, z0, (z, dz) -> [z[2], z[1], JF * dz[2] + k * z[1]], 2.0)
end

# P1, P2: (m + J/r²) v̇ = β T/r − (μ_R + μ_P/r²) v − k x. 센서 = m v̇ + k x.
for (name, beta, r, muP, muR) in (("P1", 1.0, 0.05, 0.001, 0.5), ("P2", -1.0, 20 * 0.005 / (2pi), 0.0, 0.0))
    J = 0.001; m = 1.0; k = 50.0; T = 0.2
    A, b, z0 = one_dof(m + J / r^2, muR + muP / r^2, k, beta * T / r)
    models[name] = (A, b, z0, (z, dz) -> [z[2], z[1], m * dz[2] + k * z[1]], 1.0)
end

if abspath(PROGRAM_FILE) == @__FILE__
    for name in ("G1", "L1", "W1", "W2", "S1", "S2", "P1", "P2")
        A, b, z0, output, t_end = models[name]
        rows = [parse.(Float64, split(line, ",")) for line in readlines(joinpath(ARGS[1], "simscape_mechanisms_$name.csv"))[2:end]]
        worst = zeros(3)
        scale = zeros(3)
        for row in rows
            z = solution(A, b, z0, row[1])
            exact = output(z, A * z + b)
            for k in 1:3
                worst[k] = max(worst[k], abs(row[k + 1] - exact[k]))
                scale[k] = max(scale[k], abs(exact[k]))
            end
        end
        @printf("%s: 상대 차이 속도 %.2e 위치 %.2e 센서 %.2e (끝 속도 Simscape %.6g)\n", name,
            worst[1] / scale[1], worst[2] / scale[2], worst[3] / scale[3], rows[end][2])
    end
end
