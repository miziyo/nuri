# 시제품 021: 기계 속도 비교(Nuri ↔ Simscape)에 쓰는 닫힌 해 기준 CSV를 쓴다.
# 문제: M5, R2 (작업 020 모델), G1, L1, P1 (작업 021 모델). 식은 prototypes/020-mechanical/analytic_check.jl과
# prototypes/021-mechanisms/analytic_check.jl과 같다. 행렬 지수는 BigFloat로 계산한다 (Float64 반올림을 피한다).
# 출력: benchmarks/data/mechanical_reference_<이름>.csv. 열: t [s], 속도, 위치, 센서 힘·토크. 기록 시각 101개.
# 사용: julia --project=. prototypes/021-mechanisms/write_references.jl <출력 폴더>
using LinearAlgebra, Printf

setprecision(BigFloat, 256)

# exp(M t)를 BigFloat 테일러 급수와 제곱 반복으로 계산한다.
function exp_big(M::Matrix{BigFloat})
    squarings = max(0, ceil(Int, log2(Float64(opnorm(M, 1)) + 1)) + 4)
    S = M / big(2)^squarings
    result = Matrix{BigFloat}(I, size(M)...)
    term = Matrix{BigFloat}(I, size(M)...)
    for n in 1:80
        term = term * S / n
        result += term
    end
    for _ in 1:squarings
        result = result * result
    end
    return result
end

function solution(A, b, z0, t)
    n = length(z0)
    M = zeros(BigFloat, n + 1, n + 1)
    M[1:n, 1:n] = A
    M[1:n, n + 1] = b
    return (exp_big(M * big(t)) * vcat(big.(z0), big(1)))[1:n]
end

function one_dof(m_eq, c, k, f)
    A = BigFloat[0 1; -k/m_eq -c/m_eq]
    b = BigFloat[0, f / m_eq]
    return A, b, zeros(BigFloat, 2)
end

b(x) = parse(BigFloat, x)

problems = Dict{String, Any}()

# M5: 등가 스프링 300·600/900 = 200 N/m, 질량 1 kg, 감쇠기 2. 센서 = 200 x.
let (A, bb, z0) = one_dof(b("1"), b("2"), b("200"), b("1"))
    problems["M5"] = (A, bb, z0, (z, dz) -> [z[2], z[1], 200 * z[1]], 1)
end
# R2: z = [θ1, ω1, θ2, ω2]. 출력 = J2. 센서 = k (θ1 − θ2).
let J1 = b("0.01"), J2 = b("0.03"), k = b("2"), d = b("0.005"), T = b("0.05")
    A = [0 1 0 0; -k/J1 -d/J1 k/J1 d/J1; 0 0 0 1; k/J2 d/J2 -k/J2 -d/J2]
    problems["R2"] = (A, [0, T / J1, 0, 0], zeros(BigFloat, 4), (z, dz) -> [z[4], z[3], k * (z[1] - z[3])], 2)
end
# G1: (J_O + r² J_S) ω̇_O = r T − d ω_O − k θ_O. 센서 = T − J_S r ω̇_O.
let r = b("5"), JS = b("0.01"), JO = b("0.2"), k = b("2"), d = b("0.05"), T = b("0.1")
    A, bb, z0 = one_dof(JO + r^2 * JS, d, k, r * T)
    problems["G1"] = (A, bb, z0, (z, dz) -> [z[2], z[1], T - JS * r * dz[2]], 2)
end
# L1: 지렛대. z = [x_A, x_B, v_A, v_B], v_C = a v_A + b v_B.
let a = b("0.75"), c = b("0.25"), mA = b("1"), mB = b("2"), mC = b("0.5"), k = b("100"), d = b("3"), F = b("1")
    M = [mA + a^2 * mC a * c * mC; a * c * mC mB + c^2 * mC]
    K = BigFloat[0 0; 0 k]
    C = d * [a^2 a * c; a * c c^2]
    A = [zeros(BigFloat, 2, 2) Matrix{BigFloat}(I, 2, 2); -(M \ K) -(M \ C)]
    bb = vcat(zeros(BigFloat, 2), M \ [F, big(0)])
    output(z, dz) = [a * z[3] + c * z[4], a * z[1] + c * z[2], mC * (a * dz[3] + c * dz[4]) + d * (a * z[3] + c * z[4])]
    problems["L1"] = (A, bb, zeros(BigFloat, 4), output, 1)
end
# P1: (m + J/r²) v̇ = T/r − (μ_R + μ_P/r²) v − k x. 센서 = m v̇ + k x.
let r = b("0.05"), J = b("0.001"), m = b("1"), k = b("50"), T = b("0.2"), muP = b("0.001"), muR = b("0.5")
    A, bb, z0 = one_dof(m + J / r^2, muR + muP / r^2, k, T / r)
    problems["P1"] = (A, bb, z0, (z, dz) -> [z[2], z[1], m * dz[2] + k * z[1]], 1)
end

folder = ARGS[1]
for name in ("M5", "R2", "G1", "L1", "P1")
    A, bb, z0, output, t_end = problems[name]
    open(joinpath(folder, "mechanical_reference_$name.csv"), "w") do io
        println(io, "t_s,velocity,position,sensor")
        for i in 0:100
            t = big(t_end) * i / 100
            z = solution(A, bb, z0, t)
            values = output(z, A * z + bb)
            println(io, join([@sprintf("%.17e", Float64(v)) for v in vcat(t, values)], ","))
        end
    end
    println("wrote ", name)
end
