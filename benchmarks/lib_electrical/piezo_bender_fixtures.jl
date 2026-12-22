# 작업 311a: Piezo Bender의 시험 모델과 기준해를 만든다.
#
# 회로: 사인 전압원 → 직렬 저항 R_s → 굽힘 압전 + (− 접지).
# - B1: 데이터시트 기본값, 요소 3개, 외팔보 (Ctr, Cro 접지, R 끝 자유), b_k 1e-5 s, b_m 20 1/s.
#       원천 180 sin(2π 200 t) V, R_s 2 kΩ. 출력 [전류, Rtr 속도, Rtr 위치]. 20 ms, 기록 40 구간.
# - B2: 재료 기본값, 질량 1.6 g, 요소 2개, 양끝 단순 지지 (Ctr, Rtr 접지, 회전 자유), b_k 2e-5 s.
#       원천 100 sin(2π 500 t) V, R_s 1 kΩ. 출력 [전류, Rro 속도, Rro 각]. 10 ms, 기록 40 구간.
# 기준해는 블록 코드와 따로 조립한 행렬에서 접지된 자유도를 지운 축소 계 (구속을 손으로 푼 꼴)다. 원천을 진동자 상태로
# 넣어 x' = A x 선형 시불변 계를 만들고 기록 구간마다 행렬 지수로 푼다.
module ElectricalPiezoBenderFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export BENDER_CASE_NAMES, BENDER_CASES, bender_case_system, bender_reference_outputs, bender_relative_error

const BENDER_CASE_NAMES = ("B1", "B2")
const BENDER_CASES = Dict("B1" => (stop_s=0.02, steps=40), "B2" => (stop_s=0.01, steps=40))

const PARAMETERS = Dict(
    "B1" => (keywords=(; elements=3, mass_damping_1_s=20), amplitude=180.0, frequency=200.0, Rs=2e3,
        fixed=(1, 2), output=:tip),
    "B2" => (keywords=(; elements=2, parameterization=:material, inertia_parameterization=:material,
        stiffness_damping_s=2e-5), amplitude=100.0, frequency=500.0, Rs=1e3, fixed=(1, 5), output=:rotation))

function bender_case_system(name)
    parameters = PARAMETERS[name]
    network = PhysicalNetwork()
    add_component!(network, "source", SineVoltageSource(; amplitude_V=parameters.amplitude,
        frequency_Hz=parameters.frequency), "s", "ground")
    add_component!(network, "resistor", Resistor(; resistance_Ohm=parameters.Rs), "s", "m")
    add_component!(network, "current", CurrentSensor(), "m", "p")
    bender = PiezoBender(; parameters.keywords...)
    if name == "B1"
        add_component!(network, "bender", bender, "p", "ground", "ground", "ground", "rt", "rr")
        add_component!(network, "motion", TranslationalMotionSensor(), "rt", "ground")
    else
        add_component!(network, "bender", bender, "p", "ground", "ground", "cr", "ground", "rr")
        add_component!(network, "motion", RotationalMotionSensor(), "rr", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 문서 식에서 따로 만든 행렬 (K, M, Γ)과 용량.
function matrices(name)
    L = 3.175e-2
    w = 1.27e-2
    d = 5.08e-4
    if name == "B1"
        V = 180.0
        y = 0.233e-3
        F = -0.414
        e31 = -2 * L * F / (3 * d * w * V)
        E = -4 * F * L^3 / (y * d^3 * w)
        epsilon = d / (L * w) * (15e-9 + 4 / 3 * F * y / V^2)
        N = 3
    else
        e31 = 7.5459
        E = 1.36628e11
        epsilon = 1.38965e-8
        N = 2
    end
    EI = E * w * d^3 / 12
    m = name == "B1" ? 1.855^4 * EI / ((2pi * 391)^2 * L^3) : 1.6e-3
    l = L / N
    n = 2 * (N + 1)
    K = zeros(n, n)
    M = zeros(n, n)
    G = zeros(n)
    for element in 1:N
        idx = (2 * element - 1):(2 * element + 2)
        Ke = EI / l^3 * [12 6l -12 6l; 6l 4l^2 -6l 2l^2; -12 -6l 12 -6l; 6l 2l^2 -6l 4l^2]
        Me = m / L * l / 420 * [156 22l 54 -13l; 22l 4l^2 13l -3l^2; 54 13l 156 -22l; -13l -3l^2 -22l 4l^2]
        K[idx, idx] .+= Ke
        M[idx, idx] .+= Me
        G[2 * element] -= w * d * e31
        G[2 * element + 2] += w * d * e31
    end
    bk = name == "B1" ? 1e-5 : 2e-5
    bm = name == "B1" ? 20.0 : 0.0
    return (K=K, M=M, B=bk * K + bm * M, G=G, C=epsilon * w * L / d, n=n)
end

# 상태 [q_f, q̇_f, v, sin, cos] (q_f는 접지되지 않은 자유도).
function system_matrix(name)
    parameters = PARAMETERS[name]
    mat = matrices(name)
    free = setdiff(1:mat.n, parameters.fixed)
    f = length(free)
    K = mat.K[free, free]
    M = mat.M[free, free]
    B = mat.B[free, free]
    G = mat.G[free]
    size_x = 2f + 3
    A = zeros(size_x, size_x)
    A[1:f, f + 1:2f] = I(f)
    A[f + 1:2f, 1:f] = -(M \ K)
    A[f + 1:2f, f + 1:2f] = -(M \ B)
    A[f + 1:2f, 2f + 1] = M \ G
    # C dv/dt = (v_s − v)/R_s − Γᵀ q̇, v_s = a sin.
    A[2f + 1, 2f + 1] = -1 / (parameters.Rs * mat.C)
    A[2f + 1, f + 1:2f] = -G' / mat.C
    A[2f + 1, 2f + 2] = parameters.amplitude / (parameters.Rs * mat.C)
    omega = 2pi * parameters.frequency
    A[2f + 2, 2f + 3] = omega
    A[2f + 3, 2f + 2] = -omega
    return A, free
end

function bender_reference_outputs(name, times_s)
    parameters = PARAMETERS[name]
    A, free = system_matrix(name)
    f = length(free)
    dof = parameters.output === :tip ? findfirst(==(maximum(free) - 1), free) : findfirst(==(maximum(free)), free)
    state = zeros(2f + 3)
    state[2f + 3] = 1.0
    output(x) = [(parameters.amplitude * x[2f + 2] - x[2f + 1]) / parameters.Rs, x[f + dof], x[dof]]
    values = zeros(3, length(times_s))
    values[:, 1] = output(state)
    for k in 2:length(times_s)
        state = exp(A * (times_s[k] - times_s[k - 1])) * state
        values[:, k] = output(state)
    end
    return values
end

function bender_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
