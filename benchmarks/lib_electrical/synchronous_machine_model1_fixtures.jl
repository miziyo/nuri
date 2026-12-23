# 작업 311y: Synchronous Machine Model 1.0의 시험 모델과 기준해를 만든다.
#
# 블록 기본값 (N 4, L_d 1.5e-4, L_q 2.1e-4, L_0 1.2e-5, L_f 0.5, L_mf 0.007 H, R_s 0.08, R_f 3 Ω, J 0.01).
# 상마다 부하 저항 R_L (상 → 접지), 중성점 접지, 계자는 직류 전압 원천 30 V.
# 회전자는 자유 (처음 속도 100 rad/s). 이상 각속도 원천은 관성 상태와 함께 쓸 수 없어 (입력 미분이 필요) 쓰지 않는다.
# - S1: 관성 J 1e3 (거의 일정 속도), R_L = 1 Ω. 0.2 s.
# - S2: 관성 J 0.01 (기본), 감쇠 B 1e-3, R_L = 0.5 Ω. 0.2 s.
# 기록 (출력 순서): 상 a 전압, 상 a 전류 (부하 → 기계), 계자 전류, 회전자 각속도.
#
# 기준해는 블록 코드 (dq0 전류 식)와 따로 쓴 abc 좌표 인덕턴스 행렬 식이다 (문서의 L_aa = L_s + L_m cos 2θ_e,
# L_ab = −M_s − L_m cos 2(θ_e + π/6) 등, L_mf 벡터 L_mf cos(θ_e − α_k)):
#     L(θ_e) di/dt = v − R i − N ω (∂L/∂θ_e) i,   T_e = N [½ i_sᵀ (∂L_ss/∂θ_e) i_s + i_sᵀ (∂L_sf/∂θ_e) i_f]
# NuriODE DOPRI5 (rtol 1e-12)로 푼다.
module ElectricalSynchronousModel1Fixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export MODEL1_CASE_NAMES, MODEL1_CASES, model1_case_system, model1_reference, model1_relative_error

const MODEL1_CASE_NAMES = ("S1", "S2")
const MODEL1_CASES = Dict(name => (stop_s=0.2, steps=400) for name in MODEL1_CASE_NAMES)
const N, LD, LQ, L0, LF, LMF, RS, RF = 4, 1.5e-4, 2.1e-4, 1.2e-5, 0.5, 0.007, 0.08, 3.0
const FIELD_V, SPEED = 30.0, 100.0
const AXES = (0.0, 2pi / 3, -2pi / 3)

case_load(name) = name == "S1" ? 1.0 : 0.5
case_damping(name) = name == "S1" ? 0.0 : 1e-3
case_inertia(name) = name == "S1" ? 1e3 : 0.01

"""
    model1_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function model1_case_system(name)
    network = PhysicalNetwork()
    machine = SynchronousMachineModel1(; damping_N_m_s_rad=case_damping(name), inertia_kg_m2=case_inertia(name),
        initial_speed_rad_s=SPEED)
    add_component!(network, "field", DCVoltageSource(; voltage_V=FIELD_V), "fp", "ground")
    add_component!(network, "machine", machine, "a", "b", "c", "r", "ground", "ground", "fs", "ground")
    add_component!(network, "voltage_a", VoltageSensor(), "a", "ground")
    add_component!(network, "current_a", CurrentSensor(), "la", "a")
    add_component!(network, "field_current", CurrentSensor(), "fp", "fs")
    add_component!(network, "motion", RotationalMotionSensor(), "r", "ground")
    add_component!(network, "load_a", Resistor(; resistance_Ohm=case_load(name)), "la", "ground")
    add_component!(network, "load_b", Resistor(; resistance_Ohm=case_load(name)), "b", "ground")
    add_component!(network, "load_c", Resistor(; resistance_Ohm=case_load(name)), "c", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# L_d, L_q, L_0에서 L_s, L_m, M_s를 되돌린다.
function self_mutual()
    swing = (LD - LQ) / 3
    mutual = ((LD + LQ) / 2 - L0) / 3
    return L0 + 2mutual, swing, mutual
end

# 4×4 인덕턴스 행렬 (상 a, b, c, 계자)과 그 θ_e 미분.
function inductances(electrical)
    self, swing, mutual = self_mutual()
    L = zeros(4, 4)
    dL = zeros(4, 4)
    for j in 1:3
        for k in 1:3
            base = j == k ? self : -mutual
            L[j, k] = base + swing * cos(2electrical - AXES[j] - AXES[k])
            dL[j, k] = -2swing * sin(2electrical - AXES[j] - AXES[k])
        end
        L[j, 4] = LMF * cos(electrical - AXES[j])
        L[4, j] = L[j, 4]
        dL[j, 4] = -LMF * sin(electrical - AXES[j])
        dL[4, j] = dL[j, 4]
    end
    L[4, 4] = LF
    return L, dL
end

"""
    model1_reference(name, times_s)

기준해 기록 (4 × 시각 수): 상 a 전압 [V], 상 a 전류 [A] (부하 → 기계), 계자 전류 [A], 각속도 [rad/s].
"""
function model1_reference(name, times_s)
    load = case_load(name)
    damping = case_damping(name)
    resistances = [RS + load, RS + load, RS + load, RF]
    # 상태: i_a, i_b, i_c, i_f, ω, θ_r.
    function rhs!(dx, x, t)
        currents = x[1:4]
        speed = x[5]
        L, dL = inductances(N * x[6])
        sources = [0.0, 0.0, 0.0, FIELD_V]
        dx[1:4] .= L \ (sources .- resistances .* currents .- N * speed .* (dL * currents))
        stator = currents[1:3]
        torque = N * (0.5 * dot(stator, dL[1:3, 1:3] * stator) + dot(stator, dL[1:3, 4]) * currents[4])
        dx[5] = (torque - damping * speed) / case_inertia(name)
        dx[6] = speed
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    x = [0.0, 0.0, 0.0, 0.0, SPEED, 0.0]
    record = zeros(4, length(times_s))
    for (column, t) in enumerate(times_s)
        if column > 1
            x = solve_ode(ODEProblem(rhs!, x, (times_s[column - 1], t)), method).x[:, end]
        end
        record[1, column] = -load * x[1]
        record[2, column] = x[1]
        record[3, column] = x[4]
        record[4, column] = x[5]
    end
    return record
end

function model1_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
