# 작업 312b: Induction Machine (Single-Phase)의 시험 모델 U1~U3과 기준해를 만든다.
#
# 블록 기본 SI 값 (180 VA, 60 Hz, 극쌍 2, 권수비 1.1), 회전자 관성 J 0.002 kg·m², 감쇠 1e-4 N·m·s/rad, 정지에서 출발.
# - U1: 주·보조 권선 따로 (`winding_type=:main_auxiliary`). 주 권선 220√2 sin(ωt), 보조 권선 220√2 cos(ωt). 0.4 s.
# - U2: 기동·운전 용량 (`:capacitor_start_run`), 단자에 220√2 sin(ωt). 0.8 s (0.8 동기 속도에서 운전 가지로 바뀜).
# - U3: 분상 (`:split_phase`), 같은 전원. 0.8 s.
# 기록 (출력 순서): 선 전류 (원천 → a1), 회전자 각속도.
#
# 기준해는 블록 코드 (자속 상태)와 따로 쓴 권선 전류 상태 식이다:
#     L_q d[i_qs; i'_qr]/dt = [v_qs − R_as i_qs; −R'_ar i'_qr + ω_r ψ'_dr/a]
#     L_d d[i_ds; i'_dr]/dt = [v_ds − R_bs i_ds; −a² R'_ar i'_dr − a ω_r ψ'_qr]
# 보조 가지가 끊기면 i_ds = 0이고 a² (L'_lar + L_ms) di'_dr/dt = −a² R'_ar i'_dr − a ω_r ψ'_qr다. 끊기는 시각은
# 기록 구간을 20개로 나눈 소구간 안에서 이분법 (1e-13 s)으로 찾는다. 끊길 때 회전자 자속 ψ'_dr는 이어진다. NuriODE DOPRI5 (rtol 1e-12)로 푼다.
module ElectricalSinglePhaseInductionFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SINGLE_PHASE_CASE_NAMES, SINGLE_PHASE_CASES, single_phase_case_system, single_phase_reference,
    single_phase_relative_error

const SINGLE_PHASE_CASE_NAMES = ("U1", "U2", "U3")
const SINGLE_PHASE_CASES = Dict("U1" => (stop_s=0.4, steps=800), "U2" => (stop_s=0.8, steps=1600),
    "U3" => (stop_s=0.8, steps=1600))
const FREQ, P = 60.0, 2
const RAS, LLAS, RAR, LLAR, LMS, RBS, LLBS, A = 1.818, 0.0067, 3.708, 0.005, 0.1595, 6.426, 0.0077, 1.1
const RS, CS, RR, CR = 3.0, 1.8e-4, 9.0, 1.5e-5
const J, B = 0.002, 1e-4
const PEAK = 220 * sqrt(2)

case_type(name) = name == "U1" ? :main_auxiliary : (name == "U2" ? :capacitor_start_run : :split_phase)

"""
    single_phase_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function single_phase_case_system(name)
    network = PhysicalNetwork()
    machine = InductionMachineSinglePhase(; winding_type=case_type(name), inertia_kg_m2=J, damping_N_m_s_rad=B)
    add_component!(network, "main", ACVoltageSource(; amplitude_V=PEAK, frequency_Hz=FREQ), "s", "ground")
    add_component!(network, "line", CurrentSensor(), "s", "a1")
    if name == "U1"
        add_component!(network, "auxiliary", ACVoltageSource(; amplitude_V=PEAK, frequency_Hz=FREQ, shift_deg=90),
            "b1", "ground")
        add_component!(network, "machine", machine, "a1", "ground", "b1", "ground", "r", "ground")
    else
        add_component!(network, "machine", machine, "a1", "ground", "r", "ground")
    end
    add_component!(network, "motion", RotationalMotionSensor(), "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

"""
    single_phase_reference(name, times_s)

기준해 기록 (2 × 시각 수): 선 전류 [A], 회전자 각속도 [rad/s].
"""
function single_phase_reference(name, times_s)
    type = case_type(name)
    q_matrix = [LLAS+LMS LMS; LMS LLAR+LMS]
    d_matrix = [LLBS+A^2 * LMS A^2 * LMS; A^2 * LMS A^2 * (LLAR + LMS)]
    switch_speed = 0.8 * 2pi * FREQ / P
    # 상태: i_qs, i_ds, i'_qr, i'_dr, v_C, ω. mode 1 = 기동 가지가 끊긴 뒤.
    function make_rhs(mode)
        return function rhs!(dx, x, t)
            iqs, ids, iqr, idr, vc, speed = x
            wr = P * speed
            vline = PEAK * sin(2pi * FREQ * t)
            psi_qr = LMS * iqs + (LLAR + LMS) * iqr
            psi_dr = A^2 * LMS * ids + A^2 * (LLAR + LMS) * idr
            dq = q_matrix \ [vline - RAS * iqs, -RAR * iqr + wr * psi_dr / A]
            rotor_d = -A^2 * RAR * idr - A * wr * psi_qr
            open = mode == 1 && type != :capacitor_start_run && type != :main_auxiliary
            if open
                dd = [0.0, rotor_d / (A^2 * (LLAR + LMS))]
                dvc = 0.0
            else
                if type == :main_auxiliary
                    vds = PEAK * cos(2pi * FREQ * t)
                    dvc = 0.0
                elseif type == :capacitor_start_run
                    resistance = mode == 1 ? RR : RS
                    capacitance = mode == 1 ? CR : CS
                    vds = vline - resistance * ids - vc
                    dvc = ids / capacitance
                else
                    vds = vline
                    dvc = 0.0
                end
                dd = d_matrix \ [vds - RBS * ids, rotor_d]
            end
            torque = P * (A * psi_qr * idr - psi_dr * iqr / A)
            dx[1] = dq[1]
            dx[2] = dd[1]
            dx[3] = dq[2]
            dx[4] = dd[2]
            dx[5] = dvc
            dx[6] = (torque - B * speed) / J
            return nothing
        end
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    advance(x, mode, t0, t1) = solve_ode(ODEProblem(make_rhs(mode), x, (t0, t1)), method).x[:, end]
    x = zeros(6)
    # 바꿈 29: 속도가 문턱을 한 번 넘은 뒤, 분상은 보조 권선 고정자 자속이, 기동·운전 용량은 보조 전류가 0을 지날 때 전환한다.
    waiting(x) = type == :split_phase ? d_matrix[1, 1] * x[2] + d_matrix[1, 2] * x[4] : x[2]
    armed = false
    mode = 0
    record = zeros(2, length(times_s))
    for (column, t) in enumerate(times_s)
        if column > 1 && (mode == 1 || type == :main_auxiliary)
            x = advance(x, mode, times_s[column - 1], t)
        elseif column > 1
            # 기동 가지가 붙어 있으면 기록 구간을 20개로 나눠 속도가 문턱을 넘는지 본다 (토크 맥동으로 구간 안에서
            # 넘었다가 내려올 수 있다).
            substeps = range(times_s[column - 1], t; length=21)
            for k in 2:21
                t0 = substeps[k - 1]
                next = advance(x, mode, t0, substeps[k])
                armed |= next[6] > switch_speed
                if mode == 0 && armed && waiting(x) * waiting(next) <= 0
                    # 끊기는 시각을 이분법으로 찾는다.
                    low = t0
                    high = substeps[k]
                    while high - low > 1e-13
                        middle = (low + high) / 2
                        if waiting(x) * waiting(advance(x, mode, t0, middle)) <= 0
                            high = middle
                        else
                            low = middle
                        end
                    end
                    x = advance(x, mode, t0, high)
                    mode = 1
                    if type == :split_phase
                        # 회전자 d축 자속 ψ'_dr는 이어진다: i'_dr += L_ms/(L'_lar + L_ms) i_ds, 그리고 i_ds = 0.
                        x[4] += LMS / (LLAR + LMS) * x[2]
                        x[2] = 0.0
                    end
                    next = advance(x, mode, high, substeps[k])
                end
                x = next
            end
        end
        open = mode == 1 && type == :split_phase
        record[1, column] = x[1] + (open ? 0.0 : x[2]) * (type == :main_auxiliary ? 0.0 : 1.0)
        record[2, column] = x[6]
    end
    return record
end

function single_phase_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
