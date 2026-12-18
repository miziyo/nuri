# 작업 310d: Stepper Motor, Unipolar Stepper Motor의 시험 모델 S1~S3과 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 문서 식 (권선 전류, ω, θ)을 NuriODE DOPRI5 (rtol 1e-12)로 푼 것이다.
# 권선은 사인 전압으로 미세 걸음 구동한다: v_A = V cos(2π f t), v_B = V sin(2π f t). 회전자는 부하 감쇠
# 1e-3 N·m·s/rad에 묶인다. 출력은 [i_A (단극은 i_A+), i_B (단극은 i_B+), ω]다.
# - S1: Stepper Motor 기본값 (R 0.55 Ω, L 1.5 mH, K_m 0.19, 1.8°, J 4.5e-5, B 8e-4), V 3 V, f 2 Hz. 0.5 s.
# - S2: Stepper Motor, T_d 0.05 N·m, R_m 100 Ω, 처음 각 0.01 rad, V 3 V, f 5 Hz. 0.5 s.
# - S3: Unipolar Stepper Motor (중간 탭 접지), T_d 0.02 N·m, v_A± = ±V cos, v_B± = ±V sin, V 3 V, f 2 Hz. 0.5 s.
module ElectricalStepperMotorsFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export STEPPER_CASE_NAMES, STEPPER_CASES, stepper_case_system, stepper_output_rows, stepper_reference_outputs,
    stepper_relative_error

const STEPPER_CASE_NAMES = ("S1", "S2", "S3")
const STEPPER_CASES = Dict(name => (stop_s=0.5, steps=500) for name in STEPPER_CASE_NAMES)

const DRIVE_V = 3.0
const LOAD_DAMPING = 1e-3

function case_parameters(name)
    common = (R=0.55, L=1.5e-3, Km=0.19, Td=0.0, G=0.0, Nr=50.0, J=4.5e-5, B=8e-4, angle0=0.0, f=2.0,
        unipolar=false)
    if name == "S2"
        return merge(common, (Td=0.05, G=1 / 100, angle0=0.01, f=5.0))
    elseif name == "S3"
        return merge(common, (Td=0.02, unipolar=true))
    end
    return common
end

function stepper_component(name)
    if name == "S1"
        return StepperMotor()
    elseif name == "S2"
        return StepperMotor(; detent_torque_N_m=0.05, magnetizing_resistance_Ohm=100, initial_angle_rad=0.01)
    end
    return UnipolarStepperMotor(; detent_torque_N_m=0.02)
end

function add_drive!(network, system, name, node, sign, cosine, f)
    add_component!(network, "source_$name", ControlledVoltageSource(), "s_$name", "ground")
    add_component!(network, "current_$name", CurrentSensor(), "s_$name", node)
    phase_rad = cosine ? pi / 2 : 0.0
    add_block!(system, "drive_$name", SineWave(; amplitude=sign * DRIVE_V, frequency_Hz=f, phase_rad=phase_rad))
    return "drive_$name"
end

function stepper_case_system(name)
    p = case_parameters(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    drives = String[]
    if p.unipolar
        # 출력 순서를 [i_A+, i_B+]로 하려고 A+, B+ 센서를 먼저 더한다.
        push!(drives, add_drive!(network, system, "ap", "ap", 1.0, true, p.f))
        push!(drives, add_drive!(network, system, "bp", "bp", 1.0, false, p.f))
        push!(drives, add_drive!(network, system, "am", "am", -1.0, true, p.f))
        push!(drives, add_drive!(network, system, "bm", "bm", -1.0, false, p.f))
        add_component!(network, "motor", stepper_component(name), "ap", "ground", "am", "bp", "ground", "bm",
            "ground", "r")
    else
        push!(drives, add_drive!(network, system, "a", "a", 1.0, true, p.f))
        push!(drives, add_drive!(network, system, "b", "b", 1.0, false, p.f))
        add_component!(network, "motor", stepper_component(name), "a", "ground", "b", "ground", "ground", "r")
    end
    add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=LOAD_DAMPING), "r", "ground")
    add_component!(network, "speed", RotationalMotionSensor(), "r", "ground")
    add_block!(system, "net", NetworkBlock(network))
    for (k, drive) in enumerate(drives)
        connect!(system, (drive, 1), ("net", k))
    end
    return system
end

# 회로망 출력에서 [i_A, i_B, ω] 행. 단극은 센서가 A+, B+, A−, B− 순서라 ω가 5행이다.
stepper_output_rows(name) = case_parameters(name).unipolar ? [1, 2, 5] : [1, 2, 3]

# ---------------------------------------------------------------------------------------------------------------
# 기준해: 문서 식.

function stepper_reference_model(name)
    p = case_parameters(name)
    windings = p.unipolar ? 4 : 2
    function rhs!(dx, x, t)
        speed = x[windings + 1]
        electrical = p.Nr * x[windings + 2]
        vA = DRIVE_V * cos(2pi * p.f * t)
        vB = DRIVE_V * sin(2pi * p.f * t)
        eA = -p.Km * speed * sin(electrical)
        eB = p.Km * speed * cos(electrical)
        if p.unipolar
            # 반 권선 A+, B+, A−, B− (상태 순서). e_A− = −e_A, e_B− = −e_B, v_A− = −v_A, v_B− = −v_B.
            dx[1] = (vA - p.R * x[1] - eA) / p.L
            dx[2] = (vB - p.R * x[2] - eB) / p.L
            dx[3] = (-vA - p.R * x[3] + eA) / p.L
            dx[4] = (-vB - p.R * x[4] + eB) / p.L
            iA = x[1] - x[3]
            iB = x[2] - x[4]
            emfA = 2eA
            emfB = 2eB
        else
            dx[1] = (vA - p.R * x[1] - eA) / p.L
            dx[2] = (vB - p.R * x[2] - eB) / p.L
            iA = x[1]
            iB = x[2]
            emfA = eA
            emfB = eB
        end
        torque = -p.Km * (iA - emfA * p.G) * sin(electrical) + p.Km * (iB - emfB * p.G) * cos(electrical) -
            p.Td * sin(4electrical)
        dx[windings + 1] = (torque - (p.B + LOAD_DAMPING) * speed) / p.J
        dx[windings + 2] = speed
        return nothing
    end
    state = zeros(windings + 2)
    state[end] = p.angle0
    output = x -> [x[1], x[2], x[windings + 1]]
    return rhs!, state, output
end

function stepper_reference_outputs(name, times_s)
    rhs!, state, output = stepper_reference_model(name)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    values = reduce(hcat, [output(state)])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function stepper_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
