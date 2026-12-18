# 작업 310c: Induction Machine Squirrel Cage, Wound Rotor의 시험 모델 I1~I4와 기준해를 만든다.
#
# 기준해는 블록 코드 (정지 좌표계 dq0 자속 식)와 따로 쓴 abc 좌표 권선 식이다. 고정자·회전자 상 권선의 인덕턴스
# 행렬 L(θ_e) (상 자화 인덕턴스 L_ms = (2/3) L_m, 같은 장 상호 −L_ms/2, 고정자-회전자 L_ms cos(θ_e + α_j − α_i))
# 에 영상 보정 (고정자 (L_0 − L_ls)/3, 권선형 회전자 (L_rr − L_lr)/3)을 더하고
#     L di/dt = v − R i − ω_e (dL/dθ_e) i,   T_e = N i_sᵀ (dL_sr/dθ_e) i_r
# 를 NuriODE DOPRI5 (rtol 1e-12)로 푼다. 처음 전류와 속도는 0이다.
# 원천은 3상 전압 원천 (임피던스 없음, 60 Hz)이고 선 a에만 직렬 저항이 있다. 기계는 관성이 없으므로 회전자 절점에
# 관성 J와 감쇠 B를 둔다. 출력은 [선 a 전류, 선 b 전류, ω]다.
# - I1: 농형 단일 장, 기본값, 델타 결선 (권선 a: a→b), 선간 220 V, 선 저항 0.1 Ω, J 0.05, B 0.01. 0.5 s.
# - I2: 농형 이중 장 (기본값), Y 접지 결선, 영상 포함, N 2, 선간 380 V, 선 저항 0.5 Ω, J 0.05, B 0.01. 0.5 s.
# - I3: 농형 단일 장, Y 접지 결선, 영상 제외, 선간 380 V, 선 저항 0.5 Ω, J 0.05, B 0.01. 0.5 s.
# - I4: 권선형, 델타 고정자, 회전자 권선 x1r마다 1 Ω 접지 (x2r 접지), 선간 220 V, 선 저항 0.1 Ω, J 0.05, B 0.01. 0.5 s.
module ElectricalInductionMachinesFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export INDUCTION_CASE_NAMES, INDUCTION_CASES, induction_case_system, induction_reference_outputs,
    induction_relative_error

const INDUCTION_CASE_NAMES = ("I1", "I2", "I3", "I4")
const INDUCTION_CASES = Dict(name => (stop_s=0.5, steps=500) for name in INDUCTION_CASE_NAMES)

const FREQUENCY_HZ = 60.0
const INERTIA = 0.05
const DAMPING = 0.01
const ROTOR_EXTERNAL_OHM = 1.0
# 상 축 각 α_k (Park 변환 cos(θ − α_k)).
const AXIS_ANGLES = (0.0, 2pi / 3, -2pi / 3)

function case_parameters(name)
    base = 2pi * FREQUENCY_HZ
    common = (Rs=0.25, Lls=0.4 / base, Lm=17 / base, L0=0.4 / base, rotor_R=[0.14], rotor_L=[0.41 / base], N=1,
        connection=:delta, zero=true, wound=false, line_V=220.0, line_R=0.1)
    if name == "I2"
        return merge(common, (rotor_R=[0.28, 0.28], rotor_L=[0.82 / base, 0.82 / base], N=2, connection=:wye,
            line_V=380.0, line_R=0.5))
    elseif name == "I3"
        return merge(common, (connection=:wye, zero=false, line_V=380.0, line_R=0.5))
    elseif name == "I4"
        return merge(common, (wound=true,))
    end
    return common
end

function induction_component(name)
    if name == "I1"
        return InductionMachineSquirrelCage()
    elseif name == "I2"
        return InductionMachineSquirrelCage(; cage=:double, pole_pairs=2)
    elseif name == "I3"
        return InductionMachineSquirrelCage(; zero_sequence=:exclude)
    end
    return InductionMachineWoundRotor()
end

function induction_case_system(name)
    p = case_parameters(name)
    network = PhysicalNetwork()
    add_component!(network, "supply", ThreePhaseVoltageSource(; line_voltage_rms_V=p.line_V, frequency_Hz=FREQUENCY_HZ,
        impedance=:none), "sa", "sb", "c", "ground")
    add_component!(network, "current_a", CurrentSensor(), "sa", "xa")
    add_component!(network, "line_a", Resistor(; resistance_Ohm=p.line_R), "xa", "a")
    add_component!(network, "current_b", CurrentSensor(), "sb", "b")
    if p.connection == :delta
        stator = ("a", "b", "c", "b", "c", "a")
    else
        stator = ("a", "b", "c", "ground", "ground", "ground")
    end
    if p.wound
        rotor = ("ra", "rb", "rc", "ground", "ground", "ground")
        add_component!(network, "machine", induction_component(name), stator..., rotor..., "r", "ground")
        for phase in ("ra", "rb", "rc")
            add_component!(network, "external_$phase", Resistor(; resistance_Ohm=ROTOR_EXTERNAL_OHM), phase, "ground")
        end
    else
        add_component!(network, "machine", induction_component(name), stator..., "r", "ground")
    end
    add_component!(network, "inertia", Inertia(; inertia_kg_m2=INERTIA), "r")
    add_component!(network, "damper", RotationalDamper(; damping_N_m_s_rad=DAMPING), "r", "ground")
    add_component!(network, "speed", RotationalMotionSensor(), "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: abc 좌표 권선 식.

function supply_voltages(p, t)
    peak = sqrt(2) * p.line_V / sqrt(3)
    angle = 2pi * FREQUENCY_HZ * t
    return [peak * sin(angle), peak * sin(angle - 2pi / 3), peak * sin(angle + 2pi / 3)]
end

# 같은 장 안의 상 결합 행렬 K[i, j] = cos(α_j − α_i).
same_set_matrix() = [cos(AXIS_ANGLES[j] - AXIS_ANGLES[i]) for i in 1:3, j in 1:3]

# 고정자-회전자 결합 행렬과 그 θ_e 미분.
stator_rotor_matrix(electrical) = [cos(electrical + AXIS_ANGLES[j] - AXIS_ANGLES[i]) for i in 1:3, j in 1:3]
stator_rotor_slope(electrical) = [-sin(electrical + AXIS_ANGLES[j] - AXIS_ANGLES[i]) for i in 1:3, j in 1:3]

function inductance_matrices(p, electrical)
    sets = 1 + length(p.rotor_R)
    Lms = (2 / 3) * p.Lm
    K = same_set_matrix()
    L = zeros(3sets, 3sets)
    dL = zeros(3sets, 3sets)
    L[1:3, 1:3] .= p.Lls .* I(3) .+ Lms .* K .+ (p.L0 - p.Lls) / 3 .* ones(3, 3)
    for k in 1:(sets - 1)
        rows = (3k + 1):(3k + 3)
        L[rows, rows] .= p.rotor_L[k] .* I(3) .+ Lms .* K
        if p.wound
            # 회전자 영상 자속 ψ_0r = L_rr i_0r (L_rr = L_lr + L_m).
            L[rows, rows] .+= p.Lm / 3 .* ones(3, 3)
        end
        L[1:3, rows] .= Lms .* stator_rotor_matrix(electrical)
        L[rows, 1:3] .= transpose(L[1:3, rows])
        dL[1:3, rows] .= Lms .* stator_rotor_slope(electrical)
        dL[rows, 1:3] .= transpose(dL[1:3, rows])
        for j in (k + 1):(sets - 1)
            columns = (3j + 1):(3j + 3)
            L[rows, columns] .= Lms .* K
            L[columns, rows] .= Lms .* K
        end
    end
    return L, dL
end

function induction_reference_model(name)
    p = case_parameters(name)
    sets = 1 + length(p.rotor_R)
    count = 3sets
    resistances = vcat(fill(p.Rs, 3), [r for r in p.rotor_R for _ in 1:3])
    # 상태: 권선 전류 3·sets개, ω, θ_r.
    function rhs!(dx, x, t)
        currents = x[1:count]
        speed = x[count + 1]
        electrical = p.N * x[count + 2]
        L, dL = inductance_matrices(p, electrical)
        source = supply_voltages(p, t)
        stator = currents[1:3]
        voltages = zeros(count)
        if p.connection == :delta
            port = [source[1] - p.line_R * (stator[1] - stator[3]), source[2], source[3]]
            voltages[1:3] .= [port[1] - port[2], port[2] - port[3], port[3] - port[1]]
        else
            voltages[1:3] .= [source[1] - p.line_R * stator[1], source[2], source[3]]
        end
        if p.wound
            voltages[4:6] .= -ROTOR_EXTERNAL_OHM .* currents[4:6]
        end
        b = voltages .- resistances .* currents .- p.N * speed .* (dL * currents)
        if p.zero
            derivative = L \ b
        else
            # 고정자 영상 전류 0: 미지 공통 전압과 Σ di_s/dt = 0을 함께 푼다.
            constraint = zeros(1, count)
            constraint[1, 1:3] .= 1
            common = zeros(count)
            common[1:3] .= 1
            A = [L common; constraint 0.0]
            derivative = (A \ [b; 0.0])[1:count]
        end
        torque = p.N * dot(stator, dL[1:3, 4:count] * currents[4:count])
        dx[1:count] .= derivative
        dx[count + 1] = (torque - DAMPING * speed) / INERTIA
        dx[count + 2] = speed
        return nothing
    end
    state = zeros(count + 2)
    if p.connection == :delta
        output = x -> [x[1] - x[3], x[2] - x[1], x[count + 1]]
    else
        output = x -> [x[1], x[2], x[count + 1]]
    end
    return rhs!, state, output
end

function induction_reference_outputs(name, times_s)
    rhs!, state, output = induction_reference_model(name)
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
function induction_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
