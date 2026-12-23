# 작업 310m: Switched Reluctance Machine (3상, 다상)의 시험 모델 S1~S3과 기준해를 만든다.
#
# 매개변수는 문서 기본값 (R 3 Ω, λ_sat 0.43 Wb, L_max 4.6 mH, L_min 0.67 mH, J 0.01 kg·m²)에 감쇠 B를 더했다.
# 회전자 R에 부하 감쇠기 0.01 N·m·s/rad, 케이스 C는 기준점이다. 출력 [i_a, i_b, ω, θ]. 0~0.4 s, 800점.
# - S1: 3상, N_r 4, B 0.002. a 상 DC 30 V, b 상 사인 60 V 15 Hz, c 상은 5 Ω 저항으로 닫음. 처음 θ 0.4 rad.
# - S2: 4상, N_r 8. 네 상에 사인 80 V 25 Hz (90°씩 늦음). 처음 θ 0.1 rad.
# - S3: 5상, N_r 6. a, c, e 상에 사인 70 V 20 Hz (144°씩 늦음), b, d 상은 2 Ω 저항. 처음 θ −0.2 rad.
# 음 전류는 Simscape와 같이 λ = λ_sat (1 − exp(−i f))를 그대로 쓴다 (포화 안 함, PC 비교 170).
# 기준해는 상 전류를 상태로 쓴 따로 쓴 식 L_t di/dt = v − R i − (∂λ/∂θ) ω (L_t = ∂λ/∂i)과
# 토크 T = ∫₀ⁱ ∂λ/∂θ di (Gauss-Legendre 20점 적분)를 NuriODE DOPRI5 (rtol 1e-12)로 기록 점 사이마다 푼 것이다.
module ElectricalSwitchedReluctanceFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SRM_CASE_NAMES, SRM_CASES, srm_case_system, srm_output_rows, srm_reference_outputs, srm_relative_error

const SRM_CASE_NAMES = ("S1", "S2", "S3")
const SRM_CASES = Dict(name => (stop_s=0.4, steps=800) for name in SRM_CASE_NAMES)

const RESISTANCE_OHM = 3.0
const SATURATED_WB = 0.43
const ALIGNED_H = 0.0046
const UNALIGNED_H = 6.7e-4
const INERTIA = 0.01
const LOAD_DAMPING = 0.01
const PHASE_NAMES = ("a", "b", "c", "d", "e", "f")

# 상마다 (:dc, V), (:sine, 진폭, 주파수, 늦음 [deg]), (:resistor, R).
function case_setup(name)
    if name == "S1"
        return (phases=3, poles=4, damping=0.002, angle0=0.4,
            drives=[(:dc, 30.0, 0.0, 0.0), (:sine, 60.0, 15.0, 0.0), (:resistor, 5.0, 0.0, 0.0)])
    elseif name == "S2"
        return (phases=4, poles=8, damping=0.0, angle0=0.1,
            drives=[(:sine, 80.0, 25.0, -90.0 * (k - 1)) for k in 1:4])
    end
    return (phases=5, poles=6, damping=0.0, angle0=-0.2,
        drives=[(:sine, 70.0, 20.0, 0.0), (:resistor, 2.0, 0.0, 0.0), (:sine, 70.0, 20.0, -288.0),
            (:resistor, 2.0, 0.0, 0.0), (:sine, 70.0, 20.0, -576.0)])
end

function srm_case_system(name)
    setup = case_setup(name)
    network = PhysicalNetwork()
    positive_nodes = String[]
    for k in 1:setup.phases
        phase = PHASE_NAMES[k]
        kind, value, frequency, shift = setup.drives[k]
        if kind == :resistor
            add_component!(network, "resistor_$phase", Resistor(; resistance_Ohm=value), "p$phase", "ground")
        else
            if kind == :dc
                add_component!(network, "source_$phase", DCVoltageSource(; voltage_V=value), "s$phase", "ground")
            else
                add_component!(network, "source_$phase", ACVoltageSource(; amplitude_V=value, frequency_Hz=frequency,
                    shift_deg=shift), "s$phase", "ground")
            end
        end
        push!(positive_nodes, "p$phase")
    end
    # 출력 순서: a, b 상 전류 센서, 속도 센서.
    for k in 1:2
        phase = PHASE_NAMES[k]
        if setup.drives[k][1] == :resistor
            # 저항 상: 기계 k2 (마디 g상)에서 접지로 가는 전류를 잰다.
            add_component!(network, "current_$phase", CurrentSensor(), "g$phase", "ground")
        else
            add_component!(network, "current_$phase", CurrentSensor(), "s$phase", "p$phase")
        end
    end
    for k in 3:setup.phases
        phase = PHASE_NAMES[k]
        if setup.drives[k][1] != :resistor
            add_component!(network, "link_$phase", CurrentSensor(), "s$phase", "p$phase")
        end
    end
    negative_nodes = String[]
    for k in 1:setup.phases
        if k <= 2 && setup.drives[k][1] == :resistor
            push!(negative_nodes, "g$(PHASE_NAMES[k])")
        else
            push!(negative_nodes, "ground")
        end
    end
    machine = SwitchedReluctanceMachine(; phases=setup.phases, rotor_poles=setup.poles, inertia_kg_m2=INERTIA,
        damping_N_m_s_rad=setup.damping, initial_angle_rad=setup.angle0)
    add_component!(network, "machine", machine, positive_nodes..., negative_nodes..., "r", "ground")
    add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=LOAD_DAMPING), "r", "ground")
    add_component!(network, "speed", RotationalMotionSensor(; initial_angle_rad=setup.angle0), "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 회로망 출력 중 [i_a, i_b, ω, θ] 행 (다른 상의 연결 센서 출력은 건너뛴다).
function srm_output_rows(output_count)
    return [1, 2, output_count - 1, output_count]
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해.

# Gauss-Legendre 점과 가중치 ([−1, 1], Golub-Welsch).
function gauss_legendre(count)
    off_diagonal = [k / sqrt(4k^2 - 1) for k in 1:(count - 1)]
    decomposition = eigen(SymTridiagonal(zeros(count), off_diagonal))
    return decomposition.values, 2 .* decomposition.vectors[1, :] .^ 2
end

const GAUSS_POINTS, GAUSS_WEIGHTS = gauss_legendre(20)

function srm_reference_outputs(name, times_s)
    setup = case_setup(name)
    phases = setup.phases
    poles = setup.poles
    stroke = 2pi / (phases * poles)
    mean = (ALIGNED_H + UNALIGNED_H) / (2 * SATURATED_WB)
    ripple = (ALIGNED_H - UNALIGNED_H) / (2 * SATURATED_WB)
    shape(angle) = mean + ripple * cos(poles * angle)
    shape_slope(angle) = -ripple * poles * sin(poles * angle)
    # λ(i, θ) = λ_sat (1 − exp(−i f)).
    flux_angle_slope(current, angle) = SATURATED_WB * current * exp(-current * shape(angle)) * shape_slope(angle)
    function phase_torque(current, angle)
        half = current / 2
        total = 0.0
        for k in eachindex(GAUSS_POINTS)
            total += GAUSS_WEIGHTS[k] * flux_angle_slope(half * (GAUSS_POINTS[k] + 1), angle)
        end
        return half * total
    end
    function drive_voltage(k, current, t)
        kind, value, frequency, shift = setup.drives[k]
        if kind == :dc
            return value
        elseif kind == :resistor
            return -value * current
        end
        return value * sin(2pi * frequency * t + deg2rad(shift))
    end
    function rhs!(dx, x, t)
        speed = x[phases + 1]
        angle = x[phases + 2]
        torque = 0.0
        for k in 1:phases
            phase_angle = angle - (k - 1) * stroke
            current = x[k]
            incremental_H = SATURATED_WB * shape(phase_angle) * exp(-current * shape(phase_angle))
            emf = flux_angle_slope(current, phase_angle) * speed
            dx[k] = (drive_voltage(k, current, t) - RESISTANCE_OHM * current - emf) / incremental_H
            torque += phase_torque(current, phase_angle)
        end
        dx[phases + 1] = (torque - (setup.damping + LOAD_DAMPING) * speed) / INERTIA
        dx[phases + 2] = speed
        return nothing
    end
    output(x) = [x[1], x[2], x[phases + 1], x[phases + 2]]
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
    state = vcat(zeros(phases), 0.0, setup.angle0)
    values = reduce(hcat, [output(state)])
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        values = hcat(values, output(state))
    end
    return values
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function srm_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
