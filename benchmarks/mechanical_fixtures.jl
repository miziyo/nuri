# 기계 기본 부품과 기구의 모델, 닫힌 해, 수치 비교 도구를 공유한다.
module MechanicalFixtures

using LinearAlgebra: I, exp
using NuriNetwork
using NuriSystem: BlockSystem, Constant, add_block!, connect!, initial_state,
    simulation_derivatives!, simulation_internal_state

function build_model(name)
    network = PhysicalNetwork()
    # 시제품 build()와 같은 순서로 상태와 대수 미지수의 번호를 매긴다.
    if startswith(name, "M")
        add_component!(network, "sensor", TranslationalMotionSensor(), "m", "ground")
    else
        add_component!(network, "sensor", RotationalMotionSensor(), "m", "ground")
    end
    if name == "M1"
        add_component!(network, "mass", Mass(; mass_kg=1), "m")
        add_component!(network, "source", ControlledForceSource(), "m", "ground")
        source_value = 1.0
    elseif name == "M2"
        add_component!(network, "mass", Mass(; mass_kg=2), "m")
        add_component!(network, "fs", ForceSensor(), "m", "fc")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=800), "fc", "ground")
        add_component!(network, "d", TranslationalDamper(; damping_N_s_m=8), "m", "ground")
        add_component!(network, "source", ControlledForceSource(), "m", "ground")
        source_value = 10.0
    elseif name == "M3"
        add_component!(network, "mass", Mass(; mass_kg=1), "m")
        spring = TranslationalSpring(; stiffness_N_m=1e4, initial_deformation_m=0.01)
        add_component!(network, "k", spring, "m", "ground")
        add_component!(network, "d", TranslationalDamper(; damping_N_s_m=10), "m", "ground")
        add_component!(network, "source", ControlledForceSource(), "m", "ground")
        source_value = 0.0
    elseif name == "M4"
        add_component!(network, "m1", Mass(; mass_kg=1), "m")
        add_component!(network, "m2", Mass(; mass_kg=3), "m")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=400), "m", "ground")
        add_component!(network, "d", TranslationalDamper(; damping_N_s_m=4), "m", "ground")
        add_component!(network, "source", ControlledForceSource(), "m", "ground")
        source_value = 2.0
    elseif name == "M5"
        add_component!(network, "mass", Mass(; mass_kg=1), "m")
        add_component!(network, "fs", ForceSensor(), "fr", "ground")
        add_component!(network, "k1", TranslationalSpring(; stiffness_N_m=300), "fr", "n")
        add_component!(network, "k2", TranslationalSpring(; stiffness_N_m=600), "m", "n")
        add_component!(network, "d", TranslationalDamper(; damping_N_s_m=2), "m", "ground")
        add_component!(network, "source", ControlledForceSource(), "m", "ground")
        source_value = 1.0
    elseif name == "M6"
        add_component!(network, "mass", Mass(; mass_kg=1), "m")
        add_component!(network, "b", TranslationalInerter(; inertance_kg=0.5), "m", "ground")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=100), "m", "ground")
        add_component!(network, "source", ControlledForceSource(), "m", "ground")
        source_value = 1.0
    elseif name == "M7"
        add_component!(network, "mass", Mass(; mass_kg=1), "m")
        add_component!(network, "d", TranslationalDamper(; damping_N_s_m=5), "a", "m")
        add_component!(network, "fs", ForceSensor(), "a", "fc")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=200), "fc", "m")
        add_component!(network, "source", ControlledVelocitySource(), "a", "ground")
        source_value = 0.5
    elseif name == "R1"
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.02), "m")
        add_component!(network, "fs", TorqueSensor(), "m", "fc")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=5), "fc", "ground")
        add_component!(network, "d", RotationalDamper(; damping_N_m_s_rad=0.01), "m", "ground")
        add_component!(network, "source", ControlledTorqueSource(), "m", "ground")
        source_value = 0.1
    elseif name == "R2"
        add_component!(network, "J2", Inertia(; inertia_kg_m2=0.03), "m")
        add_component!(network, "J1", Inertia(; inertia_kg_m2=0.01), "j1")
        add_component!(network, "fs", TorqueSensor(), "j1", "fc")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=2), "fc", "m")
        add_component!(network, "d", RotationalDamper(; damping_N_m_s_rad=0.005), "j1", "m")
        add_component!(network, "source", ControlledTorqueSource(), "j1", "ground")
        source_value = 0.05
    elseif name == "R3"
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.01), "m")
        add_component!(network, "b", RotationalInerter(; inertance_kg_m2=0.02), "m", "ground")
        add_component!(network, "d", RotationalDamper(; damping_N_m_s_rad=0.01), "m", "ground")
        add_component!(network, "fs", TorqueSensor(), "a", "fc")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=1), "fc", "m")
        add_component!(network, "source", ControlledAngularVelocitySource(), "a", "ground")
        source_value = 2.0
    else
        throw(ArgumentError("unknown mechanical benchmark model $name"))
    end
    return NetworkBlock(network), source_value
end

# 021 시제품 build()의 부품 추가 순서로 상태와 대수 미지수를 번호 붙인다.
function build_mechanism(name)
    network = PhysicalNetwork()
    if name in ("G1", "S1", "S2")
        add_component!(network, "sensor", RotationalMotionSensor(), "out", "ground")
    else
        add_component!(network, "sensor", TranslationalMotionSensor(), "out", "ground")
    end

    if name == "G1"
        add_component!(network, "gear", GearBox(; ratio=5), "gs", "out")
        add_component!(network, "JS", Inertia(; inertia_kg_m2=0.01), "js")
        add_component!(network, "src", ControlledTorqueSource(), "js", "ground")
        add_component!(network, "ts", TorqueSensor(), "js", "gs")
        add_component!(network, "JO", Inertia(; inertia_kg_m2=0.2), "out")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=2.0), "out", "ground")
        add_component!(network, "d", RotationalDamper(; damping_N_m_s_rad=0.05), "out", "ground")
        source_value = 0.1
    elseif name == "L1"
        add_component!(network, "lever", Lever(; arm_AC_m=0.1, arm_BC_m=0.3), "a", "b", "lc")
        add_component!(network, "mA", Mass(; mass_kg=1.0), "a")
        add_component!(network, "src", ControlledForceSource(), "a", "ground")
        add_component!(network, "mB", Mass(; mass_kg=2.0), "b")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=100.0), "b", "ground")
        add_component!(network, "fs", ForceSensor(), "lc", "out")
        add_component!(network, "mC", Mass(; mass_kg=0.5), "out")
        add_component!(network, "d", TranslationalDamper(; damping_N_s_m=3.0), "out", "ground")
        source_value = 1.0
    elseif name in ("W1", "W2")
        orientation = name == "W1" ? :positive : :negative
        add_component!(network, "wheel", WheelAndAxle(; radius_m=0.05, orientation), "j", "wp")
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.001), "j")
        add_component!(network, "src", ControlledTorqueSource(), "j", "ground")
        add_component!(network, "fs", ForceSensor(), "wp", "out")
        add_component!(network, "m", Mass(; mass_kg=2.0), "out")
        add_component!(network, "d", TranslationalDamper(; damping_N_s_m=4.0), "out", "ground")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=30.0), "out", "ground")
        source_value = 0.2
    elseif name in ("S1", "S2")
        if name == "S1"
            gear = SimpleGear(; ratio=2, output_direction=:opposite,
                base_viscous_N_m_s_rad=0.002, follower_viscous_N_m_s_rad=0.003)
        else
            gear = SimpleGear(; ratio=2, output_direction=:same)
        end
        add_component!(network, "gear", gear, "jb", "gf")
        add_component!(network, "JB", Inertia(; inertia_kg_m2=0.01), "jb")
        add_component!(network, "src", ControlledTorqueSource(), "jb", "ground")
        add_component!(network, "ts", TorqueSensor(), "gf", "out")
        add_component!(network, "JF", Inertia(; inertia_kg_m2=0.05), "out")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=1.0), "out", "ground")
        source_value = 0.1
    elseif name in ("P1", "P2")
        if name == "P1"
            gear = RackAndPinion(; radius_m=0.05, pinion_viscous_N_m_s_rad=0.001, rack_viscous_N_s_m=0.5)
        else
            gear = RackAndPinion(; parameterization=:tooth, teeth_count=20, tooth_spacing_m=0.005,
                rack_direction=:negative)
        end
        add_component!(network, "rack", gear, "j", "rr")
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.001), "j")
        add_component!(network, "src", ControlledTorqueSource(), "j", "ground")
        add_component!(network, "fs", ForceSensor(), "rr", "out")
        add_component!(network, "m", Mass(; mass_kg=1.0), "out")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=50.0), "out", "ground")
        source_value = 0.2
    else
        throw(ArgumentError("알 수 없는 기구 모델 $name"))
    end
    return NetworkBlock(network), source_value
end

# 닫힌 해의 계수는 prototypes/020-mechanical/analytic_check.jl에서 가져왔다.
# 상태 순서는 [위치, 속도]이며, 회전 모델에서는 각도와 각속도다.
function oscillator_equations(mass_or_inertia, damping, stiffness, load)
    matrix = [0.0 1.0; -stiffness/mass_or_inertia -damping/mass_or_inertia]
    forcing = [0.0, load / mass_or_inertia]
    return matrix, forcing
end

function oscillator(mass_or_inertia, damping, stiffness, load, sensor_stiffness=0.0)
    matrix, forcing = oscillator_equations(mass_or_inertia, damping, stiffness, load)
    return matrix, forcing, 2, 1, state -> sensor_stiffness * state[1]
end

function driven_oscillator(mass_or_inertia, damping, stiffness, source_speed, damping_load)
    # 원천 위치를 세 번째 상태로 더한다. d(원천 위치)/dt = 원천 속도.
    matrix = [0.0 1.0 0.0; -stiffness/mass_or_inertia -damping/mass_or_inertia stiffness/mass_or_inertia; 0.0 0.0 0.0]
    forcing = [0.0, damping_load / mass_or_inertia, source_speed]
    return matrix, forcing, 2, 1, state -> stiffness * (state[3] - state[1])
end

function coupled_rotors()
    first_inertia_kg_m2 = 0.01
    second_inertia_kg_m2 = 0.03
    stiffness_N_m_rad = 2.0
    damping_N_m_s_rad = 0.005
    first_stiffness = stiffness_N_m_rad / first_inertia_kg_m2
    first_damping = damping_N_m_s_rad / first_inertia_kg_m2
    second_stiffness = stiffness_N_m_rad / second_inertia_kg_m2
    second_damping = damping_N_m_s_rad / second_inertia_kg_m2
    # 상태 [θ₁, ω₁, θ₂, ω₂]에서 두 번째 관성기의 운동을 읽는다.
    matrix = [
        0.0 1.0 0.0 0.0
        -first_stiffness -first_damping first_stiffness first_damping
        0.0 0.0 0.0 1.0
        second_stiffness second_damping -second_stiffness -second_damping
    ]
    forcing = [0.0, 0.05 / first_inertia_kg_m2, 0.0, 0.0]
    return matrix, forcing, 4, 3, state -> stiffness_N_m_rad * (state[1] - state[3])
end

function analytic_equations(name)
    if name == "M1"
        return oscillator(1.0, 0.0, 0.0, 1.0)
    elseif name == "M2"
        return oscillator(2.0, 8.0, 800.0, 10.0, 800.0)
    elseif name == "M3"
        # 센서 위치 p는 0에서 시작하므로 스프링 힘은 k(p + 0.01)이다.
        return oscillator(1.0, 10.0, 1e4, -1e4 * 0.01)
    elseif name == "M4"
        return oscillator(4.0, 4.0, 400.0, 2.0)
    elseif name == "M5"
        stiffness_N_m = 1 / (1 / 300 + 1 / 600)
        return oscillator(1.0, 2.0, stiffness_N_m, 1.0, stiffness_N_m)
    elseif name == "M6"
        return oscillator(1.5, 0.0, 100.0, 1.0)
    elseif name == "M7"
        return driven_oscillator(1.0, 5.0, 200.0, 0.5, 5.0 * 0.5)
    elseif name == "R1"
        return oscillator(0.02, 0.01, 5.0, 0.1, 5.0)
    elseif name == "R2"
        return coupled_rotors()
    elseif name == "R3"
        return driven_oscillator(0.03, 0.01, 1.0, 2.0, 0.0)
    end
    throw(ArgumentError("unknown analytic mechanical benchmark model $name"))
end

function augmented_equations(matrix, forcing)
    state_count = length(forcing)
    # dz/dt = A z + b, z(0) = 0이므로 [z(t); 1] = exp([A b; 0 0] t) [0; 1]이다.
    augmented = zeros(state_count + 1, state_count + 1)
    augmented[1:state_count, 1:state_count] = matrix
    augmented[1:state_count, end] = forcing
    return augmented
end

function analytic_outputs(problem, times_s)
    matrix, forcing, velocity_index, position_index, sensor_value = analytic_equations(problem.name)
    augmented = augmented_equations(matrix, forcing)
    outputs = zeros(problem.outputs, length(times_s))
    for (i, t) in enumerate(times_s)
        solution = exp(augmented * t)[:, end]
        outputs[1, i] = solution[velocity_index]
        outputs[2, i] = solution[position_index]
        if problem.outputs == 3
            outputs[3, i] = sensor_value(solution)
        end
    end
    return outputs
end

# 021 analytic_check.jl의 닫힌 해. 저장 부품을 출력 좌표로 환산한 뒤 센서 힘·토크를 복원한다.
function mechanism_equations(name)
    if name == "G1"
        ratio = 5.0
        source_inertia_kg_m2 = 0.01
        output_inertia_kg_m2 = 0.2
        torque_N_m = 0.1
        equivalent_inertia_kg_m2 = output_inertia_kg_m2 + ratio^2 * source_inertia_kg_m2
        matrix, forcing = oscillator_equations(equivalent_inertia_kg_m2, 0.05, 2.0, ratio * torque_N_m)
        output = (values, rates) -> [values[2], values[1], torque_N_m - source_inertia_kg_m2 * ratio * rates[2]]
    elseif name == "L1"
        output_from_A = 0.75
        output_from_B = 0.25
        output_mass_kg = 0.5
        damping_N_s_m = 3.0
        cross_mass_kg = output_from_A * output_from_B * output_mass_kg
        mass_A_kg = 1.0 + output_from_A^2 * output_mass_kg
        mass_B_kg = 2.0 + output_from_B^2 * output_mass_kg
        mass_matrix = [mass_A_kg cross_mass_kg; cross_mass_kg mass_B_kg]
        stiffness = [0.0 0.0; 0.0 100.0]
        damping = damping_N_s_m * [
            output_from_A^2 output_from_A * output_from_B
            output_from_A * output_from_B output_from_B^2
        ]
        # 상태 [x_A, x_B, v_A, v_B]의 가속도는 M⁻¹(F − Kx − Dv)다.
        matrix = [zeros(2, 2) I; -(mass_matrix \ stiffness) -(mass_matrix \ damping)]
        forcing = vcat(zeros(2), mass_matrix \ [1.0, 0.0])
        output = function (values, rates)
            velocity_m_s = output_from_A * values[3] + output_from_B * values[4]
            position_m = output_from_A * values[1] + output_from_B * values[2]
            acceleration_m_s2 = output_from_A * rates[3] + output_from_B * rates[4]
            force_N = output_mass_kg * acceleration_m_s2 + damping_N_s_m * velocity_m_s
            return [velocity_m_s, position_m, force_N]
        end
    elseif name in ("W1", "W2")
        direction = name == "W1" ? 1.0 : -1.0
        radius_m = 0.05
        mass_kg = 2.0
        damping_N_s_m = 4.0
        stiffness_N_m = 30.0
        equivalent_mass_kg = mass_kg + 0.001 / radius_m^2
        matrix, forcing = oscillator_equations(equivalent_mass_kg, damping_N_s_m, stiffness_N_m,
            direction * 0.2 / radius_m)
        output = function (values, rates)
            force_N = mass_kg * rates[2] + damping_N_s_m * values[2] + stiffness_N_m * values[1]
            return [values[2], values[1], force_N]
        end
    elseif name in ("S1", "S2")
        signed_ratio = name == "S1" ? -2.0 : 2.0
        base_damping_N_m_s_rad = name == "S1" ? 0.002 : 0.0
        follower_damping_N_m_s_rad = name == "S1" ? 0.003 : 0.0
        follower_inertia_kg_m2 = 0.05
        stiffness_N_m_rad = 1.0
        equivalent_inertia_kg_m2 = follower_inertia_kg_m2 + signed_ratio^2 * 0.01
        equivalent_damping_N_m_s_rad = follower_damping_N_m_s_rad + signed_ratio^2 * base_damping_N_m_s_rad
        matrix, forcing = oscillator_equations(equivalent_inertia_kg_m2, equivalent_damping_N_m_s_rad,
            stiffness_N_m_rad, signed_ratio * 0.1)
        output = (values, rates) -> [values[2], values[1],
            follower_inertia_kg_m2 * rates[2] + stiffness_N_m_rad * values[1]]
    elseif name in ("P1", "P2")
        direction = name == "P1" ? 1.0 : -1.0
        radius_m = name == "P1" ? 0.05 : 20 * 0.005 / (2π)
        pinion_damping_N_m_s_rad = name == "P1" ? 0.001 : 0.0
        rack_damping_N_s_m = name == "P1" ? 0.5 : 0.0
        mass_kg = 1.0
        stiffness_N_m = 50.0
        equivalent_mass_kg = mass_kg + 0.001 / radius_m^2
        equivalent_damping_N_s_m = rack_damping_N_s_m + pinion_damping_N_m_s_rad / radius_m^2
        matrix, forcing = oscillator_equations(equivalent_mass_kg, equivalent_damping_N_s_m,
            stiffness_N_m, direction * 0.2 / radius_m)
        output = (values, rates) -> [values[2], values[1], mass_kg * rates[2] + stiffness_N_m * values[1]]
    else
        throw(ArgumentError("알 수 없는 기구 모델 $name"))
    end
    return matrix, forcing, output
end

function mechanism_analytic_outputs(name, times_s)
    matrix, forcing, output = mechanism_equations(name)
    state_count = length(forcing)
    augmented = augmented_equations(matrix, forcing)
    outputs = zeros(3, length(times_s))
    for (i, t) in enumerate(times_s)
        values = exp(augmented * t)[1:state_count, end]
        outputs[:, i] = output(values, matrix * values + forcing)
    end
    return outputs
end

function relative_error(outputs, reference)
    # 각 출력의 전체 기록에서 최대 오차를 구해 그 출력의 기준 최대 크기로 나눈다.
    worst = 0.0
    for row in axes(reference, 1)
        expected = view(reference, row, :)
        error = maximum(abs, view(outputs, row, :) - expected)
        worst = max(worst, error / maximum(abs, expected))
    end
    return worst
end

function dependent_count(block, source_value)
    work = simulation_internal_state(block)
    x = initial_state(block)
    simulation_derivatives!(zeros(length(x)), block, x, [source_value], 0.0, work, nothing)
    if isnothing(work.reduction)
        return 0
    end
    return size(work.reduction.left_null, 2)
end

function mechanical_system(block, source_value; source_name="value")
    system = BlockSystem()
    add_block!(system, source_name, Constant(source_value))
    add_block!(system, "net", block)
    connect!(system, (source_name, 1), ("net", 1))
    return system
end

function record_columns(path)
    lines = readlines(path)
    rows = [parse.(Float64, split(line, ',')) for line in lines[2:end]]
    return reduce(hcat, rows)
end

end
