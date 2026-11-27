# 기계 회로망 10개의 닫힌 해 오차, Simscape 차이와 종속 상태 수를 검사한다.
module MechanicalBenchmark

using LinearAlgebra: exp
using NuriNetwork
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: BlockSystem, Constant, add_block!, connect!, initial_state, simulate,
    simulation_derivatives!, simulation_internal_state
using Printf
using Test

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
const RECORD_STEPS = 100
const SIMSCAPE_LIMIT = 1e-7

# 020 B1의 한계다. 각 행에서 DOPRI5, BDF, NDF 순이며, 각 방법의 rtol은 TOLERANCES 순이다.
const CASES = (
    (name="M1", stop_s=1.0, outputs=2, dependents=0,
        limits=((1e-12, 1e-12, 1e-12), (3e-8, 3e-10, 3e-12), (2e-8, 2e-10, 2e-12))),
    (name="M2", stop_s=1.0, outputs=3, dependents=0,
        limits=((3e-6, 3e-8, 3e-10), (4e-5, 8e-7, 2e-8), (4e-5, 8e-7, 2e-8))),
    (name="M3", stop_s=0.2, outputs=2, dependents=0,
        limits=((4e-6, 3e-8, 3e-10), (7e-5, 2e-6, 3e-8), (7e-5, 2e-6, 3e-8))),
    (name="M4", stop_s=1.0, outputs=2, dependents=1,
        limits=((4e-6, 4e-8, 4e-10), (5e-5, 1e-6, 3e-8), (6e-5, 1e-6, 3e-8))),
    (name="M5", stop_s=1.0, outputs=3, dependents=1,
        limits=((5e-6, 5e-8, 5e-10), (7e-5, 2e-6, 3e-8), (7e-5, 2e-6, 3e-8))),
    (name="M6", stop_s=1.0, outputs=2, dependents=1,
        limits=((4e-6, 4e-8, 4e-10), (6e-5, 2e-6, 3e-8), (5e-5, 2e-6, 3e-8))),
    (name="M7", stop_s=1.0, outputs=3, dependents=0,
        limits=((3e-6, 2e-8, 2e-10), (2e-5, 5e-7, 2e-8), (2e-5, 5e-7, 2e-8))),
    (name="R1", stop_s=2.0, outputs=3, dependents=0,
        limits=((2e-5, 2e-7, 1e-9), (3e-4, 5e-6, 8e-8), (3e-4, 5e-6, 9e-8))),
    (name="R2", stop_s=2.0, outputs=3, dependents=0,
        limits=((3e-5, 2e-7, 2e-9), (2e-4, 5e-6, 1e-7), (2e-4, 5e-6, 1e-7))),
    (name="R3", stop_s=2.0, outputs=3, dependents=1,
        limits=((5e-6, 5e-8, 5e-10), (8e-5, 2e-6, 3e-8), (7e-5, 2e-6, 3e-8))),
)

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

# 닫힌 해의 계수는 prototypes/020-mechanical/analytic_check.jl에서 가져왔다.
# 상태 순서는 [위치, 속도]이며, 회전 모델에서는 각도와 각속도다.
function oscillator(mass_or_inertia, damping, stiffness, load, sensor_stiffness=0.0)
    matrix = [0.0 1.0; -stiffness/mass_or_inertia -damping/mass_or_inertia]
    forcing = [0.0, load / mass_or_inertia]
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

function analytic_outputs(problem, times_s)
    matrix, forcing, velocity_index, position_index, sensor_value = analytic_equations(problem.name)
    state_count = length(forcing)
    # dz/dt = A z + b, z(0) = 0이므로 [z(t); 1] = exp([A b; 0 0] t) [0; 1]이다.
    augmented = zeros(state_count + 1, state_count + 1)
    augmented[1:state_count, 1:state_count] = matrix
    augmented[1:state_count, end] = forcing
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

function simscape_outputs(problem, times_s)
    # simscape_mechanical.m의 ode15s 기준 기록이다. 열은 시간, 속도, 위치, 센서 순이다.
    path = joinpath(@__DIR__, "data", "simscape_mechanical_$(problem.name).csv")
    lines = readlines(path)
    rows = [parse.(Float64, split(line, ',')) for line in lines[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:(problem.outputs + 1), :]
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

function check_model(problem)
    block, source_value = build_model(problem.name)
    @test dependent_count(block, source_value) == problem.dependents
    system = BlockSystem()
    add_block!(system, "force", Constant(source_value))
    add_block!(system, "net", block)
    connect!(system, ("force", 1), ("net", 1))

    times_s = range(0.0, problem.stop_s; length=RECORD_STEPS + 1)
    analytic = analytic_outputs(problem, times_s)
    simscape = simscape_outputs(problem, times_s)
    for (method_index, (label, method_type)) in enumerate(METHODS)
        for (tolerance_index, rtol) in enumerate(TOLERANCES)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(system, method; t_end=problem.stop_s, n_steps=RECORD_STEPS)
            outputs = result.outputs["net"]
            analytic_error = relative_error(outputs, analytic)
            simscape_error = relative_error(outputs, simscape)
            @printf("MECHANICAL %s %s rtol=%.0e analytic=%.3e simscape=%.3e\n",
                problem.name, label, rtol, analytic_error, simscape_error)
            @test analytic_error <= problem.limits[method_index][tolerance_index]
            if rtol == 1e-10
                @test simscape_error <= SIMSCAPE_LIMIT
            end
        end
    end
    return nothing
end

@testset "020 기계 회로망 B1~B3" begin
    for problem in CASES
        @testset "$(problem.name)" begin
            check_model(problem)
        end
    end
end

end
