# 작업 502e 실린더 마찰의 시험 모델 F1 (IL), F2 (TL)이다.
# F1: 502 L2 (복동 작동기 (IL)) 회로에 Cylinder Friction (IL)을 방 a, b와 피스톤 r, 바닥 사이에 더한다.
#     독립 기준해는 502 L2 식 (il_actuators_fixtures.jl)에 마찰력을 빼서 NuriODE DOPRI5 (rtol 1e-12)로 푼다.
# F2: 502b T2 (복동 작동기 (TL)) 회로에 Cylinder Friction (TL)을 같은 자리에 더한다. 기준해는 같은 회로의
#     BDF rtol 1e-12 풀이 (수렴 확인)이고, 식은 Simscape 기록으로 확인한다.
module CylinderFrictionFixtures

using NuriNetwork
using NuriODE: BDF, DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!, simulate

include("il_actuators_fixtures.jl")
using .ILActuatorsFixtures
include("fluid_actuators_fixtures.jl")
using .FluidActuatorsFixtures

export CYLINDER_FRICTION_MODELS, CYLINDER_FRICTION_STEPS, CYLINDER_FRICTION_END_S, CYLINDER_FRICTION,
    build_cylinder_friction_system, cylinder_friction_outputs, cylinder_friction_reference, cylinder_friction_simscape,
    cylinder_friction_relative_error

const CYLINDER_FRICTION_MODELS = ("F1", "F2")
const CYLINDER_FRICTION_STEPS = 100
const CYLINDER_FRICTION_END_S = 1.0
# 마찰 매개변수. 압력 계수를 키워 (1e-4 N/Pa) 압력에 따른 쿨롱 힘이 보이게 한다.
const CYLINDER_FRICTION = (breakaway_ratio=1.5, breakaway_velocity_m_s=0.01, preload_N=20.0,
    coulomb_coefficient_N_Pa=1e-4, viscous_N_s_m=100.0)
const ATMOSPHERIC_PA = 101325.0

function build_cylinder_friction_network(name)
    if name == "F1"
        network = ILActuatorsFixtures.build_il_actuators_network("L2")
        add_component!(network, "friction", CylinderFrictionIL(; CYLINDER_FRICTION...), "a", "b", "ground", "r")
        return network
    end
    network = FluidActuatorsFixtures.build_fluid_actuators_network("T2")
    add_component!(network, "friction", CylinderFrictionTL(; CYLINDER_FRICTION...), "a", "b", "ground", "r")
    return network
end

"""
    build_cylinder_friction_system(name)

F1은 502 L2, F2는 502b T2와 같은 입력 (방 A 유입 0.15 sin(2πt) + 0.15 kg/s)이다.
출력 F1: v, x, p_A, p_B. F2: v, x, p_A, T_A, p_B, T_B.
"""
function build_cylinder_friction_system(name)
    system = BlockSystem()
    add_block!(system, "u", SineWave(; amplitude=0.15, bias=0.15, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_cylinder_friction_network(name)))
    connect!(system, ("u", 1), ("net", 1))
    return system
end

cylinder_friction_outputs(name, outputs) = name == "F2" ? FluidActuatorsFixtures.fluid_actuators_outputs("T2", outputs) :
    outputs

# ---------------------------------------------------------------------------
# 독립 기준해 (F1)
# ---------------------------------------------------------------------------

# 마찰력 f(v; F_c): c_v v + √(2e) (R − 1) F_c (v/v_s) exp(−(v/v_s)²) + F_c tanh(v/v_C), v_s = √2 v_brk, v_C = v_brk/10.
# F_c = F_pre + f_c (max(p_A − p_atm, 0) + max(p_B − p_atm, 0)).
function friction_force(velocity, p_A, p_B)
    parameters = CYLINDER_FRICTION
    gauge_sum = max(p_A - ATMOSPHERIC_PA, 0.0) + max(p_B - ATMOSPHERIC_PA, 0.0)
    coulomb = parameters.preload_N + parameters.coulomb_coefficient_N_Pa * gauge_sum
    stribeck_velocity = sqrt(2) * parameters.breakaway_velocity_m_s
    ratio = velocity / stribeck_velocity
    stribeck = sqrt(2 * exp(1)) * (parameters.breakaway_ratio - 1) * coulomb * ratio * exp(-ratio^2)
    return parameters.viscous_N_s_m * velocity + stribeck + coulomb * tanh(velocity / (parameters.breakaway_velocity_m_s / 10))
end

# 상태 [p_A, p_B, x, v]. 502 L2 식에서 부하 식에 −f/m을 더한다.
function friction_rhs!(dx, state, t)
    spec = ILActuatorsFixtures.IL_ACTUATORS.L2
    ILActuatorsFixtures.actuator_rhs!(dx, state, spec, t)
    dx[4] -= friction_force(state[4], state[1], state[2]) / spec.inertia
    return nothing
end

"""
    cylinder_friction_reference(name)

F1: 출력 시각 101개의 (v, x, p_A, p_B), NuriODE DOPRI5 rtol 1e-12.
F2: 같은 회로의 BDF rtol 1e-12 풀이.
"""
function cylinder_friction_reference(name)
    times_s = collect(range(0.0, CYLINDER_FRICTION_END_S; length=CYLINDER_FRICTION_STEPS + 1))
    if name == "F2"
        result = simulate(build_cylinder_friction_system(name), BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15);
            t_end=CYLINDER_FRICTION_END_S, n_steps=CYLINDER_FRICTION_STEPS)
        return (times_s=times_s, outputs=cylinder_friction_outputs(name, result.outputs["net"]))
    end
    spec = ILActuatorsFixtures.IL_ACTUATORS.L2
    x0 = [ILActuatorsFixtures.start_pressure_A(spec), ATMOSPHERIC_PA, spec.start, 0.0]
    problem = ODEProblem(friction_rhs!, x0, (0.0, CYLINDER_FRICTION_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15))
    columns = [[x0[4], x0[3], x0[1], x0[2]]]
    for t in times_s[2:end]
        state = copy(advance_dopri5_to!(integrator, t))
        push!(columns, [state[4], state[3], state[1], state[2]])
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    cylinder_friction_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_cylinder_friction_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function cylinder_friction_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_cylinder_friction_$name.csv")
    if !isfile(path)
        return nothing
    end
    header, rows... = readlines(path)
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    cylinder_friction_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function cylinder_friction_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
