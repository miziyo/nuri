# 작업 502 작동기 (IL)의 시험 모델 L1 (단동), L2 (복동), R1 (단동 회전), R2 (복동 회전)과 독립 기준해다.
# 회로: 대기 저장조 n0 → 질량 유량 원천 (입력 ṁ(t) = 0.15 sin(2πt) + 0.15 kg/s) → 방 A, 방 A → 층류 누설 → n0.
# 복동은 방 B → 층류 누설 → n0. 피스톤 (축)에는 질량 (관성), 스프링, 감쇠기가 바닥에 이어진다.
# 압력이 올라 피스톤이 행정 끝 (Hard Stop)에 닿았다가 유량이 줄면 스프링에 밀려 돌아온다.
# 기준해는 블록 코드를 쓰지 않고 상태 [p_A, (p_B), x, v]의 식을 이 파일에서 세워 NuriODE DOPRI5 (rtol 1e-12)로 푼다.
module ILActuatorsFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export IL_ACTUATORS_MODELS, IL_ACTUATORS_STEPS, IL_ACTUATORS_END_S, IL_ACTUATORS_REFERENCE_LIMITS, IL_ACTUATORS,
    build_il_actuators_network, build_il_actuators_system, il_actuators_reference, il_actuators_simscape,
    il_actuators_relative_error

const IL_ACTUATORS_MODELS = ("L1", "L2", "R1", "R2")
const IL_ACTUATORS_STEPS = 100
const IL_ACTUATORS_END_S = 1.0
const IL_ACTUATORS_FLUID = (density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
const ATMOSPHERIC_PA = 101325.0
# 방 A 유입 ṁ(t) = A sin(2πνt) + b [kg/s] (0 이상).
const INFLOW = (0.15, 0.15, 1.0)
# 층류 누설 (원 d, L): 방마다 하나.
const LEAKAGE = (diameter_m=2e-3, length_m=0.1)

# 작동기와 부하. 직선: 면적 [m²], 행정 [m], 질량 [kg], 스프링 [N/m], 감쇠 [N·s/m], 멈춤 강성 [N/m]·감쇠 [N·s/m]·전이 [m].
# 회전: 체적 변위 [m³/rad], 행정 [rad], 관성 [kg·m²], 스프링 [N·m/rad], 감쇠 [N·m·s/rad], 멈춤은 회전 단위.
const IL_ACTUATORS = (
    L1=(rotary=false, chambers=1, factor_A=1e-3, factor_B=0.0, stroke=0.1, dead_A=1e-5, dead_B=1e-5, start=0.02,
        inertia=5.0, spring=2e3, damping=200.0, stop_stiffness=1e7, stop_damping=1e3, transition=1e-4),
    L2=(rotary=false, chambers=2, factor_A=1e-3, factor_B=6e-4, stroke=0.1, dead_A=1e-5, dead_B=2e-5, start=0.02,
        inertia=5.0, spring=2e3, damping=200.0, stop_stiffness=1e7, stop_damping=1e3, transition=1e-4),
    R1=(rotary=true, chambers=1, factor_A=1e-5, factor_B=0.0, stroke=0.1, dead_A=1e-5, dead_B=1e-5, start=0.02,
        inertia=0.01, spring=50.0, damping=2.0, stop_stiffness=1e5, stop_damping=10.0, transition=1e-3),
    R2=(rotary=true, chambers=2, factor_A=1e-5, factor_B=6e-6, stroke=0.1, dead_A=1e-5, dead_B=2e-5, start=0.02,
        inertia=0.01, spring=50.0, damping=2.0, stop_stiffness=1e5, stop_damping=10.0, transition=1e-3),
)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다. 행정 끝의 꺾인 힘 때문에 BDF, NDF는 rtol에 비해 천천히 준다.
const IL_ACTUATORS_REFERENCE_LIMITS = (
    L1=((8e-7, 6e-9, 6e-11), (3e-3, 9e-6, 4e-7), (2e-3, 5e-6, 4e-7)),
    L2=((6e-6, 6e-8, 5e-10), (7e-4, 2e-5, 6e-8), (2e-3, 1e-5, 3e-7)),
    R1=((7e-6, 3e-8, 3e-10), (2e-4, 4e-6, 1e-7), (2e-4, 4e-6, 1e-7)),
    R2=((3e-6, 4e-8, 3e-10), (3e-5, 4e-7, 8e-9), (3e-5, 5e-7, 6e-9)))

# 시작 압력: 스프링 (시작 변형 = 시작 변위)과 맞서는 방 A 압력. 방 B는 대기압.
start_pressure_A(spec) = ATMOSPHERIC_PA + spec.spring * spec.start / spec.factor_A

function actuator(spec)
    p_A = start_pressure_A(spec)
    if spec.rotary
        stop = (stiffness_N_m_rad=spec.stop_stiffness, damping_N_m_s_rad=spec.stop_damping,
            transition_rad=spec.transition, stroke_rad=spec.stroke, initial_angle_rad=spec.start)
        if spec.chambers == 1
            return SingleActingRotaryActuatorIL(; volume_displacement_m3_rad=spec.factor_A, dead_volume_m3=spec.dead_A,
                initial_pressure_Pa=p_A, stop...)
        end
        return DoubleActingRotaryActuatorIL(; volume_displacement_A_m3_rad=spec.factor_A,
            volume_displacement_B_m3_rad=spec.factor_B, dead_volume_A_m3=spec.dead_A, dead_volume_B_m3=spec.dead_B,
            initial_pressure_A_Pa=p_A, initial_pressure_B_Pa=ATMOSPHERIC_PA, stop...)
    end
    stop = (stiffness_N_m=spec.stop_stiffness, damping_N_s_m=spec.stop_damping, transition_m=spec.transition,
        stroke_m=spec.stroke, initial_displacement_m=spec.start)
    if spec.chambers == 1
        return SingleActingActuatorIL(; piston_area_m2=spec.factor_A, dead_volume_m3=spec.dead_A, initial_pressure_Pa=p_A,
            stop...)
    end
    return DoubleActingActuatorIL(; piston_area_A_m2=spec.factor_A, piston_area_B_m2=spec.factor_B,
        dead_volume_A_m3=spec.dead_A, dead_volume_B_m3=spec.dead_B, initial_pressure_A_Pa=p_A,
        initial_pressure_B_Pa=ATMOSPHERIC_PA, stop...)
end

"""
    build_il_actuators_network(name)

n0 (물성, 대기 저장조) → 질량 유량 원천 (입력) → a → 작동기 방 A, a → 층류 누설 → n0. 복동은 b → 층류 누설 → n0.
작동기 R은 마디 r, C는 바닥. r에 질량 (관성), r–바닥에 스프링 (시작 변형 = 시작 변위)과 감쇠기, 운동 센서.
출력: 상대 속도, 변위, p_A (절대), (복동) p_B (절대).
"""
function build_il_actuators_network(name)
    spec = getproperty(IL_ACTUATORS, Symbol(name))
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_ACTUATORS_FLUID...), "n0")
    add_component!(network, "atmosphere", ReservoirIL(), "n0")
    add_component!(network, "source", FlowRateSourceIL(), "n0", "a")
    add_component!(network, "leakage_A", LaminarLeakageIL(; LEAKAGE...), "a", "n0")
    if spec.chambers == 2
        add_component!(network, "leakage_B", LaminarLeakageIL(; LEAKAGE...), "b", "n0")
        add_component!(network, "actuator", actuator(spec), "a", "b", "r", "ground")
    else
        add_component!(network, "actuator", actuator(spec), "a", "r", "ground")
    end
    if spec.rotary
        add_component!(network, "load", Inertia(; inertia_kg_m2=spec.inertia), "r")
        add_component!(network, "spring", RotationalSpring(; stiffness_N_m_rad=spec.spring,
            initial_deformation_rad=spec.start), "r", "ground")
        add_component!(network, "damper", RotationalDamper(; damping_N_m_s_rad=spec.damping), "r", "ground")
        add_component!(network, "motion", RotationalMotionSensor(; initial_angle_rad=spec.start), "r", "ground")
    else
        add_component!(network, "load", Mass(; mass_kg=spec.inertia), "r")
        add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=spec.spring,
            initial_deformation_m=spec.start), "r", "ground")
        add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=spec.damping), "r", "ground")
        add_component!(network, "motion", TranslationalMotionSensor(; initial_position_m=spec.start), "r", "ground")
    end
    add_component!(network, "pressure_A", PressureSensorIL(; pressure_measure=:absolute), "a")
    if spec.chambers == 2
        add_component!(network, "pressure_B", PressureSensorIL(; pressure_measure=:absolute), "b")
    end
    return network
end

function build_il_actuators_system(name)
    amplitude, bias, frequency_Hz = INFLOW
    system = BlockSystem()
    add_block!(system, "u", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_il_actuators_network(name)))
    connect!(system, ("u", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------

const RHO0 = IL_ACTUATORS_FLUID.density_kg_m3
const BETA = IL_ACTUATORS_FLUID.bulk_modulus_Pa
const NU = IL_ACTUATORS_FLUID.kinematic_viscosity_m2_s
density(p) = RHO0 * exp((p - ATMOSPHERIC_PA) / BETA)
density_slope(p) = density(p) / BETA
const CONDUCTANCE = π * LEAKAGE.diameter_m^4 / (128 * NU * LEAKAGE.length_m)
sine(parameters, t) = parameters[1] * sin(2π * parameters[3] * t) + parameters[2]

# 매끈한 행정 끝 힘 (R에서 C로, 피스톤을 미는 쪽이 아니라 막는 쪽이 +).
# 위 끝 δ = x − L_s > 0: F = max(0, w (k δ + D v)), 아래 끝 δ = −x > 0: F = min(0, w (k x + D v)),
# w = 3d² − 2d³, d = min(δ/δ_t, 1). 벽은 당기지 않는다.
function stop_force(spec, x, v)
    if x > spec.stroke
        distance = x - spec.stroke
        ratio = min(distance / spec.transition, 1.0)
        weight = 3 * ratio^2 - 2 * ratio^3
        return max(0.0, weight * (spec.stop_stiffness * distance + spec.stop_damping * v))
    elseif x < 0
        ratio = min(-x / spec.transition, 1.0)
        weight = 3 * ratio^2 - 2 * ratio^3
        return min(0.0, weight * (spec.stop_stiffness * x + spec.stop_damping * v))
    end
    return 0.0
end

# 상태 [p_A, (p_B), x, v].
# 방 A: ρ'(p_A) V_A ṗ_A + ρ(p_A) S_A v = ṁ(t) − G (p_A − p_atm), V_A = V_dA + S_A x.
# 방 B: ρ'(p_B) V_B ṗ_B − ρ(p_B) S_B v = −G (p_B − p_atm), V_B = V_dB + S_B (L_s − x).
# 부하: m v̇ = S_A (p_A − p_atm) − S_B (p_B − p_atm) − k x − c v − F_stop.
function actuator_rhs!(dx, state, spec, t)
    p_A = state[1]
    x = state[end - 1]
    v = state[end]
    inflow = sine(INFLOW, t)
    volume_A = spec.dead_A + spec.factor_A * x
    dx[1] = (inflow - CONDUCTANCE * (p_A - ATMOSPHERIC_PA) - density(p_A) * spec.factor_A * v) /
        (density_slope(p_A) * volume_A)
    force = spec.factor_A * (p_A - ATMOSPHERIC_PA)
    if spec.chambers == 2
        p_B = state[2]
        volume_B = spec.dead_B + spec.factor_B * (spec.stroke - x)
        dx[2] = (-CONDUCTANCE * (p_B - ATMOSPHERIC_PA) + density(p_B) * spec.factor_B * v) /
            (density_slope(p_B) * volume_B)
        force -= spec.factor_B * (p_B - ATMOSPHERIC_PA)
    end
    dx[end - 1] = v
    dx[end] = (force - spec.spring * x - spec.damping * v - stop_force(spec, x, v)) / spec.inertia
    return nothing
end

function actuator_outputs(state, spec)
    outputs = [state[end], state[end - 1], state[1]]
    if spec.chambers == 2
        push!(outputs, state[2])
    end
    return outputs
end

"""
    il_actuators_reference(name)

출력 시각 101개의 (v, x, p_A, (p_B)). NuriODE DOPRI5 rtol 1e-12.
"""
function il_actuators_reference(name)
    spec = getproperty(IL_ACTUATORS, Symbol(name))
    times_s = collect(range(0.0, IL_ACTUATORS_END_S; length=IL_ACTUATORS_STEPS + 1))
    x0 = spec.chambers == 2 ? [start_pressure_A(spec), ATMOSPHERIC_PA, spec.start, 0.0] :
        [start_pressure_A(spec), spec.start, 0.0]
    rhs!(dx, state, t) = actuator_rhs!(dx, state, spec, t)
    problem = ODEProblem(rhs!, x0, (0.0, IL_ACTUATORS_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15))
    columns = [actuator_outputs(x0, spec)]
    for t in times_s[2:end]
        push!(columns, actuator_outputs(copy(advance_dopri5_to!(integrator, t)), spec))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    il_actuators_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_il_actuators_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function il_actuators_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_il_actuators_$name.csv")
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
    il_actuators_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function il_actuators_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
