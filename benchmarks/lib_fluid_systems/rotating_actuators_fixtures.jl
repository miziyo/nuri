# 작업 502d 회전 단동 작동기 (IL)의 시험 모델 W1 (Rotating Single-Acting Actuator (IL))과 W2 (같은 회로를
# Rotating Channel (IL), Rotating Cylinder Force (IL), Single-Acting Actuator (IL) 따로 이음), 독립 기준해다.
# 회로: 대기 저장조 n0 → 질량 유량 원천 (입력 ṁ(t) = 0.03 sin(2πt) + 0.03 kg/s) → a (축) → 회전 관 → 방 c.
# 층류 누설은 W1에서 a → n0 (Simscape 작동기의 방은 블록 안에 있어 밖에서 이을 수 없다), W2에서 c → n0이다.
# 축 각속도 W(t) = 100 sin(2πt) + 300 rad/s. 피스톤에는 질량, 스프링, 감쇠기.
# 기준해는 블록 코드를 쓰지 않고 상태 [p_c, x, v]의 식을 이 파일에서 세워 NuriODE DOPRI5 (rtol 1e-12)로 푼다.
# a의 압력은 대수 조건 (유입 = 관 유량)을 이분법으로 푼다.
module RotatingActuatorsFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export ROTATING_ACTUATORS_MODELS, ROTATING_ACTUATORS_STEPS, ROTATING_ACTUATORS_END_S, build_rotating_actuators_system,
    rotating_actuators_reference, rotating_actuators_simscape, rotating_actuators_relative_error

const ROTATING_ACTUATORS_MODELS = ("W1", "W2")
const ROTATING_ACTUATORS_STEPS = 100
const ROTATING_ACTUATORS_END_S = 1.0
const ATMOSPHERIC_PA = 101325.0
const FLUID = (density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
# 유입 ṁ(t)와 각속도 W(t): (진폭, 치우침) = A sin(2πt) + b.
const INFLOW = (0.03, 0.03)
const SPEED = (100.0, 300.0)
const LEAKAGE = (diameter_m=2e-3, length_m=0.1)
# 피스톤 고리 r_i ~ r_o, 유체 들어오는 반지름 r_p, 관 면적, 유량 계수, 임계 레이놀즈 수.
const GEOMETRY = (outer=0.05, inner=0.02, fluid=0.03, channel_area=1e-5, discharge=0.64, reynolds=150.0)
const PISTON = (stroke=0.1, dead=1e-5, start=0.02, stop_stiffness=1e7, stop_damping=1e3, transition=1e-4)
const LOAD = (mass=5.0, spring=2e4, damping=500.0)

piston_area() = π * (GEOMETRY.outer^2 - GEOMETRY.inner^2)
start_pressure() = ATMOSPHERIC_PA + LOAD.spring * PISTON.start / piston_area()
actuator_keywords() = (stroke_m=PISTON.stroke, dead_volume_m3=PISTON.dead, initial_displacement_m=PISTON.start,
    initial_pressure_Pa=start_pressure(), stiffness_N_m=PISTON.stop_stiffness, damping_N_s_m=PISTON.stop_damping,
    transition_m=PISTON.transition)

# 방 절점 이름. W1은 작동기가 "actuator/chamber"를 만든다. W2도 같은 이름을 쓴다.
const CHAMBER = "actuator/chamber"
leakage_node(name) = name == "W1" ? "a" : CHAMBER

"""
    build_rotating_actuators_network(name)

입력 순서: 유입 ṁ, (W1) 각속도 W, (W2) 회전 관의 W, 원심 힘의 W. 출력: v, x, p_a, p_c.
"""
function build_rotating_actuators_network(name)
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; FLUID...), "n0")
    add_component!(network, "atmosphere", ReservoirIL(), "n0")
    add_component!(network, "source", FlowRateSourceIL(), "n0", "a")
    add_component!(network, "load", Mass(; mass_kg=LOAD.mass), "r")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=LOAD.spring, initial_deformation_m=PISTON.start),
        "r", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=LOAD.damping), "r", "ground")
    add_component!(network, "motion", TranslationalMotionSensor(; initial_position_m=PISTON.start), "r", "ground")
    if name == "W1"
        actuator = RotatingSingleActingActuatorIL(; outer_radius_m=GEOMETRY.outer, inner_radius_m=GEOMETRY.inner,
            fluid_radius_m=GEOMETRY.fluid, channel_area_m2=GEOMETRY.channel_area,
            discharge_coefficient=GEOMETRY.discharge, critical_reynolds=GEOMETRY.reynolds, actuator_keywords()...)
        add_component!(network, "actuator", actuator, "a", "r", "ground")
    else
        channel = RotatingChannelIL(; channel_area_m2=GEOMETRY.channel_area, radius_B_m=GEOMETRY.fluid,
            discharge_coefficient=GEOMETRY.discharge, critical_reynolds=GEOMETRY.reynolds)
        force = RotatingCylinderForceIL(; outer_radius_m=GEOMETRY.outer, inner_radius_m=GEOMETRY.inner,
            fluid_radius_m=GEOMETRY.fluid)
        add_component!(network, "channel", channel, "a", CHAMBER)
        add_component!(network, "force", force, CHAMBER, "r", "ground")
        add_component!(network, "actuator", SingleActingActuatorIL(; piston_area_m2=piston_area(), actuator_keywords()...),
            CHAMBER, "r", "ground")
    end
    add_component!(network, "leakage", LaminarLeakageIL(; LEAKAGE...), leakage_node(name), "n0")
    add_component!(network, "pressure_a", PressureSensorIL(; pressure_measure=:absolute), "a")
    add_component!(network, "pressure_c", PressureSensorIL(; pressure_measure=:absolute), CHAMBER)
    return network
end

function build_rotating_actuators_system(name)
    system = BlockSystem()
    add_block!(system, "u", SineWave(; amplitude=INFLOW[1], bias=INFLOW[2], frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "w", SineWave(; amplitude=SPEED[1], bias=SPEED[2], frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_rotating_actuators_network(name)))
    connect!(system, ("u", 1), ("net", 1))
    connect!(system, ("w", 1), ("net", 2))
    if name == "W2"
        connect!(system, ("w", 1), ("net", 3))
    end
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------

const RHO0 = FLUID.density_kg_m3
const BETA = FLUID.bulk_modulus_Pa
const NU = FLUID.kinematic_viscosity_m2_s
density(p) = RHO0 * exp((p - ATMOSPHERIC_PA) / BETA)
density_slope(p) = density(p) / BETA
# 층류 누설의 질량 컨덕턴스 π d⁴/(128 ν L) [kg/(s·Pa)].
const CONDUCTANCE = π * LEAKAGE.diameter_m^4 / (128 * NU * LEAKAGE.length_m)
sine(parameters, t) = parameters[1] * sin(2π * t) + parameters[2]

# 오리피스 (IL) 유량: ṁ = C_d S √(2ρ̄) Δp / (Δp² + Δp_c²)^(1/4), Δp_c = ρ̄/2 (Re_c ν/(C_d D_h))², D_h = √(4S/π).
function orifice_flow(p_in, p_out)
    mean_density = (density(p_in) + density(p_out)) / 2
    diameter = sqrt(4 * GEOMETRY.channel_area / π)
    critical = mean_density / 2 * (GEOMETRY.reynolds * NU / (GEOMETRY.discharge * diameter))^2
    difference = p_in - p_out
    return GEOMETRY.discharge * GEOMETRY.channel_area * sqrt(2 * mean_density) * difference /
        (difference^2 + critical^2)^(1 / 4)
end

# 회전 관 유량: 축 압력에 원심 상승 P = ρ(p_a) W² r_p²/2를 더한 압력에서 방으로 가는 오리피스 유량.
channel_flow(p_a, p_c, speed) = orifice_flow(p_a + density(p_a) * speed^2 * GEOMETRY.fluid^2 / 2, p_c)

# a의 질량 보존: 유입 = 관 유량 + (W1) 누설 G (p_a − p_atm). 이 조건의 p_a를 이분법으로 찾는다 (p_a에 대해 증가).
function axis_pressure(name, inflow, p_c, speed)
    conductance = name == "W1" ? CONDUCTANCE : 0.0
    low = p_c - 1e8
    high = p_c + 1e8
    for _ in 1:200
        middle = (low + high) / 2
        if channel_flow(middle, p_c, speed) + conductance * (middle - ATMOSPHERIC_PA) < inflow
            low = middle
        else
            high = middle
        end
    end
    return (low + high) / 2
end

# 원심 힘 F = ρ(p_c) π W²/4 (r_o⁴ − r_i⁴ − 2 r_p² (r_o² − r_i²)).
function centrifugal_force(p_c, speed)
    geometry = GEOMETRY.outer^4 - GEOMETRY.inner^4 - 2 * GEOMETRY.fluid^2 * (GEOMETRY.outer^2 - GEOMETRY.inner^2)
    return density(p_c) * π * speed^2 / 4 * geometry
end

# 매끈한 행정 끝 힘 (502 기준해와 같은 식).
function stop_force(x, v)
    if x > PISTON.stroke
        distance = x - PISTON.stroke
        ratio = min(distance / PISTON.transition, 1.0)
        weight = 3 * ratio^2 - 2 * ratio^3
        return max(0.0, weight * (PISTON.stop_stiffness * distance + PISTON.stop_damping * v))
    elseif x < 0
        ratio = min(-x / PISTON.transition, 1.0)
        weight = 3 * ratio^2 - 2 * ratio^3
        return min(0.0, weight * (PISTON.stop_stiffness * x + PISTON.stop_damping * v))
    end
    return 0.0
end

# 상태 [p_c, x, v].
# 방: ρ'(p_c) V ṗ_c + ρ(p_c) S v = ṁ_in − ṁ_leak, V = V_d + S x.
#   W1: ṁ_in = 관 유량 (a의 압력은 이분법), ṁ_leak = 0. W2: ṁ_in = 유입 ṁ(t) (a에 저장이 없다), ṁ_leak = G (p_c − p_atm).
# 부하: m v̇ = S (p_c − p_atm) + F_rot − k x − c v − F_stop.
function rotating_rhs!(dx, state, t, name)
    p_c = state[1]
    x = state[2]
    v = state[3]
    area = piston_area()
    inflow = sine(INFLOW, t)
    speed = sine(SPEED, t)
    volume = PISTON.dead + area * x
    if name == "W1"
        p_a = axis_pressure(name, inflow, p_c, speed)
        net_inflow = channel_flow(p_a, p_c, speed)
    else
        net_inflow = inflow - CONDUCTANCE * (p_c - ATMOSPHERIC_PA)
    end
    dx[1] = (net_inflow - density(p_c) * area * v) / (density_slope(p_c) * volume)
    force = area * (p_c - ATMOSPHERIC_PA) + centrifugal_force(p_c, speed)
    dx[2] = v
    dx[3] = (force - LOAD.spring * x - LOAD.damping * v - stop_force(x, v)) / LOAD.mass
    return nothing
end

function rotating_outputs(name, state, t)
    p_a = axis_pressure(name, sine(INFLOW, t), state[1], sine(SPEED, t))
    return [state[3], state[2], p_a, state[1]]
end

"""
    rotating_actuators_reference(name)

출력 시각 101개의 (v, x, p_a, p_c). NuriODE DOPRI5 rtol 1e-12.
"""
function rotating_actuators_reference(name)
    times_s = collect(range(0.0, ROTATING_ACTUATORS_END_S; length=ROTATING_ACTUATORS_STEPS + 1))
    x0 = [start_pressure(), PISTON.start, 0.0]
    rhs!(dx, state, t) = rotating_rhs!(dx, state, t, name)
    problem = ODEProblem(rhs!, x0, (0.0, ROTATING_ACTUATORS_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15))
    columns = [rotating_outputs(name, x0, 0.0)]
    for t in times_s[2:end]
        push!(columns, rotating_outputs(name, copy(advance_dopri5_to!(integrator, t)), t))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    rotating_actuators_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_rotating_actuators_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function rotating_actuators_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_rotating_actuators_$name.csv")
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
    rotating_actuators_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function rotating_actuators_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
