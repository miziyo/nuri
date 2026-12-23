# 작업 502g 실린더 쿠션 (IL, IL-PB)의 시험 모델 K1, K2와 독립 기준해다.
# 회로: 502 L1 (단동 작동기 (IL), 질량·스프링·감쇠기)의 공급 쪽에 쿠션을 넣는다.
#   대기 저장조 n0 → 질량 유량 원천 (0.15 sin(2πt) + 0.15 kg/s) → s, s → 층류 누설 → n0,
#   쿠션 A = s, B = a (작동기 방 A), C = 바닥, R = 피스톤 r. a → 층류 누설 → n0.
# 유량이 클 때는 체크 밸브가 열려 들어가고, 유량이 줄면 방이 쿠션 오리피스와 플런저 틈으로 s를 거쳐 빠진다.
# 플런저 길이 0.05 m라 피스톤이 x = 0.05 m 근처를 지날 때 플런저 틈이 열리고 닫힌다.
# 기준해는 블록 코드를 쓰지 않는다: 상태 [p_A, x, v]의 식을 세우고, 대수 마디 압력 p_s는 이분법으로 푼다 (DOPRI5 rtol 1e-12).
module CylinderCushionFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

include("il_actuators_fixtures.jl")
using .ILActuatorsFixtures

export CYLINDER_CUSHION_MODELS, CYLINDER_CUSHION_STEPS, CYLINDER_CUSHION_END_S, CYLINDER_CUSHION, build_cylinder_cushion_system,
    cylinder_cushion_reference, cylinder_cushion_simscape, cylinder_cushion_relative_error

const CYLINDER_CUSHION_MODELS = ("K1", "K2")
# K2의 막대 길이 [m]. 위치 기반 쿠션의 플런저 위치는 블록 길이 L = x + L_rod라 플런저 길이에 L_rod를 더한다.
const ROD_LENGTH_M = 0.1
const CYLINDER_CUSHION_STEPS = IL_ACTUATORS_STEPS
const CYLINDER_CUSHION_END_S = IL_ACTUATORS_END_S
# K2: K1과 같은 회로를 위치 기반 부품 (Single-Acting Actuator (IL-PB), Cylinder Cushion (IL-PB), Mass·Spring·Damper (PB))으로 잇는다.
# 바깥 응답은 K1과 같고 변위 출력만 L = x + L_rod다.
# 쿠션 매개변수. 플런저 길이와 쿠션 오리피스 면적만 Simscape 기본값과 다르다.
const CYLINDER_CUSHION = (plunger_area_m2=1e-4, plunger_length_m=0.05, initial_position_m=0.02,
    cushion_orifice_area_m2=1e-5, plunger_leakage_area_m2=1e-7, cracking_pressure_Pa=1e4, maximum_pressure_Pa=1e5,
    check_valve_maximum_area_m2=1e-4, check_valve_leakage_area_m2=1e-10, smoothing_factor=0.01)
const SPEC = IL_ACTUATORS.L1

function build_cylinder_cushion_network()
    p_A = ILActuatorsFixtures.start_pressure_A(SPEC)
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; ILActuatorsFixtures.IL_ACTUATORS_FLUID...), "n0")
    add_component!(network, "atmosphere", ReservoirIL(), "n0")
    add_component!(network, "source", FlowRateSourceIL(), "n0", "s")
    add_component!(network, "leakage_S", LaminarLeakageIL(; ILActuatorsFixtures.LEAKAGE...), "s", "n0")
    add_component!(network, "cushion", CylinderCushionIL(; CYLINDER_CUSHION...), "s", "a", "ground", "r")
    add_component!(network, "leakage_A", LaminarLeakageIL(; ILActuatorsFixtures.LEAKAGE...), "a", "n0")
    actuator = SingleActingActuatorIL(; piston_area_m2=SPEC.factor_A, dead_volume_m3=SPEC.dead_A, initial_pressure_Pa=p_A,
        stiffness_N_m=SPEC.stop_stiffness, damping_N_s_m=SPEC.stop_damping, transition_m=SPEC.transition,
        stroke_m=SPEC.stroke, initial_displacement_m=SPEC.start)
    add_component!(network, "actuator", actuator, "a", "r", "ground")
    add_component!(network, "load", Mass(; mass_kg=SPEC.inertia), "r")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=SPEC.spring, initial_deformation_m=SPEC.start),
        "r", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=SPEC.damping), "r", "ground")
    add_component!(network, "motion", TranslationalMotionSensor(; initial_position_m=SPEC.start), "r", "ground")
    add_component!(network, "pressure_A", PressureSensorIL(; pressure_measure=:absolute), "a")
    add_component!(network, "pressure_S", PressureSensorIL(; pressure_measure=:absolute), "s")
    return network
end

function build_cylinder_cushion_pb_network()
    p_A = ILActuatorsFixtures.start_pressure_A(SPEC)
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; ILActuatorsFixtures.IL_ACTUATORS_FLUID...), "n0")
    add_component!(network, "atmosphere", ReservoirIL(), "n0")
    add_component!(network, "source", FlowRateSourceIL(), "n0", "s")
    add_component!(network, "leakage_S", LaminarLeakageIL(; ILActuatorsFixtures.LEAKAGE...), "s", "n0")
    pb_cushion = CylinderCushionILPB(; plunger_area_m2=CYLINDER_CUSHION.plunger_area_m2,
        plunger_length_m=CYLINDER_CUSHION.plunger_length_m + ROD_LENGTH_M,
        cushion_orifice_area_m2=CYLINDER_CUSHION.cushion_orifice_area_m2,
        plunger_leakage_area_m2=CYLINDER_CUSHION.plunger_leakage_area_m2,
        cracking_pressure_Pa=CYLINDER_CUSHION.cracking_pressure_Pa, maximum_pressure_Pa=CYLINDER_CUSHION.maximum_pressure_Pa,
        check_valve_maximum_area_m2=CYLINDER_CUSHION.check_valve_maximum_area_m2,
        check_valve_leakage_area_m2=CYLINDER_CUSHION.check_valve_leakage_area_m2,
        smoothing_factor=CYLINDER_CUSHION.smoothing_factor)
    add_component!(network, "cushion", pb_cushion, "s", "a", "ground", "f")
    add_component!(network, "leakage_A", LaminarLeakageIL(; ILActuatorsFixtures.LEAKAGE...), "a", "n0")
    actuator = SingleActingActuatorILPB(; piston_area_m2=SPEC.factor_A, dead_volume_m3=SPEC.dead_A, initial_pressure_Pa=p_A,
        stiffness_N_m=SPEC.stop_stiffness, damping_N_s_m=SPEC.stop_damping, transition_m=SPEC.transition,
        stroke_m=SPEC.stroke, rod_length_m=ROD_LENGTH_M)
    add_component!(network, "actuator", actuator, "a", "ground", "f")
    add_component!(network, "load", MassPB(; mass_kg=SPEC.inertia), "f")
    add_component!(network, "spring", TranslationalSpringPB(; stiffness_N_m=SPEC.spring, rest_length_m=ROD_LENGTH_M,
        initial_length_m=ROD_LENGTH_M + SPEC.start), "ground", "f")
    add_component!(network, "damper", TranslationalDamperPB(; damping_N_s_m=SPEC.damping), "ground", "f")
    add_component!(network, "motion", TranslationalMotionSensorPB(), "ground", "f")
    add_component!(network, "pressure_A", PressureSensorIL(; pressure_measure=:absolute), "a")
    add_component!(network, "pressure_S", PressureSensorIL(; pressure_measure=:absolute), "s")
    return network
end

"""
    build_cylinder_cushion_system(name)

입력 ṁ(t)를 원천에 넣은 K1 (IL) 또는 K2 (IL-PB) 시스템이다. 출력: v, x (K2는 L = x + L_rod), p_A, p_s (절대 압력).
"""
function build_cylinder_cushion_system(name)
    if name == "K1"
        network = build_cylinder_cushion_network()
    elseif name == "K2"
        network = build_cylinder_cushion_pb_network()
    else
        throw(ArgumentError("unknown model $name"))
    end
    amplitude, bias, frequency_Hz = ILActuatorsFixtures.INFLOW
    system = BlockSystem()
    add_block!(system, "u", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("u", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------
const FLUID = ILActuatorsFixtures.IL_ACTUATORS_FLUID
const ATMOSPHERIC_PA = ILActuatorsFixtures.ATMOSPHERIC_PA
const CONDUCTANCE = ILActuatorsFixtures.CONDUCTANCE
density(p) = ILActuatorsFixtures.density(p)
density_slope(p) = ILActuatorsFixtures.density_slope(p)

# Simscape 매끈한 열림 비 (w = f/2).
function smoothed(fraction, factor)
    half = factor / 2
    if fraction <= 0
        return 0.0
    elseif fraction >= 1
        return 1.0
    elseif fraction < half
        return fraction^2 / (2 * half * (1 - half))
    elseif fraction <= 1 - half
        return (fraction - half / 2) / (1 - half)
    end
    return 1 - (1 - fraction)^2 / (2 * half * (1 - half))
end

# 오리피스 ṁ = C_d S √(2 ρ̄) Δp/(Δp² + Δp_c²)^(1/4), Δp_c = ρ̄/2 (Re_c ν/(C_d D_h))², D_h = √(4S/π).
function orifice(area, p_a, p_b)
    discharge = 0.64
    average_density = (density(p_a) + density(p_b)) / 2
    hydraulic_diameter = sqrt(4 * area / π)
    critical = average_density / 2 * (150 * FLUID.kinematic_viscosity_m2_s / (discharge * hydraulic_diameter))^2
    difference = p_a - p_b
    return discharge * area * sqrt(2 * average_density) * difference / (difference^2 + critical^2)^(1 / 4)
end

# 쿠션 유량 s → a: 쿠션 오리피스 + 플런저 틈 (위치 x) + 체크 밸브.
function cushion_flow(p_s, p_a, x)
    c = CYLINDER_CUSHION
    diameter = sqrt(4 * c.plunger_area_m2 / π)
    plunger_opening = smoothed((x - c.plunger_length_m) / (diameter / 4), c.smoothing_factor)
    plunger_area = c.plunger_leakage_area_m2 + (c.plunger_area_m2 - c.plunger_leakage_area_m2) * plunger_opening
    valve_fraction = (p_s - p_a - c.cracking_pressure_Pa) / (c.maximum_pressure_Pa - c.cracking_pressure_Pa)
    valve_area = c.check_valve_leakage_area_m2 +
        (c.check_valve_maximum_area_m2 - c.check_valve_leakage_area_m2) * smoothed(valve_fraction, c.smoothing_factor)
    return orifice(c.cushion_orifice_area_m2, p_s, p_a) + orifice(plunger_area, p_s, p_a) + orifice(valve_area, p_s, p_a)
end

# 마디 s: ṁ_in = G (p_s − p_atm) + ṁ_cushion(p_s, p_a, x). 오른쪽은 p_s에 단조 증가이므로 이분법으로 푼다.
function supply_pressure(inflow, p_a, x)
    balance(p) = CONDUCTANCE * (p - ATMOSPHERIC_PA) + cushion_flow(p, p_a, x) - inflow
    lower = p_a - 1e5
    upper = p_a + 1e5
    while balance(lower) > 0
        lower -= 2 * (upper - lower)
    end
    while balance(upper) < 0
        upper += 2 * (upper - lower)
    end
    for _ in 1:200
        middle = (lower + upper) / 2
        if balance(middle) > 0
            upper = middle
        else
            lower = middle
        end
    end
    return (lower + upper) / 2
end

# 상태 [p_A, x, v]. 방 A: ρ'(p_A) V_A ṗ_A + ρ(p_A) S_A v = ṁ_cushion − G (p_A − p_atm), V_A = V_d + S_A x.
# 부하: m v̇ = S_A (p_A − p_atm) − k x − c v − F_stop. 쿠션 플런저 위치는 작동기 변위 x와 같다 (같은 시작값, 같은 속도).
function cushion_rhs!(dx, state, t)
    p_A = state[1]
    x = state[2]
    v = state[3]
    inflow = ILActuatorsFixtures.sine(ILActuatorsFixtures.INFLOW, t)
    p_s = supply_pressure(inflow, p_A, x)
    flow = cushion_flow(p_s, p_A, x)
    volume = SPEC.dead_A + SPEC.factor_A * x
    dx[1] = (flow - CONDUCTANCE * (p_A - ATMOSPHERIC_PA) - density(p_A) * SPEC.factor_A * v) / (density_slope(p_A) * volume)
    dx[2] = v
    force = SPEC.factor_A * (p_A - ATMOSPHERIC_PA)
    dx[3] = (force - SPEC.spring * x - SPEC.damping * v - ILActuatorsFixtures.stop_force(SPEC, x, v)) / SPEC.inertia
    return nothing
end

function cushion_outputs(state, t)
    inflow = ILActuatorsFixtures.sine(ILActuatorsFixtures.INFLOW, t)
    p_s = supply_pressure(inflow, state[1], state[2])
    return [state[3], state[2], state[1], p_s]
end

"""
    cylinder_cushion_reference(name)

출력 시각 101개의 (v, x, p_A, p_s). NuriODE DOPRI5 rtol 1e-12. K2는 x 대신 L = x + L_rod다.
"""
function cylinder_cushion_reference(name)
    times_s = collect(range(0.0, CYLINDER_CUSHION_END_S; length=CYLINDER_CUSHION_STEPS + 1))
    x0 = [ILActuatorsFixtures.start_pressure_A(SPEC), SPEC.start, 0.0]
    problem = ODEProblem(cushion_rhs!, x0, (0.0, CYLINDER_CUSHION_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15))
    columns = [cushion_outputs(x0, 0.0)]
    for t in times_s[2:end]
        push!(columns, cushion_outputs(copy(advance_dopri5_to!(integrator, t)), t))
    end
    outputs = reduce(hcat, columns)
    if name == "K2"
        outputs[2, :] .+= ROD_LENGTH_M
    end
    return (times_s=times_s, outputs=outputs)
end

"""
    cylinder_cushion_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_cylinder_cushion_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function cylinder_cushion_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_cylinder_cushion_$name.csv")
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

cylinder_cushion_relative_error(outputs, reference) = il_actuators_relative_error(outputs, reference)

end
