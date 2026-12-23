# 작업 502i Air Muscle Actuator (G)의 시험 모델 U1 (닫힌 근육, 열전도), U2 (큰 힘으로 긴 끝 정지 장치에 닿음)다.
# 회로: 근육 포트 A는 물성 블록과 압력·온도 센서만 있는 마디 a (유량 0, 닫힌 근육)다. 열 포트 H는 전도 (L_c k = 10 W/K)로
# 대기 온도원 (293.15 K)에 잇는다. R은 마디 r (질량, 바닥과 스프링·감쇠기·운동 센서), C는 바닥이다.
# r에는 힘 원천 u(t) = U sin(2πt) [N]이 민다 (양이면 근육을 늘린다).
# 기준해는 블록 코드를 쓰지 않고 상태 [T, x, v]의 식을 이 파일에서 세워 NuriODE DOPRI5 (rtol 1e-12)로 푼다.
# 닫힌 근육은 기체 질량 M이 일정하다: p = M Z R T/V(L), M c_v dT/dt = Q_H − p dV/dt, L = L0 + x.
module AirMuscleFixtures

using NuriNetwork
using NuriODE: DormandPrince, DormandPrinceIntegrator, ODEProblem, advance_dopri5_to!
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export AIR_MUSCLE_MODELS, AIR_MUSCLE_STEPS, AIR_MUSCLE_END_S, AIR_MUSCLE, build_air_muscle_network,
    build_air_muscle_system, air_muscle_reference, air_muscle_simscape, air_muscle_relative_error

const AIR_MUSCLE_MODELS = ("U1", "U2")
const AIR_MUSCLE_STEPS = 100
const AIR_MUSCLE_END_S = 1.0
const ATMOSPHERIC_PA = 101325.0
const AMBIENT_K = 293.15
# 근육 (Simscape 기본값): 망 길이 l* [m], 감은 수 n, 관 두께 t [m], 시작 길이 L0 [m], 정지 장치 강성 [N/m]·감쇠 [N·s/m].
const MUSCLE = (braid_length=0.65, turns=4.7, thickness=7.5e-4, start_length=0.575, stop_stiffness=1e6,
    stop_damping=1e4)
# 기체 (Gas Properties (G) 기본값): Z R [J/(kg·K)], c_p [J/(kg·K)].
const GAS = (specific_gas_constant=287.0, specific_heat=1000.0)
# 열전도 L_c k = 면적/두께 × 열전도율 = 0.05/0.001 × 0.2 = 10 W/K.
const CONDUCTION = (area_m2=0.05, thickness_m=1e-3, conductivity_W_m_K=0.2)
# 부하: 질량 [kg], 스프링 [N/m] (시작 변형 0), 감쇠 [N·s/m]. 시작 압력 [Pa], 힘 진폭 [N].
const AIR_MUSCLE = (
    U1=(mass=2.0, spring=1e4, damping=100.0, start_pressure=5e5, force=300.0),
    U2=(mass=20.0, spring=1e4, damping=100.0, start_pressure=3e5, force=1500.0),
)

function air_muscle(spec)
    return AirMuscleActuatorG(; braid_length_m=MUSCLE.braid_length, turn_count=MUSCLE.turns,
        thickness_m=MUSCLE.thickness, initial_length_m=MUSCLE.start_length, stop_stiffness_N_m=MUSCLE.stop_stiffness,
        stop_damping_N_s_m=MUSCLE.stop_damping, initial_pressure_Pa=spec.start_pressure,
        initial_temperature_K=AMBIENT_K)
end

"""
    build_air_muscle_network(name)

a (물성, 압력·온도 센서) — 근육 (a, r, 바닥, h), h — 전도 — amb (온도원). r에 질량, r–바닥에 스프링·감쇠기·운동 센서,
바닥–r 힘 원천 (입력). 출력: v, x, p, T.
"""
function build_air_muscle_network(name)
    spec = getproperty(AIR_MUSCLE, Symbol(name))
    network = PhysicalNetwork()
    add_component!(network, "properties", GasPropertiesG(), "a")
    add_component!(network, "force", ControlledForceSource(), "r", "ground")
    add_component!(network, "load", Mass(; mass_kg=spec.mass), "r")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=spec.spring), "r", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=spec.damping), "r", "ground")
    add_component!(network, "motion", TranslationalMotionSensor(), "r", "ground")
    add_component!(network, "muscle", air_muscle(spec), "a", "r", "ground", "h")
    add_component!(network, "conduction", ConductiveHeatTransfer(; CONDUCTION...), "h", "amb")
    add_component!(network, "ambient", TemperatureSource(; temperature_K=AMBIENT_K), "amb")
    add_component!(network, "sensor", PressureTemperatureSensorG(; temperature=true), "a")
    return network
end

function build_air_muscle_system(name)
    spec = getproperty(AIR_MUSCLE, Symbol(name))
    system = BlockSystem()
    add_block!(system, "u", SineWave(; amplitude=spec.force, bias=0.0, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_air_muscle_network(name)))
    connect!(system, ("u", 1), ("net", 1))
    return system
end

# 문서 식: V = (l*² − L²) L/(4πn²), dV/dL = (l*² − 3L²)/(4πn²).
reference_volume(length_m) = (MUSCLE.braid_length^2 - length_m^2) * length_m / (4 * π * MUSCLE.turns^2)
reference_volume_slope(length_m) = (MUSCLE.braid_length^2 - 3 * length_m^2) / (4 * π * MUSCLE.turns^2)

# 문서 식: F = (p − p_env){l*²/(4πn²)(3L²/l*² − 1) + π[D0 t(2s − 1/s) − t²]}, L ≥ l*/√3, p ≥ p_env일 때만.
function reference_pull(pressure_Pa, length_m)
    star = MUSCLE.braid_length
    if length_m < star / sqrt(3)
        return 0.0
    end
    if pressure_Pa < ATMOSPHERIC_PA
        return 0.0
    end
    sine = sqrt(1 - (length_m / star)^2)
    diameter = star / (MUSCLE.turns * π)
    t = MUSCLE.thickness
    factor = star^2 / (4 * π * MUSCLE.turns^2) * (3 * (length_m / star)^2 - 1) + π * (diameter * t * (2 * sine - 1 / sine) - t^2)
    return (pressure_Pa - ATMOSPHERIC_PA) * factor
end

# 길이 끝 l*/√3, l* cos 20° 밖에서 정지 장치가 k δ + c v로 되돌린다 (R에서 C로 흐르는 힘, 당김이 양).
function reference_stop(length_m, velocity_m_s)
    shortest = MUSCLE.braid_length / sqrt(3)
    longest = MUSCLE.braid_length * cosd(20)
    if length_m < shortest
        return MUSCLE.stop_stiffness * (length_m - shortest) + MUSCLE.stop_damping * velocity_m_s
    end
    if length_m > longest
        return MUSCLE.stop_stiffness * (length_m - longest) + MUSCLE.stop_damping * velocity_m_s
    end
    return 0.0
end

gas_mass(spec) = spec.start_pressure * reference_volume(MUSCLE.start_length) / (GAS.specific_gas_constant * AMBIENT_K)

function reference_pressure(spec, temperature_K, length_m)
    return gas_mass(spec) * GAS.specific_gas_constant * temperature_K / reference_volume(length_m)
end

function air_muscle_rhs!(dx, state, spec, t)
    temperature_K = state[1]
    position_m = state[2]
    velocity_m_s = state[3]
    length_m = MUSCLE.start_length + position_m
    pressure_Pa = reference_pressure(spec, temperature_K, length_m)
    conductance = CONDUCTION.area_m2 / CONDUCTION.thickness_m * CONDUCTION.conductivity_W_m_K
    heat_W = conductance * (AMBIENT_K - temperature_K)
    volume_rate = reference_volume_slope(length_m) * velocity_m_s
    specific_heat_volume = GAS.specific_heat - GAS.specific_gas_constant
    dx[1] = (heat_W - pressure_Pa * volume_rate) / (gas_mass(spec) * specific_heat_volume)
    dx[2] = velocity_m_s
    force_N = spec.force * sin(2 * π * t)
    muscle_N = reference_pull(pressure_Pa, length_m) + reference_stop(length_m, velocity_m_s)
    dx[3] = (force_N - spec.spring * position_m - spec.damping * velocity_m_s - muscle_N) / spec.mass
    return nothing
end

function reference_outputs(state, spec)
    length_m = MUSCLE.start_length + state[2]
    return [state[3], state[2], reference_pressure(spec, state[1], length_m), state[1]]
end

"""
    air_muscle_reference(name)

상태 [T, x, v]의 독립 식을 DOPRI5 (rtol 1e-12)로 풀어 기록 시각마다 (v, x, p, T)를 반환한다.
"""
function air_muscle_reference(name)
    spec = getproperty(AIR_MUSCLE, Symbol(name))
    times_s = collect(range(0.0, AIR_MUSCLE_END_S; length=AIR_MUSCLE_STEPS + 1))
    x0 = [AMBIENT_K, 0.0, 0.0]
    rhs!(dx, state, t) = air_muscle_rhs!(dx, state, spec, t)
    problem = ODEProblem(rhs!, x0, (0.0, AIR_MUSCLE_END_S))
    integrator = DormandPrinceIntegrator(problem, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15))
    columns = [reference_outputs(x0, spec)]
    for t in times_s[2:end]
        push!(columns, reference_outputs(copy(advance_dopri5_to!(integrator, t)), spec))
    end
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    air_muscle_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_air_muscle_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function air_muscle_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_air_muscle_$name.csv")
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
    air_muscle_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function air_muscle_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
