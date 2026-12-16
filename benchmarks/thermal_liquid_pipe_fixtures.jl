# 열액체 관과 기계 변환기 시험 모델 P1, C1의 시스템과 비교 기준을 제공한다.
module ThermalLiquidPipeFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export THERMAL_LIQUID_PIPE_MODELS, THERMAL_LIQUID_PIPE_STEPS, THERMAL_LIQUID_PIPE_INPUTS,
    THERMAL_LIQUID_PIPE_END_S, THERMAL_LIQUID_PIPE_REFERENCE_LIMITS, THERMAL_LIQUID_PIPE_SIMSCAPE_LIMITS,
    build_thermal_liquid_pipe_network, build_thermal_liquid_pipe_system, thermal_liquid_pipe_record,
    thermal_liquid_pipe_relative_error

const THERMAL_LIQUID_PIPE_MODELS = ("P1", "C1")
const THERMAL_LIQUID_PIPE_STEPS = 200
const THERMAL_LIQUID_PIPE_END_S = (P1=2.0, C1=2.0)

# 입력 u(t) = A sin(2πνt + φ) + b의 (A, b, ν [Hz], φ [rad]). 망 입력 순서와 같다.
# P1: 출구 저장조 압력 [Pa]. C1: 입구 저장조 압력 [Pa], 회전 변환기의 접면 각도 [rad].
const THERMAL_LIQUID_PIPE_INPUTS = (
    P1=((2.5e5, 3e5, 1.0, 0.0),),
    C1=((2e5, 3e5, 2.0, 0.0), (0.2, -0.3, 1.0, 0.0)),
)

# 행은 DOPRI5, BDF, NDF 순이다. 각 행은 rtol 1e-6, 1e-8, 1e-10의 한계다 (측정값의 4배를 유효 숫자 1개로 올림).
# 측정 (DOPRI5 / BDF / NDF, rtol 1e-6, 1e-8, 1e-10):
# P1 7.2e-6, 7.8e-8, 2.6e-9 / 1.2e-5, 2.6e-7, 6.2e-9 / 2.0e-5, 2.5e-7, 6.3e-9.
# C1 1.3e-4, 1.5e-6, 1.6e-8 / 1.9e-5, 4.5e-7, 9.8e-9 / 1.7e-5, 4.3e-7, 9.7e-9 (가장 큰 출력은 축 각속도 ω).
# DOPRI5는 rtol 1e-13에서 기준해와 P1 1.8e-12, C1 1.6e-11 안으로 수렴한다.
const THERMAL_LIQUID_PIPE_REFERENCE_LIMITS = (
    P1=((3e-5, 4e-7, 2e-8), (5e-5, 2e-6, 3e-8), (8e-5, 2e-6, 3e-8)),
    C1=((6e-4, 6e-6, 7e-8), (8e-5, 2e-6, 4e-8), (7e-5, 2e-6, 4e-8)),
)
# Simscape 기록과의 차이 (rtol 1e-10, DOPRI5 / BDF / NDF 중 최대): P1 1.09e-8, C1 1.53e-8.
# 이 차이는 Simscape 기록 자체의 오차다: Simscape 기록은 기준해와 P1 1.1e-8 (ṁ), C1 1.5e-8 (ω) 다르고,
# Nuri DOPRI5 rtol 1e-13은 기준해와 1.6e-11 안이면서 Simscape와 1.1e-8, 1.5e-8 다르다.
const THERMAL_LIQUID_PIPE_SIMSCAPE_LIMITS = (P1=5e-8, C1=7e-8)

function read_csv_numbers(path)
    rows = readlines(path)[2:end]
    values = [parse.(Float64, split(row, ',')) for row in rows if !isempty(row)]
    return permutedims(reduce(hcat, values))
end

# 기본 물 표 (IAPWS, 059a)와 공기 0.5 %, 용해 없음.
function thermal_liquid_water_table_keywords()
    data = read_csv_numbers(joinpath(@__DIR__, "data", "thermal_liquid_water_iapws.csv"))
    temperatures_K = unique(data[:, 1])
    pressures_Pa = unique(data[:, 2])
    table(column) = permutedims(reshape(data[:, column], length(pressures_Pa), length(temperatures_K)))
    return (temperatures_K=temperatures_K, pressures_Pa=pressures_Pa, density_kg_m3=table(3),
        bulk_modulus_Pa=table(4), expansion_1_K=table(5), internal_energy_J_kg=table(6),
        specific_heat_J_kgK=table(7), kinematic_viscosity_m2_s=table(8), conductivity_W_mK=table(9),
        air_fraction=0.005, air_dissolution=false)
end

# P1: 저장조 n0 (3e5 Pa, 340 K) → 관 1 (압축성, 벽 h1은 열 질량) → n1 → 관 2 (관성, 벽 h2는 단열)
# → n2 → 유량 센서 → 입력 압력 저장조 n3 (300 K). 출구 압력이 0.5e5 ~ 5.5e5 Pa로 흔들려 흐름이 뒤집힌다.
function thermal_liquid_pipe_network_p1()
    network = PhysicalNetwork()
    add_component!(network, "settings", ThermalLiquidSettingsTL(; thermal_liquid_water_table_keywords()...), "n0")
    inlet = ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5, reservoir_temperature_K=340,
        area_m2=1e-4)
    add_component!(network, "inlet", inlet, "n0")
    pipe_1 = PipeTL(; length_m=10, area_m2=1e-4, hydraulic_diameter_m=0.0113, added_length_m=0.5,
        roughness_m=5e-5, initial_pressure_Pa=2e5, initial_temperature_K=320)
    add_component!(network, "pipe_1", pipe_1, "n0", "n1", "h1")
    thermal_mass = ThermalMass(; mass_kg=0.5, specific_heat_J_kg_K=500, initial_temperature_K=300)
    add_component!(network, "thermal_mass", thermal_mass, "h1")
    pipe_2 = PipeTL(; length_m=0.1, area_m2=2e-4, hydraulic_diameter_m=0.016, added_length_m=2,
        fluid_inertia=true, initial_pressure_Pa=2e5, initial_temperature_K=310)
    add_component!(network, "pipe_2", pipe_2, "n1", "n2", "h2")
    add_component!(network, "flow_sensor", FlowRateSensorTL(; energy_flow=true), "n2", "n3")
    outlet = ReservoirTL(; pressure_input=true, reservoir_temperature_K=300, area_m2=2e-4)
    add_component!(network, "outlet", outlet, "n3")
    add_component!(network, "sensor_1", PressureTemperatureSensorTL(; temperature=true), "n1")
    add_component!(network, "sensor_2", PressureTemperatureSensorTL(; temperature=true), "n2")
    return network
end

# C1: 입력 압력 저장조 n0 (330 K) → 국부 조임 → n1 → 병진 변환기 (질량-스프링-감쇠기, 벽 h1 → 열 저항 → 열 질량)
# n1 → 국부 조임 → n2 → 회전 변환기 (음 방향, 각도 입력, 지정 환경 압력 1.5e5 Pa, 단열, 관성-감쇠기 축).
function thermal_liquid_pipe_network_c1()
    network = PhysicalNetwork()
    add_component!(network, "settings", ThermalLiquidSettingsTL(; thermal_liquid_water_table_keywords()...), "n0")
    add_component!(network, "inlet", ReservoirTL(; pressure_input=true, reservoir_temperature_K=330, area_m2=1e-4), "n0")
    restriction_1 = LocalRestrictionTL(; restriction_type=:fixed, restriction_area_m2=5e-6, area_m2=1e-4,
        discharge_coefficient=0.7)
    add_component!(network, "restriction_1", restriction_1, "n0", "n1")
    translational = TranslationalMechanicalConverterTL(; interface_area_m2=1e-3, dead_volume_m3=2e-5,
        initial_displacement_m=0.01, initial_pressure_Pa=2e5, initial_temperature_K=300)
    add_component!(network, "translational", translational, "n1", "m1", "ground", "h1")
    add_component!(network, "mass", Mass(; mass_kg=1), "m1")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=2e4), "m1", "ground")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=20), "m1", "ground")
    add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=2), "h1", "hm")
    thermal_mass = ThermalMass(; mass_kg=0.2, specific_heat_J_kg_K=500, initial_temperature_K=300)
    add_component!(network, "thermal_mass", thermal_mass, "hm")
    restriction_2 = LocalRestrictionTL(; restriction_type=:fixed, restriction_area_m2=2e-6, area_m2=1e-4,
        discharge_coefficient=0.7)
    add_component!(network, "restriction_2", restriction_2, "n1", "n2")
    rotational = RotationalMechanicalConverterTL(; volume_displacement_m3_rad=2e-5, dead_volume_m3=5e-5,
        area_m2=1e-4, orientation=:negative, rotation_spec=:input_signal, environment_spec=:specified,
        environment_pressure_Pa=1.5e5, initial_pressure_Pa=2e5, initial_temperature_K=310)
    add_component!(network, "rotational", rotational, "n2", "sh", "ground", "h2")
    add_component!(network, "inertia", Inertia(; inertia_kg_m2=1e-3), "sh")
    add_component!(network, "rotational_damper", RotationalDamper(; damping_N_m_s_rad=0.02), "sh", "ground")
    add_component!(network, "sensor_1", PressureTemperatureSensorTL(; temperature=true), "n1")
    add_component!(network, "motion_sensor", TranslationalMotionSensor(), "m1", "ground")
    add_component!(network, "sensor_2", PressureTemperatureSensorTL(; temperature=true), "n2")
    add_component!(network, "rotation_sensor", RotationalMotionSensor(), "sh", "ground")
    return network
end

"""
    build_thermal_liquid_pipe_network(name)

시험 모델 name ("P1", "C1")의 물리 망을 만든다. 출력 순서는 기록 CSV의 열 순서와 같다.
"""
function build_thermal_liquid_pipe_network(name)
    if name == "P1"
        return thermal_liquid_pipe_network_p1()
    end
    if name == "C1"
        return thermal_liquid_pipe_network_c1()
    end
    throw(ArgumentError("unknown thermal liquid pipe model $name"))
end

"""
    build_thermal_liquid_pipe_system(name)

망 입력 k에 u_k(t) = A sin(2πνt + φ) + b를 연결한 시스템을 만든다. 망 블록 이름은 "net"이다.
"""
function build_thermal_liquid_pipe_system(name)
    system = BlockSystem()
    inputs = getproperty(THERMAL_LIQUID_PIPE_INPUTS, Symbol(name))
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude, bias, frequency_Hz, phase_rad))
    end
    add_block!(system, "net", NetworkBlock(build_thermal_liquid_pipe_network(name)))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

"""
    thermal_liquid_pipe_record(name; simscape=true)

기록 CSV (benchmarks/data)의 시각과 출력 (행 = 출력, 열 = 시각)을 읽는다.
`simscape = true`이면 Simscape 기록, false이면 독립 기준해 기록이다.
"""
function thermal_liquid_pipe_record(name; simscape=true)
    prefix = simscape ? "simscape_thermal_liquid_pipe_" : "reference_thermal_liquid_pipe_"
    data = read_csv_numbers(joinpath(@__DIR__, "data", prefix * name * ".csv"))
    return (t=data[:, 1], outputs=permutedims(data[:, 2:end]))
end

"""
    thermal_liquid_pipe_relative_error(outputs, reference)

출력마다 max|y − y_ref|/max|y_ref|를 구하고 그 최댓값을 반환한다.
"""
function thermal_liquid_pipe_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = maximum(abs, reference[row, :])
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
