# 작업 051a의 회로망, 기준해와 Simscape 기록을 공유한다.
module GearLoadFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!, simulate

include("gear_fixtures.jl")
using .GearFixtures: GearLoad, add_gear_load!, read_gear_records, gear_relative_error

export GEAR_LOAD_MODELS, GEAR_LOAD_END_S, GEAR_LOAD_STEPS, GEAR_LOAD_REFERENCE_LIMITS,
    GEAR_LOAD_SIMSCAPE_LIMITS, GEAR_LOAD_EVENT_COUNTS, build_gear_load_system,
    gear_load_records, gear_load_reference, gear_load_simscape

const GEAR_LOAD_MODELS = ("SL1", "SL2", "ST1", "HL1", "HT1", "VE1", "VE2")
const GEAR_LOAD_END_S = 4.0
const GEAR_LOAD_STEPS = 200
const LOAD_TEMPERATURES_K = (280, 300, 320, 340)
const LOAD_EFFICIENCIES = [0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]

# 051a B1. 독립 축소 ODE를 DOPRI5 rtol 1e-13으로 푼 기록과 비교한다.
# DOPRI5, BDF, NDF 순서이며 각 허용 오차는 rtol 1e-6, 1e-8, 1e-10에 대응한다.
const GEAR_LOAD_REFERENCE_LIMITS = (
    SL1=((2e-6, 8e-9, 8e-11), (2e-5, 3e-7, 4e-9), (1e-5, 3e-7, 4e-9)),
    SL2=((2e-7, 5e-9, 2e-10), (2e-5, 3e-7, 5e-9), (7e-6, 2e-7, 5e-9)),
    ST1=((5e-7, 2e-8, 8e-11), (3e-5, 3e-7, 5e-9), (2e-5, 3e-7, 5e-9)),
    HL1=((4e-8, 2e-8, 6e-11), (3e-5, 4e-7, 1e-8), (2e-5, 4e-7, 1e-8)),
    HT1=((8e-7, 6e-8, 3e-10), (3e-5, 4e-7, 7e-9), (2e-5, 3e-7, 6e-9)),
    VE1=((6e-5, 7e-8, 6e-11), (2e-5, 2e-7, 4e-9), (8e-6, 3e-7, 4e-9)),
    VE2=((1e-4, 5e-7, 3e-9), (1e-5, 4e-7, 5e-9), (1e-5, 3e-7, 9e-9)),
)

# 051a B2·B3. Simscape R2026a ode15s 기록의 차이 한계와 독립 기준해의 사건 수다.
const GEAR_LOAD_SIMSCAPE_LIMITS = (SL1=5e-9, SL2=6e-9, ST1=6e-9, HL1=1e-8, HT1=7e-9, VE1=4e-9, VE2=9e-9)
const GEAR_LOAD_EVENT_COUNTS = (SL1=7, SL2=5, ST1=17, HL1=0, HT1=7, VE1=5, VE2=2)

function gear_load_ports(name)
    # 마디, 관성 [kg·m²], 감쇠 [N·m·s/rad], 토크의 바이어스와 진폭 [N·m], 각주파수 [rad/s].
    if name in ("SL1", "VE1")
        return (GearLoad("B", 0.01, 0, 0, 2, 3), GearLoad("F", 0.05, 0.2, -0.5, 0.3, 2))
    elseif name == "SL2"
        return (GearLoad("B", 0.02, 0, 0, 1.5, 2.5), GearLoad("F", 0.1, 0.1, 0, 2, 1.7))
    elseif name == "ST1"
        return (GearLoad("B", 0.01, 0, 0, 4, 3), GearLoad("F", 0.05, 0.2, -1, 0.5, 2))
    elseif name == "HL1"
        return (GearLoad("B", 0.0011, 0, 0, 0.2, 5), GearLoad("F", 0.5005, 2, -5, 0, 0))
    elseif name == "HT1"
        return (GearLoad("B", 0.001, 0, 0, 0.3, 5), GearLoad("F", 0.5, 2, -5, 0, 0))
    elseif name == "VE2"
        return (GearLoad("B", 0.01, 0, 0, 3, 3), GearLoad("F", 0.05, 0.2, -0.5, 0.5, 2))
    end
    throw(ArgumentError("unknown load efficiency gear model $name"))
end

function fixture_load_gear(name)
    if name == "SL1"
        return SimpleGear(; ratio=3, friction_model=:load_dependent, no_load_torque_N_m=0.05,
            nominal_output_torque_N_m=5, nominal_efficiency=0.85, speed_threshold_rad_s=0.05,
            base_viscous_N_m_s_rad=0.01, follower_viscous_N_m_s_rad=0.02)
    elseif name == "SL2"
        return SimpleGear(; ratio=2, output_direction=:same, friction_model=:load_dependent,
            no_load_torque_N_m=0.1, nominal_output_torque_N_m=3, nominal_efficiency=0.8, speed_threshold_rad_s=0.1)
    elseif name == "ST1"
        gear = SimpleGear(; ratio=2, friction_model=:temperature_load, speed_threshold_rad_s=0.1,
            temperature_table_K=LOAD_TEMPERATURES_K, load_table_N_m=(0.5, 2, 5), efficiency_matrix=LOAD_EFFICIENCIES,
            base_viscous_N_m_s_rad=0.01, follower_viscous_N_m_s_rad=0.02)
        return ThermalGear(gear; thermal_mass_J_K=2, initial_temperature_K=299)
    elseif name == "HL1"
        return HarmonicDrive(; friction_model=:load_dependent, no_load_torque_N_m=0.002,
            nominal_output_torque_N_m=5, nominal_efficiency=0.85, speed_threshold_rad_s=0.05,
            viscous_N_m_s_rad=(0.001, 0.01))
    elseif name == "HT1"
        return HarmonicDrive(; friction_model=:temperature_load, speed_threshold_rad_s=0.05,
            temperature_table_K=LOAD_TEMPERATURES_K, load_table_N_m=(0.02, 0.1, 0.2),
            efficiency_matrix=LOAD_EFFICIENCIES, viscous_N_m_s_rad=(0.001, 0.01),
            thermal_mass_J_K=1, initial_temperature_K=299)
    elseif name == "VE1"
        return SimpleGearVariableEfficiency(; ratio=2, minimum_efficiency=0.15, power_threshold_W=0.5,
            base_viscous_N_m_s_rad=0.01, follower_viscous_N_m_s_rad=0.02)
    elseif name == "VE2"
        gear = SimpleGearVariableEfficiency(; ratio=3, output_direction=:same, minimum_efficiency=0.3,
            power_threshold_W=0.5, base_viscous_N_m_s_rad=0.01, follower_viscous_N_m_s_rad=0.02,
            thermal_port=true)
        return ThermalGear(gear; thermal_mass_J_K=2, initial_temperature_K=299)
    end
    throw(ArgumentError("unknown load efficiency gear model $name"))
end

load_gear_is_thermal(name) = name in ("ST1", "HT1", "VE2")

function gear_efficiency_signal(name)
    if name == "VE1"
        return (; amplitude=0.5, bias=0.6, angular_frequency_rad_s=2.0)
    elseif name == "VE2"
        return (; amplitude=0.35, bias=0.55, angular_frequency_rad_s=1.5)
    end
    return nothing
end

"""
    build_gear_load_system(name; linear_solver=:auto, add_gear! = add_component!)

기어 제약 `ω_B = s g ω_F`에 연결된 051a 시험 회로망을 만든다.
토크와 효율 입력은 `bias + amplitude sin(ωt)`를 따른다.
"""
function build_gear_load_system(name; linear_solver=:auto, add_gear! = add_component!)
    network = PhysicalNetwork()
    loads = gear_load_ports(name)
    for load in loads
        add_component!(network, "w_$(load.node)", RotationalMotionSensor(), load.node, "ground")
    end
    thermal = load_gear_is_thermal(name)
    nodes = thermal ? ("B", "F", "H") : ("B", "F")
    add_gear!(network, "gear", fixture_load_gear(name), nodes...)
    for load in loads
        add_gear_load!(network, name, load)
    end
    if thermal
        add_component!(network, "rth", ThermalResistance(; resistance_K_W=2), "H", "amb")
        add_component!(network, "tamb", TemperatureSource(; temperature_K=295), "amb")
        add_component!(network, "t_H", TemperatureSensor(), "H", "ground")
    end

    # 가변 효율 신호를 먼저 연결하고, 토크 원천은 B, F 순서로 연결한다.
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    input_index = 0
    efficiency_signal = gear_efficiency_signal(name)
    if efficiency_signal !== nothing
        add_block!(system, "eff", SineWave(; efficiency_signal...))
        input_index += 1
        connect!(system, ("eff", 1), ("net", input_index))
    end
    for load in loads
        if load.bias == 0 && load.amplitude == 0
            continue
        end
        source_name = "sig_$(load.node)"
        add_block!(system, source_name, SineWave(; amplitude=load.amplitude, bias=load.bias,
            angular_frequency_rad_s=load.frequency_rad_s))
        input_index += 1
        connect!(system, (source_name, 1), ("net", input_index))
    end
    return system
end

"""
    gear_load_records(name, method; linear_solver=:auto)

`ω_B = s g ω_F`를 만족하는 B, F 각속도 [rad/s]와 열 모델의 T_H [K]를
시각 [s]과 함께 기록하고 전체 풀이 결과를 반환한다.
"""
function gear_load_records(name, method; linear_solver=:auto)
    system = build_gear_load_system(name; linear_solver)
    result = simulate(system, method; t_end=GEAR_LOAD_END_S, n_steps=GEAR_LOAD_STEPS)
    rows = load_gear_is_thermal(name) ? [1, 3, 5] : [1, 3]
    return hcat(result.t, permutedims(result.outputs["net"][rows, :])), result
end

"""기준해의 `ω_B = s g ω_F` [rad/s]와 열 모델의 T_H [K] 기록을 읽는다."""
gear_load_reference(name) = read_gear_records("gears_load_reference_$name.csv")

"""Simscape의 `ω_B = s g ω_F` [rad/s]와 열 모델의 T_H [K] 기록을 읽는다."""
gear_load_simscape(name) = read_gear_records("simscape_gears_load_$name.csv")

end
