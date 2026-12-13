# 051b의 시험 회로망, 독립 기준해와 Simscape 기록을 공유한다.
module GearBacklashFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!, simulate

include("gear_fixtures.jl")
using .GearFixtures: GearLoad, add_gear_load!, read_gear_records, gear_relative_error

export GEAR_BACKLASH_MODELS, GEAR_BACKLASH_END_S, GEAR_BACKLASH_STEPS, GEAR_BACKLASH_REFERENCE_LIMITS,
    GEAR_BACKLASH_SIMSCAPE_LIMITS, GEAR_BACKLASH_EVENT_COUNTS, build_gear_backlash_system,
    gear_backlash_records, gear_backlash_reference, gear_backlash_simscape

const GEAR_BACKLASH_MODELS = ("BL1", "BL2", "BL3", "BL4", "BL5", "BL6", "BL7", "BL8", "BL9", "BL10")
const GEAR_BACKLASH_END_S = 4.0
const GEAR_BACKLASH_STEPS = 200
const TEMPERATURES_K = (280, 300, 320, 340)
const TEMPERATURE_EFFICIENCIES = (0.95, 0.9, 0.85, 0.8)
const LOAD_EFFICIENCIES = [0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]

# 051b B1. 독립 축소 ODE 기준해는 DOPRI5 rtol 1e-12, atol 1e-14로 계산했다.
# DOPRI5, BDF, NDF 순서이며 각 오차 한계는 rtol 1e-6, 1e-8, 1e-10에 대응한다.
const GEAR_BACKLASH_REFERENCE_LIMITS = (
    BL1=((4e-5, 4e-7, 8e-9), (3e-5, 5e-7, 2e-8), (4e-5, 4e-7, 2e-8)),
    BL2=((6e-5, 6e-8, 8e-10), (5e-5, 8e-7, 2e-8), (5e-5, 7e-7, 2e-8)),
    BL3=((9e-5, 2e-6, 1e-8), (2e-4, 2e-6, 6e-8), (2e-4, 2e-6, 5e-8)),
    BL4=((4e-5, 2e-7, 7e-10), (8e-5, 9e-7, 8e-9), (4e-5, 5e-7, 1e-8)),
    BL5=((7e-5, 3e-7, 6e-10), (2e-5, 2e-7, 3e-9), (2e-5, 2e-7, 5e-9)),
    BL6=((2e-5, 2e-8, 3e-10), (3e-5, 4e-7, 9e-9), (2e-5, 5e-7, 6e-9)),
    BL7=((3e-4, 3e-6, 3e-8), (2e-4, 4e-6, 5e-8), (2e-4, 2e-6, 4e-8)),
    BL8=((5e-7, 9e-9, 8e-11), (4e-5, 4e-7, 7e-9), (3e-5, 3e-7, 7e-9)),
    BL9=((3e-6, 6e-8, 7e-10), (2e-5, 4e-7, 5e-9), (2e-5, 3e-7, 4e-9)),
    BL10=((5e-5, 2e-6, 3e-9), (4e-5, 7e-7, 2e-8), (2e-5, 8e-7, 2e-8)),
)

# 051b B2·B3. Simscape R2026a ode15s 기록과 비교한다. BL5, BL8의 Simscape 차이는 기록만 한다.
const GEAR_BACKLASH_SIMSCAPE_LIMITS = (BL1=2e-8, BL2=8e-9, BL3=3e-8, BL4=4e-8, BL5=nothing,
    BL6=7e-9, BL7=5e-8, BL8=nothing, BL9=6e-9, BL10=2e-8)
const GEAR_BACKLASH_EVENT_COUNTS = (BL1=70, BL2=29, BL3=109, BL4=35, BL5=33, BL6=29, BL7=109, BL8=38, BL9=45, BL10=60)

function gear_backlash_ports(name)
    # 마디, 관성 [kg·m²], 감쇠 [N·m·s/rad], 바이어스와 진폭 [N·m], 각주파수 [rad/s].
    if name in ("BL1", "BL4", "BL8")
        return (GearLoad("B", 0.01, 0, 0, 1, 3), GearLoad("F", 0.05, 0.2, -0.3, 0.3, 2))
    elseif name in ("BL2", "BL7")
        return (GearLoad("B", 0.02, 0, 0, 1.5, 2.5), GearLoad("F", 0.1, 0.1, 0, 2, 1.7))
    elseif name in ("BL3", "BL5")
        return (GearLoad("B", 0.01, 0, 0, 2, 3), GearLoad("F", 0.05, 0.2, -0.5, 0.5, 2))
    elseif name == "BL6"
        return (GearLoad("B", 0.01, 0, 0, 2, 3), GearLoad("F", 0.05, 0.2, -0.5, 0.3, 2))
    elseif name == "BL9"
        return (GearLoad("B", 0.01, 0, 0, 3, 3), GearLoad("F", 0.05, 0.2, -1, 0.5, 2))
    elseif name == "BL10"
        return (GearLoad("B", 0.01, 0, 0, 2, 3), GearLoad("F", 0.05, 0.2, -0.4, 0.4, 2))
    end
    throw(ArgumentError("unknown gear backlash model $name"))
end

function fixture_backlash_gear(name)
    viscosity = (; base_viscous_N_m_s_rad=0.01, follower_viscous_N_m_s_rad=0.02)
    continuous_contact = (; backlash_m=0.5e-3, base_radius_m=0.05, stiffness_N_m=1e5, damping_N_s_m=100)
    thermal_efficiency = (; friction_model=:temperature, temperature_table_K=TEMPERATURES_K,
        efficiency_table=TEMPERATURE_EFFICIENCIES, power_threshold_W=0.5)
    load_efficiency = (; friction_model=:load_dependent, nominal_efficiency=0.85,
        nominal_output_torque_N_m=5, no_load_torque_N_m=0.05, speed_threshold_rad_s=0.05)
    if name == "BL1"
        return SimpleGearBacklash(; continuous_contact..., viscosity..., friction_model=:constant,
            efficiency=0.85, power_threshold_W=0.5, transition_m=0.05e-3)
    elseif name == "BL2"
        return SimpleGearBacklash(; ratio=3, output_direction=:same, hard_stop_model=:full_damped,
            backlash_m=1e-3, base_radius_m=0.04, stiffness_N_m=2e5, damping_N_s_m=200)
    elseif name == "BL3"
        gear = SimpleGearBacklash(; continuous_contact..., viscosity..., thermal_efficiency...,
            hard_stop_model=:full_undamped)
    elseif name == "BL4"
        return SimpleGearBacklash(; viscosity..., output_direction=:same, friction_model=:constant,
            efficiency=0.8, power_threshold_W=0.5, hard_stop_model=:impact, backlash_m=0.5e-3,
            base_radius_m=0.05, restitution=0.6)
    elseif name == "BL5"
        gear = SimpleGearBacklash(; viscosity..., thermal_efficiency..., ratio=3, hard_stop_model=:impact,
            backlash_m=1e-3, base_radius_m=0.04, restitution=0.5, thermal_time_constant_s=0.2)
    elseif name == "BL6"
        return SimpleGearBacklash(; continuous_contact..., viscosity..., load_efficiency...,
            ratio=3, hard_stop_model=:full_damped)
    elseif name == "BL7"
        return SimpleGearBacklash(; output_direction=:same, friction_model=:load_dependent,
            nominal_efficiency=0.8, nominal_output_torque_N_m=3, no_load_torque_N_m=0.1,
            speed_threshold_rad_s=0.1, backlash_m=1e-3, base_radius_m=0.04,
            stiffness_N_m=2e5, damping_N_s_m=200, transition_m=0.1e-3)
    elseif name == "BL8"
        return SimpleGearBacklash(; viscosity..., load_efficiency..., hard_stop_model=:impact,
            backlash_m=0.5e-3, base_radius_m=0.05, restitution=0.55)
    elseif name == "BL9"
        gear = SimpleGearBacklash(; continuous_contact..., viscosity..., friction_model=:temperature_load,
            hard_stop_model=:full_damped, temperature_table_K=TEMPERATURES_K, load_table_N_m=(0.5, 2, 5),
            efficiency_matrix=LOAD_EFFICIENCIES, speed_threshold_rad_s=0.1)
    elseif name == "BL10"
        gear = SimpleGearBacklash(; continuous_contact..., viscosity..., thermal_efficiency...,
            output_direction=:same, backlash_m=0.8e-3, transition_m=0.1e-3)
    else
        throw(ArgumentError("unknown gear backlash model $name"))
    end
    return ThermalGear(gear; thermal_mass_J_K=2, initial_temperature_K=299)
end

"""
    build_gear_backlash_system(name; linear_solver=:auto, add_gear! = add_component!)

백래시의 `dx/dt = r(ω_B − s g ω_F)`를 푸는 회로망을 만든다.
두 바깥 축의 입력 토크 [N·m]는 각각 `bias + amplitude sin(ωt)`다.
"""
function build_gear_backlash_system(name; linear_solver=:auto, add_gear! = add_component!)
    network = PhysicalNetwork()
    loads = gear_backlash_ports(name)
    for load in loads
        add_component!(network, "w_$(load.node)", RotationalMotionSensor(), load.node, "ground")
    end
    gear = fixture_backlash_gear(name)
    thermal = gear isa ThermalGear
    nodes = thermal ? ("B", "F", "H") : ("B", "F")
    add_gear!(network, "gear", gear, nodes...)
    for load in loads
        add_gear_load!(network, name, load)
    end
    if thermal
        add_component!(network, "rth", ThermalResistance(; resistance_K_W=2), "H", "amb")
        add_component!(network, "tamb", TemperatureSource(; temperature_K=295), "amb")
        add_component!(network, "t_H", TemperatureSensor(), "H", "ground")
    end

    system = BlockSystem()
    for load in loads
        add_block!(system, "sig_$(load.node)", SineWave(; amplitude=load.amplitude, bias=load.bias,
            angular_frequency_rad_s=load.frequency_rad_s))
    end
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    for (i, load) in enumerate(loads)
        connect!(system, ("sig_$(load.node)", 1), ("net", i))
    end
    return system
end

"""각속도 [rad/s]와 온도 [K]의 출력 행을 시각 [s]과 합친다."""
function backlash_output_records(result)
    outputs = result.outputs["net"]
    rows = size(outputs, 1) == 5 ? [1, 3, 5] : [1, 3]
    return hcat(result.t, permutedims(outputs[rows, :]))
end

"""
    gear_backlash_records(name, method; linear_solver=:auto)

`dx/dt = r(ω_B − s g ω_F)`를 푼 각속도와 열 모델의 온도를 시각과 함께 반환한다.
"""
function gear_backlash_records(name, method; linear_solver=:auto)
    system = build_gear_backlash_system(name; linear_solver)
    result = simulate(system, method; t_end=GEAR_BACKLASH_END_S, n_steps=GEAR_BACKLASH_STEPS)
    return backlash_output_records(result), result
end

"""독립 기준해의 열 `(t, ω_B, ω_F[, T_H])`를 읽는다."""
gear_backlash_reference(name) = read_gear_records("gears_backlash_reference_$name.csv")

"""Simscape 기록의 열 `(t, ω_B, ω_F[, T_H])`를 읽는다."""
gear_backlash_simscape(name) = read_gear_records("simscape_gears_backlash_$name.csv")

end
