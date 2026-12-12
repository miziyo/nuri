# 작업 051의 시험 모델과 기준해를 벤치마크와 단위 테스트에서 공유한다.
module GearFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!, simulate

export GEAR_MODELS, GEAR_END_S, GEAR_STEPS, GEAR_REFERENCE_LIMITS, GEAR_SIMSCAPE_LIMITS,
    GEAR_EVENT_COUNTS, build_gear_system, gear_records, gear_reference, gear_simscape, gear_relative_error

const GEAR_MODELS = ("SG1", "RP1", "RP2", "WG1", "WG2", "LS1", "CD1", "CD2",
    "HD1", "HD2", "HD3", "HD4", "BV1", "SW1", "DF1", "DF2")
const GEAR_END_S = 4.0
const GEAR_STEPS = 200
const TEMPERATURES_K = (280, 300, 320, 340)
const EFFICIENCIES = (0.95, 0.9, 0.85, 0.8)
const SECOND_EFFICIENCIES = (0.97, 0.94, 0.9, 0.85)

# 작업 051 B1. 줄인 ODE의 기준해와 비교하며, 방법별 rtol은 1e-6, 1e-8, 1e-10 순서다.
const GEAR_REFERENCE_LIMITS = (
    SG1=((7e-5, 4e-7, 2e-9), (9e-6, 3e-7, 5e-9), (9e-6, 3e-7, 6e-9)),
    RP1=((7e-5, 2e-6, 2e-9), (8e-6, 2e-7, 4e-9), (5e-6, 2e-7, 4e-9)),
    RP2=((2e-6, 2e-8, 2e-10), (2e-5, 3e-7, 6e-9), (2e-5, 3e-7, 6e-9)),
    WG1=((2e-4, 3e-7, 7e-10), (7e-5, 2e-7, 3e-9), (2e-5, 5e-7, 4e-9)),
    WG2=((4e-6, 2e-7, 2e-10), (9e-6, 3e-7, 6e-9), (4e-5, 6e-7, 6e-9)),
    LS1=((2e-7, 2e-8, 3e-10), (1e-5, 3e-7, 5e-9), (9e-6, 3e-7, 5e-9)),
    CD1=((4e-4, 6e-8, 5e-10), (9e-6, 2e-7, 3e-9), (1e-5, 4e-7, 3e-9)),
    CD2=((1e-4, 3e-6, 2e-9), (2e-5, 3e-7, 6e-9), (2e-5, 3e-7, 6e-9)),
    HD1=((2e-6, 2e-8, 7e-11), (2e-5, 4e-7, 1e-8), (2e-5, 4e-7, 1e-8)),
    HD2=((4e-6, 2e-8, 2e-10), (8e-6, 2e-7, 4e-9), (7e-6, 2e-7, 4e-9)),
    HD3=((1e-6, 6e-9, 5e-11), (4e-5, 9e-7, 2e-8), (4e-5, 8e-7, 2e-8)),
    HD4=((2e-6, 2e-8, 1e-10), (2e-5, 3e-7, 8e-9), (2e-5, 3e-7, 8e-9)),
    BV1=((8e-5, 2e-7, 7e-10), (2e-5, 4e-7, 7e-9), (2e-5, 4e-7, 6e-9)),
    SW1=((7e-6, 1e-8, 9e-11), (4e-6, 9e-8, 2e-9), (6e-6, 2e-7, 2e-9)),
    DF1=((2e-4, 5e-7, 3e-10), (4e-6, 1e-7, 3e-9), (5e-6, 1e-7, 3e-9)),
    DF2=((2e-4, 9e-7, 2e-9), (2e-5, 2e-7, 4e-9), (8e-6, 2e-7, 4e-9)),
)

# 작업 051 B2·B3. Simscape R2026a ode15s 기록과 효율표 경계 통과 횟수다.
const GEAR_SIMSCAPE_LIMITS = (SG1=6e-9, RP1=4e-9, RP2=6e-9, WG1=4e-9, WG2=6e-9, LS1=5e-9,
    CD1=4e-9, CD2=6e-9, HD1=1e-8, HD2=4e-9, HD3=2e-8, HD4=7e-9, BV1=6e-9, SW1=2e-9, DF1=3e-9, DF2=4e-9)
const GEAR_EVENT_COUNTS = (SG1=0, RP1=5, RP2=0, WG1=0, WG2=0, LS1=1, CD1=0, CD2=3,
    HD1=0, HD2=10, HD3=0, HD4=0, BV1=0, SW1=0, DF1=0, DF2=2)

struct GearLoad
    node::String
    inertia_or_mass::Float64
    damping::Float64
    bias::Float64
    amplitude::Float64
    frequency_rad_s::Float64
end

function gear_loads(name)
    # 마디, 관성 [kg·m²] 또는 질량 [kg], 감쇠, 원천 바이어스, 진폭, 각주파수 [rad/s].
    if name == "SG1"
        return (GearLoad("B", 0.01, 0, 0, 2, 3), GearLoad("F", 0.05, 0.2, -0.5, 0.3, 2))
    elseif name == "RP1"
        return (GearLoad("P", 0.01, 0, 0, 4, 3), GearLoad("R", 2, 5, -10, 0, 0))
    elseif name == "RP2"
        return (GearLoad("P", 0.01, 0, 0, 2, 3), GearLoad("R", 1, 2, -5, 0, 0))
    elseif name == "WG1"
        return (GearLoad("W", 0.002, 0, 0, 0.5, 4), GearLoad("G", 0.1, 0.5, -1, 0, 0))
    elseif name == "WG2"
        return (GearLoad("W", 0.002, 0.01, 0, 0.2, 3), GearLoad("G", 0.1, 0.2, 0, 1.5, 2))
    elseif name == "LS1"
        return (GearLoad("S", 0.001, 0, 0, 0.5, 3), GearLoad("N", 5, 50, -50, 0, 0))
    elseif name == "CD1"
        return (GearLoad("B", 0.002, 0, 0, 1, 3), GearLoad("F", 0.1, 0.5, -1, 2, 1))
    elseif name == "CD2"
        return (GearLoad("B", 0.002, 0, 0, 2, 3), GearLoad("R", 0.05, 0.3, 0, 0, 0),
            GearLoad("F", 0.1, 0.5, -1, 0, 0))
    elseif name == "HD1"
        return (GearLoad("B", 0.0011, 0, 0, 0.2, 5), GearLoad("F", 0.5005, 2, -5, 0, 0))
    elseif name in ("HD2", "HD4")
        return (GearLoad("B", 0.001, 0, 0, 0.3, 5), GearLoad("F", 0.5, 2, -5, 0, 0),
            GearLoad("C", 0.2, 3, 0, 0, 0))
    elseif name == "HD3"
        return (GearLoad("B", 0.001, 0, 0, 0.3, 5), GearLoad("F", 0.2, 1, -2, 0, 0))
    elseif name == "BV1"
        return (GearLoad("C", 0.05, 0.2, 0, 0, 0), GearLoad("P", 0.002, 0.01, 0, 0, 0),
            GearLoad("S", 0.01, 0, 0, 2, 3))
    elseif name == "SW1"
        return (GearLoad("C", 0.05, 0.2, 0, 0, 0), GearLoad("W", 0.001, 0, 0, 0.3, 3),
            GearLoad("S", 0.02, 0.1, -0.5, 0, 0))
    elseif name in ("DF1", "DF2")
        return (GearLoad("D", 0.01, 0, 0, 5, 2), GearLoad("S1", 0.5, 1, 0, 0, 0),
            GearLoad("S2", 0.5, 2, -1, 0, 0))
    end
    throw(ArgumentError("unknown gear model $name"))
end

function fixture_gear(name)
    if name == "SG1"
        return SimpleGear(; ratio=3, friction_model=:constant, efficiency=0.9, power_threshold_W=0.5,
            base_viscous_N_m_s_rad=0.01, follower_viscous_N_m_s_rad=0.02)
    elseif name == "RP1"
        gear = RackAndPinion(; radius_m=0.05, friction_model=:temperature, power_threshold_W=0.5,
            pinion_viscous_N_m_s_rad=0.01, rack_viscous_N_s_m=0.5,
            temperature_table_K=TEMPERATURES_K, efficiency_table=EFFICIENCIES)
        return ThermalGear(gear; thermal_mass_J_K=2, initial_temperature_K=299)
    elseif name == "RP2"
        return RackAndPinion(; parameterization=:tooth, teeth_count=20, tooth_spacing_m=0.005, rack_direction=:negative,
            friction_model=:constant, efficiency=0.85, power_threshold_W=0.3, pinion_viscous_N_m_s_rad=0.01, rack_viscous_N_s_m=0.5)
    elseif name == "WG1"
        return WormGear(; ratio=10, thread_direction=:left, friction_model=:constant, power_threshold_W=0.5,
            worm_viscous_N_m_s_rad=0.01, gear_viscous_N_m_s_rad=0.05)
    elseif name == "WG2"
        return WormGear(; ratio=8, friction_model=:constant, parameterization=:efficiencies,
            efficiency_wg=0.7, efficiency_gw=-0.2, power_threshold_W=0.5)
    elseif name == "LS1"
        gear = Leadscrew(; lead_m=0.01, friction_model=:temperature, power_threshold_W=0.5, screw_viscous_N_m_s_rad=0.001,
            temperature_table_K=TEMPERATURES_K, efficiency_sn_table=(0.8, 0.75, 0.7, 0.65), efficiency_ns_table=(0.5, 0.45, 0.4, 0.35))
        return ThermalGear(gear; thermal_mass_J_K=2, initial_temperature_K=299)
    elseif name == "CD1"
        return CycloidalDrive(; friction_model=:constant, efficiency_fb=0.3, power_threshold_W=0.5)
    elseif name == "CD2"
        gear = CycloidalDrive(; ring_rotation=true, friction_model=:temperature, power_threshold_W=0.5,
            temperature_table_K=TEMPERATURES_K, efficiency_bf_table=EFFICIENCIES, efficiency_fb_table=(0.4, 0.35, 0.3, 0.25))
        return ThermalGear(gear; thermal_mass_J_K=1, initial_temperature_K=299)
    elseif name == "HD1"
        return HarmonicDrive(; friction_model=:constant, efficiency=0.85, power_threshold_W=0.5, viscous_N_m_s_rad=(0.001, 0.01))
    elseif name == "HD2"
        return HarmonicDrive(; ring_rotation=true, friction_model=:temperature, ring_rotation_power_threshold_W=(0.5, 0.5),
            viscous_N_m_s_rad=(0.001, 0.002), temperature_table_K=TEMPERATURES_K, efficiency_table=EFFICIENCIES,
            wave_flex_efficiency_table=EFFICIENCIES, ring_flex_efficiency_table=SECOND_EFFICIENCIES,
            thermal_mass_J_K=2, initial_temperature_K=299)
    elseif name == "HD3"
        return HarmonicDrive(; friction_model=:constant, efficiency=0.9, power_threshold_W=0.5,
            inertia=true, wave_generator_inertia_kg_m2=0.002, flexspline_inertia_kg_m2=0.03)
    elseif name == "HD4"
        return HarmonicDrive(; ring_rotation=true, friction_model=:constant, ring_rotation_efficiency=(0.95, 0.97),
            ring_rotation_power_threshold_W=(0.5, 0.5), inertia=true, wave_generator_inertia_kg_m2=0.002,
            flexspline_inertia_kg_m2=0.03, circular_spline_inertia_kg_m2=0.05)
    elseif name == "BV1"
        return SunPlanetBevel(; ratio=1.5, orientation=:right, friction_model=:constant,
            power_threshold_W=0.5, viscous_N_m_s_rad=0.01)
    elseif name == "SW1"
        return SunPlanetWormGear(; ratio=10, friction_model=:constant, parameterization=:efficiencies,
            efficiency_wg=0.8, efficiency_gw=0.5, power_threshold_W=0.5,
            worm_carrier_viscous_N_m_s_rad=0.01, sun_carrier_viscous_N_m_s_rad=0.005)
    elseif name == "DF1"
        return Differential(; friction_model=:constant, power_threshold_W=(0.5, 0.5), viscous_N_m_s_rad=(0.01, 0.02),
            inertia=true, sun_inertia_kg_m2=0.001, sun_radius_m=0.05, carrier_inertia_kg_m2=0.002,
            planet_inertia_kg_m2=1e-4, planet_mass_kg=0.2)
    elseif name == "DF2"
        return Differential(; driveshaft_location=:left, friction_model=:temperature, power_threshold_W=(0.5, 0.5),
            viscous_N_m_s_rad=(0.01, 0.02), temperature_table_K=TEMPERATURES_K,
            sun_sun_efficiency_table=EFFICIENCIES, carrier_drive_efficiency_table=SECOND_EFFICIENCIES,
            thermal_mass_J_K=4, initial_temperature_K=299)
    end
    throw(ArgumentError("unknown gear model $name"))
end

gear_is_thermal(name) = name in ("RP1", "LS1", "CD2", "HD2", "DF2")
gear_is_translational(name, node) = (name in ("RP1", "RP2") && node == "R") || (name == "LS1" && node == "N")

function add_gear_load!(network, name, load)
    node = load.node
    translational = gear_is_translational(name, node)
    inertia = translational ? Mass(; mass_kg=load.inertia_or_mass) : Inertia(; inertia_kg_m2=load.inertia_or_mass)
    add_component!(network, "j_$node", inertia, node)
    if load.damping > 0
        damper = translational ? TranslationalDamper(; damping_N_s_m=load.damping) :
            RotationalDamper(; damping_N_m_s_rad=load.damping)
        add_component!(network, "b_$node", damper, node, "ground")
    end
    if load.bias != 0 || load.amplitude != 0
        source = translational ? ControlledForceSource() : ControlledTorqueSource()
        add_component!(network, "tau_$node", source, node, "ground")
    end
    return nothing
end

function build_gear_system(name; linear_solver=:auto, add_gear! = add_component!)
    loads = gear_loads(name)
    network = PhysicalNetwork()
    for load in loads
        node = load.node
        sensor = gear_is_translational(name, node) ? TranslationalMotionSensor() : RotationalMotionSensor()
        add_component!(network, "w_$node", sensor, node, "ground")
    end
    nodes = map(load -> load.node, loads)
    if gear_is_thermal(name)
        nodes = (nodes..., "H")
    end
    add_gear!(network, "gear", fixture_gear(name), nodes...)
    for load in loads
        add_gear_load!(network, name, load)
    end
    if gear_is_thermal(name)
        add_component!(network, "rth", ThermalResistance(; resistance_K_W=2), "H", "amb")
        add_component!(network, "tamb", TemperatureSource(; temperature_K=295), "amb")
        add_component!(network, "t_H", TemperatureSensor(), "H", "ground")
    end

    # 원천 입력은 바깥 포트 순서에 따라 회로망으로 연결한다.
    system = BlockSystem()
    source_loads = filter(load -> load.bias != 0 || load.amplitude != 0, loads)
    for load in source_loads
        source = SineWave(; amplitude=load.amplitude, bias=load.bias, angular_frequency_rad_s=load.frequency_rad_s)
        add_block!(system, "sig_$(load.node)", source)
    end
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    for (i, load) in enumerate(source_loads)
        connect!(system, ("sig_$(load.node)", 1), ("net", i))
    end
    return system
end

function gear_records(name, method; linear_solver=:auto)
    system = build_gear_system(name; linear_solver)
    result = simulate(system, method; t_end=GEAR_END_S, n_steps=GEAR_STEPS)
    mechanical_count = length(gear_loads(name))
    rows = collect(1:2:(2 * mechanical_count - 1))
    if gear_is_thermal(name)
        push!(rows, 2 * mechanical_count + 1)
    end
    return hcat(result.t, permutedims(result.outputs["net"][rows, :])), result
end

function read_gear_records(filename)
    records = readlines(joinpath(@__DIR__, "data", filename))
    columns = length(split(first(records), ','))
    values = Matrix{Float64}(undef, length(records) - 1, columns)
    for (i, record) in enumerate(Iterators.drop(records, 1))
        values[i, :] .= parse.(Float64, split(record, ','))
    end
    return values
end

gear_reference(name) = read_gear_records("gears_reference_$name.csv")
gear_simscape(name) = read_gear_records("simscape_gears_$name.csv")

function gear_relative_error(reference, computed)
    worst = 0.0
    for i in 2:size(reference, 2)
        expected = view(reference, :, i)
        values = view(computed, :, i)
        worst = max(worst, maximum(abs, expected .- values) / max(1.0, maximum(abs, expected)))
    end
    return worst
end

end
