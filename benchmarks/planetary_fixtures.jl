# 작업 050의 시험 회로망과 독립 기준해를 공유한다.
module PlanetaryFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!, simulate

export PLANETARY_MODELS, PLANETARY_END_S, PLANETARY_STEPS, PLANETARY_REFERENCE_LIMITS,
    PLANETARY_SIMSCAPE_LIMITS, PLANETARY_EVENT_COUNTS, build_planetary_system, planetary_records,
    planetary_reference, planetary_simscape, planetary_relative_error

const PLANETARY_MODELS = ("PG1", "PG2", "PG3", "CP1", "DP1", "RV1", "RV2", "ST1")
const PLANETARY_END_S = 4.0
const PLANETARY_STEPS = 200
const TEMPERATURES_K = (280, 300, 320, 340)
const SUN_EFFICIENCIES = (0.95, 0.9, 0.85, 0.8)
const RING_EFFICIENCIES = (0.97, 0.94, 0.9, 0.85)
const PLANET_EFFICIENCIES = (0.98, 0.95, 0.92, 0.9)

# 작업 050 B1. 방법별 rtol 순서 1e-6, 1e-8, 1e-10. 기준해는 줄인 ODE의 고정밀 해다.
const PLANETARY_REFERENCE_LIMITS = (
    PG1=((2e-6, 3e-8, 3e-10), (2e-5, 3e-7, 6e-9), (2e-5, 3e-7, 6e-9)),
    PG2=((2e-4, 7e-7, 2e-8), (2e-5, 4e-7, 8e-9), (2e-5, 4e-7, 7e-9)),
    PG3=((2e-4, 3e-7, 2e-9), (2e-5, 3e-7, 5e-9), (1e-5, 2e-7, 5e-9)),
    CP1=((2e-4, 2e-6, 3e-9), (7e-6, 2e-7, 3e-9), (7e-6, 2e-7, 4e-9)),
    DP1=((2e-5, 4e-8, 9e-10), (5e-6, 1e-7, 3e-9), (5e-6, 9e-8, 3e-9)),
    RV1=((5e-5, 9e-8, 7e-10), (6e-6, 9e-8, 2e-9), (5e-6, 2e-7, 2e-9)),
    RV2=((5e-5, 8e-8, 9e-10), (7e-6, 9e-8, 2e-9), (1e-5, 2e-7, 3e-9)),
    ST1=((2e-4, 7e-8, 6e-9), (7e-6, 2e-7, 3e-9), (2e-5, 2e-7, 3e-9)),
)

# 작업 050 B2·B3. Simscape R2026a ode15s 기록과 효율표 경계의 통과 횟수다.
const PLANETARY_SIMSCAPE_LIMITS = (PG1=6e-9, PG2=2e-8, PG3=5e-9, CP1=4e-9, DP1=3e-9,
    RV1=2e-9, RV2=3e-9, ST1=6e-9)
const PLANETARY_EVENT_COUNTS = (PG1=0, PG2=0, PG3=6, CP1=0, DP1=0, RV1=0, RV2=12, ST1=6)

struct PlanetaryLoad
    node::String
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    bias_N_m::Float64
    amplitude_N_m::Float64
    angular_frequency_rad_s::Float64
end

function planetary_loads(name)
    # 기록 순서의 마디, 관성, 감쇠, 토크의 바이어스와 진폭, 각주파수다.
    if name == "PG1"
        return (PlanetaryLoad("S", 0.01, 0, 0, 2, 3), PlanetaryLoad("C", 0.05, 0.2, 0, 0, 0),
            PlanetaryLoad("R", 0.02, 0.1, -0.5, 0, 0))
    elseif name == "PG2"
        return (PlanetaryLoad("S", 0.01, 0, 0, 2, 3), PlanetaryLoad("C", 0.05, 0.2, 0, 0, 0),
            PlanetaryLoad("R", 0.02, 0.1, -0.5, 0.3, 2))
    elseif name == "PG3"
        return (PlanetaryLoad("S", 0.01, 0, 0, 5, 3), PlanetaryLoad("C", 0.05, 0.5, 0, 0, 0),
            PlanetaryLoad("R", 0.02, 0.3, -1, 0, 0))
    elseif name == "CP1"
        return (PlanetaryLoad("S", 0.01, 0, 0, 2, 2.5), PlanetaryLoad("C", 0.05, 0.2, 0, 0, 0),
            PlanetaryLoad("R", 0.02, 0.1, -0.5, 0.3, 4))
    elseif name == "DP1"
        return (PlanetaryLoad("C", 0.05, 0.2, 0, 0, 0), PlanetaryLoad("S", 0.01, 0, 0, 2, 3),
            PlanetaryLoad("R", 0.02, 0.1, -0.5, 0, 0))
    elseif name == "RV1"
        return (PlanetaryLoad("SL", 0.01, 0, 0, 2, 3), PlanetaryLoad("C", 0.05, 0.2, 0, 0, 0),
            PlanetaryLoad("SS", 0.01, 0, 0.5, 1, 2), PlanetaryLoad("R", 0.02, 0.1, -0.5, 0, 0))
    elseif name == "RV2"
        return (PlanetaryLoad("SL", 0.01, 0, 0, 5, 3), PlanetaryLoad("C", 0.05, 0.5, 0, 0, 0),
            PlanetaryLoad("SS", 0.01, 0, 1, 2.5, 2), PlanetaryLoad("R", 0.02, 0.3, -1, 0, 0))
    elseif name == "ST1"
        return (PlanetaryLoad("S", 0.01, 0, 0, 4, 3), PlanetaryLoad("C", 0.05, 0.5, 0, 0, 0),
            PlanetaryLoad("R", 0.02, 0.3, -1, 0, 0))
    end
    throw(ArgumentError("unknown planetary model $name"))
end

planetary_is_thermal(name) = name in ("PG3", "RV2", "ST1")

function add_fixture_inertia!(network, name, node, inertia_kg_m2)
    add_component!(network, name, Inertia(; inertia_kg_m2), node)
    return nothing
end

function add_fixture_thermal_mass!(network, name, thermal_mass_J_K, initial_temperature_K)
    thermal_mass = ThermalMass(; mass_kg=thermal_mass_J_K, specific_heat_J_kg_K=1, initial_temperature_K)
    add_component!(network, name, thermal_mass, "H")
    return nothing
end

# 손 조립은 합성 부품의 부품 목록을 읽지 않고 같은 이름과 순서로 직접 연결한다.
function add_fixture_meshes!(network, prefix, meshes; friction_model, efficiency, power_threshold_W,
        viscous_N_m_s_rad, temperature_table_K, efficiency_tables)
    for (i, (suffix, kind, ratio, nodes)) in enumerate(meshes)
        mesh = PlanetaryMesh(; kind, ratio, friction_model, efficiency=efficiency[i],
            power_threshold_W=power_threshold_W[i], viscous_N_m_s_rad=viscous_N_m_s_rad[i],
            temperature_table_K, efficiency_table=efficiency_tables[i])
        mesh_nodes = friction_model === :temperature ? (nodes..., "H") : nodes
        add_component!(network, "$prefix/$suffix", mesh, mesh_nodes...)
    end
    return nothing
end

function add_paired_fixture!(network, name, assembly)
    is_compound = name == "CP1"
    ratio = 2.5
    sun_ratio = is_compound ? 1.5 : (ratio - 1) / 2
    ring_ratio = is_compound ? 2.5 : 2 * ratio / (ratio - 1)
    is_thermal = name == "PG3"
    friction_model = is_thermal ? :temperature : :constant
    if name == "PG1"
        friction_model = :none
    end
    efficiency = (0.96, 0.98)
    if is_compound
        efficiency = (0.92, 0.96)
    elseif name == "PG2"
        efficiency = (0.9, 0.95)
    end
    power_threshold_W = is_compound || is_thermal ? (0.5, 0.5) : (0.001, 0.001)
    viscous_N_m_s_rad = (0.01, 0.005)
    if is_compound
        viscous_N_m_s_rad = (0.01, 0.02)
    elseif name == "PG2"
        viscous_N_m_s_rad = (0, 0)
    end
    temperature_table_K = is_thermal ? TEMPERATURES_K : (280, 300, 320)
    sun_planet_efficiency_table = is_thermal ? SUN_EFFICIENCIES : (0.95, 0.9, 0.85)
    ring_planet_efficiency_table = is_thermal ? RING_EFFICIENCIES : (0.95, 0.9, 0.85)
    thermal_mass_J_K = 2
    initial_temperature_K = 299
    inertia = name in ("PG1", "CP1")
    sun_inertia_kg_m2 = 0.002
    ring_inertia_kg_m2 = 0.01
    carrier_inertia_kg_m2 = 0.005
    carrier_radius_m = is_compound ? 0.04 : 0.03
    planet_inertia_kg_m2 = is_compound ? 2e-4 : 1e-4
    planet_mass_kg = is_compound ? 0.3 : 0.2
    if assembly === :composite
        options = (; friction_model, efficiency, power_threshold_W, viscous_N_m_s_rad, temperature_table_K,
            sun_planet_efficiency_table, ring_planet_efficiency_table, thermal_mass_J_K, initial_temperature_K,
            inertia, sun_inertia_kg_m2, ring_inertia_kg_m2, carrier_inertia_kg_m2, carrier_radius_m,
            planet_inertia_kg_m2, planet_mass_kg)
        gear = is_compound ? CompoundPlanetaryGear(; planet_sun_ratio=sun_ratio, ring_planet_ratio=ring_ratio,
            options...) : PlanetaryGear(; ring_sun_ratio=ratio, options...)
        nodes = is_thermal ? ("C", "R", "S", "H") : ("C", "R", "S")
        add_component!(network, "pg", gear, nodes...)
    else
        meshes = (("sun_planet", :sun_planet, sun_ratio, ("C", "pg/P", "S")),
            ("ring_planet", :ring_planet, ring_ratio, ("C", "pg/P", "R")))
        efficiency_tables = (sun_planet_efficiency_table, ring_planet_efficiency_table)
        add_fixture_meshes!(network, "pg", meshes; friction_model, efficiency, power_threshold_W,
            viscous_N_m_s_rad, temperature_table_K, efficiency_tables)
        if inertia
            total_carrier_kg_m2 = carrier_inertia_kg_m2 + planet_mass_kg * carrier_radius_m^2
            add_fixture_inertia!(network, "pg/inertia_S", "S", sun_inertia_kg_m2)
            add_fixture_inertia!(network, "pg/inertia_R", "R", ring_inertia_kg_m2)
            add_fixture_inertia!(network, "pg/inertia_C", "C", total_carrier_kg_m2)
            add_fixture_inertia!(network, "pg/inertia_P", "pg/P", planet_inertia_kg_m2)
        end
        if is_thermal
            add_fixture_thermal_mass!(network, "pg/thermal_mass", thermal_mass_J_K, initial_temperature_K)
        end
    end
    return nothing
end

function add_double_pinion_fixture!(network, assembly)
    ring_sun_ratio = 3.0
    outer_inner_planet_ratio = 1.2
    friction_model = :constant
    efficiency = (0.95, 0.93, 0.97)
    power_threshold_W = (0.5, 0.5, 0.5)
    viscous_N_m_s_rad = (0.01, 0.02, 0.005)
    sun_inertia_kg_m2 = 0.002
    sun_radius_m = 0.03
    ring_inertia_kg_m2 = 0.01
    carrier_inertia_kg_m2 = 0.005
    inner_planet_inertia_kg_m2 = 1e-4
    inner_planet_mass_kg = 0.1
    inner_planet_radius_m = 0.015
    outer_planet_inertia_kg_m2 = 2e-4
    outer_planet_mass_kg = 0.15
    outer_planet_radius_m = 0.02
    if assembly === :composite
        gear = DoublePinionPlanetaryGear(; ring_sun_ratio, outer_inner_planet_ratio, friction_model, efficiency,
            power_threshold_W, viscous_N_m_s_rad, inertia=true, sun_inertia_kg_m2, sun_radius_m,
            ring_inertia_kg_m2, carrier_inertia_kg_m2, inner_planet_inertia_kg_m2, inner_planet_mass_kg,
            inner_planet_radius_m, outer_planet_inertia_kg_m2, outer_planet_mass_kg, outer_planet_radius_m)
        add_component!(network, "pg", gear, "C", "S", "R")
    else
        sun_ratio = (ring_sun_ratio - 1) / (2 * (1 + outer_inner_planet_ratio))
        ring_ratio = ring_sun_ratio / (outer_inner_planet_ratio * sun_ratio)
        meshes = (("sun_planet", :sun_planet, sun_ratio, ("C", "pg/Pi", "S")),
            ("ring_planet", :ring_planet, ring_ratio, ("C", "pg/Po", "R")),
            ("planet_planet", :planet_planet, outer_inner_planet_ratio, ("C", "pg/Po", "pg/Pi")))
        add_fixture_meshes!(network, "pg", meshes; friction_model, efficiency, power_threshold_W,
            viscous_N_m_s_rad, temperature_table_K=(280, 300, 320),
            efficiency_tables=((0.75, 0.65, 0.6), (0.5, 0.45, 0.4), (0.5, 0.45, 0.4)))
        total_carrier_kg_m2 = carrier_inertia_kg_m2 + inner_planet_mass_kg * (sun_radius_m + inner_planet_radius_m)^2 +
            outer_planet_mass_kg * (sun_radius_m + 2 * inner_planet_radius_m + outer_planet_radius_m)^2
        add_fixture_inertia!(network, "pg/inertia_S", "S", sun_inertia_kg_m2)
        add_fixture_inertia!(network, "pg/inertia_R", "R", ring_inertia_kg_m2)
        add_fixture_inertia!(network, "pg/inertia_C", "C", total_carrier_kg_m2)
        add_fixture_inertia!(network, "pg/inertia_Pi", "pg/Pi", inner_planet_inertia_kg_m2)
        add_fixture_inertia!(network, "pg/inertia_Po", "pg/Po", outer_planet_inertia_kg_m2)
    end
    return nothing
end

function add_ravigneaux_fixture!(network, name, assembly)
    large_ratio = 2.2
    small_ratio = 2.8
    is_thermal = name == "RV2"
    friction_model = is_thermal ? :temperature : :constant
    efficiency = is_thermal ? (0.98, 0.98, 0.98, 0.99) : (0.95, 0.96, 0.93, 0.97)
    power_threshold_W = (0.5, 0.5, 0.5, 0.5)
    viscous_N_m_s_rad = (0.01, 0.005, 0.008, 0.003)
    temperature_table_K = is_thermal ? TEMPERATURES_K : (280, 300, 320)
    default_table = (0.95, 0.9, 0.85)
    large_sun_planet_efficiency_table = is_thermal ? SUN_EFFICIENCIES : default_table
    small_sun_planet_efficiency_table = is_thermal ? (0.96, 0.92, 0.88, 0.84) : default_table
    ring_planet_efficiency_table = is_thermal ? RING_EFFICIENCIES : default_table
    planet_planet_efficiency_table = is_thermal ? PLANET_EFFICIENCIES : default_table
    small_sun_inertia_kg_m2 = 0.002
    large_sun_inertia_kg_m2 = 0.003
    ring_inertia_kg_m2 = 0.01
    carrier_inertia_kg_m2 = 0.005
    inner_carrier_radius_m = 0.03
    outer_carrier_radius_m = 0.045
    inner_planet_inertia_kg_m2 = 1e-4
    inner_planet_mass_kg = 0.1
    outer_planet_inertia_kg_m2 = 2e-4
    outer_planet_mass_kg = 0.15
    if assembly === :composite
        gear = RavigneauxGear(; ring_large_sun_ratio=large_ratio, ring_small_sun_ratio=small_ratio,
            friction_model, efficiency, power_threshold_W, viscous_N_m_s_rad, temperature_table_K,
            large_sun_planet_efficiency_table, small_sun_planet_efficiency_table, ring_planet_efficiency_table,
            planet_planet_efficiency_table, thermal_mass_J_K=4, initial_temperature_K=299, inertia=!is_thermal,
            small_sun_inertia_kg_m2, large_sun_inertia_kg_m2, ring_inertia_kg_m2, carrier_inertia_kg_m2,
            inner_carrier_radius_m, outer_carrier_radius_m, inner_planet_inertia_kg_m2, inner_planet_mass_kg,
            outer_planet_inertia_kg_m2, outer_planet_mass_kg)
        nodes = is_thermal ? ("SL", "C", "SS", "R", "H") : ("SL", "C", "SS", "R")
        add_component!(network, "pg", gear, nodes...)
    else
        meshes = (
            ("large_sun_planet", :sun_planet, (large_ratio - 1) / 2, ("C", "pg/Po", "SL")),
            ("small_sun_planet", :sun_planet, (small_ratio / large_ratio - 1) / 2, ("C", "pg/Pi", "SS")),
            ("ring_planet", :ring_planet, 2 * large_ratio / (large_ratio - 1), ("C", "pg/Po", "R")),
            ("planet_planet", :planet_planet, small_ratio * (large_ratio - 1) / (small_ratio - large_ratio),
                ("C", "pg/Po", "pg/Pi")),
        )
        efficiency_tables = (large_sun_planet_efficiency_table, small_sun_planet_efficiency_table,
            ring_planet_efficiency_table, planet_planet_efficiency_table)
        add_fixture_meshes!(network, "pg", meshes; friction_model, efficiency, power_threshold_W,
            viscous_N_m_s_rad, temperature_table_K, efficiency_tables)
        if is_thermal
            add_fixture_thermal_mass!(network, "pg/thermal_mass", 4, 299)
        else
            total_carrier_kg_m2 = carrier_inertia_kg_m2 + inner_planet_mass_kg * inner_carrier_radius_m^2 +
                outer_planet_mass_kg * outer_carrier_radius_m^2
            add_fixture_inertia!(network, "pg/inertia_SS", "SS", small_sun_inertia_kg_m2)
            add_fixture_inertia!(network, "pg/inertia_SL", "SL", large_sun_inertia_kg_m2)
            add_fixture_inertia!(network, "pg/inertia_R", "R", ring_inertia_kg_m2)
            add_fixture_inertia!(network, "pg/inertia_C", "C", total_carrier_kg_m2)
            add_fixture_inertia!(network, "pg/inertia_Pi", "pg/Pi", inner_planet_inertia_kg_m2)
            add_fixture_inertia!(network, "pg/inertia_Po", "pg/Po", outer_planet_inertia_kg_m2)
        end
    end
    return nothing
end

function add_shared_thermal_fixture!(network, assembly)
    parts = (
        ("sp", :sun_planet, SunPlanet, ("C", "Pi", "S", "H"), 0.6, SUN_EFFICIENCIES, 0.01, 1),
        ("pp", :planet_planet, PlanetPlanet, ("C", "Po", "Pi", "H"), 1.3, PLANET_EFFICIENCIES, 0.02, 1.5),
        ("rp", :ring_planet, RingPlanet, ("C", "Po", "R", "H"), 4.0, RING_EFFICIENCIES, 0.005, 2),
    )
    for (name, kind, constructor, nodes, ratio, efficiency_table, viscous_N_m_s_rad, thermal_mass_J_K) in parts
        options = (; ratio, friction_model=:temperature, temperature_table_K=TEMPERATURES_K, efficiency_table,
            power_threshold_W=0.5, viscous_N_m_s_rad)
        if assembly === :composite
            gear = constructor(; options..., thermal_mass_J_K, initial_temperature_K=299)
            add_component!(network, name, gear, nodes...)
        else
            add_component!(network, "$name/$kind", PlanetaryMesh(; kind, options...), nodes...)
            add_fixture_thermal_mass!(network, "$name/thermal_mass", thermal_mass_J_K, 299)
        end
    end
    add_fixture_inertia!(network, "gj_Pi", "Pi", 1e-4)
    add_fixture_inertia!(network, "gj_Po", "Po", 2e-4)
    return nothing
end

"""
    build_planetary_system(name; assembly=:composite, linear_solver=:auto)

각 바깥 마디에 τ(t) = bias + amp sin(ωt) [N·m]로 구동하는 작업 050 회로망을 만든다.
온도 모델은 H와 295 K 사이에 R = 2 K/W를 둔다. `:hand`는 하위 부품을 직접 연결한다.
"""
function build_planetary_system(name; assembly=:composite, linear_solver=:auto)
    if assembly ∉ (:composite, :hand)
        throw(ArgumentError("unknown planetary assembly $assembly"))
    end
    network = PhysicalNetwork()
    loads = planetary_loads(name)
    for load in loads
        add_component!(network, "w_$(load.node)", RotationalMotionSensor(), load.node, "ground")
    end
    if name == "ST1"
        add_shared_thermal_fixture!(network, assembly)
    elseif name == "DP1"
        add_double_pinion_fixture!(network, assembly)
    elseif name in ("RV1", "RV2")
        add_ravigneaux_fixture!(network, name, assembly)
    else
        add_paired_fixture!(network, name, assembly)
    end
    drives = PlanetaryLoad[]
    for load in loads
        node = load.node
        add_fixture_inertia!(network, "j_$node", node, load.inertia_kg_m2)
        if load.damping_N_m_s_rad > 0
            damper = RotationalDamper(; damping_N_m_s_rad=load.damping_N_m_s_rad)
            add_component!(network, "b_$node", damper, node, "ground")
        end
        if load.bias_N_m != 0 || load.amplitude_N_m != 0
            add_component!(network, "tau_$node", ControlledTorqueSource(), node, "ground")
            push!(drives, load)
        end
    end
    if planetary_is_thermal(name)
        add_component!(network, "rth", ThermalResistance(; resistance_K_W=2), "H", "amb")
        add_component!(network, "tamb", TemperatureSource(; temperature_K=295), "amb")
        add_component!(network, "t_H", TemperatureSensor(), "H", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    for (i, load) in enumerate(drives)
        signal_name = "sig_$(load.node)"
        signal = SineWave(; amplitude=load.amplitude_N_m, bias=load.bias_N_m,
            angular_frequency_rad_s=load.angular_frequency_rad_s)
        add_block!(system, signal_name, signal)
        connect!(system, (signal_name, 1), ("net", i))
    end
    return system
end

"""
    planetary_records(name, method; assembly=:composite, linear_solver=:auto)

작업 050의 201개 기록에서 열 (t, ω₁, …, T_H)을 고른 행렬과 원래 풀이 결과를 반환한다.
회전 센서는 (ω, θ)를 출력하고 온도 모델의 마지막 출력은 T_H다.
"""
function planetary_records(name, method; assembly=:composite, linear_solver=:auto)
    system = build_planetary_system(name; assembly, linear_solver)
    result = simulate(system, method; t_end=PLANETARY_END_S, n_steps=PLANETARY_STEPS)
    sensor_count = length(planetary_loads(name))
    rows = collect(1:2:(2 * sensor_count - 1))
    if planetary_is_thermal(name)
        push!(rows, 2 * sensor_count + 1)
    end
    return hcat(result.t, permutedims(result.outputs["net"][rows, :])), result
end

function read_planetary_csv(prefix, name)
    path = joinpath(@__DIR__, "data", "$(prefix)_$(name).csv")
    rows = readlines(path)
    columns = length(split(first(rows), ','))
    values = Matrix{Float64}(undef, length(rows) - 1, columns)
    for (i, row) in enumerate(view(rows, 2:length(rows)))
        values[i, :] = parse.(Float64, split(row, ','))
    end
    return values
end

"""
    planetary_reference(name)

작업 050 줄인 ODE 기준해의 기록 (t, ω₁, …, T_H)을 읽는다.
"""
planetary_reference(name) = read_planetary_csv("planetary_reference", name)

"""
    planetary_simscape(name)

Simscape ode15s 기준 기록 (t, ω₁, …, T_H)을 읽는다.
"""
planetary_simscape(name) = read_planetary_csv("simscape_planetary", name)

"""
    planetary_relative_error(reference, actual; minimum_scale=1.0)

시각 열을 건너뛰고 maxⱼ(maxᵢ|actualᵢⱼ − referenceᵢⱼ| / max(minimum_scale, maxᵢ|referenceᵢⱼ|))를 구한다.
크기와 하한이 모두 0인 열은 절대 오차를 쓴다.
"""
function planetary_relative_error(reference, actual; minimum_scale=1.0)
    worst = 0.0
    for column in 2:size(reference, 2)
        expected = view(reference, :, column)
        observed = view(actual, :, column)
        scale = max(minimum_scale, maximum(abs, expected))
        if scale == 0
            scale = 1.0
        end
        worst = max(worst, maximum(abs, observed .- expected) / scale)
    end
    return worst
end

end
