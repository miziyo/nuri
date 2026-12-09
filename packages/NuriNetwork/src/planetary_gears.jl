# 맞물림, 관성과 열 질량을 Simscape 유성 기어의 포트 순서로 연결한다.

abstract type PlanetaryGearAssembly <: CompositeComponent end
const PlanetaryGearPart = Tuple{String, Component, Tuple}

composite_parts(gear::PlanetaryGearAssembly) = gear.parts

function composite_port_domains(gear::PlanetaryGearAssembly)
    return planetary_port_domains(planetary_rotational_ports(gear), gear.has_thermal_port)
end

planetary_rotational_ports(::PlanetaryGearAssembly) = 3

function add_planetary_thermal_mass!(parts, has_thermal_port, heat_port, thermal_mass_J_K, initial_temperature_K)
    capacity_J_K = positive_planetary_parameter(thermal_mass_J_K, "thermal_mass_J_K")
    temperature_K = positive_planetary_parameter(initial_temperature_K, "initial_temperature_K")
    if has_thermal_port
        thermal_mass = ThermalMass(; mass_kg=capacity_J_K, specific_heat_J_kg_K=1,
            initial_temperature_K=temperature_K)
        push!(parts, ("thermal_mass", thermal_mass, (heat_port,)))
    end
    return nothing
end

function single_planetary_parts(kind; thermal_mass_J_K=50, initial_temperature_K=300, kwargs...)
    mesh = PlanetaryMesh(; kwargs..., kind)
    has_thermal_port = mesh.friction_model === :temperature
    mesh_ports = has_thermal_port ? (1, 2, 3, 4) : (1, 2, 3)
    parts = PlanetaryGearPart[(String(kind), mesh, mesh_ports)]
    add_planetary_thermal_mass!(parts, has_thermal_port, 4, thermal_mass_J_K, initial_temperature_K)
    return parts, has_thermal_port
end

"""
    SunPlanet(; ratio=2, thermal_mass_J_K=50, initial_temperature_K=300, kwargs...)

포트 (C, P, S)에서 ω_S − ω_C = −g (ω_P − ω_C), g = N_P/N_S를 만족한다.
마찰 키워드는 `PlanetaryMesh`와 같다. 온도 의존 모델은 포트 H와 열용량 m [J/K]을
더하며, 열 질량은 m dT/dt = ΣQ [W]를 따른다.
"""
struct SunPlanet <: PlanetaryGearAssembly
    parts::Vector{PlanetaryGearPart}
    has_thermal_port::Bool

    function SunPlanet(; ratio=2, kwargs...)
        return new(single_planetary_parts(:sun_planet; ratio, kwargs...)...)
    end
end

"""
    RingPlanet(; ratio=2, thermal_mass_J_K=50, initial_temperature_K=300, kwargs...)

포트 (C, P, R)에서 ω_P − ω_C = g (ω_R − ω_C), g = N_R/N_P를 만족한다.
마찰 키워드는 `PlanetaryMesh`와 같다. 온도 의존 모델은 포트 H와
m dT/dt = ΣQ [W]를 따르는 열 질량 m [J/K]을 더한다.
"""
struct RingPlanet <: PlanetaryGearAssembly
    parts::Vector{PlanetaryGearPart}
    has_thermal_port::Bool

    function RingPlanet(; ratio=2, kwargs...)
        return new(single_planetary_parts(:ring_planet; ratio, kwargs...)...)
    end
end

"""
    PlanetPlanet(; ratio=2, thermal_mass_J_K=50, initial_temperature_K=300, kwargs...)

포트 (C, Po, Pi)에서 ω_Po − ω_C = −(ω_Pi − ω_C)/g, g = N_Po/N_Pi를 만족한다.
마찰 키워드는 `PlanetaryMesh`와 같다. 온도 의존 모델은 포트 H와
m dT/dt = ΣQ [W]를 따르는 열 질량 m [J/K]을 더한다.
"""
struct PlanetPlanet <: PlanetaryGearAssembly
    parts::Vector{PlanetaryGearPart}
    has_thermal_port::Bool

    function PlanetPlanet(; ratio=2, kwargs...)
        return new(single_planetary_parts(:planet_planet; ratio, kwargs...)...)
    end
end

function planetary_gear_parts(meshes, inertias, heat_port; friction_model, efficiency, power_threshold_W,
        viscous_N_m_s_rad, temperature_table_K, thermal_mass_J_K, initial_temperature_K)
    mesh_count = length(meshes)
    if length(efficiency) != mesh_count || length(power_threshold_W) != mesh_count ||
            length(viscous_N_m_s_rad) != mesh_count
        throw(ArgumentError("efficiency, power_threshold_W and viscous_N_m_s_rad must each have $mesh_count entries"))
    end
    has_thermal_port = friction_model === :temperature
    parts = PlanetaryGearPart[]
    for (i, (name, kind, ratio, ports, efficiency_table)) in enumerate(meshes)
        mesh = PlanetaryMesh(; kind, ratio, friction_model, efficiency=efficiency[i],
            power_threshold_W=power_threshold_W[i], viscous_N_m_s_rad=viscous_N_m_s_rad[i],
            temperature_table_K, efficiency_table)
        mesh_ports = has_thermal_port ? (ports..., heat_port) : ports
        push!(parts, (name, mesh, mesh_ports))
    end
    for (name, port, inertia_kg_m2) in inertias
        push!(parts, ("inertia_$name", Inertia(; inertia_kg_m2), (port,)))
    end
    add_planetary_thermal_mass!(parts, has_thermal_port, heat_port, thermal_mass_J_K, initial_temperature_K)
    return parts, has_thermal_port
end

function check_planetary_inertias(parameters)
    for (name, value) in pairs(parameters)
        positive_planetary_parameter(value, name)
    end
    return nothing
end

# 두 기어는 맞물림 비만 다르고 마디와 관성의 배치는 같다.
function paired_planetary_parts(sun_ratio, ring_ratio; friction_model=:none, efficiency=[0.96, 0.98],
        power_threshold_W=[0.001, 0.001], viscous_N_m_s_rad=[0, 0],
        temperature_table_K=[280, 300, 320], sun_planet_efficiency_table=[0.95, 0.9, 0.85],
        ring_planet_efficiency_table=[0.95, 0.9, 0.85], thermal_mass_J_K=50, initial_temperature_K=300,
        inertia=false, sun_inertia_kg_m2=0.001, ring_inertia_kg_m2=0.001, carrier_inertia_kg_m2=0.001,
        carrier_radius_m=0.01, planet_inertia_kg_m2=0.001, planet_mass_kg=0.001)
    meshes = (
        ("sun_planet", :sun_planet, sun_ratio, (1, "P", 3), sun_planet_efficiency_table),
        ("ring_planet", :ring_planet, ring_ratio, (1, "P", 2), ring_planet_efficiency_table),
    )
    inertias = ()
    if inertia
        check_planetary_inertias((; sun_inertia_kg_m2, ring_inertia_kg_m2, carrier_inertia_kg_m2,
            carrier_radius_m, planet_inertia_kg_m2, planet_mass_kg))
        # 유성의 공전에 의한 관성을 평행축 정리로 운반대에 더한다.
        total_carrier_kg_m2 = carrier_inertia_kg_m2 + planet_mass_kg * carrier_radius_m^2
        inertias = (("S", 3, sun_inertia_kg_m2), ("R", 2, ring_inertia_kg_m2),
            ("C", 1, total_carrier_kg_m2), ("P", "P", planet_inertia_kg_m2))
    end
    return planetary_gear_parts(meshes, inertias, 4; friction_model, efficiency, power_threshold_W,
        viscous_N_m_s_rad, temperature_table_K, thermal_mass_J_K, initial_temperature_K)
end

"""
    PlanetaryGear(; ring_sun_ratio=2, inertia=false, kwargs...)

외부 포트 (C, R, S)에서 ω_S − ω_C = −r_s (ω_R − ω_C)를 만족한다.
맞물림 비는 g_SP = (r_s − 1)/2, g_RP = 2r_s/(r_s − 1)이다.
효율, 동력 문턱 [W]과 점성 [N·m·s/rad]은 해–유성, 링–유성 순서이며
`:temperature`이면 공통 열 포트 H를 더한다. 관성 옵션의 운반대 관성은 J_C + m_P r_C² [kg·m²]다.
"""
struct PlanetaryGear <: PlanetaryGearAssembly
    parts::Vector{PlanetaryGearPart}
    has_thermal_port::Bool

    function PlanetaryGear(; ring_sun_ratio=2, kwargs...)
        ratio = positive_planetary_parameter(ring_sun_ratio, "ring_sun_ratio")
        if ratio <= 1
            throw(ArgumentError("ring_sun_ratio must be greater than 1"))
        end
        return new(paired_planetary_parts((ratio - 1) / 2, 2 * ratio / (ratio - 1); kwargs...)...)
    end
end

"""
    CompoundPlanetaryGear(; ring_planet_ratio=2, planet_sun_ratio=1, inertia=false, kwargs...)

외부 포트 (C, R, S)에서 ω_S − ω_C = −g_SP g_RP (ω_R − ω_C)를 만족한다.
g_SP와 g_RP를 따로 지정한다. 효율, 동력 문턱 [W]과 점성 [N·m·s/rad]은
해–유성, 링–유성 순서다. `:temperature`이면 공통 열 포트 H를 더하며,
관성 옵션의 운반대 관성은 J_C + m_P r_C² [kg·m²]다.
"""
struct CompoundPlanetaryGear <: PlanetaryGearAssembly
    parts::Vector{PlanetaryGearPart}
    has_thermal_port::Bool

    function CompoundPlanetaryGear(; ring_planet_ratio=2, planet_sun_ratio=1, kwargs...)
        return new(paired_planetary_parts(planet_sun_ratio, ring_planet_ratio; kwargs...)...)
    end
end

"""
    DoublePinionPlanetaryGear(; ring_sun_ratio=2, outer_inner_planet_ratio=1, inertia=false, ...)

외부 포트 (C, S, R)에서 ω_S − ω_C = r_s (ω_R − ω_C)를 만족한다.
g_PP = r_oi, g_SP = (r_s − 1)/(2 (1 + r_oi)), g_RP = r_s/(g_PP g_SP)다.
효율, 동력 문턱 [W]과 점성 [N·m·s/rad]은 해–유성, 링–유성, 유성–유성 순서다.
`:temperature`이면 공통 열 포트 H를 더한다. 관성 옵션의 운반대 관성은
J_C + m_Pi (r_S + r_Pi)² + m_Po (r_S + 2r_Pi + r_Po)² [kg·m²]다.
"""
struct DoublePinionPlanetaryGear <: PlanetaryGearAssembly
    parts::Vector{PlanetaryGearPart}
    has_thermal_port::Bool

    function DoublePinionPlanetaryGear(; ring_sun_ratio=2, outer_inner_planet_ratio=1, friction_model=:none,
            efficiency=[0.98, 0.98, 0.99], power_threshold_W=[0.001, 0.001, 0.001],
            viscous_N_m_s_rad=[0, 0, 0], temperature_table_K=[280, 300, 320],
            sun_planet_efficiency_table=[0.75, 0.65, 0.6], ring_planet_efficiency_table=[0.5, 0.45, 0.4],
            planet_planet_efficiency_table=[0.5, 0.45, 0.4], thermal_mass_J_K=50, initial_temperature_K=300,
            inertia=false, sun_inertia_kg_m2=0.001, sun_radius_m=0.01, ring_inertia_kg_m2=0.001,
            carrier_inertia_kg_m2=0.001, inner_planet_inertia_kg_m2=0.001, inner_planet_mass_kg=0.001,
            inner_planet_radius_m=0.01, outer_planet_inertia_kg_m2=0.001, outer_planet_mass_kg=0.001,
            outer_planet_radius_m=0.02)
        ratio = positive_planetary_parameter(ring_sun_ratio, "ring_sun_ratio")
        if ratio <= 1
            throw(ArgumentError("ring_sun_ratio must be greater than 1"))
        end
        planet_ratio = positive_planetary_parameter(outer_inner_planet_ratio, "outer_inner_planet_ratio")
        sun_ratio = (ratio - 1) / (2 * (1 + planet_ratio))
        ring_ratio = ratio / (planet_ratio * sun_ratio)
        meshes = (
            ("sun_planet", :sun_planet, sun_ratio, (1, "Pi", 2), sun_planet_efficiency_table),
            ("ring_planet", :ring_planet, ring_ratio, (1, "Po", 3), ring_planet_efficiency_table),
            ("planet_planet", :planet_planet, planet_ratio, (1, "Po", "Pi"), planet_planet_efficiency_table),
        )
        inertias = ()
        if inertia
            check_planetary_inertias((; sun_inertia_kg_m2, sun_radius_m, ring_inertia_kg_m2,
                carrier_inertia_kg_m2, inner_planet_inertia_kg_m2, inner_planet_mass_kg, inner_planet_radius_m,
                outer_planet_inertia_kg_m2, outer_planet_mass_kg, outer_planet_radius_m))
            # 해의 중심부터 두 유성의 중심까지의 거리 [m]를 구한다.
            inner_orbit_m = sun_radius_m + inner_planet_radius_m
            outer_orbit_m = sun_radius_m + 2 * inner_planet_radius_m + outer_planet_radius_m
            total_carrier_kg_m2 = carrier_inertia_kg_m2 + inner_planet_mass_kg * inner_orbit_m^2 +
                outer_planet_mass_kg * outer_orbit_m^2
            inertias = (("S", 2, sun_inertia_kg_m2), ("R", 3, ring_inertia_kg_m2),
                ("C", 1, total_carrier_kg_m2), ("Pi", "Pi", inner_planet_inertia_kg_m2),
                ("Po", "Po", outer_planet_inertia_kg_m2))
        end
        return new(planetary_gear_parts(meshes, inertias, 4; friction_model, efficiency, power_threshold_W,
            viscous_N_m_s_rad, temperature_table_K, thermal_mass_J_K, initial_temperature_K)...)
    end
end

"""
    RavigneauxGear(; ring_large_sun_ratio=2, ring_small_sun_ratio=3, inertia=false, ...)

외부 포트는 (SL, C, SS, R)이다. 맞물림 비는 큰 해–유성 (r_sl − 1)/2,
작은 해–유성 (r_ss/r_sl − 1)/2, 링–유성 2r_sl/(r_sl − 1),
유성–유성 r_ss (r_sl − 1)/(r_ss − r_sl)이다. 효율, 동력 문턱 [W]과
점성 [N·m·s/rad]은 이 순서로 지정한다. `:temperature`이면 공통 열 포트 H를
더한다. 관성 옵션의 운반대 관성은 J_C + m_Pi r_ic² + m_Po r_oc² [kg·m²]다.
"""
struct RavigneauxGear <: PlanetaryGearAssembly
    parts::Vector{PlanetaryGearPart}
    has_thermal_port::Bool

    function RavigneauxGear(; ring_large_sun_ratio=2, ring_small_sun_ratio=3, friction_model=:none,
            efficiency=[0.98, 0.98, 0.98, 0.99], power_threshold_W=[0.001, 0.001, 0.001, 0.001],
            viscous_N_m_s_rad=[0, 0, 0, 0], temperature_table_K=[280, 300, 320],
            large_sun_planet_efficiency_table=[0.95, 0.9, 0.85],
            small_sun_planet_efficiency_table=[0.95, 0.9, 0.85],
            ring_planet_efficiency_table=[0.95, 0.9, 0.85], planet_planet_efficiency_table=[0.95, 0.9, 0.85],
            thermal_mass_J_K=50, initial_temperature_K=300, inertia=false, small_sun_inertia_kg_m2=0.001,
            large_sun_inertia_kg_m2=0.001, ring_inertia_kg_m2=0.001, carrier_inertia_kg_m2=0.001,
            inner_carrier_radius_m=0.01, outer_carrier_radius_m=0.02, inner_planet_inertia_kg_m2=0.001,
            inner_planet_mass_kg=0.001, outer_planet_inertia_kg_m2=0.001, outer_planet_mass_kg=0.001)
        large_ratio = positive_planetary_parameter(ring_large_sun_ratio, "ring_large_sun_ratio")
        small_ratio = positive_planetary_parameter(ring_small_sun_ratio, "ring_small_sun_ratio")
        if large_ratio <= 1
            throw(ArgumentError("ring_large_sun_ratio must be greater than 1"))
        end
        if small_ratio <= large_ratio
            throw(ArgumentError("ring_small_sun_ratio must be greater than ring_large_sun_ratio"))
        end
        large_sun_ratio = (large_ratio - 1) / 2
        small_sun_ratio = (small_ratio / large_ratio - 1) / 2
        ring_ratio = 2 * large_ratio / (large_ratio - 1)
        planet_ratio = small_ratio * (large_ratio - 1) / (small_ratio - large_ratio)
        meshes = (
            ("large_sun_planet", :sun_planet, large_sun_ratio, (2, "Po", 1), large_sun_planet_efficiency_table),
            ("small_sun_planet", :sun_planet, small_sun_ratio, (2, "Pi", 3), small_sun_planet_efficiency_table),
            ("ring_planet", :ring_planet, ring_ratio, (2, "Po", 4), ring_planet_efficiency_table),
            ("planet_planet", :planet_planet, planet_ratio, (2, "Po", "Pi"), planet_planet_efficiency_table),
        )
        inertias = ()
        if inertia
            check_planetary_inertias((; small_sun_inertia_kg_m2, large_sun_inertia_kg_m2, ring_inertia_kg_m2,
                carrier_inertia_kg_m2, inner_carrier_radius_m, outer_carrier_radius_m,
                inner_planet_inertia_kg_m2, inner_planet_mass_kg, outer_planet_inertia_kg_m2, outer_planet_mass_kg))
            if outer_carrier_radius_m <= inner_carrier_radius_m
                throw(ArgumentError("outer_carrier_radius_m must be greater than inner_carrier_radius_m"))
            end
            total_carrier_kg_m2 = carrier_inertia_kg_m2 + inner_planet_mass_kg * inner_carrier_radius_m^2 +
                outer_planet_mass_kg * outer_carrier_radius_m^2
            inertias = (("SS", 3, small_sun_inertia_kg_m2), ("SL", 1, large_sun_inertia_kg_m2),
                ("R", 4, ring_inertia_kg_m2), ("C", 2, total_carrier_kg_m2),
                ("Pi", "Pi", inner_planet_inertia_kg_m2), ("Po", "Po", outer_planet_inertia_kg_m2))
        end
        return new(planetary_gear_parts(meshes, inertias, 5; friction_model, efficiency, power_threshold_W,
            viscous_N_m_s_rad, temperature_table_K, thermal_mass_J_K, initial_temperature_K)...)
    end
end

planetary_rotational_ports(::RavigneauxGear) = 4
