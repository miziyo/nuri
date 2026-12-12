# 기어, 관성, 열 질량을 지정된 순서와 포트에 연결한다.

"""
    ThermalGear(gear; thermal_mass_J_K=50, initial_temperature_K=300)

열 포트가 있는 기어의 포트를 그대로 내보내고, 마지막 포트 H에 열 질량을 단다.
열용량 m [J/K]과 처음 온도 [K]를 지정하며 열 질량은 `m dT/dt = ΣQ` [W]를 따른다.
"""
struct ThermalGear{G<:LossGear} <: CompositeComponent
    gear::G
    parts::Vector{PlanetaryGearPart}

    function ThermalGear(gear; thermal_mass_J_K=50, initial_temperature_K=300)
        if !isa(gear, LossGear) || !gear_has_heat(gear)
            throw(ArgumentError("ThermalGear requires a temperature-dependent gear"))
        end
        heat_port = length(port_domains(gear))
        parts = PlanetaryGearPart[("gear", gear, Tuple(1:heat_port))]
        add_planetary_thermal_mass!(parts, true, heat_port, thermal_mass_J_K, initial_temperature_K)
        return new{typeof(gear)}(gear, parts)
    end
end

composite_parts(gear::ThermalGear) = gear.parts
composite_port_domains(gear::ThermalGear) = port_domains(gear.gear)

function check_gear_pair(values, name)
    if length(values) != 2
        throw(ArgumentError("$name must have two entries"))
    end
    return nothing
end

function check_gear_flag(value, name)
    if !isa(value, Bool)
        throw(ArgumentError("$name must be a boolean"))
    end
    return nothing
end

function push_gear_part!(parts, name, gear, ports, has_heat, heat_port)
    part_ports = has_heat ? (ports..., heat_port) : ports
    push!(parts, (name, gear, part_ports))
    return nothing
end

function push_gear_inertia!(parts, name, port, inertia_kg_m2)
    push!(parts, (name, Inertia(; inertia_kg_m2), (port,)))
    return nothing
end

"""
    HarmonicDrive(; flexspline_teeth=100, circular_spline_teeth=102, ring_rotation=false, inertia=false, ...)

포트 (B, F) 또는 (B, F, C)의 각속도 [rad/s]는 `ω_B − ω_C = −r_s (ω_F − ω_C)`를 만족한다.
`r_s = n_E/(n_C − n_E)`이며 고정 링이면 `ω_C = 0`이다. 회전 링의 맞물림 비는
`g_SP = (r_s − 1)/2`, `g_RP = 2r_s/(r_s − 1)`이다.
관성 옵션은 각 외부 축에 관성 [kg·m²]을 붙이고, `:temperature`에서는 H와 열용량 [J/K]을 더한다.
"""
struct HarmonicDrive <: PlanetaryGearAssembly
    parts::Vector{PlanetaryGearPart}
    has_thermal_port::Bool
    ring_rotation::Bool

    function HarmonicDrive(; flexspline_teeth=100, circular_spline_teeth=102, ring_rotation=false,
            friction_model=:none, efficiency=0.95, power_threshold_W=0.001, efficiency_table=[0.95, 0.9, 0.85],
            ring_rotation_efficiency=[0.96, 0.98], ring_rotation_power_threshold_W=[0.001, 0.001],
            wave_flex_efficiency_table=[0.95, 0.9, 0.85], ring_flex_efficiency_table=[0.95, 0.9, 0.85],
            temperature_table_K=[280, 300, 320], viscous_N_m_s_rad=[0, 0], thermal_mass_J_K=50,
            initial_temperature_K=300, inertia=false, wave_generator_inertia_kg_m2=0.001,
            flexspline_inertia_kg_m2=0.0005, circular_spline_inertia_kg_m2=0.001,
            no_load_torque_N_m=0.1, nominal_output_torque_N_m=5, nominal_efficiency=0.95,
            speed_threshold_rad_s=0.01, load_table_N_m=[1, 5, 10],
            efficiency_matrix=default_load_efficiency_matrix())
        flex_count = positive_planetary_parameter(flexspline_teeth, "flexspline_teeth")
        circular_count = positive_planetary_parameter(circular_spline_teeth, "circular_spline_teeth")
        check_gear_flag(ring_rotation, "ring_rotation")
        check_gear_flag(inertia, "inertia")
        if circular_count <= flex_count
            throw(ArgumentError("circular_spline_teeth must exceed flexspline_teeth"))
        end
        if ring_rotation && circular_count >= 2 * flex_count
            throw(ArgumentError("circular_spline_teeth must be less than twice flexspline_teeth for a rotating ring"))
        end
        load_efficiency = is_load_efficiency_model(friction_model)
        if ring_rotation && load_efficiency
            throw(ArgumentError("load-dependent efficiency requires a fixed circular spline"))
        end
        ratio = flex_count / (circular_count - flex_count)
        check_gear_pair(viscous_N_m_s_rad, "viscous_N_m_s_rad")
        check_gear_pair(ring_rotation_efficiency, "ring_rotation_efficiency")
        check_gear_pair(ring_rotation_power_threshold_W, "ring_rotation_power_threshold_W")

        # 두 배치의 키워드를 검사하고 실제 배치에 해당하는 부품을 연결한다.
        simple_gear = SimpleGear(; ratio, output_direction=:opposite, friction_model, efficiency, power_threshold_W,
            base_viscous_N_m_s_rad=viscous_N_m_s_rad[1], follower_viscous_N_m_s_rad=viscous_N_m_s_rad[2],
            temperature_table_K, efficiency_table, no_load_torque_N_m, nominal_output_torque_N_m,
            nominal_efficiency, speed_threshold_rad_s, load_table_N_m, efficiency_matrix)
        has_heat = gear_has_heat(simple_gear)
        heat_port = ring_rotation ? 4 : 3
        sun_ratio = ring_rotation ? (ratio - 1) / 2 : 1.0
        ring_ratio = ring_rotation ? 2 * ratio / (ratio - 1) : 2.0
        mesh_model = friction_model
        wave_table = wave_flex_efficiency_table
        ring_table = ring_flex_efficiency_table
        if load_efficiency
            # 고정 링에서 회전 링 효율표는 원소만 검사한다.
            foreach(planetary_efficiency_value, wave_table)
            foreach(planetary_efficiency_value, ring_table)
            mesh_model = :none
            wave_table = ones(length(temperature_table_K))
            ring_table = wave_table
        end
        sun_planet = PlanetaryMesh(; kind=:sun_planet, ratio=sun_ratio, friction_model=mesh_model,
            efficiency=ring_rotation_efficiency[1], power_threshold_W=ring_rotation_power_threshold_W[1],
            viscous_N_m_s_rad=viscous_N_m_s_rad[1], temperature_table_K, efficiency_table=wave_table)
        ring_planet = PlanetaryMesh(; kind=:ring_planet, ratio=ring_ratio, friction_model=mesh_model,
            efficiency=ring_rotation_efficiency[2], power_threshold_W=ring_rotation_power_threshold_W[2],
            viscous_N_m_s_rad=viscous_N_m_s_rad[2], temperature_table_K, efficiency_table=ring_table)
        parts = PlanetaryGearPart[]
        if ring_rotation
            push_gear_part!(parts, "sun_planet", sun_planet, (3, "P", 1), has_heat, heat_port)
            push_gear_part!(parts, "ring_planet", ring_planet, (3, "P", 2), has_heat, heat_port)
        else
            push_gear_part!(parts, "simple_gear", simple_gear, (1, 2), has_heat, heat_port)
        end
        if inertia
            check_planetary_inertias((; wave_generator_inertia_kg_m2, flexspline_inertia_kg_m2, circular_spline_inertia_kg_m2))
            push_gear_inertia!(parts, "inertia_B", 1, wave_generator_inertia_kg_m2)
            push_gear_inertia!(parts, "inertia_F", 2, flexspline_inertia_kg_m2)
            if ring_rotation
                push_gear_inertia!(parts, "inertia_C", 3, circular_spline_inertia_kg_m2)
            end
        end
        add_planetary_thermal_mass!(parts, has_heat, heat_port, thermal_mass_J_K, initial_temperature_K)
        return new(parts, has_heat, ring_rotation)
    end
end

planetary_rotational_ports(gear::HarmonicDrive) = gear.ring_rotation ? 3 : 2

"""
    Differential(; carrier_ratio=4, driveshaft_location=:right, friction_model=:none, inertia=false, ...)

바깥 포트는 (D, S1, S2)이고, 안쪽 마디 C와 P에서 `ω_S1 = ω_C + ω_P`, `ω_S2 = ω_C − ω_P`다.
구동축 각속도 [rad/s]는 `ω_D = s cd ω_C`이며 `:right`는 s = +1, `:left`는 s = −1이다.
관성 옵션의 운반대 관성은 `J_C + m_P r_S²` [kg·m²]다.
`:temperature`이면 두 손실 부품에 열 포트 H와 열용량 m [J/K]을 공유시켜 `m dT/dt = ΣQ`를 푼다.
"""
struct Differential <: PlanetaryGearAssembly
    parts::Vector{PlanetaryGearPart}
    has_thermal_port::Bool

    function Differential(; carrier_ratio=4, driveshaft_location=:right, friction_model=:none,
            efficiency=[0.85, 0.92], power_threshold_W=[0.001, 0.001], viscous_N_m_s_rad=[0, 0],
            temperature_table_K=[280, 300, 320], sun_sun_efficiency_table=[0.95, 0.9, 0.85],
            carrier_drive_efficiency_table=[0.95, 0.9, 0.85], thermal_mass_J_K=50, initial_temperature_K=300,
            inertia=false, sun_inertia_kg_m2=0.001, sun_radius_m=0.01, carrier_inertia_kg_m2=0.001,
            planet_inertia_kg_m2=0.001, planet_mass_kg=0.001)
        ratio = positive_planetary_parameter(carrier_ratio, "carrier_ratio")
        if driveshaft_location ∉ (:left, :right)
            throw(ArgumentError("driveshaft_location must be left or right"))
        end
        check_gear_flag(inertia, "inertia")
        check_gear_pair(efficiency, "efficiency")
        check_gear_pair(power_threshold_W, "power_threshold_W")
        check_gear_pair(viscous_N_m_s_rad, "viscous_N_m_s_rad")

        left_bevel = SunPlanetBevel(; ratio=1, orientation=:left, friction_model, efficiency=efficiency[1],
            power_threshold_W=power_threshold_W[1], viscous_N_m_s_rad=2 * viscous_N_m_s_rad[1],
            temperature_table_K, efficiency_table=sun_sun_efficiency_table)
        right_bevel = SunPlanetBevel(; ratio=1, orientation=:right)
        direction = driveshaft_location === :left ? :opposite : :same
        carrier_gear = SimpleGear(; ratio, output_direction=direction, friction_model, efficiency=efficiency[2],
            power_threshold_W=power_threshold_W[2] / ratio, base_viscous_N_m_s_rad=viscous_N_m_s_rad[2],
            temperature_table_K, efficiency_table=carrier_drive_efficiency_table)
        has_heat = friction_model === :temperature
        parts = PlanetaryGearPart[]
        push_gear_part!(parts, "left_bevel", left_bevel, ("C", "P", 2), has_heat, 4)
        push!(parts, ("right_bevel", right_bevel, ("C", "P", 3)))
        push_gear_part!(parts, "carrier_gear", carrier_gear, (1, "C"), has_heat, 4)
        if inertia
            check_planetary_inertias((; sun_inertia_kg_m2, sun_radius_m, carrier_inertia_kg_m2,
                planet_inertia_kg_m2, planet_mass_kg))
            # 유성의 공전 관성을 평행축 정리로 운반대에 합친다.
            total_carrier_kg_m2 = carrier_inertia_kg_m2 + planet_mass_kg * sun_radius_m^2
            push_gear_inertia!(parts, "inertia_C", "C", total_carrier_kg_m2)
            push_gear_inertia!(parts, "inertia_P", "P", planet_inertia_kg_m2)
            push_gear_inertia!(parts, "inertia_S1", 2, sun_inertia_kg_m2)
            push_gear_inertia!(parts, "inertia_S2", 3, sun_inertia_kg_m2)
        end
        add_planetary_thermal_mass!(parts, has_heat, 4, thermal_mass_J_K, initial_temperature_K)
        return new(parts, has_heat)
    end
end
