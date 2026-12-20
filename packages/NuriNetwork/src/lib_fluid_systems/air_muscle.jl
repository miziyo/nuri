# 502l 공압 인공근육. 편조 기하와 기체 수지, 수축력과 접촉력을 분리한다.
struct MuscleBraid
    length_m::Float64
    turns::Float64
    thickness_m::Float64
    elastic::Bool
    strands::Int
    strand_diameter_m::Float64
    modulus_Pa::Float64
end

struct BraidedChamberG <: Component
    converter::TranslationalMechanicalConverterG
    braid::MuscleBraid
end

"""
    AirMuscleActuatorG(; initial_length_m=0.575, braid_length_m=0.65, turns=4.7, stretch=:inelastic, ...)

포트 (A 기체, R, C, H 열)에서 편조 길이 b, 축 길이 L [m]과 감김 수 n으로 지름을 구한다.
D² = (b² − L²)/(π n)², V = π D² L/4 [m³]이다. 압력차가 양수인 수축 구간에서
두께 보정 전 장력은 π Dₘ² Δp (3L²/b² − 1)/4 [N]이다. Dₘ은 무하중 편조 길이로 계산한다.
`:elastic`이면 압력에 따라 늘어나는 b를 쓴다. 변위와 열역학 상태는 내부에서 적분한다.
"""
struct AirMuscleActuatorG <: FluidAssembly
    chamber::BraidedChamberG
    stop::TranslationalHardStop
end

function muscle_strand_count(value, name)
    numeric = positive_liquid_parameter(value, name)
    if !isinteger(numeric) || value isa Bool || numeric >= typemax(Int)
        throw(ArgumentError("$name must be a positive integer"))
    end
    return Int(numeric)
end

function AirMuscleActuatorG(; initial_length_m=0.575, braid_length_m=0.65, turns=4.7, stretch=:inelastic,
        braids=80, strands_per_braid=3, strand_diameter_m=0.00025, modulus_Pa=3e9,
        thickness_m=0.00075, port_area_m2=0.01, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, stiffness_N_m=1e6, damping_N_s_m=1e4,
        initial_pressure_Pa=101325, initial_temperature_K=293.15)
    start = positive_liquid_parameter(initial_length_m, :initial_length_m)
    nominal = positive_liquid_parameter(braid_length_m, :braid_length_m)
    winding = positive_liquid_parameter(turns, :turns)
    wall = positive_liquid_parameter(thickness_m, :thickness_m)
    elastic = liquid_choice(stretch, :stretch, (:inelastic, :elastic)) === :elastic
    bundles = muscle_strand_count(braids, :braids)
    threads = muscle_strand_count(strands_per_braid, :strands_per_braid)
    if bundles > div(typemax(Int), threads)
        throw(ArgumentError("total strand count exceeds integer range"))
    end
    if start >= nominal
        throw(ArgumentError("initial length must be below braid length"))
    end
    strand = positive_liquid_parameter(strand_diameter_m, :strand_diameter_m)
    modulus = positive_liquid_parameter(modulus_Pa, :modulus_Pa)
    braid = MuscleBraid(nominal, winding, wall, elastic, bundles * threads, strand, modulus)
    area = nominal^2 / (4π * winding^2)
    converter = TranslationalMechanicalConverterG(; interface_area_m2=area, area_A_m2=port_area_m2,
        initial_displacement_m=start, environment_spec, environment_pressure_Pa, initial_pressure_Pa,
        initial_temperature_K)
    chamber = BraidedChamberG(converter, braid)
    muscle_geometry(chamber, start, converter.initial_pressure_Pa)
    # R2026a에서 기계적 접촉이 시작되는 편조 각은 신장 쪽 20도, 수축 쪽 acos(1/√3)이다.
    stop = TranslationalHardStop(; upper_bound_m=nominal * cospi(1 / 9), lower_bound_m=nominal / sqrt(3),
        upper_stiffness_N_m=stiffness_N_m, lower_stiffness_N_m=stiffness_N_m,
        upper_damping_N_s_m=damping_N_s_m, lower_damping_N_s_m=damping_N_s_m,
        model=:full_damped, initial_position_m=start)
    return AirMuscleActuatorG(chamber, stop)
end

composite_port_domains(component::AirMuscleActuatorG) = port_domains(component.chamber)
port_node_suffixes(component::AirMuscleActuatorG) = port_node_suffixes(component.chamber)

function composite_parts(component::AirMuscleActuatorG)
    return Tuple{String,Component,Tuple}[
        ("muscle", component.chamber, (1, 2, 3, 4, 5)),
        ("stop", component.stop, (3, 4)),
    ]
end

function with_domain_parameters(component::BraidedChamberG, parameters)
    converter = with_domain_parameters(component.converter, parameters)
    chamber = BraidedChamberG(converter, component.braid)
    muscle_geometry(chamber, converter.initial_displacement, converter.initial_pressure_Pa)
    return chamber
end

port_domains(component::BraidedChamberG) = port_domains(component.converter)
port_node_suffixes(component::BraidedChamberG) = port_node_suffixes(component.converter)
component_internals(::BraidedChamberG) = 4
component_states(::BraidedChamberG) = 3
initial_states(component::BraidedChamberG) = initial_states(component.converter)
initial_internals(component::BraidedChamberG) = initial_internals(component.converter)
has_state_dependent_coefficients(::BraidedChamberG) = true
is_linear(::BraidedChamberG) = false

function limit_newton_step!(component::BraidedChamberG, view, point, step)
    return limit_newton_step!(component.converter, view, point, step)
end

# Chou–Hannaford 신장 보정식에서 1/C를 사용해 압력차가 0일 때의 나눗셈을 피한다.
function loaded_braid_length(braid, length_m, gauge_Pa)
    nominal = braid.length_m
    if !braid.elastic || gauge_Pa == 0
        return nominal
    end
    scale = (π * braid.turns)^2
    stiffness = scale * braid.modulus_Pa * braid.strand_diameter_m^2 * braid.strands
    compliance = gauge_Pa * nominal * length_m / stiffness
    base = (nominal + sqrt(nominal^2 + 12 * length_m^2 * compliance * (1 + compliance))) / (2 * (1 + compliance))
    # b = base + k(b² − L²)의 작은 근을 유리화한다. k → 0일 때도 유효하다.
    factor = 2 * braid.turns * gauge_Pa / (braid.modulus_Pa * braid.strand_diameter_m * scale)
    offset = base - factor * length_m^2
    discriminant = 1 - 4 * factor * offset
    if discriminant < 0
        throw(DomainError(gauge_Pa, "no real braid equilibrium"))
    end
    return 2 * offset / (1 + sqrt(discriminant))
end

function muscle_geometry(component, length_m, pressure_Pa)
    braid = component.braid
    gauge = max(pressure_Pa - component.converter.used_environment_pressure_Pa, 0.0)
    loaded = loaded_braid_length(braid, length_m, gauge)
    diameter_squared = (loaded^2 - length_m^2) / (π * braid.turns)^2
    volume = π * diameter_squared * length_m / 4
    # 최소 물리 체적은 무하중 신장 접촉점에서 계산한 체적의 10%다.
    minimum_volume = braid.length_m^3 * cospi(1 / 9) * sinpi(1 / 9)^2 / (40π * braid.turns^2)
    if length_m <= 0 || volume <= minimum_volume
        throw(DomainError(volume, "air muscle gas volume must exceed the physical minimum"))
    end
    diameter = sqrt(diameter_squared)
    maximum_squared = (braid.length_m / (π * braid.turns))^2
    ideal = maximum_squared * (3 * (length_m / loaded)^2 - 1) / 4
    wall = braid.thickness_m
    correction = wall * (2 * diameter - maximum_squared / diameter) - wall^2
    tension = length_m > braid.length_m / sqrt(3) ? π * gauge * (ideal + correction) : 0.0
    # 열역학 수지에는 지금의 편조 길이를 고정한 체적 편미분을 쓴다.
    gain = (loaded^2 - 3 * length_m^2) / (4π * braid.turns^2)
    return (; volume, gain, tension, diameter, loaded)
end

@inline function evaluate!(residual, jacobian, component::BraidedChamberG, view, point, mode)
    converter = component.converter
    pressure = state(point, view, 1)
    geometry = muscle_geometry(component, state(point, view, 3), pressure)
    # 기체 대류와 열 포트 식은 병진 변환기와 같다. 피스톤 힘만 편조 장력으로 교체한다.
    evaluate!(residual, jacobian, converter, view, point, mode)
    difference = geometry.tension - converter.gain * (converter.used_environment_pressure_Pa - pressure)
    add_flow!(residual, view, 3, difference)
    add_flow!(residual, view, 4, -difference)
    return nothing
end

@inline function state_derivatives!(rates, component::BraidedChamberG, view, point, mode)
    gas = component.converter.gas
    pressure = state(point, view, 1)
    temperature = state(point, view, 2)
    geometry = muscle_geometry(component, state(point, view, 3), pressure)
    speed = across(point, view, 3) - across(point, view, 4)
    swept_mass = gas_density(gas, temperature, pressure) * geometry.gain * speed
    mass_rate = point.z[view.internals[1]] - swept_mass
    power = point.z[view.internals[2]] + point.z[view.internals[4]] - gas_enthalpy(gas, temperature) * swept_mass
    pressure_rate, temperature_rate = gas_chamber_rates(gas, geometry.volume, pressure, temperature, mass_rate, power)
    rates[view.states[1]] = pressure_rate
    rates[view.states[2]] = temperature_rate
    rates[view.states[3]] = speed
    return nothing
end

register_network_component!("air_muscle_actuator_g", AirMuscleActuatorG,
    (actuator_length_init=:initial_length_m, braid_length_nom=:braid_length_m, turn_count=:turns,
        model_stretch=:stretch, num_braids=:braids, braid_strands=:strands_per_braid, D_strand=:strand_diameter_m,
        E=:modulus_Pa, t_k=:thickness_m, area_A=:port_area_m2, pressure_spec=:environment_spec,
        environment_pressure=:environment_pressure_Pa, braid_stiff=:stiffness_N_m, braid_damp=:damping_N_s_m,
        p_I=:initial_pressure_Pa, T_I=:initial_temperature_K); symbol_keywords=(:stretch, :environment_spec))
