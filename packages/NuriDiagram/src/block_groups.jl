# 블록을 묶음으로 나누고 차례를 정한다.

# 묶음의 이름과 제목. 화면의 차례이기도 하다.
const BLOCK_GROUPS = [
    "signal_source" => "신호 원천",
    "signal_math" => "신호 연산",
    "signal_other" => "그 밖의 신호 블록",
    "electrical" => "전기",
    "electrical_source" => "전기 전원과 센서",
    "semiconductor" => "반도체와 집적 회로",
    "power_converter" => "전력 변환기",
    "three_phase" => "3상 전기",
    "machine" => "전기 기계",
    "battery" => "배터리와 연료 전지",
    "translational" => "직선 기계",
    "rotational" => "회전 기계",
    "driveline" => "구동계와 차량",
    "thermal" => "열",
    "magnetic" => "자기",
    "hydraulic" => "유압",
    "isothermal_liquid" => "등온 액체",
    "thermal_liquid" => "열액체",
    "gas" => "기체",
    "moist_air" => "습공기",
    "two_phase" => "2상 유체",
    "heat_exchanger" => "열교환기",
]

const SIGNAL_SOURCES = Set(["constant", "step", "ramp", "sine_wave", "repeating_sequence", "random_number", "uniform_random_number", "counter"])
const SIGNAL_MATH = Set(["gain", "sum", "product", "divide", "bias", "abs", "sign", "math_function", "min", "max", "saturation", "dead_zone",
    "round", "floor", "ceil", "fix", "integrator", "transfer_function", "state_space", "dot_product", "vector_norm", "sum_of_elements",
    "limited_second_order_integrator"])

# 포트의 분야만으로는 갈리지 않는 부품. 나머지는 포트의 분야가 묶음이다.
const GROUP_MEMBERS = Dict{String, Vector{String}}(
    "electrical_source" => ["dc_voltage_source", "ac_voltage_source", "dc_current_source", "ac_current_source", "controlled_voltage_source",
        "controlled_current_source", "voltage_sensor", "current_sensor", "power_sensor", "ee_voltage_source", "ee_current_source",
        "exponential_current_source", "exponential_voltage_source", "piecewise_linear_current_source", "piecewise_linear_voltage_source",
        "programmable_voltage_source", "pulse_current_source", "pulse_voltage_source", "sffm_current_source", "sffm_voltage_source",
        "sine_current_source", "sine_voltage_source", "spice_dc_current_source", "spice_dc_voltage_source", "positive_supply_rail",
        "negative_supply_rail", "pcccs", "pcccs2", "pccvs", "pccvs2", "pvccs", "pvccs2", "pvcvs", "pvcvs2", "controlled_pwm_voltage",
        "current_controlled_current_source", "current_controlled_voltage_source", "voltage_controlled_current_source",
        "voltage_controlled_voltage_source", "voltage_controlled_oscillator", "ps_sensor", "proximity_sensor", "strain_gauge",
        "accelerometer", "gyro", "pressure_transducer", "solar_cell"],
    "semiconductor" => ["diode", "diode_electrical", "recovery_diode", "light_emitting_diode", "photodiode", "optocoupler", "n_channel_mosfet", "p_channel_mosfet",
        "npn_bipolar_transistor", "pnp_bipolar_transistor", "n_channel_jfet", "p_channel_jfet", "ideal_semiconductor_switch",
        "mosfet_ideal_switching", "igbt_ideal_switching", "n_channel_igbt", "event_igbt", "spice_nigbt", "thyristor_piecewise_linear", "gto", "semiconductor_switch_selector",
        "nmos_capacitor", "pmos_capacitor", "spice_diode", "spice_njfet", "spice_nmos", "spice_npn", "spice_pjfet", "spice_pmos", "spice_pnp",
        "op_amp", "band_limited_op_amp", "finite_gain_op_amp", "ota", "comparator_electrical", "multiplier_electrical", "schmitt_trigger",
        "cmos_logic_gate", "d_flip_flop", "d_latch", "sr_latch", "timer", "push_pull_output", "gate_driver", "half_bridge_driver"],
    "power_converter" => ["buck_converter", "boost_converter", "buck_boost_converter", "bidirectional_dc_dc_converter", "one_quadrant_chopper",
        "two_quadrant_chopper", "four_quadrant_chopper", "half_bridge_ideal_switching", "h_bridge", "converter_three_phase",
        "three_level_converter_three_phase", "rectifier_three_phase", "ac_dc_converter_three_phase", "average_value_chopper",
        "average_value_dcdc_converter", "average_value_inverter", "average_value_rectifier",
        "average_value_voltage_source_converter_three_phase"],
    "three_phase" => ["floating_neutral", "grounded_neutral", "neutral_port", "phase_permute", "phase_splitter", "delta_reference",
        "phase_shifting_transformer", "earthing_transformer", "zigzag_delta_wye_transformer", "three_phase_load", "load_flow_source"],
    "machine" => ["dc_motor", "shunt_motor", "compound_motor", "universal_motor", "bldc", "pmsm", "pmsm_dq0", "pmsm_single_phase",
        "pmsm_four_phase", "pmsm_five_phase", "pmsm_six_phase", "pmlsm", "synchronous_reluctance_machine", "switched_reluctance_machine",
        "induction_machine_squirrel_cage", "induction_machine_wound_rotor", "stepper_motor", "unipolar_stepper_motor", "motor_drive",
        "machine_inertia", "machine_mechanical_power", "solenoid", "rotational_electromechanical_converter",
        "translational_electromechanical_converter", "piezo_bender", "piezo_stack", "resolver", "incremental_shaft_encoder",
        "hall_effect_rotary_encoder", "inductive_rotor_position_sensor", "wind_turbine", "wind_turbine_mechanical"],
    "battery" => ["fuel_cell_equivalent_circuit", "table_battery"],
    "driveline" => ["simple_gear", "simple_gear_variable_efficiency", "planetary_gear", "compound_planetary_gear", "double_pinion_planetary_gear",
        "ravigneaux_gear", "planet_planet", "ring_planet", "sun_planet", "sun_planet_bevel", "sun_planet_worm_gear", "worm_gear",
        "cycloidal_drive", "harmonic_drive", "differential", "limited_slip_differential", "leadscrew", "rack_and_pinion", "belt_drive",
        "belt_pulley", "chain_drive", "rope_drum", "disc_friction_clutch", "cone_clutch", "dog_clutch", "unidirectional_clutch",
        "fundamental_friction_clutch", "logic_controlled_clutch", "synchronizer", "double_sided_synchronizer", "torque_converter",
        "transmission", "variable_ratio_transmission", "disc_brake", "band_brake", "double_shoe_brake", "generic_engine", "piston_engine",
        "piston", "crankshaft", "air_intake", "exhaust_manifold_thermal", "ignition_trigger", "vehicle_body", "three_axle_vehicle_body",
        "longitudinal_vehicle", "road_profile", "rolling_resistance", "tire_simple", "tire_magic_formula",
        "flexible_shaft", "universal_joint", "bearing", "aerodynamic_propeller",
        "marine_propeller", "torsional_spring_damper", "loaded_contact_rotational_friction", "loaded_contact_translational_friction",
        "shock_absorber", "air_spring", "unbalanced_load", "variable_inertia", "variable_mass", "swash_plate"],
    "magnetic" => ["winding", "electromagnetic_converter", "reluctance_force_actuator"],
    "heat_exchanger" => ["entu_heat_transfer", "specific_dissipation_heat_transfer"],
    "thermal" => ["thermal_resistor_electrical", "peltier_device", "heatsink"],
    "electrical" => ["thermistor", "ptc_thermistor", "thermocouple"],
)

const GROUP_OF_TYPE = Dict{String, String}(type => group for (group, types) in GROUP_MEMBERS for type in types)

# 묶음마다 앞에 둘 흔한 블록. 나머지는 이름 차례다.
const COMMON_BLOCKS = [
    "constant", "step", "ramp", "sine_wave", "repeating_sequence",
    "gain", "sum", "product", "divide", "integrator", "transfer_function", "saturation", "math_function", "abs", "bias", "min", "max",
    "switch", "ps_lookup_table_1d", "ps_lookup_table_2d", "constant_delay", "selector", "terminator",
    "electrical_reference", "resistor", "capacitor", "inductor", "variable_resistor", "ideal_transformer", "mutual_inductor",
    "dc_voltage_source", "ac_voltage_source", "controlled_voltage_source", "dc_current_source", "ac_current_source",
    "controlled_current_source", "voltage_sensor", "current_sensor", "power_sensor",
    "diode", "n_channel_mosfet", "p_channel_mosfet", "npn_bipolar_transistor", "pnp_bipolar_transistor", "ideal_semiconductor_switch", "op_amp",
    "buck_converter", "boost_converter", "buck_boost_converter", "converter_three_phase",
    "voltage_source_three_phase", "rlc_three_phase", "three_phase_load", "current_voltage_sensor_three_phase",
    "dc_motor", "pmsm", "bldc", "induction_machine_squirrel_cage", "rotational_electromechanical_converter",
    "battery_electrical", "table_battery", "battery_equivalent_circuit",
    "mass", "translational_spring", "translational_damper", "controlled_force_source", "controlled_velocity_source",
    "translational_motion_sensor", "force_sensor", "translational_friction", "translational_hard_stop",
    "inertia", "rotational_spring", "rotational_damper", "controlled_torque_source", "controlled_angular_velocity_source",
    "rotational_motion_sensor", "torque_sensor", "rotational_friction", "rotational_hard_stop", "gear_box", "wheel_and_axle",
    "simple_gear", "planetary_gear", "differential", "disc_friction_clutch", "dog_clutch", "disc_brake", "generic_engine", "vehicle_body",
    "thermal_mass", "conductive_heat_transfer", "convective_heat_transfer", "radiative_heat_transfer", "thermal_resistance",
    "temperature_source", "heat_flow_rate_source", "controlled_temperature_source", "controlled_heat_flow_rate_source", "temperature_sensor",
    "heat_flow_rate_sensor", "reluctance", "winding", "electromagnetic_converter", "mmf_source", "flux_source",
    "hydraulic_pressure_source", "hydraulic_flow_rate_source", "hydraulic_resistive_tube", "constant_area_hydraulic_orifice",
]

# 유체 분야마다 앞에 둘 부품 (끝말을 뗀 이름).
const COMMON_FLUID_BLOCKS = ["reservoir", "pipe", "constant_volume_chamber", "local_restriction", "flow_resistance", "pressure_source",
    "flow_rate_source", "pressure_sensor", "pressure_temperature_sensor", "flow_rate_sensor", "tank", "fixed_displacement_pump",
    "centrifugal_pump", "translational_mechanical_converter", "rotational_mechanical_converter"]

"""
    block_group(type, kind, shape) -> String

블록이 든 묶음의 이름.
"""
function block_group(type::String, kind::String, shape::BlockShape)
    if kind == "block"
        return type in SIGNAL_SOURCES ? "signal_source" : type in SIGNAL_MATH ? "signal_math" : "signal_other"
    elseif haskey(GROUP_OF_TYPE, type)
        return GROUP_OF_TYPE[type]
    elseif occursin("heat_exchanger", type)
        return "heat_exchanger"
    elseif startswith(type, "battery_")
        return "battery"
    elseif endswith(type, "_three_phase")
        return "three_phase"
    end
    return domain_group([port.domain for port in shape.ports])
end

# 유체 포트가 있으면 유체, 자기 포트가 있으면 자기, 그 밖에는 첫 포트의 분야.
function domain_group(domains::Vector{String})
    position = findfirst(domain -> domain in FLUID_DOMAINS || domain == "moist_air_source" || domain == "magnetic", domains)
    if isempty(domains)
        return "driveline"
    end
    domain = domains[something(position, 1)]
    renamed = Dict("physical_signal" => "signal_other", "moist_air_source" => "moist_air", "translational_position" => "translational", "rotational_angle" => "rotational")
    return get(renamed, domain, domain)
end

# 묶음 안의 차례: 흔한 블록, 그다음 이름 차례.
function block_rank(type::String)
    position = findfirst(==(type), COMMON_BLOCKS)
    if position === nothing
        base, domains = split_domain_suffixes(type)
        position = isempty(domains) ? nothing : findfirst(==(base), COMMON_FLUID_BLOCKS)
    end
    return (something(position, typemax(Int)), type)
end
