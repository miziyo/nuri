# Simscape 라이브러리 블록을 Nuri 회로망 부품 이름과 포트 차례로 옮긴다.

const REFERENCE_BLOCKS = ("Electrical Reference", "Mechanical Rotational Reference", "Mechanical Translational Reference",
    "Thermal Reference", "Magnetic Reference", "Hydraulic Reference", "Rotational World (AB)", "Translational World (PB)",
    "Absolute Reference (G)", "Absolute Reference (TL)", "Absolute Reference (MA)", "Absolute Reference (2P)")

# 자동으로 만든 이름 (소문자, 밑줄)이 Nuri 이름과 다른 블록.
const COMPONENT_NAMES = Dict(
    "Ideal Force Source" => "controlled_force_source", "Ideal Torque Source" => "controlled_torque_source",
    "Ideal Translational Velocity Source" => "controlled_velocity_source",
    "Ideal Angular Velocity Source" => "controlled_angular_velocity_source",
    "Ideal Force Sensor" => "force_sensor", "Ideal Torque Sensor" => "torque_sensor",
    "Ideal Translational Motion Sensor" => "translational_motion_sensor",
    "Ideal Rotational Motion Sensor" => "rotational_motion_sensor",
    "Pressure, Temperature & Internal Energy Sensor (2P)" => "pressure_internal_energy_sensor_2p",
)

component_name(title) = get(COMPONENT_NAMES, title) do
    String(strip(replace(lowercase(replace(title, "&" => "")), r"[^a-z0-9]+" => "_"), '_'))
end

# Simscape 포트 (L1, L2, ..., R1, R2, ...) 차례로 적은 Nuri 포트. `<`는 신호 입력 하나, `<*`는 남은 입력 모두,
# `>`는 신호 출력 하나, `>*`는 남은 출력 모두, `>F`는 습공기 측정 묶음 (출력 9개)이다.
# 부품에 없는 포트 이름은 건너뛴다. 여기 없는 부품은 `default_layout`을 쓴다.
const PORT_LAYOUTS = Dict(
    # L3은 전달 열량 신호 Q, R1은 열 보존 포트 H2, R2와 R3은 열용량률과 열전달계수 입력이다.
    "heat_exchanger_tl" => "A1 B1 > H2 < <",
    "motor_drive_system_level" => "+ < R − > C",
    "strain_gauge" => "< + −",
    "variable_resistor" => "< + −", "variable_area_hydraulic_orifice" => "< A B", "hydraulic_pressure_source" => "P < T",
    "rotational_electromechanical_converter" => "+ R − C", "translational_electromechanical_converter" => "+ R − C",
    "reluctance_force_actuator" => "N R S C", "translational_hydro_mechanical_converter" => "C A R",
    "translational_mechanical_converter_il" => "A C R", "translational_mechanical_converter_tl" => "A C H R",
    "translational_mechanical_converter_g" => "A C H R", "translational_mechanical_converter_2p" => "A C H R",
    "translational_mechanical_converter_ma" => "A C H S < R > >F", "thermal_resistor" => "+ H −", "dc_motor" => "+ R − C",
    "gate_driver" => "< G S",
    "external_force_source_pb" => "< R", "external_torque_source_ab" => "< R",
    "external_angular_velocity_source_ab" => "< R", "external_translational_velocity_source_pb" => "< R",
    "pipe_g" => "A H B", "pipe_tl" => "A H B", "pipe_2p" => "A H B", "pipe_ma" => "A H S B > >F",
    "constant_volume_chamber_g" => "A H D B C", "constant_volume_chamber_tl" => "A H D B C",
    "constant_volume_chamber_2p" => "A H D B C", "constant_volume_chamber_ma" => "A B C D > >F H S",
    "moisture_separator_ma" => "A > > B", "current_sensor" => "+ > −", "voltage_sensor" => "+ > −",
    "heat_flow_rate_sensor" => "A > B", "heat_flow_rate_source" => "B A", "temperature_source" => "B A",
    "wheel_and_axle_ab_pb" => "Br Rt Fr", "cam_and_follower_ab_pb" => "Br Bt Fr Ft", "rotational_friction_ab" => "B < F",
    "translational_friction_pb" => "B < F",
    "controlled_heat_flow_rate_source" => "B < A", "controlled_temperature_source" => "B < A",
    "voltage_controlled_voltage_source" => "in+ out+ in− out−", "voltage_controlled_current_source" => "in+ out+ in− out−",
    "current_controlled_voltage_source" => "in+ out+ in− out−", "current_controlled_current_source" => "in+ out+ in− out−",
)

const FLUID_DOMAINS = ("gas", "thermal_liquid", "isothermal_liquid", "moist_air", "two_phase", "hydraulic")

function default_layout(shape)
    names = [port.name for port in shape.ports]
    if isempty(shape.inputs) || length(names) != 2
        return [names; "<*"; ">*"]
    end
    return [names[1], "<*", names[2], ">*"]
end

"""
    port_roles(type, shape, count, block) -> Vector

Simscape 포트 `count`개의 역할을 차례로 준다: `(:node, i)`는 Nuri의 i번째 마디, `(:input, i)`와 `(:output, 범위)`는 신호다.
"""
function port_roles(type, shape, count, block, params)
    if type == "one_quadrant_chopper" && block.library == ONE_CHOPPER_LIBRARY
        return control_power_roles(block, shape)
    end
    if type == "average_value_chopper" && block.library == CHOPPER_LIBRARY
        return control_power_roles(block, shape)
    end
    if type == "pmsm" && block.library == CONSTANT_MOTOR_LIBRARY
        return constant_motor_ports(block, shape)
    end
    if type == "receiver_accumulator_2p" && block.library == RECEIVER_LIBRARY
        return receiver_ports(block, shape)
    end
    if type == "fem_parameterized_pmsm" && block.library == FEM_MACHINE_LIBRARY
        # 모터의 여덟 계측값은 내부 관측용이다. L1~L4와 R1~R2는 보존 포트다.
        return [(:node, index) for index in eachindex(shape.ports)]
    end
    if type == "push_pull_output" && block.library == PUSH_PULL_LIBRARY && count == 2
        return [(:input, 1), (:node, 1)]
    end
    # 발광 다이오드의 L1은 광출력 [W]이고 L2와 R1은 각각 양극과 음극이다.
    if type == "light_emitting_diode" && block.library == EMITTER_LIBRARY && count == 3 &&
            length(shape.ports) == 2 && length(shape.outputs) == 1
        return [(:output, 1:1), (:node, 1), (:node, 2)]
    end
    # P채널은 오른쪽 위가 소스, 아래가 드레인이다. 내부 순서는 G, D, S다.
    if type == "p_channel_mosfet" && block.library == FIXED_MOSFET_LIBRARIES[2] &&
            count == 3 && length(shape.ports) == 3
        return [(:node, 1), (:node, 3), (:node, 2)]
    end
    # PNP의 오른쪽 단자 순서는 E, C이고 Nuri 내부 순서는 C, E다.
    if type == "pnp_bipolar_transistor" && count == 3 && length(shape.ports) == 3
        return [(:node, 1), (:node, 3), (:node, 2)]
    end
    if type == "battery_equivalent_circuit"
        if block.library == TABLE_BATTERY_LIBRARY && count == 4
            return [(:node, 1), (:output, 1:1), (:node, 2), (:node, 3)]
        end
        # 측정 출력은 내부 센서다. Simscape의 보존 포트 수에는 포함하지 않는다.
        return [(:node, index) for index in eachindex(shape.ports)]
    end
    # Simscape의 양극 스텝 모터는 오른쪽에 회전자 R 다음 고정자 C가 나온다.
    # Nuri 부품 내부의 마지막 두 포트는 C, R 순이다.
    if type == "unipolar_stepper_motor" && block.library == UNIPOLAR_MOTOR_LIBRARY
        return unipolar_motor_ports(block, shape)
    end
    if type == "stepper_motor" && count == 6 && length(shape.ports) == 6
        return [(:node, index) for index in (1, 2, 3, 4, 6, 5)]
    end
    if type == "flow_rate_sensor_ma"
        return flow_sensor_ma_roles(block)
    end
    if startswith(block.library, "sdl_lib/")
        layout = driveline_layout(type, shape, count, params)
    else
        layout = haskey(PORT_LAYOUTS, type) ? split(PORT_LAYOUTS[type]) : default_layout(shape)
    end
    names = [port.name for port in shape.ports]
    if type in ("wheel_and_axle_ab_pb", "cam_and_follower_ab_pb") && count == length(names) - 1
        # 회전 포트 하나는 보이지 않을 수 있다. 값의 앞부분이 보이는 포트의 이름이다.
        fr_only = startswith(get(block.parameters, "visible_rotational_ports", ""), r"(\S*\.)?Fr\b")
        layout = filter(!=(fr_only ? "Br" : "Fr"), layout)
    end
    if type == "cam_and_follower_ab_pb" && contains(string(get(block.parameters, "translational_follower_port", "")), r"\bBt\b")
        # 종동절 쪽을 Bt로 고르면 블록 그림에서 Ft와 Bt의 자리가 바뀐다.
        layout = [get(Dict("Bt" => "Ft", "Ft" => "Bt"), name, name) for name in layout]
    end
    roles = Tuple{Symbol, Any}[]
    input = output = 0
    for token in layout
        if token in ("<", "<*")
            last_input = token == "<" ? min(input + 1, length(shape.inputs)) : length(shape.inputs)
            append!(roles, [(:input, i) for i in input+1:last_input])
            input = last_input
        elseif token in (">", ">*")
            last_output = token == ">" ? min(output + 1, length(shape.outputs)) : length(shape.outputs)
            append!(roles, [(:output, i:i) for i in output+1:last_output])
            output = last_output
        elseif token == ">F"
            push!(roles, (:output, output+1:length(shape.outputs)))
            output = length(shape.outputs)
        elseif (shared = match(r"^<(\d+)\+(\d+)$", token)) !== nothing
            push!(roles, (:input, parse.(Int, Tuple(shared.captures))))
        elseif token == "_"
            push!(roles, (:reference, 0))
        elseif (found = match(r"^([<>])(\d+)(?::(\d+))?$", token)) !== nothing
            first_number = parse(Int, found[2])
            last_number = something(found[3] === nothing ? nothing : parse(Int, found[3]), first_number)
            push!(roles, (found[1] == "<" ? :input : :output, first_number:last_number))
        else
            index = findfirst(==(token), names)
            if index !== nothing
                push!(roles, (:node, index))
            end
        end
    end
    if startswith(type, "reservoir_") && all(startswith(get(block.parameters, key, ""), "true")
            for key in ("pressure_input", "temperature_input"))
        # Simscape는 온도 포트가 압력 포트보다 앞에 있다. Nuri는 압력이 첫째 입력이다.
        exchange = Dict((:input, 1) => (:input, 2), (:input, 2) => (:input, 1))
        roles = Tuple{Symbol, Any}[get(exchange, role, role) for role in roles]
    end
    if length(roles) > count && length(names) == 2 && isempty(shape.inputs)
        # 절대값을 재는 센서: 기준 포트가 없다 (마디는 ground로 채운다).
        reference = findlast(==((:node, 2)), roles)
        deleteat!(roles, reference)
    end
    return roles
end

# 습공기 유량 센서의 신호 포트는 켠 것만 있다. Nuri 출력도 켠 것만 (ṁ, V̇, Φ, ṁ_w, ṁ_g, ṁ_d) 차례로 있다.
# Simscape의 포트는 A, ṁ_w, ṁ_g, B, ṁ, V̇, Φ, ṁ_d 차례다.
function flow_sensor_ma_roles(block)
    outputs = Dict{String, Int}()
    for (key, default) in (("mass_flow", "true"), ("volumetric_flow", "false"), ("energy_flow", "false"),
            ("vapor_flow", "false"), ("gas_flow", "false"), ("droplets_flow", "false"))
        if startswith(get(block.parameters, key * "_measure", default), "true")
            outputs[key] = length(outputs) + 1
        end
    end
    measured(keys...) = Tuple{Symbol, Any}[(:output, outputs[key]:outputs[key]) for key in keys if haskey(outputs, key)]
    return Tuple{Symbol, Any}[(:node, 1); measured("vapor_flow", "gas_flow"); (:node, 2);
        measured("mass_flow", "volumetric_flow", "energy_flow", "droplets_flow")]
end

# 운동 센서의 신호 포트는 켠 것만 있다. Nuri 출력은 늘 (속도, 위치) 둘이다. 가속도는 없다.
function motion_sensor_roles(type, block)
    # 위치 기준 블록에는 각도와 위치 가운데 하나만 있고, 여기 없는 신호 포트는 꺼진 것이다.
    has_switches = haskey(block.parameters, "velocity_port")
    enabled(key, default) = get(block.parameters, key, has_switches && endswith(key, "_port") ? "false" : default)
    roles = Tuple{Symbol, Any}[(:node, 1)]
    if !contains(enabled("reference", "difference"), "absolute")
        push!(roles, (:node, 2))
    end
    signals = [("acceleration_port", "false", 0:0), ("velocity_port", "true", 1:1), ("position_port", "true", 2:2),
        ("angle_port", "false", 2:2)]
    for (key, default, outputs) in signals
        if startswith(enabled(key, default), "true")
            # 위치 기준 (PB)과 각도 기준 (AB) 센서는 켠 출력만 차례로 있다. 가속도는 Nuri에 없어 세지 않는다.
            number = count(role -> role[1] == :output && role[2] != 0:0, roles) + 1
            only_enabled = endswith(type, r"_ab|_pb") && outputs != 0:0
            push!(roles, (:output, only_enabled ? (number:number) : outputs))
        end
    end
    return roles
end

const HUMIDITY_KEYS = Dict("relative" => "RH", "specific" => "x_w", "mole" => "y_w", "ratio" => "HR", "wetbulb" => "Tw")

# 습도는 고른 방식에 따라 다른 매개변수에 있다. Nuri는 값 하나 (humidity, humidity_init)로 받는다.
function humidity_parameter(parameters, prefix, suffix)
    kind = lowercase(get(parameters, "humidity_spec", "relative"))
    for (word, key) in HUMIDITY_KEYS
        if contains(kind, "." * word) || contains(kind, word)
            return prefix * key * suffix
        end
    end
    return prefix * "RH" * suffix
end

const BIPOLAR_PARAMETERS = Dict("Ic" => "Ic_h", "Vce" => "Vce_h", "Vbe" => "V1", "Ib" => "I1",
    "Tm" => "Tmeas", "CBC" => "C_BC", "CBE" => "C_BE")

const JFET_PARAMETERS = Dict("Idss_point" => "Idss_v", "small_signal" => "ssig", "small_signal_point" => "ssig_v",
    "beta" => "Beta", "lambda" => "Lchannel", "Tm" => "Tmeas", "Cgs" => "C_GS", "Cgd" => "C_GD",
    "Ciss" => "C_iss", "Crss" => "C_rss")

const DRIVER_PARAMETERS = Dict("output_voltage_V" => "Vm", "supply_voltage_V" => "Vsupply",
    "enable_threshold_V" => "Venable", "reverse_threshold_V" => "Vreverse",
    "maximum_current_A" => "Im", "step_rate_sensitivity_Hz_V" => "step_rate_per_volt")

const PWM_PARAMETERS = Dict("frequency" => "F", "delay" => "TD", "width_offset" => "pulse_width_offset",
    "min_width" => "pulse_min", "V0" => "Vmin", "V100" => "Vmax", "amplitude" => "Vm",
    "u0" => "u_min", "u100" => "u_max")

const STEPPER_PARAMETERS = Dict("R" => "Ra", "L" => "La", "step_angle" => "Step", "w0" => "speed0")

const PARAMETER_ALIASES = Dict("environment_spec" => "pressure_spec", "p0" => "p_I", "T0" => "T_I", "p_init" => "p_I",
    "T_init" => "T_I", "p_I" => "p_init", "T_I" => "T_init", "breakaway_coefficient" => "brkwy_coef",
    "coulomb_coefficient" => "Col_coef", "viscous_coefficient" => "visc_coef", "normal_force" => "N_constant",
    "restitution" => "coeff_rest", "force_tolerance" => "f_tol", "mdot0" => "mdot_init",
    "Vdot" => "Vdotmax")

# 기체 물성의 종류. Simscape는 이름이나 번호 (1, 2, 3)로 준다.
function gas_model_name(parameters)
    kind = lowercase(parameters["gas_spec"])
    return contains(kind, "semi") || startswith(kind, "2") ? "semiperfect" :
        contains(kind, "real") || startswith(kind, "3") ? "real" : "perfect"
end

# 유효 범위를 표에서 정하는 선택인지 본다 (첫 번째 선택, `from_props`).
is_first_choice(text) = startswith(text, "1 ") || contains(text, "from_props")

# 블록에 따라 이름이 다르거나 고른 방식에 따라 다른 매개변수에 있는 값.
function parameter_source(parameters, name)
    if haskey(parameters, name)
        return name
    elseif name == "breakaway_velocity"
        return haskey(parameters, "brkwy_vel") ? "brkwy_vel" : "brkwy_w_rel"
    elseif name in ("trace_gas", "trace_gas_init")
        # 미량 기체도 고른 방식 (질량 분율, 몰분율)에 따라 다른 매개변수에 있다.
        letter = contains(lowercase(get(parameters, "trace_gas_spec", "mass")), "mole") ? "y_g" : "x_g"
        return name == "trace_gas" ? "reservoir_$letter" : "$(letter)_init"
    elseif name == "velocity_tolerance"
        return haskey(parameters, "v_tol") ? "v_tol" : "w_tol"
    elseif name in ("p_min", "p_max", "T_min", "T_max") && haskey(parameters, "gas_spec")
        kind = gas_model_name(parameters)
        range_flag = Dict("real" => "pT_region_flag", "semiperfect" => "T_range_flag")
        from_table = kind == "real" || (kind == "semiperfect" && startswith(name, "T"))
        # 유효 범위를 표에서 정하면 옮기지 않는다 (Nuri의 기본값과 같다).
        return from_table && is_first_choice(parameters[range_flag[kind]]) ? "" : "$(name)_$kind"
    elseif endswith(name, "_TLU") && haskey(parameters, "gas_spec")
        return name * get(Dict("semiperfect" => "1", "real" => "2"), gas_model_name(parameters), "")
    end
    return get(PARAMETER_ALIASES, name, name)
end

# Dog Clutch는 모델마다 쓰는 매개변수가 다르다. 옛 블록은 이름 대신 번호를 준다.
const DOG_CLUTCH_MODELS = Dict{Any, Any}(1 => "clutch", 2 => "backlash", 3 => "dynamicmodal")

function component_mapping(type, model=nothing)
    if type == "dog_clutch" && model !== nothing
        return merge((model=:model,), NuriNetwork.DOG_CLUTCH_COMPONENTS[Symbol(model)][2])
    elseif haskey(NuriNetwork.LANE_COMPONENT_TYPES, type)
        return NuriNetwork.LANE_COMPONENT_TYPES[type][2]
    elseif type in NuriNetwork.MIXTURE_COMPONENT_KINDS
        return NuriNetwork.moist_air_case_keys(type)
    elseif type == "diode"
        return merge((model=:model,), NuriNetwork.DIODE_MODELS.piecewise_linear[2])
    end
    return getproperty(NuriNetwork.NETWORK_COMPONENT_TYPES, Symbol(type))[2]
end

# 결과에 영향이 없거나 초기 추정에만 쓰는 매개변수. 경고하지 않는다.
const QUIET_PARAMETERS = ("num_ports", "acceleration_port", "velocity_port", "position_port", "input_error_spec")

# Nuri의 키워드가 SI 단위가 아닌 값을 받으면 SI 값에 곱할 배율.
const CASE_UNIT_SCALES = ("_N_m_rpm2" => (pi / 30)^2, "_rpm" => 30 / pi, "_deg" => 180 / pi, "_bar" => 1e-5, "_Ah" => 1 / 3600,
    "_per_revolution_kg" => 2pi)

function case_unit_scale(keyword)
    index = findfirst(entry -> endswith(keyword, first(entry)), CASE_UNIT_SCALES)
    return isnothing(index) ? 1.0 : last(CASE_UNIT_SCALES[index])
end

function case_value(value, keyword)
    scale = case_unit_scale(String(keyword))
    if scale != 1 && value isa Union{Float64, Matrix}
        value = value .* scale
    end
    if value isa Matrix
        if 1 in size(value)
            return vec(value)
        end
        return [value[row, :] for row in axes(value, 1)]
    elseif value isa Float64 && isinteger(value) && abs(value) < 1e9 &&
            keyword in (:tooth_count, :port_count)
        return Int(value)
    end
    return value
end

"""
    component_parameters(netlist, block, type, warnings) -> Dict

블록의 매개변수를 Nuri 케이스 키로 옮긴다. 대응이 없는 켜진 초기 목표와 읽지 못한 값은 `warnings`에 적는다.
"""
function component_parameters(netlist, block, type, warnings)
    if type == "one_quadrant_chopper" && block.library == ONE_CHOPPER_LIBRARY
        return one_chopper_parameters(netlist, block)
    end
    if type == "average_value_chopper" && block.library == CHOPPER_LIBRARY
        return chopper_parameters(netlist, block)
    end
    if type == "pmsm" && block.library == CONSTANT_MOTOR_LIBRARY
        return constant_motor_parameters(netlist, block, warnings)
    end
    if type == "receiver_accumulator_2p" && block.library == RECEIVER_LIBRARY
        return receiver_parameters(netlist, block, warnings)
    end
    if haskey(THERMAL_LIQUID_BLOCKS, block.library)
        return THERMAL_LIQUID_BLOCKS[block.library](netlist, block)
    end
    if type == "fem_parameterized_pmsm" && block.library == FEM_MACHINE_LIBRARY
        return fem_example_parameters(netlist, block)
    end
    if block.library == PUSH_PULL_LIBRARY
        return push_pull_parameters(netlist, block)
    end
    if type == "three_winding_mutual_inductor" && block.library == THREE_WINDING_LIBRARY
        return three_winding_parameters(netlist, block)
    end
    if fixed_junction(netlist, block)
        return junction_data(netlist, block, warnings)
    end
    if block.library == EMITTER_LIBRARY
        throw(UnsupportedBlock(block.path, "이 발광 다이오드의 접합·온도 설정은 아직 옮기지 못함"))
    end
    if block.library in (PWL_VOLTAGE_LIBRARY, PWL_CURRENT_LIBRARY)
        return pwl_source(netlist, block)
    end
    if type == "diode"
        recovery = recovery_diode_parameters(netlist, block, warnings)
        if !isnothing(recovery)
            return recovery
        end
    end
    dog_model = type == "dog_clutch" ? physical_value(netlist, block, block.parameters["model"]).value : nothing
    mapping = component_mapping(type, get(DOG_CLUTCH_MODELS, dog_model, dog_model))
    params = Dict{String, Any}("type" => type)
    used = Set{String}()
    for (key, keyword) in pairs(mapping)
        name = String(key)
        source = name
        if name in ("humidity", "humidity_init")
            source = humidity_parameter(block.parameters, name == "humidity" ? "reservoir_" : "", name == "humidity" ? "" : "_init")
        else
            source = parameter_source(block.parameters, name)
            if !haskey(block.parameters, name)
                if type == "positive_supply_rail" && name == "V"
                    source = "v0"
                elseif type == "dc_voltage_source" && name == "v0" && startswith(block.library, "ee_lib/")
                    source = "DC"
                elseif type in ("npn_bipolar_transistor", "pnp_bipolar_transistor")
                    source = get(BIPOLAR_PARAMETERS, name, name)
                elseif type in ("n_channel_jfet", "p_channel_jfet")
                    source = get(JFET_PARAMETERS, name, name)
                elseif type in ("stepper_motor_driver", "unipolar_stepper_motor_driver")
                    source = get(DRIVER_PARAMETERS, name, name)
                elseif type == "controlled_pwm_voltage"
                    source = get(PWM_PARAMETERS, name, name)
                elseif type in ("stepper_motor", "unipolar_stepper_motor")
                    source = get(STEPPER_PARAMETERS, name, name)
                elseif type == "strain_gauge" && name == "gauge_factor"
                    source = "K"
                end
            end
        end
        if !haskey(block.parameters, source)
            continue
        end
        push!(used, source)
        found = physical_value(netlist, block, block.parameters[source])
        if found.target == :off
            continue
        elseif isnothing(found.value)
            push!(warnings, "$(block.path): $source 값을 읽지 못함: $(first(found.text, 80))")
            continue
        end
        params[name] = case_value(found.value, keyword)
    end
    if block.library in (UNIPOLAR_MOTOR_LIBRARY, UNIPOLAR_DRIVER_LIBRARY)
        unipolar_options!(params, netlist, block)
    end
    if type == "dog_clutch"
        params["model"] = get(DOG_CLUTCH_MODELS, params["model"], params["model"])
    end
    if startswith(block.library, "sdl_lib/")
        adapt_driveline!(params, netlist, block, type)
    end
    if type == "gas_properties_g"
        params["gas_spec"] = gas_model_name(block.parameters)
        if params["gas_spec"] == "real"
            foreach(key -> delete!(params, key), ("R", "Z"))
        end
    end
    if haskey(mapping, :num_ports) && haskey(block.parameters, "num_ports")
        found = physical_value(netlist, block, block.parameters["num_ports"])
        params["num_ports"] = something(findfirst(==(found.value), ["one", "two", "three", "four"]), found.value)
    end
    mosfet_model = fixed_mosfet_model(netlist, block)
    if !isnothing(mosfet_model)
        fixed_mosfet_parameters!(params, netlist, block, mosfet_model)
    end
    if block.library in BIPOLAR_LIBRARIES
        bipolar_equation!(params)
    end
    if type == "translational_spring" && !haskey(params, "x")
        # 켜진 힘 목표는 시작 변형 f/k와 같다.
        force = physical_value(netlist, block, get(block.parameters, "f", "0 [N] (specify off, None)"))
        if force.target == :on
            params["x"] = force.value / params["stiffness"]
            push!(used, "f")
        end
    end
    for bound in ("upper_bnd", "lower_bnd")
        # 무한히 먼 벽은 없는 벽이다. Nuri의 멈춤 장치는 유한한 값만 받는다.
        if get(params, bound, nothing) in (Inf, -Inf)
            params[bound] = copysign(DISTANT_BOUND, params[bound])
        end
    end
    for (key, text) in block.parameters
        if key ∉ used && !haskey(LENGTH_TARGETS, type) && contains(text, "(specify on")
            push!(warnings, "$(block.path): 켜진 초기 목표 $(key)을 옮길 곳이 없음: $text")
        end
    end
    return params
end

# 닿지 않는 벽의 위치 [m] 또는 [rad].
const DISTANT_BOUND = 1e6

# Simscape의 번호 차례가 Nuri가 받는 이름의 차례와 다른 선택값.
const NUMBERED_CHOICES = Dict("volumetric_flow_conditions" => ["actual", "standard"])

squashed(text) = replace(lowercase(string(text)), r"[^a-z0-9]" => "")

"""
    fit_component(params) -> (params, shape)

선택값의 이름을 Nuri가 받는 이름으로 바꾸며 부품을 만들어 본다. Nuri의 오류가 받는 이름을 알려 준다.
Simscape가 번호로 준 선택값은 그 차례의 이름으로 읽는다.
"""
function fit_component(params)
    params = copy(params)
    mapping = component_mapping(params["type"], get(params, "model", nothing))
    numbers = Dict{String, Any}()   # 이름을 알아보려고 잠깐 "?"로 바꾼 번호
    for _ in 1:12
        try
            return params, NuriDiagram.block_shape(params; kind="component")
        catch error
            message = sprint(showerror, error)
            name, choices = requested_choice(params, mapping, message)
            if isnothing(name)
                rethrow()
            end
            value = get(numbers, name, get(params, name, nothing))
            if choices == ["boolean"]
                params[name] = value isa Real ? value != 0 : value == "on"
                continue
            elseif choices == ["string"]
                numbers[name] = value
                params[name] = "?"
                continue
            end
            if value isa Real && !isa(value, Bool)
                choices = get(NUMBERED_CHOICES, name, choices)
                choice = value == -1 && "negative" in choices ? "negative" : get(choices, Int(value), nothing)
            else
                choice = matching_choice(value, choices)
            end
            if isnothing(choice) || choice == value
                rethrow()
            end
            params[name] = choice
        end
    end
    throw(ArgumentError("$(params["type"])의 선택값을 맞추지 못했습니다"))
end

# Nuri의 오류 글에서 고칠 케이스 키와 받는 이름을 읽는다. 고를 것이 아니면 (nothing, [])이다.
function requested_choice(params, mapping, message)
    found = match(r"unknown ([\w -]+?) (\S+); available: (.*)$"m, message)
    if found !== nothing
        # 같은 값의 키가 여럿이면 (기어비 2와 손실 모델 2) 오류가 부르는 이름과 낱말이 가장 많이 겹치는 키를 고른다.
        matching = [name for (name, value) in params if string(value) == found[2]]
        wanted = split(lowercase(found[1]), r"[\W_]+")
        shared(name) = count(word -> contains(lowercase("$name $(get(mapping, Symbol(name), name))"), word), wanted)
        key = isempty(matching) ? nothing : argmax(shared, matching)
        return key, [String(m.match) for m in eachmatch(r"\w+", found[3])]
    end
    found = match(r"(\w+) must be (.*)$"m, message)
    if found === nothing
        return nothing, String[]
    end
    key = findfirst(==(Symbol(found[1])), mapping)
    name = isnothing(key) ? String(found[1]) : String(key)
    choices = [String(m.match) for m in eachmatch(r"\w+", replace(found[2], "one of" => "", "either" => ""))
        if m.match ∉ ("or", "a")]
    return haskey(params, name) ? (name, choices) : (nothing, String[])
end

const CHOICE_SYNONYMS = Dict("constant" => "fixed", "1" => "positive", "-1" => "negative")

function matching_choice(value, choices)
    if value isa Bool
        value = value ? "on" : "off"
    end
    wanted = squashed(value)
    if haskey(CHOICE_SYNONYMS, string(value)) && CHOICE_SYNONYMS[string(value)] in choices
        return CHOICE_SYNONYMS[string(value)]
    end
    index = findfirst(choice -> squashed(choice) == wanted, choices)
    if isnothing(index)
        index = findfirst(choice -> contains(squashed(choice), wanted) || contains(wanted, squashed(choice)), choices)
    end
    return isnothing(index) ? nothing : choices[index]
end

include("tl_example_blocks.jl")
