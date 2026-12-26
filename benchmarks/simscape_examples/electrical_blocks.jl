# Simscape Electrical과 Battery 블록의 매개변수를 Nuri 케이스 키로 옮긴다. 이름이나 선택값이 1:1로 맞지 않는 블록만 있다.
# 옮길 수 없는 선택은 조용히 기본값을 쓰지 않고 오류로 알린다.

function electrical_values(netlist, block, keys)
    return Dict{String, Any}(name => physical_value(netlist, block, block.parameters[source]).value for (name, source) in keys)
end

function require_choices(netlist, block, choices)
    for (key, wanted) in choices
        value = physical_value(netlist, block, block.parameters[key]).value
        if value != wanted
            throw(UnsupportedBlock(block.path, "$key = $value 선택은 아직 옮기지 못함"))
        end
    end
    return nothing
end

# 전압원과 전류원의 교류 성분은 진폭으로 준다. 모르는 설정을 직류로 처리하지 않는다.
function source_scalar(netlist, block, key)
    if !haskey(block.parameters, key)
        throw(UnsupportedBlock(block.path, "원천 매개변수 $key 누락"))
    end
    value = physical_value(netlist, block, block.parameters[key]).value
    if !isa(value, Float64) || !isfinite(value)
        throw(UnsupportedBlock(block.path, "원천 매개변수 $key 값이 유한한 스칼라가 아님"))
    end
    return value
end

# 파형은 x_dc + A sin(2π f t + φ)다. physical_value가 SI 단위로 준 φ [rad]를
# 기존 ee_voltage_source와 ee_current_source의 ac_shift [deg]로 한 번만 바꾼다.
function electrical_source_parameters(netlist, block, kind, dc_key, amplitude_key)
    if !haskey(block.parameters, "noise_mode")
        throw(UnsupportedBlock(block.path, "원천의 잡음 설정 누락"))
    end
    noise = physical_value(netlist, block, block.parameters["noise_mode"]).value
    # R2026a의 ee.enum.sources.noise.Disabled는 0이다. 활성 잡음에는 이 파형을 쓰지 않는다.
    if noise != "Disabled" && noise !== 0.0
        throw(UnsupportedBlock(block.path, "잡음이 꺼진 전기 원천만 옮길 수 있음"))
    end
    dc = source_scalar(netlist, block, dc_key)
    amplitude = source_scalar(netlist, block, amplitude_key)
    frequency_Hz = source_scalar(netlist, block, "ac_frequency")
    phase_rad = source_scalar(netlist, block, "ac_shift")
    # 주파수와 진폭이 모두 0이면 x(t) = x_dc다. 임의의 주파수를 넣지 않고 직류원으로 옮긴다.
    if iszero(frequency_Hz) && iszero(amplitude)
        dc_kind = kind == "ee_voltage_source" ? "spice_dc_voltage_source" : "spice_dc_current_source"
        return Dict{String, Any}("type" => dc_kind, "DC" => dc)
    end
    if frequency_Hz <= 0
        throw(UnsupportedBlock(block.path, "교류 주파수는 양수여야 함"))
    end
    return Dict{String, Any}("type" => kind, dc_key => dc,
        amplitude_key => amplitude, "ac_frequency" => frequency_Hz,
        "ac_shift" => rad2deg(phase_rad))
end

function voltage_source_parameters(netlist, block)
    return electrical_source_parameters(netlist, block, "ee_voltage_source", "dc_voltage", "ac_voltage")
end

function current_source_parameters(netlist, block)
    return electrical_source_parameters(netlist, block, "ee_current_source", "dc_current", "ac_current")
end

# R2026a의 SPICE 물리 전류원은 +단자로 들어가는 전류를 양으로 잡는다.
# Nuri는 +단자로 공급하는 전류가 양이다. 전류의 값과 진폭만 변환기에서 반전한다.
function source_shunt(netlist, block)
    if !haskey(block.parameters, "Gmin_param")
        # Pulse Current Source 등 R2026a의 공개 기본값은 병렬 GMIN 사용이다.
        return true
    end
    choice = physical_value(netlist, block, block.parameters["Gmin_param"]).value
    if choice == "yes"
        return true
    elseif choice == "no"
        return false
    end
    throw(UnsupportedBlock(block.path, "병렬 컨덕턴스 설정을 읽을 수 없음"))
end

function spice_source(netlist, block, kind, signed, names)
    params = Dict{String, Any}("type" => kind)
    is_current = endswith(kind, "_current_source")
    for key in signed
        value = source_scalar(netlist, block, key)
        params[key] = is_current ? -value : value
    end
    for (target, key) in names
        params[target] = source_scalar(netlist, block, key)
    end
    if is_current
        params["Gmin_param"] = source_shunt(netlist, block)
    end
    return params
end

function positive_rail_parameters(netlist, block)
    return Dict{String, Any}("type" => "positive_supply_rail", "V" => source_scalar(netlist, block, "v0"))
end

function negative_rail_parameters(netlist, block)
    return Dict{String, Any}("type" => "negative_supply_rail", "V" => source_scalar(netlist, block, "v0"))
end

function spice_dc_voltage_parameters(netlist, block)
    return spice_source(netlist, block, "spice_dc_voltage_source", ("DC",), ())
end

function spice_dc_current_parameters(netlist, block)
    return spice_source(netlist, block, "spice_dc_current_source", ("DC",), ())
end

function pulse_parameters(netlist, block, kind, levels)
    params = spice_source(netlist, block, kind, levels, ("TD" => "TD", "TR" => "TR", "TF" => "TF"))
    for key in ("PW", "PER")
        if !haskey(block.parameters, key)
            throw(UnsupportedBlock(block.path, "펄스 매개변수 $key 누락"))
        end
        time_s = physical_value(netlist, block, block.parameters[key]).value
        if !isa(time_s, Float64) || isnan(time_s) || time_s <= 0
            throw(UnsupportedBlock(block.path, "$key 값은 양수 또는 Inf여야 함"))
        end
        params[key] = time_s
    end
    return params
end

function spice_pulse_voltage_parameters(netlist, block)
    return pulse_parameters(netlist, block, "pulse_voltage_source", ("V1", "V2"))
end

function spice_pulse_current_parameters(netlist, block)
    return pulse_parameters(netlist, block, "pulse_current_source", ("I1", "I2"))
end

function source_vector(netlist, block, key)
    if !haskey(block.parameters, key)
        throw(UnsupportedBlock(block.path, "파형 벡터 $key 누락"))
    end
    values = physical_value(netlist, block, block.parameters[key]).value
    if !isa(values, AbstractVector) && (!isa(values, AbstractMatrix) || 1 ∉ size(values))
        throw(UnsupportedBlock(block.path, "$key 값은 행 또는 열 벡터여야 함"))
    end
    if length(values) < 2 || !all(value -> value isa Real && isfinite(value), values)
        throw(UnsupportedBlock(block.path, "$key 값은 유한한 수 두 개 이상이어야 함"))
    end
    return vec(Float64.(values))
end

function table_parameters(netlist, block, kind)
    # INTERP 1은 구간 선형이다. EXTRAP 1은 직선 연장, 2는 가까운 끝값이다.
    interpolation = source_scalar(netlist, block, "INTERP")
    extension = source_scalar(netlist, block, "EXTRAP")
    if interpolation != 1 || extension ∉ (1, 2)
        throw(UnsupportedBlock(block.path, "구간 선형 전원 보간 또는 외삽 설정 미지원"))
    end
    params = spice_source(netlist, block, kind, (), ())
    params["linear_extrapolation"] = extension == 1
    params["t"] = source_vector(netlist, block, "TIMElist")
    if kind == "piecewise_linear_current_source"
        params["i"] = -source_vector(netlist, block, "CURRlist")
    else
        params["v"] = source_vector(netlist, block, "VOLTlist")
    end
    return params
end

function table_voltage_parameters(netlist, block)
    return table_parameters(netlist, block, "piecewise_linear_voltage_source")
end

function table_current_parameters(netlist, block)
    return table_parameters(netlist, block, "piecewise_linear_current_source")
end

const SINE_KEYS = ("FREQ" => "FREQ", "TD" => "TD", "THETA" => "DF")
const EXPONENTIAL_KEYS = ("TD1" => "TDR", "TD2" => "TDF", "TAU1" => "TR", "TAU2" => "TF")
const MODULATION_KEYS = ("FC" => "FC", "FS" => "FS", "MDI" => "MI")

function spice_sine_voltage_parameters(netlist, block)
    return spice_source(netlist, block, "sine_voltage_source", ("VO", "VA"), SINE_KEYS)
end

function spice_sine_current_parameters(netlist, block)
    return spice_source(netlist, block, "sine_current_source", ("IO", "IA"), SINE_KEYS)
end

function spice_exponential_voltage_parameters(netlist, block)
    return spice_source(netlist, block, "exponential_voltage_source", ("V1", "V2"), EXPONENTIAL_KEYS)
end

function spice_exponential_current_parameters(netlist, block)
    return spice_source(netlist, block, "exponential_current_source", ("I1", "I2"), EXPONENTIAL_KEYS)
end

function spice_modulated_voltage_parameters(netlist, block)
    return spice_source(netlist, block, "sffm_voltage_source", ("VO", "VA"), MODULATION_KEYS)
end

function spice_modulated_current_parameters(netlist, block)
    return spice_source(netlist, block, "sffm_current_source", ("IO", "IA"), MODULATION_KEYS)
end

# 302b. 전하를 내보내면 L2가 측정 단자이고 R1이 여전히 음극이다.
PORT_LAYOUTS["battery_electrical"] = "+ >* −"

# R2026a에서 같은 선택이 열거 이름과 1부터 시작하는 번호 두 형태로 기록된다.
function battery_setting(netlist, block, key, names)
    if !haskey(block.parameters, key)
        throw(UnsupportedBlock(block.path, "배터리 선택 $key 누락"))
    end
    value = physical_value(netlist, block, block.parameters[key]).value
    if value isa Float64 && isinteger(value) && 1 <= value <= length(names)
        return names[Int(value)]
    end
    if value === false && key == "prm_dyn"
        return "off"
    end
    if value isa AbstractString && value in names
        return value
    end
    throw(UnsupportedBlock(block.path, "배터리 $key = $value 선택은 아직 옮기지 못함"))
end

function initial_battery_charge_Ah(netlist, block)
    if !haskey(block.parameters, "charge")
        throw(UnsupportedBlock(block.path, "유한 용량 배터리의 처음 전하 누락"))
    end
    charge = physical_value(netlist, block, block.parameters["charge"])
    if charge.target == :off
        # R2026a에서 초기 목표를 끄면 입력란과 정격 용량에 무관하게 50 Ah로 시작한다.
        return 50.0
    end
    if charge.target != :on || charge.priority != "High"
        throw(UnsupportedBlock(block.path, "전하 초기 목표의 우선순위를 지원하지 않음"))
    end
    return source_scalar(netlist, block, "charge") / 3600
end

function battery_parameters(netlist, block)
    setting(key, names) = battery_setting(netlist, block, key, names)
    number(key) = source_scalar(netlist, block, key)
    setting("prm_fade", ("disabled",))
    setting("prm_age", ("disabled",))
    setting("thermal_port", ("omit",))
    for key in ("i", "v")
        if haskey(block.parameters, key)
            target = physical_value(netlist, block, block.parameters[key])
            if target.target == :on && target.priority != "None"
                throw(UnsupportedBlock(block.path, "배터리 $key 초기 목표는 아직 옮기지 못함"))
            end
        end
    end
    capacity = setting("prm_AH", ("infinite", "finite"))
    params = Dict{String, Any}("type" => "battery_electrical", "capacity" => capacity,
        "Vnom" => number("Vnom"))
    if setting("prm_dir", ("disabled", "enabled")) == "enabled"
        params["directional"] = true
        params["R_discharge"] = number("R1_dis")
        params["R_charge"] = number("R1_ch")
    else
        params["R0"] = number("R1")
    end
    if capacity == "finite"
        # physical_value의 전하는 C이고 케이스 파일은 Ah다.
        params["AH"] = number("AH") / 3600
        params["V1"] = number("V1")
        params["AH1"] = number("AH1") / 3600
        params["AH0"] = initial_battery_charge_Ah(netlist, block)
    end
    if haskey(block.parameters, "charge_measurement_port")
        expose = setting("charge_measurement_port", ("no", "yes")) == "yes"
        if expose && capacity == "infinite"
            throw(UnsupportedBlock(block.path, "무한 용량의 전하 출력은 지원하지 않음"))
        end
        params["expose_charge"] = expose
    elseif length(block.ports) != 2
        throw(UnsupportedBlock(block.path, "배터리 전하 단자 설정 누락"))
    end
    if setting("prm_R2", ("disabled", "enabled")) == "enabled"
        params["self_discharge"] = true
        params["R_self"] = number("R2")
    end
    options = ("off", "rc1", "rc2", "rc3", "rc4", "rc5")
    dynamics = setting("prm_dyn", options)
    sections = findfirst(==(dynamics), options) - 1
    if sections > 0
        params["R_rc"] = [number("Rp$k") for k in 1:sections]
        params["tau_rc"] = [number("tau$k") for k in 1:sections]
    end
    return params
end

function dc_motor_parameters(netlist, block)
    require_choices(netlist, block, ["field_option" => "pm"])
    choice(key) = physical_value(netlist, block, block.parameters[key]).value
    params = electrical_values(netlist, block, ["Ra" => "Ra", "La" => "La", "kv" => "Kv", "kt" => "Ki",
        "stall_torque" => "T_stall", "w_noload" => "w_max", "w_rated" => "w_rated", "P_rated" => "P_rated",
        "V_rated" => "V_rated", "i_noload" => "i_noload", "V_noload" => "V_i_noload", "J" => "J", "B" => "lam",
        "w0" => "speed0"])
    parameterizations = Dict("equiv_circuit" => "equivalent_circuit", "stall_torque" => "stall_torque",
        "load_speed" => "rated_load")
    params["type"] = "dc_motor"
    params["parameterization"] = parameterizations[choice("parameterization")]
    params["constant_spec"] = choice("emf_or_torque") == "kv" ? "back_emf" : "torque"
    params["damping_spec"] = choice("lam_param") == "current" ? "no_load_current" : "damping"
    return params
end

function gate_driver_parameters(netlist, block)
    choice(key) = physical_value(netlist, block, block.parameters[key]).value
    params = electrical_values(netlist, block, ["logic1" => "uHighValue", "logic0" => "uLowValue", "logic1_V" => "uHigh",
        "logic0_V" => "uLow", "Von" => "vHigh", "Voff" => "vLow", "delay_on" => "tHigh", "delay_off" => "tLow",
        "R_on" => "rHigh", "R_off" => "rLow", "rise_time" => "tRise", "fall_time" => "tFall", "C_load" => "cLoad"])
    params["type"] = "gate_driver"
    params["input"] = choice("port_option") == "ps" ? "ps" : "electrical"
    params["parameterization"] = choice("parameterization") == "outputImpedance" ? "impedance" : "rise_fall"
    return params
end

# 전기 게이트와 열 포트가 있는 이상 MOSFET을 식 부품으로 옮긴다. 켜짐 전압은 온도와 전류의 표다. 손실 가운데 도통 손실만 열 포트로
# 보낸다. 스위칭 에너지는 옮기지 않으므로, 접합의 온도가 손실로 바뀌는 회로는 받지 않는다.
function ideal_mosfet_parameters(netlist, block)
    require_choices(netlist, block, ["port_option" => "elec", "thermal_loss_option" => "tabulated2d",
        "diode_param" => "nodynamics", "thermal_network_parameterization" => "external"])
    heat_node = only(node for (port, node) in block.ports if port == "L2")
    if !any(other -> title(other) == "Temperature Source" && heat_node in last.(other.ports), values(netlist.blocks))
        throw(UnsupportedBlock(block.path, "열 포트가 온도원에 바로 이어지지 않은 MOSFET의 스위칭 손실은 아직 옮기지 못함"))
    end
    parameters = electrical_values(netlist, block, ["G_off" => "Goff", "V_th" => "Vth", "V_diode" => "diode_Vf",
        "R_diode" => "diode_Ron", "G_diode" => "diode_Goff"])
    tables = electrical_values(netlist, block, ["V_on" => "Von_data", "T_on" => "Tj", "I_on" => "Iout_data"])
    merge!(parameters, Dict(name => case_table(table) for (name, table) in tables))
    return Dict{String, Any}("type" => "equation_component",
        "ports" => ["G: electrical", "H: thermal", "D: electrical", "S: electrical"], "parameters" => parameters,
        "variables" => Dict("i_channel" => 0.0),
        "definitions" => Dict("v_ds" => "D.v - S.v",
            "i_diode" => "-v_ds > V_diode ? (-v_ds - V_diode * (1 - R_diode * G_diode)) / R_diode : -v_ds * G_diode"),
        "modes" => ["off", "on"], "transitions" => ["off -> on: G.v - S.v > V_th", "on -> off: G.v - S.v < V_th"],
        "equations" => ["(mode == 2 ? v_ds : i_channel) == " *
            "(mode == 2 ? lookup(T_on, I_on, V_on, H.T, i_channel, \"linear\") : G_off * v_ds)"],
        "flows" => Dict("D.i" => "i_channel - i_diode", "S.i" => "i_diode - i_channel",
            "H.Q" => "-(i_channel - i_diode) * v_ds"))
end

# 302b. Solar Cell의 L1은 일사량 [W/m²]이고 L2와 R1은 각각 전기 단자 +와 −다.
PORT_LAYOUTS["solar_cell"] = "< + −"

# 추출한 R2026a의 세 가지 선택을 Nuri의 같은 등가 회로로 옮긴다.
function solar_cell_parameters(netlist, block)
    if first.(block.ports) != ["L1", "L2", "R1"]
        throw(UnsupportedBlock(block.path, "태양 전지의 일사량 포트와 두 전기 단자가 필요함"))
    end
    value(key) = source_scalar(netlist, block, key)
    params = Dict{String, Any}("type" => "solar_cell")
    params["series_cells"] = value("N_series")
    params["parallel_strings"] = value("N_parallel")
    params["N"] = value("ec")
    params["Tm"] = value("Tmeas")
    params["Ts"] = value("TFIXED")
    # physical_value가 J로 읽은 띠틈 에너지를 SolarCell의 입력 단위 eV로 되돌린다.
    params["EG"] = value("EG") / unit_factor("eV")
    for key in ("Ir0", "Rs", "TIPH1", "TXIS1", "TRS1")
        params[key] = value(key)
    end
    selection = value("prm")
    if selection == 1
        # 데이터시트의 단락 전류와 개방 전압은 측정 온도에서 얻은 값이다.
        # 측정 온도에서 I_s를 한 번 정하고 모의 온도의 보정은 기존 5매개변수 모델이 맡는다.
        measured = SolarCell(; short_circuit_current_A=value("Isc"), open_circuit_voltage_V=value("Voc"),
            emission_coefficient=params["N"], measurement_temperature_K=params["Tm"],
            simulation_temperature_K=params["Tm"])
        params["parameterization"] = "five_parameter"
        params["Iph0"] = measured.photo_current_A
        params["Is"] = measured.saturation_current_A
    elseif selection == 2 || selection == 3
        params["parameterization"] = selection == 2 ? "five_parameter" : "eight_parameter"
        params["Iph0"] = value("Iph")
        params["Is"] = value("Is")
    else
        throw(UnsupportedBlock(block.path, "지원하지 않는 태양 전지 매개변수 선택 $selection"))
    end
    if selection == 3
        for key in ("Is2", "N2", "TXIS2", "TRP1")
            params[key] = value(key)
        end
        if !haskey(block.parameters, "Rp")
            throw(UnsupportedBlock(block.path, "태양 전지의 병렬 저항 누락"))
        end
        parallel_Ohm = physical_value(netlist, block, block.parameters["Rp"]).value
        if !isa(parallel_Ohm, Float64) || isnan(parallel_Ohm) || parallel_Ohm <= 0
            throw(UnsupportedBlock(block.path, "태양 전지의 병렬 저항은 양수 또는 Inf여야 함"))
        end
        params["Rp"] = parallel_Ohm
    end
    return params
end

const ELECTRICAL_BLOCKS = Dict("batteryecm_lib/Battery" => battery_parameters,
    "ee_lib/Sources/Solar Cell" => solar_cell_parameters,
    "ee_lib/Sources/Voltage Source" => voltage_source_parameters,
    "ee_lib/Sources/Current Source" => current_source_parameters,
    "ee_lib/Sources/Pulse Voltage Source" => spice_pulse_voltage_parameters,
    "ee_lib/Sources/Pulse Current Source" => spice_pulse_current_parameters,
    "ee_lib/Additional Components/SPICE Sources/Pulse Voltage Source" => spice_pulse_voltage_parameters,
    "ee_lib/Additional Components/SPICE Sources/Pulse Current Source" => spice_pulse_current_parameters,
    "ee_lib/Sources/Piecewise Linear Voltage Source" => table_voltage_parameters,
    "ee_lib/Sources/Piecewise Linear Current Source" => table_current_parameters,
    "ee_lib/Additional Components/SPICE Sources/Piecewise Linear Voltage Source" => table_voltage_parameters,
    "ee_lib/Additional Components/SPICE Sources/Piecewise Linear Current Source" => table_current_parameters,
    "ee_lib/Sources/Positive Supply Rail" => positive_rail_parameters,
    "ee_lib/Sources/Negative Supply Rail" => negative_rail_parameters,
    "ee_lib/Additional Components/SPICE Sources/DC Voltage Source" => spice_dc_voltage_parameters,
    "ee_lib/Additional Components/SPICE Sources/DC Current Source" => spice_dc_current_parameters,
    "ee_lib/Additional Components/SPICE Sources/Sinusoidal Voltage Source" => spice_sine_voltage_parameters,
    "ee_lib/Additional Components/SPICE Sources/Sinusoidal Current Source" => spice_sine_current_parameters,
    "ee_lib/Additional Components/SPICE Sources/Exponential Voltage Source" => spice_exponential_voltage_parameters,
    "ee_lib/Additional Components/SPICE Sources/Exponential Current Source" => spice_exponential_current_parameters,
    "ee_lib/Additional Components/SPICE Sources/SFFM Voltage Source" => spice_modulated_voltage_parameters,
    "ee_lib/Additional Components/SPICE Sources/SFFM Current Source" => spice_modulated_current_parameters,
    "ee_lib/Electromechanical/Brushed Motors/DC Motor" => dc_motor_parameters,
    "ee_lib/Semiconductors & Converters/Gate Driver" => gate_driver_parameters,
    "ee_lib/Semiconductors & Converters/MOSFET (Ideal, Switching)" => ideal_mosfet_parameters)
