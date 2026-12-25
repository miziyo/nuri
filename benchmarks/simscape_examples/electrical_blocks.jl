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

function battery_parameters(netlist, block)
    require_choices(netlist, block, ["prm_dir" => "disabled", "prm_AH" => "infinite", "prm_R2" => "disabled",
        "prm_dyn" => false, "prm_fade" => "disabled", "prm_age" => "disabled", "thermal_port" => "omit"])
    params = electrical_values(netlist, block, ["Vnom" => "Vnom", "R0" => "R1"])
    return merge!(params, Dict{String, Any}("type" => "battery_electrical", "capacity" => "infinite"))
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

const ELECTRICAL_BLOCKS = Dict("batteryecm_lib/Battery" => battery_parameters,
    "ee_lib/Electromechanical/Brushed Motors/DC Motor" => dc_motor_parameters,
    "ee_lib/Semiconductors & Converters/Gate Driver" => gate_driver_parameters,
    "ee_lib/Semiconductors & Converters/MOSFET (Ideal, Switching)" => ideal_mosfet_parameters)
