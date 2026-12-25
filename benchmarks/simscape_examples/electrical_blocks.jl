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

const ELECTRICAL_BLOCKS = Dict("batteryecm_lib/Battery" => battery_parameters,
    "ee_lib/Electromechanical/Brushed Motors/DC Motor" => dc_motor_parameters)
