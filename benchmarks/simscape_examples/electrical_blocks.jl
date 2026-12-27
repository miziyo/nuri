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
    # 같은 열거값이 모델에 따라 번호 또는 이름으로 저장된다.
    port = choice("port_option")
    if port in (0, "ps")
        params["input"] = "ps"
    elseif port in (1, "elec")
        params["input"] = "electrical"
    else
        throw(UnsupportedBlock(block.path, "지원하지 않는 게이트 드라이버 입력입니다 ($port)"))
    end
    method = choice("parameterization")
    if method in (1, "outputImpedance")
        params["parameterization"] = "impedance"
    elseif method in (2, "riseAndFallTimes")
        params["parameterization"] = "rise_fall"
    else
        throw(UnsupportedBlock(block.path, "지원하지 않는 게이트 드라이버 출력입니다 ($method)"))
    end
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

# 축이 속력 × 부호 있는 토크인 효율표를 부호 있는 속도 × 토크 크기의 손실표로 옮긴다.
# 각 격자점에서 전동 시 P손실 = P축 (1/η - 1), 회생 시 P손실 = |P축| (1 - η)이다.
function motor_loss_grid(path, speeds, torques, efficiencies)
    if length(speeds) < 2 || length(torques) < 2 || size(efficiencies) != (length(speeds), length(torques))
        throw(UnsupportedBlock(path, "효율표의 행과 열 수가 속력과 토크 축에 맞지 않습니다"))
    end
    if !all(isfinite, speeds) || !all(isfinite, torques) || !all(>(0), diff(speeds)) || !all(>(0), diff(torques))
        throw(UnsupportedBlock(path, "효율표의 좌표는 유한한 오름차순이어야 합니다"))
    end
    if first(speeds) < 0 || first(torques) >= 0 || last(torques) <= 0
        throw(UnsupportedBlock(path, "음수가 아닌 속력과 양방향 토크가 필요합니다"))
    end
    losses = zeros(size(efficiencies))
    for i in eachindex(speeds)
        for n in eachindex(torques)
            efficiency = efficiencies[i, n] / 100
            if !isfinite(efficiency) || efficiency <= 0 || efficiency > 1
                throw(UnsupportedBlock(path, "효율은 0보다 크고 100 이하인 백분율이어야 합니다"))
            end
            power = speeds[i] * torques[n]
            losses[i, n] = power >= 0 ? power * (1 / efficiency - 1) : -power * (1 - efficiency)
        end
    end
    # -0.0과 0.0은 같은 격자점이다. 양수만 반사해 원점의 중복을 막는다.
    signed_speeds = [-reverse(filter(>(0), speeds)); speeds]
    magnitudes = sort!(unique([0.0; abs.(torques)]))
    table = Vector{Vector{Float64}}()
    for speed in signed_speeds
        direction = speed < 0 ? -1 : 1
        row = [NuriNetwork.ee_motor_drive_bilinear(speeds, torques, losses, abs(speed), direction * torque)
            for torque in magnitudes]
        push!(table, row)
    end
    return signed_speeds, magnitudes, table
end

function motor_drive_parameters(netlist, block)
    require_choices(netlist, block, ["overtorque_param" => "no", "EnableSwitch" => false,
        "TabulateLossesForMultipleTemperatures" => false])
    value(key) = physical_value(netlist, block, block.parameters[key]).value
    params = electrical_values(netlist, block, ["inertia_kg_m2" => "J", "damping_N_m_s_rad" => "lam",
        "initial_speed_rad_s" => "speed0", "time_constant_s" => "Tc", "series_resistance_Ohm" => "Res"])
    params["type"] = "motor_drive_system_level"
    limits = value("torque_speed_param")
    if limits in (1, "tabulated")
        params["limit_model"] = "table"
        params["limit_speeds_rad_s"] = vec(value("w_t"))
        params["limit_torques_N_m"] = vec(value("T_t"))
    elseif limits in (2, "torque_power")
        params["limit_model"] = "torque_power"
        params["max_torque_N_m"] = value("torque_max")
        params["max_power_W"] = value("power_max")
    else
        throw(UnsupportedBlock(block.path, "지원하지 않는 토크 한계 방식입니다 ($limits)"))
    end

    # 정격점에서 주어진 효율과 손실 지도를 구별한다. 비활성 표는 읽지 않는다.
    losses = value("losses_param")
    if losses == 1
        params["loss_model"] = "efficiency"
        merge!(params, electrical_values(netlist, block, ["efficiency_percent" => "eff",
            "efficiency_speed_rad_s" => "w_eff", "efficiency_torque_N_m" => "T_eff",
            "iron_loss_W" => "Piron", "base_loss_W" => "Pbase"]))
    elseif losses == 3
        speeds, torques, table = motor_loss_grid(block.path, vec(value("w_eff_vec")),
            vec(value("T_eff_vec")), value("efficiency_mat"))
        params["loss_model"] = "loss_table"
        params["loss_speeds_rad_s"] = speeds
        params["loss_torques_N_m"] = torques
        params["losses_W"] = table
    else
        throw(UnsupportedBlock(block.path, "지원하지 않는 전동기 손실 방식입니다 ($losses)"))
    end
    return params
end

# 추출기는 온도별 전류 행렬을 온도 순으로 가로로 붙인다. 케이스는 [게이트][컬렉터][온도] 순서다.
function igbt_current_table(netlist, block, gate_count, collector_count, temperature_count)
    record = block.parameters["Ic_mat_3D"]
    found = match(DATA_FILE_PATTERN, record)
    if isnothing(found) || isnothing(found[1]) || !endswith(record, " [A]")
        throw(UnsupportedBlock(block.path, "전류표에는 세 축의 크기와 전류 단위 A가 필요합니다"))
    end
    sizes = parse.(Int, split(found[1]))
    if sizes != [gate_count, collector_count, temperature_count]
        throw(UnsupportedBlock(block.path, "전류표의 크기가 전압·온도 축과 맞지 않습니다"))
    end
    # 추출 자료 폴더 안의 CSV만 읽는다.
    folder = realpath(joinpath(netlist.folder, "data"))
    file = realpath(joinpath(netlist.folder, found[2]))
    if dirname(file) != folder
        throw(UnsupportedBlock(block.path, "전류표 파일이 자료 폴더 밖에 있습니다"))
    end
    flat = open(file) do io
        header = readline(io)
        if !startswith(header, "# 크기 [$(join(sizes, ' '))],")
            throw(UnsupportedBlock(block.path, "전류표 머리글과 넷리스트의 크기가 다릅니다"))
        end
        readdlm(io, ',', Float64; comments=false)
    end
    if size(flat) != (gate_count, collector_count * temperature_count) || !all(isfinite, flat)
        throw(UnsupportedBlock(block.path, "전류표의 행·열 수 또는 값이 잘못되었습니다"))
    end
    table = reshape(flat, gate_count, collector_count, temperature_count)
    return [[table[i, n, :] for n in axes(table, 2)] for i in axes(table, 1)]
end

function igbt_table_parameters(netlist, block)
    value(key) = physical_value(netlist, block, block.parameters[key]).value
    gate = vec(value("Vge_vec"))
    collector = vec(value("Vce_vec"))
    temperatures = vec(value("T_vec"))
    currents = igbt_current_table(netlist, block, length(gate), length(collector), length(temperatures))
    return Dict{String, Any}("type" => "n_channel_igbt", "parameterization" => "table",
        "table_gate_V" => gate, "table_collector_V" => collector, "table_temperatures_K" => temperatures,
        "table_current_A" => currents, "temperature_K" => value("Tdevice_3D"),
        "table_transit_time_s" => value("TT"), "gate_resistance_Ohm" => value("RG"),
        # 분기 전압과 전류를 함께 측정하면 V - v = 10⁻⁶ Ω × i이다.
        "capacitance_spec" => "input_table", "capacitance_series_Ohm" => 1e-6,
        "cap_collector_V" => vec(value("C_Vce_vec")),
        "Cies_table_F" => vec(value("C_ies_vec")), "Cres_table_F" => vec(value("C_res_vec")),
        "Coes_table_F" => vec(value("C_oes_vec")))
end

# 같은 라이브러리 경로에 상세형과 사건형의 매개변수가 모두 들어 있으므로 실제 부품 경로를 먼저 본다.
function event_igbt_parameters(netlist, block)
    keys = ["current_A" => "Ic_vec1", "voltage_V" => "Vce_vec1", "threshold_V" => "Vth",
        "off_conductance_S" => "Goff", "miller_resistance_Ohm" => "Rmiller", "turn_on_delay_s" => "t_on",
        "rise_time_s" => "t_rise", "turn_off_delay_s" => "t_off", "fall_time_s" => "t_fall",
        "measurement_voltage_V" => "v_meas"]
    for (_, key) in keys
        if !haskey(block.parameters, key)
            throw(UnsupportedBlock(block.path, "사건형 IGBT에 $key 값이 없습니다."))
        end
    end
    params = electrical_values(netlist, block, keys)
    params["current_A"] = vec(params["current_A"])
    params["voltage_V"] = vec(params["voltage_V"])
    params["type"] = "event_igbt"
    return params
end

function igbt_parameters(netlist, block)
    source = get(block.parameters, "#ssc", "")
    if source == "ee.semiconductors.igbt_event_based"
        return event_igbt_parameters(netlist, block)
    elseif startswith(source, "ee.semiconductors.igbt_event_based")
        throw(UnsupportedBlock(block.path, "열 단자가 있는 사건형 IGBT는 지원하지 않습니다."))
    end
    choice(key) = physical_value(netlist, block, block.parameters[key]).value
    model = choice("model_type")
    capacitance = choice("C_param")
    if model in (3, "lookuptable3D") && capacitance in (3, "tabulatedciss")
        return igbt_table_parameters(netlist, block)
    end
    if model ∉ (1, "equation") || capacitance ∉ (1, "fixedciss")
        throw(UnsupportedBlock(block.path, "지원하지 않는 IGBT 모델과 정전용량 조합입니다 ($model, $capacitance)"))
    end
    params = electrical_values(netlist, block, ["Ices_A" => "Ices", "Vces_V" => "Vces", "threshold_V" => "Vth",
        "Vce_sat_V" => "Vce_sat", "Ice_sat_A" => "Ice_sat", "Vge_sat_V" => "Vge_sat",
        "emission" => "ec", "early_voltage_V" => "VAF", "forward_beta" => "BF",
        "collector_resistance_Ohm" => "RC", "emitter_resistance_Ohm" => "RE", "gate_resistance_Ohm" => "RG",
        "measurement_temperature_K" => "Tmeas", "temperature_K" => "Tdevice", "transit_time_s" => "TF",
        "Cies_F" => "C_ies", "Cres_F" => "C_res", "Coes_F" => "C_oes"])
    params["type"] = "n_channel_igbt"
    # 식 방식에서 TF는 베이스 전하의 시정수다. 표 방식 전류의 시정수 TT와 구별한다.
    charge = choice("charge_linearity_param")
    if charge in (2, "nonlinear")
        params["gate_collector_charge"] = "nonlinear"
        params["oxide_capacitance_F"] = choice("C_OX")
        params["oxide_voltage_V"] = choice("V_C_OX")
    elseif charge ∉ (1, "constant")
        throw(UnsupportedBlock(block.path, "지원하지 않는 게이트 전하 방식입니다 ($charge)"))
    end
    temperature = choice("T_param")
    if temperature in (2, "IcesVce")
        params["temperature_dependence"] = "ices_vcesat"
        merge!(params, electrical_values(netlist, block, ["second_temperature_K" => "Tmeas2",
            "Ices2_A" => "Ices_T2", "Vce_sat2_V" => "Vce_sat_T2"]))
    elseif temperature ∉ (1, "none")
        throw(UnsupportedBlock(block.path, "지원하지 않는 IGBT 온도 방식입니다"))
    else
        params["rating_fit"] = "simscape"
    end
    return params
end

const ELECTRICAL_BLOCKS = Dict("ee_lib/Semiconductors & Converters/N-Channel IGBT" => igbt_parameters,
    "ee_lib/Electromechanical/Motor & Drive (System Level)" => motor_drive_parameters,
    "batteryecm_lib/Battery" => battery_parameters,
    "ee_lib/Electromechanical/Brushed Motors/DC Motor" => dc_motor_parameters,
    "ee_lib/Semiconductors & Converters/Gate Driver" => gate_driver_parameters,
    "ee_lib/Semiconductors & Converters/MOSFET (Ideal, Switching)" => ideal_mosfet_parameters)

# 고정 접합 용량과 역회복 시간이 주어진 두 점 지수 다이오드만 상세식으로 옮긴다.
# 다른 변형의 비활성 매개변수를 켜진 것으로 읽으면 안 된다.
function recovery_diode_parameters(netlist, block, warnings)
    source = get(block.parameters, "#ssc", "")
    if source != "ee.semiconductors.diode"
        return nothing
    end
    function choice(key)
        if !haskey(block.parameters, key)
            return nothing
        end
        return physical_value(netlist, block, block.parameters[key]).value
    end
    if choice("fidelity_level") != "includeChargeDyn"
        return nothing
    end
    if choice("ModelType") != "exponential" || choice("Q_param") != "peaktime" ||
            choice("C_param") ∉ (1, "fixed") || choice("prmExp") ∉ (1, "useTwo") ||
            choice("T_param") ∉ (1, false, "off") || choice("ZenerEnable") ∉ (0, false, "off") ||
            choice("N_series") != 1 || choice("N_parallel") != 1 ||
            choice("Tdevice") != choice("Tmeas")
        push!(warnings, "$(block.path) 전하 동특성의 이 설정은 아직 지원하지 않아 구간 선형으로 근사함")
        return nothing
    end
    keys = ["currents_A" => "I12", "voltages_V" => "V12", "series_resistance_Ohm" => "RS",
        "junction_capacitance_F" => "CJ", "forward_A" => "iF", "peak_A" => "iRM",
        "slope_A_s" => "didt", "recovery_s" => "trr"]
    for (_, key) in keys
        if !haskey(block.parameters, key)
            throw(UnsupportedBlock(block.path, "역회복 다이오드의 $key 값이 없습니다."))
        end
    end
    params = electrical_values(netlist, block, keys)
    params["currents_A"] = vec(params["currents_A"])
    params["voltages_V"] = vec(params["voltages_V"])
    params["type"] = "recovery_diode"
    return params
end
