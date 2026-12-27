# 표 기반 전지에서 열 포트와 선형 RC 망을 쓰는 경우를 등가회로로 표현한다.
const TABLE_BATTERY_LIBRARY = "batteryecm_lib/Battery (Table-Based)"

function table_battery_parameters(netlist, block)
    # 이 선택에서만 전하, 분극 전압, 발열의 식이 등가회로와 일치한다.
    for (key, value) in (("T_dependence", "yes"), ("thermal_port", "model"),
            ("prm_dir", "noCurrentDirectionality"), ("prm_leak", "disabled"),
            ("prm_fade", "disabled"), ("prm_age_resistance", "disabled"), ("prm_age_capacity", "disabled"))
        if battery_field(netlist, block, key).value != value
            throw(UnsupportedBlock(block.path, "표 기반 전지의 $key 선택을 옮길 수 없음"))
        end
    end
    for key in ("i", "v", "num_cycles")
        if battery_field(netlist, block, key).target != :off
            throw(UnsupportedBlock(block.path, "표 기반 전지의 $key 초기 조건을 옮길 수 없음"))
        end
    end

    # 원본 포트 순서에서 L2는 SOC 출력이다. 열 보존 포트 H는 R2에 있다.
    has_soc = equivalent_choice(netlist, block, "SOC_port", Dict("yes" => true, "no" => false))
    expected = has_soc ? ["L1", "L2", "R1", "R2"] : ["L1", "R1", "R2"]
    if first.(block.ports) != expected
        throw(UnsupportedBlock(block.path, "표 기반 전지의 SOC와 열 단자 배치가 다름"))
    end
    params = Dict{String, Any}("type" => "battery_equivalent_circuit", "ThermalModel" => "lumped",
        "ExposeMeasurements" => true, "CurrentDependence" => "disabled", "EntropicHeat" => false,
        "Hysteresis" => false, "SelfDischarge" => false)
    # 꺼진 자가 방전 가지에 예시용 저항 표의 온도 개수를 강제하지 않는다.
    params["SelfDischargeR"] = 7000.0
    params["ExtrapolationMethod"] = equivalent_choice(netlist, block, "extrapolation_option",
        Dict("nearest" => "nearest", "linear" => "linear"))
    count = equivalent_choice(netlist, block, "prm_dyn", Dict("rc1" => 1, "rc2" => 2, "rc3" => 3))
    params["RCPairs"] = count
    params["BatteryCapacity"] = battery_number(netlist, block, "AH") / 3600
    params["BatteryThermalMass"] = battery_number(netlist, block, "thermal_mass")
    params["T0"] = battery_number(netlist, block, "temperature")
    equivalent_initial!(params, netlist, block, "T0", "cell_temperature")
    initial = battery_field(netlist, block, "stateOfCharge")
    if initial.priority != "High"
        throw(UnsupportedBlock(block.path, "표 기반 전지의 초기 충전율 목표가 정해지지 않음"))
    end
    params["SOC0"] = battery_number(netlist, block, "stateOfCharge")
    params["SOCBreakpoints"] = battery_vector(netlist, block, "SOC_vec")
    params["TemperatureBreakpoints"] = battery_vector(netlist, block, "T_vec")
    rows = length(params["SOCBreakpoints"])
    columns = length(params["TemperatureBreakpoints"])
    table(key) = equivalent_table(netlist, block, key, rows, columns)
    params["OpenCircuitVoltage"] = table("V0_mat")
    params["R0"] = table("R0_mat")
    params["R"] = [table("R$(k)_mat") for k in 1:count]
    params["Tau"] = [table("tau$(k)_mat") for k in 1:count]
    return params
end

function table_battery_variable(name)
    if name == "batteryTemperature|K"
        return "cell_temperature|K"
    elseif name == "batteryCurrent|A"
        return "i|A"
    elseif name == "batteryVoltage|V"
        return "v|V"
    elseif startswith(name, "voltageDropRC")
        return replace(name, "voltageDropRC" => "vrc")
    end
    return name
end
