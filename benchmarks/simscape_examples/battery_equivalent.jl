# 전지 등가회로에서 실제로 선택된 축과 표만 읽는다.
# 원본의 숨은 매개변수에는 칸 수와 단위가 다른 예시 표가 남을 수 있다.

function equivalent_choice(netlist, block, key, choices)
    value = battery_field(netlist, block, key).value
    if !haskey(choices, value)
        throw(UnsupportedBlock(block.path, "전지 등가회로의 $key 설정을 지원하지 않음"))
    end
    return choices[value]
end

function equivalent_table(netlist, block, key, rows, columns)
    values = battery_field(netlist, block, key).value
    if !isa(values, Matrix{Float64}) || !all(isfinite, values)
        throw(UnsupportedBlock(block.path, "전지 표 $key 값이 유한한 행렬이 아님"))
    end
    if columns == 1 && minimum(size(values)) == 1 && length(values) == rows
        return vec(values)
    end
    if size(values) != (rows, columns)
        throw(UnsupportedBlock(block.path, "전지 표 $key 크기가 $rows × $columns 칸과 맞지 않음"))
    end
    # TOML은 행을 위에서부터 차례대로 쓴다.
    return [values[i, :] for i in axes(values, 1)]
end

function equivalent_initial!(params, netlist, block, name, key)
    setting = battery_field(netlist, block, key)
    if setting.target == :off
        return nothing
    end
    if setting.target != :on || setting.priority != "High"
        throw(UnsupportedBlock(block.path, "$key 초기 조건의 우선순위를 옮길 수 없음"))
    end
    params[name] = battery_number(netlist, block, key)
    return nothing
end

function equivalent_loss_tables!(params, netlist, block, suffix)
    params["ResistanceSOCBreakpoints"] = battery_vector(netlist, block, "ResistanceSOCBreakpoints")
    rows = length(params["ResistanceSOCBreakpoints"])
    columns = 1
    if !isempty(suffix)
        points = battery_vector(netlist, block, "ResistanceTemperatureBreakpoints")
        params["ResistanceTemperatureBreakpoints"] = points
        columns = length(points)
    end
    # I ≥ 0이면 충전 표를 쓴다. 방향 의존일 때 가려진 공통 표는 읽지 않는다.
    prefixes = params["CurrentDependence"] == "directional" ? ("Charge", "Discharge") : ("",)
    count = params["RCPairs"]
    for prefix in prefixes
        name = prefix * "R0"
        params[name] = equivalent_table(netlist, block, name * suffix, rows, columns)
        if count > 0
            for quantity in ("R", "Tau")
                name = prefix * quantity
                params[name] = [equivalent_table(netlist, block, name * string(i) * suffix,
                    rows, columns) for i in 1:count]
            end
        end
    end
    if params["CurrentDependence"] == "directional"
        # 생성자가 공통 표도 검사한다. 쓸 일이 없는 공통 표에는 축이 같은 충전 표를 넣는다.
        params["R0"] = params["ChargeR0"]
        if count > 0
            params["R"] = params["ChargeR"]
            params["Tau"] = params["ChargeTau"]
        end
    end
    if params["SelfDischarge"]
        if isempty(suffix)
            params["SelfDischargeR"] = battery_number(netlist, block, "SelfDischargeR")
        else
            params["SelfDischargeR"] = battery_vector(netlist, block, "SelfDischargeRThermal")
        end
    else
        # 꺼진 가지의 저항은 사용하지 않는다. 내장 예시 표의 온도 수를 강요하지 않는다.
        params["SelfDischargeR"] = 7000.0
    end
    return nothing
end

function equivalent_hysteresis!(params, netlist, block, suffix, rows, columns)
    if !params["Hysteresis"]
        return nothing
    end
    params["HysteresisMaxVoltage"] = equivalent_table(netlist, block,
        "MaximumHysteresisVoltage" * suffix, rows, columns)
    params["HysteresisInstVoltage"] = equivalent_table(netlist, block,
        "InstantaneousHysteresisVoltage" * suffix, rows, columns)
    rate = "HysteresisRate" * suffix
    if battery_field(netlist, block, rate).value isa Real
        params["HysteresisRate"] = battery_number(netlist, block, rate)
    else
        params["HysteresisRate"] = equivalent_table(netlist, block, rate, rows, columns)
    end
    equivalent_initial!(params, netlist, block, "h0", "hysteresisState")
    return nothing
end

function equivalent_circuit_parameters(netlist, block)
    for key in ("CyclingAgingMethod", "CalendarAgeResistance", "CalendarAgeCapacity")
        if battery_field(netlist, block, key).value ∉ ("disabled", "Disabled")
            throw(UnsupportedBlock(block.path, "노화가 있는 전지 등가회로는 지원하지 않음"))
        end
    end
    # 작동 중인 결함이나 초기화할 수 없는 전기 조건을 조용히 빼지 않는다.
    for key in ("batteryVoltage", "batteryCurrent", "isExothermFaulted", "reactionHeatRate", "reactionExtent")
        if haskey(block.parameters, key) && battery_field(netlist, block, key).target == :on
            throw(UnsupportedBlock(block.path, "전지의 $key 초기 조건을 옮길 수 없음"))
        end
    end
    modes = Dict("ConstantTemperature" => "constant_temperature",
        "TemperatureIndependent" => "temperature_independent", "LumpedThermalMass" => "lumped")
    choice(key, options) = equivalent_choice(netlist, block, key, options)
    thermal = choice("ThermalModel", modes)
    suffix = thermal == "temperature_independent" ? "" : "Thermal"
    params = Dict{String, Any}("type" => "battery_equivalent_circuit", "ThermalModel" => thermal)
    params["ExposeMeasurements"] = true
    params["RCPairs"] = choice("RCPairs", Dict("noDynamics" => 0, "rc1" => 1, "rc2" => 2, "rc3" => 3))
    params["CurrentDependence"] = choice("CurrentDependence",
        Dict("Disabled" => "disabled", "CurrentDirectionalityDependent" => "directional"))
    params["SelfDischarge"] = choice("SelfDischargeResistor", Dict("Disabled" => false, "Enabled" => true))
    params["Hysteresis"] = choice("HysteresisModel", Dict("none" => false, "oneStateModel" => true))
    params["ExtrapolationMethod"] = choice("ExtrapolationMethod", Dict("nearest" => "nearest", "linear" => "linear"))
    # physical_value는 전하량을 C로 읽는다. 등록된 케이스 입력의 용량 단위는 A·h다.
    params["BatteryCapacity"] = battery_number(netlist, block, "BatteryCapacity") / 3600
    params["SOCBreakpoints"] = battery_vector(netlist, block, "SOCBreakpoints")
    columns = 1
    if !isempty(suffix)
        params["TemperatureBreakpoints"] = battery_vector(netlist, block, "TemperatureBreakpoints")
        columns = length(params["TemperatureBreakpoints"])
    end
    rows = length(params["SOCBreakpoints"])
    params["OpenCircuitVoltage"] = equivalent_table(netlist, block, "OpenCircuitVoltage" * suffix, rows, columns)
    if thermal == "lumped"
        params["BatteryThermalMass"] = battery_number(netlist, block, "BatteryThermalMass")
        equivalent_initial!(params, netlist, block, "T0", "batteryTemperature")
        params["EntropicHeat"] = choice("ReversibleHeatModel",
            Dict{Any, Bool}("Disabled" => false, "Enabled" => true, 1 => false, 2 => true))
        if params["EntropicHeat"]
            params["EntropicCoefficient"] = battery_vector(netlist, block, "EntropicCoefficient")
        end
    elseif thermal == "constant_temperature"
        params["SimulationTemperature"] = battery_number(netlist, block, "SimulationTemperature")
    end
    equivalent_initial!(params, netlist, block, "SOC0", "stateOfCharge")
    equivalent_loss_tables!(params, netlist, block, suffix)
    equivalent_hysteresis!(params, netlist, block, suffix, rows, columns)
    return params
end
