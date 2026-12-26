# 320a. 충전 전류가 양수인 2단자 전지. V = OCV(SOC, T) + I R₀ + v₁, τ₁ dv₁/dt = I R₁ − v₁.
# 일정 온도와 온도 무관만 다룬다. 열 포트가 있거나 초기 상태를 회로에서 풀어야 하면 거절한다.

const BEC_CHOICES = (
    "RCPairs" => "rc1",
    "ExtrapolationMethod" => "nearest",
    "CurrentDependence" => "Disabled",
    "CurrentDirectionality" => "Disabled",
    "SelfDischargeResistor" => "Disabled",
    "HysteresisModel" => "none",
    "ReversibleHeatModel" => "Disabled",
    "CyclingAgingMethod" => "disabled",
    "CycleCalculationMethod" => "EquivalentCycles",
    "CalendarAgeCapacity" => "Disabled",
    "CalendarAgeResistance" => "Disabled",
    "CalendarAgingMethod" => "equation",
    "StorageVariable" => "OCV",
)

# physical_value는 SI 배율을 계산하지만 물리 차원을 확인하지 않는다. 먼저 허용 단위를 확인한다.
function bec_field(netlist, block, key, units; target=:none)
    text = get(block.parameters, key, "")
    found = match(r" \[([^\[\]]+)\](?: \(specify (?:on|off), \w+\))?$", text)
    if isnothing(found) || found[1] ∉ units
        throw(UnsupportedBlock(block.path, "등가 회로 전지의 $key 값이 없거나 단위가 맞지 않음"))
    end
    field = battery_field(netlist, block, key)
    if field.target != target
        throw(UnsupportedBlock(block.path, "등가 회로 전지의 $key 초기 조건 지정이 맞지 않음"))
    end
    return field
end

function bec_number(netlist, block, key, units; target=:none)
    field = bec_field(netlist, block, key, units; target)
    if !isa(field.value, Float64) || !isfinite(field.value)
        throw(UnsupportedBlock(block.path, "등가 회로 전지의 $key 값이 유한한 수가 아님"))
    end
    if target == :on && field.priority != "High"
        throw(UnsupportedBlock(block.path, "$key 초기 조건은 우선순위가 High일 때만 옮김"))
    end
    return field.value
end

function bec_options(netlist, block)
    if first.(block.ports) != ["L1", "R1"]
        throw(UnsupportedBlock(block.path, "등가 회로 전지의 양극과 음극만 연결된 경우에만 옮김"))
    end
    thermal = bec_field(netlist, block, "ThermalModel", ("1",)).value
    if thermal ∉ ("ConstantTemperature", "TemperatureIndependent")
        throw(UnsupportedBlock(block.path, "등가 회로 전지의 열 모델을 옮길 수 없음"))
    end
    for (key, expected) in BEC_CHOICES
        if bec_field(netlist, block, key, ("1",)).value != expected
            throw(UnsupportedBlock(block.path, "등가 회로 전지는 $key 설정이 $expected 일 때만 옮김"))
        end
    end
    for (key, text) in block.parameters
        if key != "stateOfCharge" && occursin(r"\(specify\s+on\b", text)
            throw(UnsupportedBlock(block.path, "등가 회로 전지의 $key 초기 조건을 옮길 수 없음"))
        end
        if key != "ThermalModel" && occursin(r"= \w+ \([\w.]+\) \[", text) && !any(pair -> first(pair) == key, BEC_CHOICES)
            throw(UnsupportedBlock(block.path, "등가 회로 전지에 알 수 없는 선택 항목 $key"))
        end
    end
    if bec_number(netlist, block, "StorageTimeIntervals", ("d", "s")) != 0
        throw(UnsupportedBlock(block.path, "저장 이력이 있는 전지는 옮길 수 없음"))
    end
    if bec_number(netlist, block, "isExothermFaulted", ("1",); target=:off) != 0
        throw(UnsupportedBlock(block.path, "발열 고장 상태를 옮길 수 없음"))
    end
    return thermal == "ConstantTemperature"
end

function bec_axis(netlist, block, key; temperature=false)
    units = temperature ? ("K", "degC") : ("1", "%")
    data = bec_field(netlist, block, key, units).value
    if !isa(data, Matrix{Float64}) || minimum(size(data)) != 1 || length(data) < 2 || !all(isfinite, data)
        throw(UnsupportedBlock(block.path, "$key 축은 유한한 값이 두 개 이상인 행 또는 열 벡터여야 함"))
    end
    points = vec(data)
    if any(diff(points) .<= 0) || (temperature ? first(points) <= 0 : first(points) < 0 || last(points) > 1)
        throw(UnsupportedBlock(block.path, "$key 축의 범위 또는 정렬이 잘못됨"))
    end
    return points
end

# 온도 축이 있으면 SOC가 행, 온도가 열이다. 1차원 표는 행·열 벡터 모두 받는다.
function bec_table(netlist, block, key, units, soc, temperatures)
    values = bec_field(netlist, block, key, units).value
    if !isa(values, Matrix{Float64}) || !all(isfinite, values)
        throw(UnsupportedBlock(block.path, "$key 표를 유한한 수로 읽을 수 없음"))
    end
    if isempty(temperatures)
        if minimum(size(values)) != 1 || length(values) != length(soc)
            throw(UnsupportedBlock(block.path, "$key 표가 SOC 축 길이와 다른 벡터이거나 행렬임"))
        end
    elseif size(values) != (length(soc), length(temperatures))
        throw(UnsupportedBlock(block.path, "$key 표는 SOC × 온도 순서여야 함"))
    end
    if minimum(values) < 0 || (minimum(values) == 0 && !startswith(key, "OpenCircuitVoltage"))
        throw(UnsupportedBlock(block.path, "$key 표 값이 허용 범위를 벗어남"))
    end
    return case_value(values, Symbol(key))
end

function equivalent_circuit_parameters(netlist, block)
    thermal = bec_options(netlist, block)
    soc0 = bec_number(netlist, block, "stateOfCharge", ("1", "%"); target=:on)
    capacity_C = bec_number(netlist, block, "BatteryCapacity", ("A*hr", "hr*A", "mA*hr", "C"))
    if soc0 < 0 || soc0 > 1 || capacity_C <= 0
        throw(UnsupportedBlock(block.path, "등가 회로 전지의 초기 SOC 또는 용량이 허용 범위를 벗어남"))
    end
    # 개방 전압 표와 저항·시정수 표의 축은 서로 다를 수 있다.
    soc = bec_axis(netlist, block, "SOCBreakpoints")
    resistance_soc = bec_axis(netlist, block, "ResistanceSOCBreakpoints")
    temperatures = Float64[]
    resistance_temperatures = Float64[]
    params = Dict{String, Any}(
        "type" => "battery_equivalent_circuit",
        "ThermalModel" => (thermal ? "constant_temperature" : "temperature_independent"),
        "RCPairs" => 1, "CurrentDependence" => "disabled", "ExtrapolationMethod" => "nearest",
        "Hysteresis" => false, "SelfDischarge" => false, "EntropicHeat" => false,
        "SOCBreakpoints" => soc, "ResistanceSOCBreakpoints" => resistance_soc,
        "SOC0" => soc0, "BatteryCapacity" => case_value(capacity_C, :capacity_Ah),
    )
    if thermal
        temperatures = bec_axis(netlist, block, "TemperatureBreakpoints"; temperature=true)
        resistance_temperatures = bec_axis(netlist, block, "ResistanceTemperatureBreakpoints"; temperature=true)
        temperature_K = bec_number(netlist, block, "SimulationTemperature", ("K", "degC"))
        if temperature_K <= 0
            throw(UnsupportedBlock(block.path, "모의 온도가 절대 영도 이하임"))
        end
        params["TemperatureBreakpoints"] = temperatures
        params["ResistanceTemperatureBreakpoints"] = resistance_temperatures
        params["SimulationTemperature"] = temperature_K
        # 비활성 자가 방전도 생성자에서 표 크기를 확인한다. 고정 길이의 기본 표 대신 입력의 스칼라를 쓴다.
        params["SelfDischargeR"] = bec_number(netlist, block, "SelfDischargeR", ("Ohm", "kOhm"))
    end
    suffix = thermal ? "Thermal" : ""
    params["OpenCircuitVoltage"] = bec_table(netlist, block, "OpenCircuitVoltage" * suffix, ("V", "mV"), soc, temperatures)
    resistance(key, units) = bec_table(netlist, block, key * suffix, units, resistance_soc, resistance_temperatures)
    params["R0"] = resistance("R0", ("Ohm", "mOhm"))
    params["R"] = [resistance("R1", ("Ohm", "mOhm"))]
    params["Tau"] = [resistance("Tau1", ("s", "ms"))]
    return params
end
