# 전지의 보존 포트에 측정기를 추가하지 않고 Nuri 등가회로의 출력을 연결한다.
function equivalent_variables(params)
    names = ["stateOfCharge|1", "batteryTemperature|K", "charge|C"]
    for k in 1:params["RCPairs"]
        push!(names, "voltageDropRC$k|V")
    end
    append!(names, ["batteryCurrent|A", "batteryVoltage|V", "ocv|V", "power_dissipated|W",
        "reversibleHeat|W", "heatGenerationRate|W"])
    if params["ThermalModel"] == "lumped"
        append!(names, ["heatDissipationRate|W", "internalPowerStoredThermal|W"])
    end
    return names
end

function register_equivalent_outputs!(builder, component, network, first_output, columns)
    variables = equivalent_variables(component.params)
    if builder.netlist.blocks[component.path].library == TABLE_BATTERY_LIBRARY
        variables = table_battery_variable.(variables)
    end
    if length(variables) != length(component.shape.outputs)
        throw(UnsupportedBlock(component.path, "등가회로 측정값과 출력 수가 다름"))
    end
    relative_path = last(split(component.path, '/'; limit=2))
    for (index, entry) in enumerate(variables)
        variable = first(split(entry, '|'))
        source = ["$network:$(first_output + index)"]
        builder.outputs[(component.path, "measure.$variable")] = source
        column = "$relative_path|$entry"
        if column in columns
            builder.probes[column] = source
        end
    end
    return nothing
end

# 기존 넷리스트의 SimscapeProbe에는 대상과 변수 이름이 없다. 원본 블록의 BoundBlock과 Variables를 확인한
# 두 예제의 연결만 명시한다. 새 넷리스트에 기록된 연결은 모델이나 블록 이름을 바꾸어도 그대로 따른다.
function equivalent_probe_binding(block)
    target = get(block.parameters, "ProbeTarget", "")
    variables = get(block.parameters, "ProbeVariables", "")
    if haskey(block.parameters, "ProbeTarget") || haskey(block.parameters, "ProbeVariables")
        return target, split(variables, ','; keepempty=true)
    end
    if block.path == "CellDischargeCC/battery_sensors"
        return "CellDischargeCC/battery", ["batteryCurrent", "batteryTemperature", "batteryVoltage", "stateOfCharge"]
    elseif block.path == "CellDischargeCC/Probe"
        return "CellDischargeCC/battery", ["stateOfCharge"]
    elseif block.path == "ThermalModelWithEntropicHeat/Probe"
        return "ThermalModelWithEntropicHeat/Battery Equivalent Circuit", ["batteryCurrent", "batteryTemperature",
            "batteryVoltage", "power_dissipated", "reversibleHeat", "stateOfCharge"]
    end
    return "", String[]
end

function connect_equivalent_probes!(builder)
    for path in builder.netlist.order
        block = builder.netlist.blocks[path]
        if block.type != "SimscapeProbe"
            continue
        end
        target, variables = equivalent_probe_binding(block)
        if isempty(target) || target in builder.netlist.duplicates || path in builder.netlist.duplicates
            continue
        end
        for (index, variable) in enumerate(variables)
            source = get(builder.outputs, (target, "measure.$variable"), nothing)
            if isnothing(source)
                continue
            end
            # 등가회로 탐침의 손실 단위는 kW이고, Nuri 회로 출력과 Simscape 로그 열은 W다.
            if variable == "power_dissipated"
                name = "$(safe_name(builder, path)) $index kW"
                source = [converted_signal!(builder, name, only(source), 0.001, 0.0)]
            end
            builder.outputs[(path, index)] = source
        end
    end
    return nothing
end
