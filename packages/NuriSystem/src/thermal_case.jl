# 부품별 필수 키를 연결 문맥과 함께 검사해 케이스 오류 위치를 알려 준다.

function required_thermal(params, key, block_name, component_name)
    if !haskey(params, key)
        throw(ArgumentError("block $block_name component $component_name missing key $key"))
    end
    return params[key]
end

function thermal_component_from_params(params, block_name, component_name)
    kind = required_thermal(params, "type", block_name, component_name)
    if kind == "resistor"
        resistance_K_W = required_thermal(params, "R", block_name, component_name)
        return ThermalResistor(resistance_K_W)
    elseif kind == "radiation"
        area_m2 = required_thermal(params, "A", block_name, component_name)
        emissivity = required_thermal(params, "emissivity", block_name, component_name)
        return ThermalRadiation(area_m2, emissivity)
    elseif kind == "capacitor"
        capacity_J_K = required_thermal(params, "C", block_name, component_name)
        temperature_K = required_thermal(params, "T0", block_name, component_name)
        return ThermalCapacitor(capacity_J_K, temperature_K)
    elseif kind == "heat_source"
        heat_flow_W = required_thermal(params, "Q", block_name, component_name)
        return HeatSource(heat_flow_W)
    elseif kind == "controlled_heat_source"
        return ControlledHeatSource()
    elseif kind == "fixed_temperature"
        temperature_K = required_thermal(params, "T", block_name, component_name)
        return FixedTemperature(temperature_K)
    elseif kind == "controlled_temperature"
        return ControlledTemperature()
    end
    throw(ArgumentError("block $block_name component $component_name unknown type $kind"))
end

function thermal_network_from_params(params)
    block_name = required(params, "name")
    network = ThermalNetwork()
    components = required_thermal(params, "component", block_name, "?")
    for component_params in components
        component_name = get(component_params, "name", "?")
        required_thermal(component_params, "name", block_name, component_name)
        try
            component = thermal_component_from_params(component_params, block_name, component_name)
            nodes = required_thermal(component_params, "nodes", block_name, component_name)
            if !isa(nodes, AbstractVector)
                throw(ArgumentError("nodes must be an array"))
            end
            if !all(node -> node isa String, nodes)
                throw(ArgumentError("nodes must contain names"))
            end
            add_component!(network, component_name, component, nodes...)
        catch exception
            if exception isa ArgumentError
                throw(ArgumentError("block $block_name component $component_name: $(exception.msg)"))
            end
            rethrow()
        end
    end
    # TOML의 두 출력 목록은 API의 등록 순서와 같은 단일 포트 목록이 된다.
    for node in get(params, "temperature_outputs", String[])
        add_temperature_output!(network, node)
    end
    for component_name in get(params, "heat_flow_outputs", String[])
        add_heat_flow_output!(network, component_name)
    end
    return ThermalNetworkBlock(network)
end
