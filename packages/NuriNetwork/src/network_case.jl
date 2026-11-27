# TOML의 Simscape 매개변수 이름을 전기 부품 생성자의 키워드로 옮긴다.

const ELECTRICAL_COMPONENT_TYPES = (
    resistor=(Resistor, (R=:resistance_Ohm,)),
    capacitor=(Capacitor, (c=:capacitance_F, r=:series_resistance_Ohm, g=:parallel_conductance_S, vc=:initial_voltage_V)),
    inductor=(Inductor, (l=:inductance_H, r=:series_resistance_Ohm, g=:parallel_conductance_S, i_L=:initial_current_A)),
    dc_voltage_source=(DCVoltageSource, (v0=:voltage_V,)),
    ac_voltage_source=(ACVoltageSource, (amp=:amplitude_V, shift=:shift_deg, frequency=:frequency_Hz)),
    dc_current_source=(DCCurrentSource, (i0=:current_A,)),
    ac_current_source=(ACCurrentSource, (amp=:amplitude_A, shift=:shift_deg, frequency=:frequency_Hz)),
    controlled_voltage_source=(ControlledVoltageSource, (;)),
    controlled_current_source=(ControlledCurrentSource, (;)),
    voltage_sensor=(VoltageSensor, (;)),
    current_sensor=(CurrentSensor, (;)),
    diode=(nothing, (;)),
)

const DIODE_MODELS = (
    piecewise_linear=(PiecewiseLinearDiode, (Vf=:forward_voltage_V, Ron=:on_resistance_Ohm, Goff=:off_conductance_S)),
    ideal=(ideal_diode, (;)),
    exponential=(ExponentialDiode, (IS=:saturation_current_A, N=:emission_coefficient, T=:temperature_K, cutoff=:reverse_cutoff)),
)

function case_entry(entries, name, label)
    if name isa String && hasproperty(entries, Symbol(name))
        return getproperty(entries, Symbol(name))
    end
    throw(ArgumentError("unknown $label $name; available: $(join(keys(entries), ", "))"))
end

function validate_case_keys(params, allowed)
    for name in sort!(collect(keys(params)))
        if Symbol(name) ∉ allowed
            throw(ArgumentError("unknown parameter $name; available: $(join(allowed, ", "))"))
        end
    end
    return nothing
end

function electrical_component_from_params(params)
    kind = NuriSystem.required(params, "type")
    constructor, mapping = case_entry(ELECTRICAL_COMPONENT_TYPES, kind, "type")
    metadata = (:name, :type, :nodes)
    if kind == "diode"
        model = get(params, "model", "piecewise_linear")
        constructor, mapping = case_entry(DIODE_MODELS, model, "diode model")
        metadata = (metadata..., :model)
    end
    validate_case_keys(params, (metadata..., keys(mapping)...))
    keywords = Pair{Symbol, Any}[]
    for (key, keyword) in pairs(mapping)
        name = String(key)
        if haskey(params, name)
            push!(keywords, keyword => params[name])
        end
    end
    return constructor(; keywords...)
end

function electrical_network_from_params(params)
    validate_case_keys(params, (:name, :type, :component))
    block_name = NuriSystem.required(params, "name")
    network = PhysicalNetwork()
    for component_params in get(params, "component", [])
        name = get(component_params, "name", "?")
        try
            name = NuriSystem.required(component_params, "name")
            nodes = NuriSystem.required(component_params, "nodes")
            if !isa(nodes, AbstractVector)
                throw(ArgumentError("nodes must be an array"))
            end
            if !all(node -> node isa String, nodes)
                throw(ArgumentError("nodes must contain names"))
            end
            component = electrical_component_from_params(component_params)
            add_component!(network, name, component, nodes...)
        catch error
            if error isa ArgumentError
                throw(ArgumentError("block $block_name component $name: $(error.msg)"))
            end
            rethrow()
        end
    end
    return NetworkBlock(network)
end

function __init__()
    NuriSystem.register_block_type!("electrical_network", electrical_network_from_params)
end
