# 단자 세 개, 고정 용량, 측정 온도에서 동작하는 MOSFET만 다룬다.
const FIXED_MOSFET_LIBRARIES = ("ee_lib/Semiconductors & Converters/N-Channel MOSFET",
    "ee_lib/Semiconductors & Converters/P-Channel MOSFET")

function fixed_mosfet_model(netlist, block)
    if block.library ∉ FIXED_MOSFET_LIBRARIES
        return nothing
    end
    function option(key)
        if !haskey(block.parameters, key)
            return nothing
        end
        return circuit_value(netlist, block, key).value
    end
    if option("paramTerminal") != "three" || option("C_param") ∉ (1, "fixedciss")
        return nothing
    end
    if option("Di_param") != "exponential" || option("IsDiode") != 0 || option("Cj0Diode") != 0
        return nothing
    end
    for key in ("LeadRs", "LeadRd", "LS", "LD", "LG")
        if option(key) != 0
            return nothing
        end
    end
    if isnothing(option("LeadRg"))
        return nothing
    end
    temperature_K = option("Tmeas")
    if isnothing(temperature_K)
        return nothing
    end
    if option("parameterization") in (1, "datasheet")
        if option("prmDatasheet") == 1 && option("TdeviceDatasheet") == temperature_K
            return "datasheet"
        end
    elseif option("parameterization") == 2
        if option("prmEquCoeff") == 1 && option("TdeviceEquCoeff") == temperature_K
            return "equation"
        end
    end
    return nothing
end

# Cgs = Ciss - Crss, Cgd = Crss, Cds = max(Coss - Crss, 0)로 Nuri가 나눈다.
function fixed_mosfet_parameters!(params, netlist, block, model)
    params["parameterization"] = model
    params["Tm"] = circuit_number(netlist, block, "Tmeas"; positive=true)
    params["Vth"] = circuit_number(netlist, block, "Vth")
    params["RD"] = circuit_number(netlist, block, "RD"; nonnegative=true)
    params["RS"] = circuit_number(netlist, block, "RS"; nonnegative=true)
    params["Ciss"] = circuit_number(netlist, block, "C_iss"; nonnegative=true)
    params["Crss"] = circuit_number(netlist, block, "C_rss"; nonnegative=true)
    params["Coss"] = circuit_number(netlist, block, "C_oss"; nonnegative=true)
    if params["Ciss"] < params["Crss"]
        throw(UnsupportedBlock(block.path, "입력 용량이 역전달 용량보다 작음"))
    end
    if model == "datasheet"
        params["Rds_on"] = circuit_number(netlist, block, "Rds"; positive=true)
        params["Id"] = circuit_number(netlist, block, "Id")
        params["Vgs"] = circuit_number(netlist, block, "Vgs")
        if params["Rds_on"] <= params["RD"] + params["RS"]
            throw(UnsupportedBlock(block.path, "켜짐 저항이 단자 저항의 합보다 크지 않음"))
        end
    else
        params["K"] = circuit_number(netlist, block, "Beta"; positive=true)
        params["lambda"] = circuit_number(netlist, block, "lam"; nonnegative=true)
    end
    return params
end

# 내부 접합의 R·C를 분리해 게이트의 전환 전류가 각 단자 저항으로 흐르게 한다.
function lead_node!(builder, network, name, node, terminal, resistance_Ohm)
    if resistance_Ohm == 0
        return node
    end
    internal = circuit_extra_name(builder, network, "$name ($terminal)")
    label = circuit_extra_name(builder, network, "$name R$(first(terminal))")
    resistor = Dict{String, Any}("type" => "resistor", "name" => label,
        "nodes" => [node, internal], "R" => resistance_Ohm)
    push!(builder.components[network], resistor)
    return internal
end

# 전환 순간 Vg − Vs = Vcgs + 10⁻⁶ Igs, Vg − Vd = Vcgd를 독립 회로식으로 확인했다.
function add_mosfet_capacitance!(builder, network, label, plus, minus, capacitance_F, resistance_Ohm)
    if capacitance_F > 0
        name = circuit_extra_name(builder, network, label)
        capacitor = Dict{String, Any}("type" => "capacitor", "name" => name,
            "nodes" => [plus, minus], "r" => resistance_Ohm, "c" => capacitance_F)
        push!(builder.components[network], capacitor)
    end
    return nothing
end

function add_mosfet_terminals!(builder, network, component, entry)
    netlist = builder.netlist
    block = get(netlist.blocks, component.path, nothing)
    if isnothing(block) || isnothing(fixed_mosfet_model(netlist, block))
        return nothing
    end
    name = entry["name"]
    terminals = entry["nodes"]
    if length(terminals) != 3
        throw(UnsupportedBlock(block.path, "MOSFET의 전기 단자 세 개를 찾지 못함"))
    end
    gate_resistance_Ohm = circuit_number(netlist, block, "LeadRg"; nonnegative=true)
    gate = lead_node!(builder, network, name, terminals[1], "gate", gate_resistance_Ohm)
    drain = lead_node!(builder, network, name, terminals[2], "drain", entry["RD"])
    source = lead_node!(builder, network, name, terminals[3], "source", entry["RS"])
    entry["nodes"] = [gate, drain, source]
    # Rds와 Vgs는 단자에서 잰 값이다. 이제 저항은 바깥에 있으므로 채널 값으로 환산한다.
    if entry["parameterization"] == "datasheet"
        entry["Rds_on"] -= entry["RD"] + entry["RS"]
        entry["Vgs"] -= entry["Id"] * entry["RS"]
    end
    entry["RD"] = 0.0
    entry["RS"] = 0.0
    gate_drain_F = entry["Crss"]
    gate_source_F = entry["Ciss"] - gate_drain_F
    drain_source_F = max(0.0, entry["Coss"] - gate_drain_F)
    add_mosfet_capacitance!(builder, network, "$name Cgs", gate, source, gate_source_F, 1e-6)
    add_mosfet_capacitance!(builder, network, "$name Cgd", gate, drain, gate_drain_F, 0.0)
    add_mosfet_capacitance!(builder, network, "$name Cds", drain, source, drain_source_F, 0.0)
    entry["Ciss"] = 0.0
    entry["Crss"] = 0.0
    entry["Coss"] = 0.0
    return nothing
end
