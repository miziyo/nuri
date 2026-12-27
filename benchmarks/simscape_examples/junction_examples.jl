# 일정한 접합 용량이 있는 다이오드와 발광 다이오드를 같은 등가 회로로 옮긴다.
const EMITTER_LIBRARY = "ee_lib/Sensors & Transducers/Light-Emitting Diode"
const EE_DIODE_LIBRARY = "ee_lib/Semiconductors & Converters/Diode"
const PWL_VOLTAGE_LIBRARY = "ee_lib/Additional Components/SPICE Sources/Piecewise Linear Voltage Source"
const PWL_CURRENT_LIBRARY = "ee_lib/Additional Components/SPICE Sources/Piecewise Linear Current Source"
const THREE_WINDING_LIBRARY = "ee_lib/Passive/Transformers/Three-Winding Mutual Inductor"

function circuit_value(netlist, block, key)
    if !haskey(block.parameters, key)
        throw(UnsupportedBlock(block.path, "매개변수 $key 없음"))
    end
    return physical_value(netlist, block, block.parameters[key])
end

function circuit_number(netlist, block, key; positive=false, nonnegative=false)
    value = circuit_value(netlist, block, key).value
    if !isa(value, Real) || isa(value, Bool) || !isfinite(value)
        throw(UnsupportedBlock(block.path, "매개변수 $key 값이 유한한 실수가 아님"))
    end
    if positive && value <= 0
        throw(UnsupportedBlock(block.path, "매개변수 $key 값이 양수가 아님"))
    end
    if nonnegative && value < 0
        throw(UnsupportedBlock(block.path, "매개변수 $key 값이 음수임"))
    end
    return Float64(value)
end

# 초기 목표를 끈 경우 저장된 수치를 초기값으로 쓰지 않는다.
function circuit_initial(netlist, block, key)
    if !haskey(block.parameters, key)
        return 0.0
    end
    data = circuit_value(netlist, block, key)
    if data.target != :on
        return 0.0
    end
    return circuit_number(netlist, block, key)
end

function fixed_junction(netlist, block)
    if block.library ∉ (EMITTER_LIBRARY, EE_DIODE_LIBRARY)
        return false
    end
    function value(key)
        if !haskey(block.parameters, key)
            return nothing
        end
        return physical_value(netlist, block, block.parameters[key]).value
    end
    if value("prmExp") != 2 || value("C_param") != 1 || value("T_param") != 1
        return false
    end
    if isnothing(value("Tmeas")) || value("Tdevice") != value("Tmeas")
        return false
    end
    if block.library == EMITTER_LIBRARY
        return true
    end
    if value("ModelType") != "exponential" || value("ZenerEnable") != 0
        return false
    end
    if value("fidelity_level") != "includeChargeDyn" || value("Q_param") ∉ (false, "off")
        return false
    end
    return value("N_series") == 1 && value("N_parallel") == 1
end

# I = Is (exp(Vj / (N k T / q)) - 1). 광출력에는 접합의 전도 전류만 쓴다.
function junction_data(netlist, block, warnings)
    params = Dict{String, Any}()
    params["IS"] = circuit_number(netlist, block, "IS"; positive=true)
    params["N"] = circuit_number(netlist, block, "ec"; positive=true)
    temperature_K = circuit_number(netlist, block, "Tmeas"; positive=true)
    for key in ("v", "i", "Qj")
        if haskey(block.parameters, key) && circuit_value(netlist, block, key).target == :on
            push!(warnings, "$(block.path) 초기 목표 $key 값은 접합의 초기 전압으로 옮기지 못함")
        end
    end
    if block.library == EMITTER_LIBRARY
        params["type"] = "light_emitting_diode"
        params["parameterization"] = "is_n"
        params["Tm"] = temperature_K
        params["optical_power_per_current"] = circuit_number(netlist, block, "Gain"; nonnegative=true)
        params["RS"] = 0.0
    else
        params["type"] = "diode"
        params["model"] = "exponential"
        params["T"] = temperature_K
    end
    return params
end

# 원래 부품 이름과 마디를 덮어쓰지 않도록 새 이름을 고른다.
function circuit_extra_name(builder, network, base)
    occupied = Set{String}()
    for block in values(builder.netlist.blocks)
        push!(occupied, safe_name(builder, block.path))
        for port in block.ports
            push!(occupied, last(port))
        end
    end
    for item in builder.components[network]
        push!(occupied, item["name"])
        union!(occupied, item["nodes"])
    end
    name = base
    index = 1
    while name in occupied
        index += 1
        name = "$base $index"
    end
    return name
end

# Vpn = Vj + Rs (I + Cj dVj/dt). 접합과 용량은 병렬, 외부 저항은 직렬이다.
function add_junction_parasitics!(builder, network, component, entry)
    netlist = builder.netlist
    block = get(netlist.blocks, component.path, nothing)
    if isnothing(block) || !fixed_junction(netlist, block)
        return nothing
    end
    resistance_Ohm = circuit_number(netlist, block, "RS"; nonnegative=true)
    capacitance_F = circuit_number(netlist, block, "CJ"; nonnegative=true)
    voltage_V = circuit_initial(netlist, block, "v_capacitor")
    if capacitance_F == 0 && voltage_V != 0
        throw(UnsupportedBlock(block.path, "접합 용량이 0인데 초기 전압을 지정함"))
    end
    plus, minus = entry["nodes"]
    name = entry["name"]
    if resistance_Ohm > 0
        junction = circuit_extra_name(builder, network, "$name (junction)")
        series_name = circuit_extra_name(builder, network, "$name R")
        resistor = Dict{String, Any}("type" => "resistor", "name" => series_name,
            "nodes" => [plus, junction], "R" => resistance_Ohm)
        push!(builder.components[network], resistor)
        entry["nodes"] = [junction, minus]
    end
    if capacitance_F > 0
        shunt_name = circuit_extra_name(builder, network, "$name C")
        capacitor = Dict{String, Any}("type" => "capacitor", "name" => shunt_name,
            "nodes" => copy(entry["nodes"]), "r" => 0.0, "c" => capacitance_F, "vc" => voltage_V)
        push!(builder.components[network], capacitor)
    end
    return nothing
end

function circuit_samples(netlist, block, key)
    data = circuit_value(netlist, block, key).value
    is_column_or_row = data isa AbstractMatrix && 1 in size(data)
    if !isa(data, AbstractVector) && !is_column_or_row
        throw(UnsupportedBlock(block.path, "매개변수 $key 값은 행 또는 열 벡터여야 함"))
    end
    if !all(value -> value isa Real && !isa(value, Bool) && isfinite(value), data)
        throw(UnsupportedBlock(block.path, "매개변수 $key 값이 유한하지 않음"))
    end
    return Float64.(vec(data))
end

function pwl_source(netlist, block)
    require_choices(netlist, block, ["INTERP" => 1, "EXTRAP" => 1])
    times_s = circuit_samples(netlist, block, "TIMElist")
    is_voltage = block.library == PWL_VOLTAGE_LIBRARY
    samples = circuit_samples(netlist, block, is_voltage ? "VOLTlist" : "CURRlist")
    if length(times_s) < 2 || length(times_s) != length(samples) || any(diff(times_s) .<= 0)
        throw(UnsupportedBlock(block.path, "시각과 값은 길이가 같은 2점 이상의 표이고 시각이 증가해야 함"))
    end
    if is_voltage
        return Dict{String, Any}("type" => "piecewise_linear_voltage_source", "t" => times_s, "v" => samples)
    end
    # Simscape의 이 전류원은 p → n, Nuri 파형 전류원은 n → p를 양으로 둔다.
    return Dict{String, Any}("type" => "piecewise_linear_current_source", "t" => times_s, "i" => -samples)
end

function add_source_leakage!(builder, network, component, entry)
    block = get(builder.netlist.blocks, component.path, nothing)
    if isnothing(block) || block.library != PWL_CURRENT_LIBRARY || !haskey(block.parameters, "Gmin_param")
        return nothing
    end
    mode = circuit_value(builder.netlist, block, "Gmin_param").value
    if mode == "no"
        return nothing
    end
    if mode != "yes"
        throw(UnsupportedBlock(block.path, "Gmin_param = $mode 선택은 아직 옮기지 못함"))
    end
    # Simscape의 i_gmin = 10⁻¹² (Vp - Vn) A. 401개 시각의 전압과 전류로 대조했다.
    name = circuit_extra_name(builder, network, entry["name"] * " Gmin")
    resistor = Dict{String, Any}("type" => "resistor", "name" => name,
        "nodes" => copy(entry["nodes"]), "R" => 1e12)
    push!(builder.components[network], resistor)
    return nothing
end

function three_winding_parameters(netlist, block)
    require_choices(netlist, block, ["perfectCoupling" => false])
    inductances_H = [circuit_number(netlist, block, key; positive=true) for key in ("L1", "L2", "L3")]
    couplings = [circuit_number(netlist, block, key) for key in ("K12", "K13", "K23")]
    currents_A = [circuit_initial(netlist, block, key) for key in ("i1", "i2", "i3")]
    # Mij = Kij √(Li Lj). 정규화한 인덕턴스 행렬도 양의 정부호여야 한다.
    k12, k13, k23 = couplings
    determinant = 1 + 2 * k12 * k13 * k23 - k12^2 - k13^2 - k23^2
    if any(abs.(couplings) .>= 1) || determinant <= 0
        throw(UnsupportedBlock(block.path, "세 권선의 인덕턴스 행렬이 양의 정부호가 아님"))
    end
    return Dict{String, Any}("type" => "three_winding_mutual_inductor",
        "L" => inductances_H, "K" => couplings, "i0" => currents_A)
end
