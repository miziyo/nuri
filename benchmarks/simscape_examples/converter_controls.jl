# 물리 신호로 듀티비를 받는 평균값 초퍼와 이산 적분기 제한 PI 제어기.
const CHOPPER_LIBRARY = "ee_lib/Semiconductors & Converters/Converters/Average-Value Chopper"
const DISCRETE_PI_TITLE = "PI Controller with Integral Anti-Windup (Discrete or Continuous)"
const DISCRETE_PI_LIBRARY = "eeDiscretePi/" * DISCRETE_PI_TITLE

function control_power_roles(block, shape)
    # PC의 lib_electrical_converters_simscape.m에서 확인한 L1, L2, L3, R1, R2 순서.
    layout = Dict("L1" => (:input, 1), "L2" => (:node, 1), "L3" => (:node, 2),
        "R1" => (:node, 3), "R2" => (:node, 4))
    names = first.(block.ports)
    if length(shape.ports) != 4 || length(shape.inputs) != 1 || !allunique(names) || Set(names) != keys(layout)
        throw(UnsupportedBlock(block.path, "포트 수가 다름: 제어 입력과 전기 단자 네 개 필요"))
    end
    return [layout[name] for name in names]
end

function chopper_parameters(netlist, block)
    mode = circuit_number(netlist, block, "chopper_type")
    if !isinteger(mode) || mode < 1 || mode > 5
        throw(UnsupportedBlock(block.path, "매개변수 chopper_type은 1~5여야 함"))
    end
    classes = ("class_a", "class_b", "class_c", "class_d", "class_e")
    params = Dict{String, Any}("type" => "average_value_chopper", "chopper_class" => classes[Int(mode)])
    option = circuit_value(netlist, block, "efficiency_option").value
    if option in (1, "constant")
        params["efficiency"] = "constant"
        params["efficiency_percent"] = circuit_number(netlist, block, "efficiency_fixed")
    elseif option in (2, "tabulated")
        params["efficiency"] = "tabulated"
        for (key, name) in (("i_vec", "output_currents_A"), ("efficiency_vec", "efficiencies_percent"))
            table = circuit_value(netlist, block, key).value
            if !isa(table, Matrix{Float64}) || 1 ∉ size(table) || !all(isfinite, table)
                throw(UnsupportedBlock(block.path, "매개변수 $key 값이 유한한 벡터가 아님"))
            end
            params[name] = vec(table)
        end
    else
        throw(UnsupportedBlock(block.path, "매개변수 efficiency_option을 해석할 수 없음"))
    end
    return params
end

function controller_scalar(builder, block, key)
    value = parameter(builder, block, key)
    if !isa(value, Real) || isa(value, Bool) || !isfinite(value)
        throw(UnsupportedBlock(block.path, "매개변수 $key 값이 유한한 수가 아님"))
    end
    return Float64(value)
end

function discrete_pi_library!(builder, block, port)
    if block.library != DISCRETE_PI_LIBRARY || port != 1 || input_ports(builder, block.path) != [1, 2]
        throw(UnsupportedBlock(block.path, "PI 제어기의 입력과 출력을 확인할 수 없음"))
    end
    name = safe_name(builder, block.path)
    period_s = controller_scalar(builder, block, "Ts")
    lower = controller_scalar(builder, block, "A")
    upper = controller_scalar(builder, block, "B")
    initial = controller_scalar(builder, block, "x0")
    if period_s <= 0 || lower >= upper || initial < lower || initial > upper
        throw(UnsupportedBlock(block.path, "이산 PI의 표본 주기, 제한 범위 또는 초깃값을 확인해야 함"))
    end
    gain = controller_scalar(builder, block, "Kp")
    integral_rate = controller_scalar(builder, block, "Ki")
    builder.outputs[(block.path, port)] = ["$name:1"]
    error = only(source_signal(builder, block.path, 1))
    reset = only(source_signal(builder, block.path, 2))
    # 같은 표본의 오차와 리셋 신호를 한 번만 읽는다.
    held = signal_block!(builder, "$name error", "discrete_state_space", [error];
        D=[[1.0]], sample_time=period_s)
    clear = signal_block!(builder, "$name reset", "discrete_state_space", [reset];
        D=[[1.0]], sample_time=period_s)
    before = signal_block!(builder, "$name memory", "discrete_state_space", ["$name state:1"];
        A=[[0.0]], B=[[1.0]], C=[[1.0]], D=[[0.0]], x0=[initial], sample_time=period_s)
    start = signal_block!(builder, "$name start", "ps_switch", [constant_signal!(builder, initial), clear, before];
        Threshold=0.5, ZeroCross=false)
    increment = signal_block!(builder, "$name increment", "gain", [held]; k=integral_rate * period_s)
    total = signal_block!(builder, "$name total", "sum", [start, increment]; signs=[1, 1])
    state = signal_block!(builder, "$name state", "saturation", [total];
        lower_limit=lower, upper_limit=upper, ZeroCross=false)
    proportional = signal_block!(builder, "$name proportional", "gain", [held]; k=gain)
    demand = signal_block!(builder, "$name demand", "sum", [state, proportional]; signs=[1, 1])
    signal_block!(builder, name, "saturation", [demand]; lower_limit=lower, upper_limit=upper, ZeroCross=false)
    return nothing
end
