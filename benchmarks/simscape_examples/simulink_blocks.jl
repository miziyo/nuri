# Simulink 블록을 Nuri 신호 블록으로 옮긴다. 가상 블록 (하위 시스템, Mux, Goto, ...)은 펼쳐 없앤다.

"Simulink 블록의 입력 자리 (경로, 포트)로 들어오는 신호들. 벡터면 여러 개다."
function source_signal(builder, path, port)
    source = get(builder.netlist.sources, (path, port), nothing)
    if isnothing(source)
        # 이어지지 않은 입력과 모델 바깥 입력은 Simulink에서 0이다.
        push!(builder.warnings, "$path: 이어지지 않은 입력 $(port)을 0으로 둠")
        return [constant_signal!(builder, 0.0)]
    end
    return simulink_signal(builder, source...)
end

function port_block(netlist, subsystem, type, port)
    for path in netlist.order
        block = netlist.blocks[path]
        if block.type == type && parent_path(path) == subsystem && get(block.parameters, "Port", "1") == string(port)
            return block
        end
    end
    return nothing
end

# 출발 자리를 실제 블록의 출력으로 푼다. 가상 블록이면 그 앞을 따라간다.
function resolve_virtual(builder, path, port)
    netlist = builder.netlist
    if path in netlist.duplicates
        throw(UnsupportedBlock(path, "이름이 같은 블록이 둘 이상"))
    end
    block = get(netlist.blocks, path, nothing)
    # 변형 하위 시스템은 켜진 하위 시스템의 같은 번호 출력을 내보낸다.
    active = get(netlist.settings, "변형 하위 시스템 $path", nothing)
    if active !== nothing
        return resolve_virtual(builder, chopprefix(active, "활성 = "), port)
    end
    if !isnothing(block) && block.type == "Integrator" && port == 2 && is_on(block, "ShowStatePort")
        # 적분기의 상태 출력은 같은 상태를 내보낸다. 되먹임에서 적분기를 두 번 만들지 않는다.
        return (:block, path, 1)
    end
    outport = port_block(netlist, path, "Outport", port)
    if outport !== nothing && (isnothing(block) || isempty(block.library) || !haskey(SIMULINK_LIBRARY, title(block)))
        return (:follow, outport.path, 1)
    elseif isnothing(block)
        throw(UnsupportedBlock(path, "블록을 찾지 못함"))
    elseif block.type in ("Inport", "InportShadow")
        parent = parent_path(path)
        variant = haskey(netlist.settings, "변형 하위 시스템 $(parent_path(parent))")
        target = variant ? parent_path(parent) : parent
        input = parse(Int, get(block.parameters, "Port", "1"))
        if is_on(block, "IsBusElementPort")
            source = named_bus_input(builder, target, input, block.parameters["Element"])
            if !isnothing(source)
                return (:follow, source.path, 1)
            end
        end
        return (:follow, target, input)
    elseif !isnothing(delayed_uniform_source(netlist, block))
        return (:block, path, port)
    elseif block.type in ("RateTransition", "DataTypeConversion", "SignalConversion", "SignalSpecification", "Probe") ||
            title(block) == "Data Type Conversion Inherited"
        return (:follow, path, 1)
    elseif block.type == "From"
        tag = block.parameters["GotoTag"]
        gotos = [candidate for candidate in values(netlist.blocks)
            if candidate.type == "Goto" && candidate.parameters["GotoTag"] == tag]
        local_goto = findfirst(candidate -> parent_path(candidate.path) == parent_path(path), gotos)
        if isempty(gotos)
            throw(UnsupportedBlock(path, "Goto $(tag)를 찾지 못함"))
        end
        return (:follow, gotos[something(local_goto, 1)].path, 1)
    end
    return (:block, path, port)
end

input_ports(builder, path) = sort!([port for (target, port) in keys(builder.netlist.sources) if target == path])

function simulink_signal(builder, path, port)
    kind, path, port = resolve_virtual(builder, path, port)
    if kind == :follow
        return source_signal(builder, path, port)
    end
    block = builder.netlist.blocks[path]
    if block.type in ("Mux", "Concatenate", "BusCreator")
        return reduce(vcat, [source_signal(builder, path, input) for input in input_ports(builder, path)])
    elseif block.type == "BusSelector"
        return simulink_signal(builder, bus_element_source(builder, path, port)...)
    elseif block.type == "Demux"
        signals = source_signal(builder, path, 1)
        outputs = parameter(builder, block, "Outputs")
        sizes = outputs isa Matrix ? Int.(vec(outputs)) : fill(length(signals) ÷ Int(outputs), Int(outputs))
        first_index = sum(sizes[1:port-1]; init=0)
        return signals[first_index+1:first_index+sizes[port]]
    elseif block.type == "Selector"
        indices = parameter(builder, block, "Indices")
        return source_signal(builder, path, 1)[Int.(indices isa Matrix ? vec(indices) : [indices])]
    end
    return signal_outputs(builder, path, port)
end

# 신호의 폭. 되먹임 고리를 만나면 1로 본다.
function signal_width(builder, path, port, visited=Set{Tuple{String, Int}}())
    source = get(builder.netlist.sources, (path, port), nothing)
    if isnothing(source)
        return 1
    end
    return output_width(builder, source..., visited)
end

# 되먹임 고리에서 이미 세는 중인 신호는 1로 본다. 고리 밖에서 오는 신호가 폭을 정한다.
function output_width(builder, path, port, visiting)
    if (path, port) in visiting
        return 1
    end
    push!(visiting, (path, port))
    width = traced_width(builder, path, port, visiting)
    delete!(visiting, (path, port))
    return width
end

function traced_width(builder, path, port, visited)
    kind, path, port = resolve_virtual(builder, path, port)
    if kind == :follow
        return signal_width(builder, path, port, visited)
    elseif haskey(builder.outputs, (path, port))
        return length(builder.outputs[(path, port)])
    end
    block = builder.netlist.blocks[path]
    if block.type in ("Mux", "Concatenate", "BusCreator")
        return sum(input -> signal_width(builder, path, input, visited), input_ports(builder, path))
    elseif block.type == "BusSelector"
        return output_width(builder, bus_element_source(builder, path, port)..., visited)
    elseif block.type == "Demux"
        outputs = parameter(builder, block, "Outputs")
        return outputs isa Matrix ? Int(vec(outputs)[port]) : max(1, signal_width(builder, path, 1, visited) ÷ Int(outputs))
    elseif block.type == "Selector"
        return length(parameter(builder, block, "Indices"))
    elseif block.type in ("FromFile", "FromWorkspace")
        return table_width(builder, block)
    elseif block.type == "Constant"
        return length(parameter(builder, block, "Value"))
    elseif is_output_converter(block)
        driver = get(builder.drivers, last(only(block.ports)), nothing)
        return isnothing(driver) ? 1 : physical_width(builder, driver)
    elseif single_input_sum(block)
        return 1
    elseif block.type in ELEMENTWISE_TYPES || title(block) in ("Compare To Constant", "Compare To Zero")
        width = maximum(input -> signal_width(builder, path, input, visited), input_ports(builder, path))
        # 처음값이나 이득이 벡터면 스칼라 입력도 벡터가 된다.
        return haskey(ARRAY_PARAMETERS, block.type) ?
            max(width, length(parameter(builder, block, ARRAY_PARAMETERS[block.type]))) : width
    end
    return 1
end

function physical_width(builder, driver)
    if haskey(builder.vectors, driver)
        return builder.vectors[driver]
    elseif haskey(builder.outputs, driver)
        return length(builder.outputs[driver])
    end
    block = builder.netlist.blocks[first(driver)]
    if title(block) == "PS Constant"
        return length(physical_parameter(builder, block, "constant"))
    end
    return is_input_converter(block) ? signal_width(builder, block.path, 1) : 1
end

const ELEMENTWISE_TYPES = ("Quantizer", "Gain", "Sum", "Product", "Saturate", "Switch", "Abs", "Bias", "MinMax", "Lookup_n-D", "LookupNDDirect", "Math",
    "Trigonometry", "UnaryMinus", "Signum", "RelationalOperator", "Logic", "Rounding", "Polyval", "MultiPortSwitch",
    "Integrator", "TransferFcn", "UnitDelay", "Memory", "ZeroOrderHold", "RateLimiter", "DeadZone", "Derivative", "Delay")

element(value::Real, index) = value
element(value::Matrix, index) = length(value) == 1 ? only(value) : value[index]

# 이름이 `name i`인 블록의 출력 자리를 먼저 정하고 원소마다 `build(i, name, inputs)`를 부른다.
function elementwise!(build, builder, block, port)
    path = block.path
    name = safe_name(builder, path)
    ports = input_ports(builder, path)
    width = isempty(ports) ? 1 : maximum(input -> signal_width(builder, path, input), ports)
    if block.type in ("FromFile", "FromWorkspace")
        width = table_width(builder, block)
    elseif haskey(ARRAY_PARAMETERS, block.type)
        width = max(width, length(parameter(builder, block, ARRAY_PARAMETERS[block.type])))
    end
    builder.outputs[(path, port)] = ["$name $i:1" for i in 1:width]
    inputs = [source_signal(builder, path, input) for input in ports]
    for i in 1:width
        build(i, "$name $i", [length(signals) == 1 ? signals[1] : signals[i] for signals in inputs])
    end
    return nothing
end

const ARRAY_PARAMETERS = Dict("Constant" => "Value", "Gain" => "Gain", "Step" => "FinalValue",
    "Integrator" => "InitialCondition")

const TIME_SIGNAL = "simulation time"

function time_signal!(builder)
    if !any(block -> block["name"] == TIME_SIGNAL, builder.blocks)
        add_block!(builder, TIME_SIGNAL, "ramp"; slope=1.0, start_time=0.0, initial_output=0.0, ZeroCross=false)
    end
    return "$TIME_SIGNAL:1"
end

function constant_signal!(builder, value)
    name = "constant $value"
    if !any(block -> block["name"] == name, builder.blocks)
        add_block!(builder, name, "constant"; value)
    end
    return "$name:1"
end

# 참이면 1, 거짓이면 0인 비교. ps_switch는 문턱과 같은 값을 위쪽으로 본다. 그래서 >와 <=는 부호를 바꿔 견준다.
# 신호가 문턱의 값으로 뛰어 머물 때 두 쪽의 답이 다르다.
function comparison!(builder, name, operator, from, limit)
    one, zero_value = constant_signal!(builder, 1.0), constant_signal!(builder, 0.0)
    if operator in (">", "<=")
        from = signal_block!(builder, "$name negated", "gain", [from]; k=-1.0)
        limit = -limit
    end
    if operator in (">=", "<=")
        return signal_block!(builder, name, "ps_switch", [one, from, zero_value]; Threshold=limit)
    elseif operator in ("<", ">")
        return signal_block!(builder, name, "ps_switch", [zero_value, from, one]; Threshold=limit)
    end
    throw(UnsupportedBlock(name, "비교 연산 $operator"))
end

is_on(block, key) = get(block.parameters, key, "off") == "on"

# 표본마다 균등 분포의 값을 하나 만든다. 초기값은 블록마다 독립적이다.
# Simulink에서 31비트 시드의 위아래 15비트 묶음이 서로 바뀌며 가운데 비트는 남는다.
function uniform_samples(seed, low, high, count)
    state = (seed % 32768) * 65536 + (seed ÷ 32768 % 2) * 32768 + seed ÷ 65536
    if iszero(state)
        state = 1144108930
    elseif state == 2147483647
        state = 2147483646
    end
    values = Vector{Float64}(undef, count)
    for i in eachindex(values)
        state = mod(16807 * state, 2147483647)
        values[i] = low + (high - low) * (state / 2147483647)
    end
    return values
end

# 한 회로를 푸는 동안 주기가 되풀이되지 않게 마지막 시각의 표본까지 만든다.
function uniform_source!(builder, block, port, value)
    seed = value("Seed")
    low = value("Minimum")
    high = value("Maximum")
    interval = sample_time(block, value)
    if !isa(seed, Real) || !isinteger(seed) || seed < 0 || seed > 2147483647
        throw(UnsupportedBlock(block.path, "균등분포 난수는 0부터 2147483647까지의 정수 시드 하나가 필요합니다"))
    end
    if !isa(low, Real) || !isa(high, Real) || !isfinite(high - low) || high <= low || !isfinite(interval)
        throw(UnsupportedBlock(block.path, "균등분포 난수에는 유한한 표본 간격과 범위가 필요합니다"))
    end
    netlist = builder.netlist
    setting(key, fallback) = try_value(get(netlist.settings, key, fallback), netlist.workspace, netlist.folder)
    start = setting("StartTime", "0")
    stop = setting("StopTime", "")
    if !isa(start, Real) || !iszero(start) || !isa(stop, Real) || !isfinite(stop) || stop <= 0
        throw(UnsupportedBlock(block.path, "시작 시각이 0이고 종료 시각이 유한한 양수인 예제만 지원합니다"))
    end
    samples = stop / interval
    if samples >= 100
        throw(UnsupportedBlock(block.path, "균등분포 난수 표본이 100개를 넘습니다"))
    end
    count = min(100, ceil(Int, samples) + 1)
    values = uniform_samples(Int64(seed), low, high, count)
    name = single_output!(builder, block, port)
    return signal_block!(builder, name, "repeating_sequence", String[]; durations=fill(interval, count),
        y_start=values, y_end=values)
end

# 입력 포트 하나의 Sum은 벡터를 한 값으로 모은다. 두 포트 이상은 같은 원소끼리 계산한다.
function single_input_sum(block)
    if block.type != "Sum" || get(block.parameters, "CollapseMode", "") != "All dimensions"
        return false
    end
    operation = replace(strip(get(block.parameters, "Inputs", "")), "|" => "")
    return operation in ("1", "+", "-")
end

function sum_elements!(builder, block, port)
    if input_ports(builder, block.path) != [1]
        throw(UnsupportedBlock(block.path, "한 입력의 합 블록에 포트 1만 필요합니다"))
    end
    # 되먹임이 들어와도 한 개의 출력을 참조할 수 있도록 먼저 정한다.
    name = safe_name(builder, block.path) * " 1"
    builder.outputs[(block.path, port)] = ["$name:1"]
    inputs = source_signal(builder, block.path, 1)
    sign = only(sum_signs(block.parameters["Inputs"]))
    signal_block!(builder, name, "sum", inputs; signs=fill(sign, length(inputs)))
    return nothing
end

function simulink_block!(builder, block, port)
    path = block.path
    if !isempty(block.library)
        build = get(SIMULINK_LIBRARY, title(block), nothing)
        if isnothing(build)
            throw(UnsupportedBlock(path, "옮기지 않은 라이브러리 블록 $(block.library)"))
        end
        return build(builder, block, port)
    end
    if haskey(block.parameters, "#function")
        return matlab_function!(builder, block, port)
    end
    value(key) = parameter(builder, block, key)
    if block.type == "RateTransition"
        return delayed_uniform!(builder, block, port)
    end
    if block.type == "UniformRandomNumber"
        return uniform_source!(builder, block, port, value)
    end
    build = get(SIMULINK_BLOCKS, block.type, nothing)
    if isnothing(build)
        throw(UnsupportedBlock(path, "옮기지 않은 Simulink 블록 $(block.type)"))
    end
    if single_input_sum(block)
        return sum_elements!(builder, block, port)
    end
    if block.type == "ZeroOrderHold" && sampled_quantizer!(builder, block, port, value)
        return nothing
    end
    elementwise!(builder, block, port) do i, name, inputs
        build(builder, block, name, inputs, key -> element(value(key), i))
    end
    return nothing
end

# MATLAB Function 블록은 아는 것만 손으로 옮긴다.
# 되돌림이 있는 온도 조절기: 표본 시각마다 방 온도가 min_temp보다 낮으면 켜고 max_temp보다 높으면 끈다. 전원이 0이면 끈다.
function matlab_function!(builder, block, port)
    if drive_limit_function!(builder, block)
        return nothing
    end
    if block.parameters["#function"] != "function heat = thermostat(power, Troom, max_temp, min_temp)"
        throw(UnsupportedBlock(block.path, "옮기지 않은 MATLAB 함수"))
    end
    name = safe_name(builder, block.path)
    power, room = only(source_signal(builder, block.path, 1)), only(source_signal(builder, block.path, 2))
    cooling = signal_block!(builder, "$name sample", "discrete_state_space", [room]; D=[[-1.0]],
        sample_time=parse(Float64, block.parameters["SampleTime"]))
    limit(key) = -builder.netlist.workspace[key]
    heating = signal_block!(builder, "$name relay", "relay", [cooling]; on_threshold=limit("min_temp"),
        off_threshold=limit("max_temp"))
    builder.outputs[(block.path, port)] = [signal_block!(builder, name, "product", [heating, power]; inputs=2)]
    return nothing
end

# 손으로 바꾸는 스위치. 위치가 기록되지 않은 옛 자료만 첫째 입력으로 둔다.
function manual_switch_block!(builder, block, name, inputs, value)
    # Simulink에서 CurrentSetting 1은 첫째, 0은 둘째 입력이다.
    setting = get(block.parameters, "CurrentSetting", nothing)
    if isnothing(setting)
        push!(builder.warnings, "$(block.path): 스위치의 위치를 첫째 입력으로 봄")
        index = 1
    elseif setting == "1"
        index = 1
    elseif setting == "0"
        index = 2
    else
        throw(UnsupportedBlock(block.path, "수동 스위치의 위치가 0이나 1이 아닙니다"))
    end
    return signal_block!(builder, name, "gain", [inputs[index]]; k=1.0)
end

function sum_signs(text)
    text = replace(strip(text), "|" => "")
    return all(in("+-"), text) ? [sign == '+' ? 1 : -1 for sign in text] : fill(1, parse(Int, text))
end

function product_block!(builder, block, name, inputs, value)
    text = strip(block.parameters["Inputs"])
    operators = all(in("*/"), text) ? collect(text) : fill('*', parse(Int, text))
    if get(block.parameters, "Multiplication", "") == "Matrix(*)"
        throw(UnsupportedBlock(block.path, "행렬 곱"))
    end
    factors = inputs[operators.=='*']
    divisors = inputs[operators.=='/']
    numerator = isempty(factors) ? constant_signal!(builder, 1.0) : factors[1]
    if isempty(divisors)
        return signal_block!(builder, name, "product", factors; inputs=length(factors))
    elseif length(factors) > 1
        numerator = signal_block!(builder, "$name numerator", "product", factors; inputs=length(factors))
    end
    denominator = divisors[1]
    if length(divisors) > 1
        denominator = signal_block!(builder, "$name denominator", "product", divisors; inputs=length(divisors))
    end
    return signal_block!(builder, name, "divide", [numerator, denominator])
end

# 전달 함수 b(s)/a(s)를 제어 가능 표준형 상태 공간으로 옮긴다.
function transfer_function_block!(builder, block, name, inputs, value)
    A, B, C, D = transfer_function_matrices(builder, block)
    if isempty(A)
        return signal_block!(builder, name, "gain", inputs; k=D)
    end
    return signal_block!(builder, name, "state_space", inputs; A=A, B=B, C=C, D=D)
end

# 전달 함수의 분자와 분모 (높은 차수부터)를 제어 표준형의 상태 공간 행렬로 바꾼다.
function transfer_function_matrices(builder, block)
    row(key) = (found = parameter(builder, block, key); found isa Matrix ? vec(found) : [found])
    denominator, numerator = row("Denominator"), row("Numerator")
    order = length(denominator) - 1
    leading = denominator[1]
    a = denominator[2:end] ./ leading
    b = [zeros(order + 1 - length(numerator)); numerator] ./ leading
    if order == 0
        return Vector{Float64}[], Float64[], Float64[], b[1]
    end
    A = [zeros(order - 1) Matrix(1.0I, order - 1, order - 1); -reverse(a)']
    return [A[i, :] for i in 1:order], [zeros(order - 1); 1.0], reverse(b[2:end] .- b[1] .* a), b[1]
end

function sample_time(block, value)
    found = value("SampleTime")
    if !isa(found, Real) || found <= 0
        throw(UnsupportedBlock(block.path, "표본 시각이 $(block.parameters["SampleTime"])인 이산 블록"))
    end
    return found
end

function discrete_transfer_function_block!(builder, block, name, inputs, value)
    if block.parameters["ExternalReset"] != "None" || any(!iszero, value("InitialStates"))
        throw(UnsupportedBlock(block.path, "되돌림이나 처음 상태가 있는 이산 전달 함수"))
    end
    A, B, C, D = transfer_function_matrices(builder, block)
    states = isempty(A) ? (;) : (A=A, B=[[b] for b in B], C=[C])
    return signal_block!(builder, name, "discrete_state_space", inputs; states..., D=[[D]], sample_time=sample_time(block, value))
end

# 되돌림이 있는 계전기 (Relay).
function relay_block!(builder, block, name, inputs, value)
    return signal_block!(builder, name, "relay", inputs; on_threshold=value("OnSwitchValue"), off_threshold=value("OffSwitchValue"),
        on_value=value("OnOutputValue"), off_value=value("OffOutputValue"))
end

function step_block!(builder, block, name, inputs, value)
    return signal_block!(builder, name, "step", inputs; t_step=value("Time"), before=value("InitialValue"),
        after=value("FinalValue"), zero_crossing=true)
end

# 표본 시각이 있는 사인파와 표본 기준 (Sample based) 신호는 옮기지 않는다.
function sine_block!(builder, block, name, inputs, value)
    if block.parameters["SineType"] != "Time based"
        throw(UnsupportedBlock(block.path, "표본 기준 사인파"))
    end
    interval = haskey(block.parameters, "SampleTime") ? parameter(builder, block, "SampleTime") : 0.0
    if !isa(interval, Real) || !isfinite(interval) || (interval < 0 && interval != -1)
        throw(UnsupportedBlock(block.path, "사인파의 표본 간격을 읽을 수 없습니다"))
    end
    # 양의 표본 간격에서는 y(t) = A sin(ω k Δt + φ) + b 를 다음 표본까지 유지한다.
    wave_name = interval > 0 ? "$name continuous" : name
    wave = signal_block!(builder, wave_name, "sine_wave", String[]; amplitude=value("Amplitude"), bias=value("Bias"),
        frequency_angular=value("Frequency"), phase=value("Phase"))
    if interval > 0
        return signal_block!(builder, name, "discrete_state_space", [wave]; D=[[1.0]],
            sample_time=interval, record_current_sample=true)
    end
    return wave
end

function pulse_block!(builder, block, name, inputs, value)
    period, width = value("Period"), value("PulseWidth") / 100
    if block.parameters["PulseType"] != "Time based"
        sample = value("SampleTime")
        period, width = period * sample, value("PulseWidth") / value("Period")
    end
    delay = value("PhaseDelay") * (block.parameters["PulseType"] == "Time based" ? 1 : value("SampleTime"))
    amplitude = value("Amplitude")
    return signal_block!(builder, name, "repeating_sequence", String[]; offset=delay, y_init=0.0,
        durations=[period * width, period * (1 - width)], y_start=[amplitude, 0.0], y_end=[amplitude, 0.0])
end

function minmax_block!(builder, block, name, inputs, value)
    type = block.parameters["Function"]
    if length(inputs) == 1
        return signal_block!(builder, name, "gain", inputs; k=1.0)
    end
    from = inputs[1]
    for i in 2:length(inputs)
        from = signal_block!(builder, i == length(inputs) ? name : "$name part$i", type, [from, inputs[i]])
    end
    return from
end

function switch_block!(builder, block, name, inputs, value)
    threshold = contains(block.parameters["Criteria"], "~= 0") ? 0.5 : value("Threshold")
    return signal_block!(builder, name, "ps_switch", inputs; Threshold=threshold)
end

function lookup_block!(builder, block, name, inputs, value)
    dimensions = Int(parameter(builder, block, "NumberOfTableDimensions"))
    if dimensions > 2
        throw(UnsupportedBlock(block.path, "$(dimensions)차원 표"))
    end
    table = parameter(builder, block, "Table")
    if dimensions == 1 && length(table) == 1
        # 점이 하나인 표는 상수다.
        return signal_block!(builder, name, "constant", []; value=Float64(first(table)))
    elseif get(block.parameters, "InterpMethod", "Linear point-slope") == "Flat"
        throw(UnsupportedBlock(block.path, "계단 보간 표"))
    end
    grids = [vec(parameter(builder, block, "BreakpointsForDimension$i")) for i in 1:dimensions]
    extrapolation = get(block.parameters, "ExtrapMethod", "Linear") == "Clip" ? "nearest" : "linear"
    if dimensions == 1
        return signal_block!(builder, name, "ps_lookup_table_1d", inputs; x=grids[1], f=vec(table),
            extrap_method=extrapolation)
    end
    return signal_block!(builder, name, "ps_lookup_table_2d", inputs; x1=grids[1], x2=grids[2],
        f=[table[row, :] for row in axes(table, 1)], extrap_method=extrapolation)
end

# 입력을 0부터 세는 칸 번호로 읽는 표. 번호는 정수로 들어온다.
function direct_lookup_block!(builder, block, name, inputs, value)
    if Int(parameter(builder, block, "NumberOfTableDimensions")) != 1 || is_on(block, "TableIsInput")
        throw(UnsupportedBlock(block.path, "1차원이 아닌 Direct Lookup Table"))
    end
    table = vec(parameter(builder, block, "Table"))
    return signal_block!(builder, name, "ps_lookup_table_1d", inputs; x=collect(0.0:length(table)-1), f=table,
        extrap_method="nearest")
end

# 기억이 없는 양자화기 Q 바로 뒤의 홀드는 Q(u(tₖ))를 유지한다. 홀드 시각
# 사이의 양자화 경계를 찾지 않아도 되도록 이 출력에서만 Q와 홀드의 순서를 바꾼다.
function sampled_quantizer!(builder, block, port, value)
    source = get(builder.netlist.sources, (block.path, 1), nothing)
    if isnothing(source) || last(source) != 1
        return false
    end
    quantizer = get(builder.netlist.blocks, first(source), nothing)
    if isnothing(quantizer) || quantizer.type != "Quantizer" || !isempty(quantizer.library)
        return false
    end
    if quantizer.path in builder.netlist.duplicates || input_ports(builder, quantizer.path) != [1]
        return false
    end
    if get(quantizer.parameters, "SampleTime", "-1") != "-1"
        return false
    end
    period = sample_time(block, value)
    name = safe_name(builder, block.path)
    width = signal_width(builder, quantizer.path, 1)
    builder.outputs[(block.path, port)] = ["$name $i:1" for i in 1:width]
    inputs = source_signal(builder, quantizer.path, 1)
    for i in 1:width
        held = signal_block!(builder, "$name $i sample", "discrete_state_space", [inputs[i]];
            D=[[1.0]], sample_time=period, record_current_sample=true)
        quantizer_block!(builder, quantizer, "$name $i", [held], nothing; sampled=true)
    end
    return true
end

# y = q round(u/q). 절반은 0에서 먼 쪽으로 반올림한다.
# 1/q를 미리 곱하면 반올림 경계가 달라질 수 있으므로 나눗셈을 유지한다.
function quantizer_block!(builder, block, name, inputs, value; sampled=false)
    interval = parameter(builder, block, "QuantizationInterval")
    if !isa(interval, Real) || !isfinite(interval) || interval <= 0
        throw(UnsupportedBlock(block.path, "양자화 간격은 양의 유한한 상수 하나여야 합니다"))
    end
    if length(inputs) != 1
        throw(UnsupportedBlock(block.path, "양자화에는 신호 입력 하나가 필요합니다"))
    end
    input = only(inputs)
    if !sampled && haskey(block.parameters, "SampleTime")
        period = parameter(builder, block, "SampleTime")
        if !isa(period, Real) || !isfinite(period) || (period < 0 && period != -1)
            throw(UnsupportedBlock(block.path, "양자화기의 표본 간격을 읽을 수 없습니다"))
        end
        if period > 0
            input = signal_block!(builder, "$name sample", "discrete_state_space", [input];
                D=[[1.0]], sample_time=period, record_current_sample=true)
            sampled = true
        end
    end
    step = constant_signal!(builder, interval)
    scaled = signal_block!(builder, "$name scaled", "divide", [input, step])
    level = signal_block!(builder, "$name level", "round", [scaled]; zero_crossing=!sampled)
    return signal_block!(builder, name, "gain", [level]; k=interval)
end

function math_block!(builder, block, name, inputs, value)
    names = Dict("exp" => "exp", "log" => "log", "10^u" => "pow10", "log10" => "log10", "square" => "square",
        "magnitude^2" => "square", "reciprocal" => "reciprocal", "sqrt" => "sqrt", "sin" => "sin", "cos" => "cos",
        "tanh" => "tanh")
    operator = get(block.parameters, "Operator", get(block.parameters, "Function", ""))
    if !haskey(names, operator)
        throw(UnsupportedBlock(block.path, "수학 함수 $operator"))
    end
    return signal_block!(builder, name, "math_function", inputs; fcn_choice=names[operator])
end

# NOR(x₁, …, xₙ) = 1 − maxᵢ |sign(xᵢ)|. 음수도 0이 아니면 참이다.
function nor_signal!(builder, name, inputs)
    if isempty(inputs)
        throw(UnsupportedBlock(name, "NOR 입력이 없음"))
    end
    active = nothing
    for (index, input) in enumerate(inputs)
        polarity = signal_block!(builder, "$name sign $index", "sign", [input])
        bit = signal_block!(builder, "$name bit $index", "abs", [polarity])
        if isnothing(active)
            active = bit
        else
            active = signal_block!(builder, "$name any $index", "max", [active, bit])
        end
    end
    high = constant_signal!(builder, 1.0)
    return signal_block!(builder, name, "sum", [high, active]; signs=[1, -1])
end

function logic_block!(builder, block, name, inputs, value)
    operator = block.parameters["Operator"]
    if operator == "NOT"
        return signal_block!(builder, name, "sum", [constant_signal!(builder, 1.0); inputs]; signs=[1, -1])
    elseif operator == "NOR"
        return nor_signal!(builder, name, inputs)
    elseif operator ∉ ("AND", "OR")
        throw(UnsupportedBlock(block.path, "논리 연산 $operator"))
    end
    type = operator == "AND" ? "min" : "max"
    from = inputs[1]
    for i in 2:length(inputs)
        from = signal_block!(builder, i == length(inputs) ? name : "$name part$i", type, [from, inputs[i]])
    end
    return from
end

function relational_block!(builder, block, name, inputs, value)
    difference = signal_block!(builder, "$name difference", "sum", inputs; signs=[1, -1])
    return comparison!(builder, name, block.parameters["Operator"], difference, 0.0)
end

function integrator_block!(builder, block, name, inputs, value)
    reset = block.parameters["ExternalReset"]
    if reset ∉ ("none", "rising") || block.parameters["InitialConditionSource"] != "internal"
        throw(UnsupportedBlock(block.path, "지원하지 않는 되돌림 방식이나 바깥 처음값이 있는 적분기"))
    end
    limits = is_on(block, "LimitOutput") ?
        (saturation_spec="Both", xu=value("UpperSaturationLimit"), xl=value("LowerSaturationLimit")) : (;)
    if reset == "rising"
        return signal_block!(builder, name, "integrator", inputs; x0=value("InitialCondition"),
            reset_method="Rising", limits...)
    end
    return signal_block!(builder, name, "integrator", inputs; x0=value("InitialCondition"), limits...)
end

function state_space_block!(builder, block, name, inputs, value)
    matrices = [matrix_value(parameter(builder, block, key)) for key in ("A", "B", "C", "D")]
    initial = vec(matrix_value(parameter(builder, block, "InitialCondition")))
    return state_space_sum!(builder, name, inputs, matrices..., initial)
end

matrix_value(value) = value isa Matrix ? value : fill(Float64(value), 1, 1)

# 입력이 여러 개인 상태 공간은 입력마다 하나씩 만들어 더한다. 처음 상태는 첫째 것에만 준다.
function state_space_sum!(builder, name, inputs, A, B, C, D, initial)
    order = size(A, 1)
    if length(initial) == 1
        initial = fill(initial[1], order)
    elseif size(C, 1) != 1 || size(B, 2) != length(inputs)
        throw(UnsupportedBlock(name, "출력이 여러 개인 상태 공간"))
    end
    rows = [A[i, :] for i in 1:order]
    parts = [signal_block!(builder, length(inputs) == 1 ? name : "$name part$i", "state_space", [input]; A=rows, B=B[:, i],
        C=vec(C), D=D[1, i], x0=i == 1 ? initial : zeros(order)) for (i, input) in enumerate(inputs)]
    return length(inputs) == 1 ? parts[1] : signal_block!(builder, name, "sum", parts; signs=fill(1, length(parts)))
end

function polyval_block!(builder, block, name, inputs, value)
    # 호너 방식으로 곱과 더하기를 잇는다.
    coefficients = vec(parameter(builder, block, "Coefs"))
    from = constant_signal!(builder, coefficients[1])
    for i in 2:length(coefficients)
        product = signal_block!(builder, "$name product$i", "product", [from, inputs[1]]; inputs=2)
        from = signal_block!(builder, i == length(coefficients) ? name : "$name part$i", "bias", [product]; bias=coefficients[i])
    end
    return from
end

# 시각과 값의 표를 시간 신호로 만든다.
# 같은 시각에 값이 둘이면 그 순간에 값이 뛴다. 뛰는 만큼을 계단 블록으로 나누고 나머지를 이어진 표로 만든다.
function time_table!(builder, name, times, values, extrapolation)
    keep = [i == 1 || times[i] > times[i-1] for i in eachindex(times)]
    jumps = [keep[i] ? 0.0 : values[i] - values[i-1] for i in eachindex(times)]
    smooth = values .- cumsum(jumps)
    steps = findall(!=(0), jumps)
    table = isempty(steps) ? name : "$name table"
    from = signal_block!(builder, table, "ps_lookup_table_1d", [time_signal!(builder)]; x=times[keep], f=smooth[keep],
        extrap_method=extrapolation)
    if isempty(steps)
        return from
    end
    inputs = [signal_block!(builder, "$name step $k", "step", []; t_step=times[k], before=0.0, after=jumps[k],
        zero_crossing=true) for k in steps]
    return signal_block!(builder, name, "sum", [from; inputs]; signs=ones(Int, length(inputs) + 1))
end

# 시각을 뺀 열의 수.
function table_width(builder, block)
    sizes = size(read_table(joinpath(builder.netlist.folder, last(only(block.tables)))))
    return (block.type == "FromFile" ? minimum(sizes) : sizes[2]) - 1
end

function table_signal_block!(builder, block, name, inputs, value)
    file = joinpath(builder.netlist.folder, last(only(block.tables)))
    data = read_table(file)
    if block.type == "FromFile" && size(data, 1) < size(data, 2)
        data = permutedims(data)
    end
    return time_table!(builder, name, data[:, 1], data[:, table_column(name, data)], "linear")
end

table_column(name, data) = size(data, 2) == 2 ? 2 : parse(Int, last(split(name, ' '))) + 1

# Signal Editor는 고른 시나리오의 표를 시각에 따라 내보낸다. 끝난 뒤의 값 (Extrapolation)은 끝 구간의 직선이다.
function signal_editor!(builder, block, port)
    scenario = block.parameters["ActiveScenario"]
    file = last(only(filter(entry -> startswith(first(entry), "$(scenario)_$port"), block.tables)))
    data = read_table(joinpath(builder.netlist.folder, file))
    builder.outputs[(block.path, port)] =
        [time_table!(builder, safe_name(builder, "$(block.path) $port"), data[:, 1], data[:, 2], "linear")]
    return nothing
end

# 앞 입력이 색인이다. 색인이 데이터 포트의 번호와 같으면 그 입력을, 맞는 것이 없으면 마지막 입력을 내보낸다.
function multiport_switch_block!(builder, block, name, inputs, value)
    if get(block.parameters, "DataPortForDefault", "Last data port") != "Last data port"
        throw(UnsupportedBlock(block.path, "따로 둔 기본 입력이 있는 MultiPortSwitch"))
    end
    count = length(inputs) - 1
    order = block.parameters["DataPortOrder"]
    indices = order == "Zero-based contiguous" ? (0:count-1) : order == "One-based contiguous" ? (1:count) :
        parse.(Float64, split(strip(block.parameters["DataPortIndices"], ['{', '}', ' ']), ','))
    from = fallback = inputs[end]
    part(k, side) = "$name $side$k"
    for (k, port) in enumerate(sortperm(collect(indices)))
        from = signal_block!(builder, part(k, "from"), "ps_switch", [inputs[port+1], inputs[1], from]; Threshold=indices[port] - 0.5)
        last_index = k == count || !any(==(indices[port] + 1), indices)
        if last_index
            from = signal_block!(builder, part(k, "after"), "ps_switch", [fallback, inputs[1], from]; Threshold=indices[port] + 0.5)
        end
    end
    return signal_block!(builder, name, "gain", [from]; k=1.0)
end

"""
    expression_block!(builder, block, name, inputs, value)

Fcn 블록의 식을 읽어 신호 블록으로 옮긴다. 더하기, 빼기, 곱하기, 나누기, 거듭제곱, 비교와 `abs`를 안다. `==`은 값이
띄엄띄엄 바뀌는 신호 (기어 번호)를 고르는 데 쓰므로 1e-6 안에서 같은 것으로 본다.
"""
function expression_block!(builder, block, name, inputs, value)
    text = strip(block.parameters["Expr"])
    single = match(r"^u\s*(>|>=|<|<=)\s*([\d.eE+-]+)$", text)
    if single !== nothing
        return comparison!(builder, name, single[1], only(inputs), parse(Float64, single[2]))
    end
    signals = source_signal(builder, block.path, 1)
    counter = Ref(0)
    result = expression_signal!(builder, block, Meta.parse(text), signals, () -> "$name part$(counter[] += 1)")
    if result isa Real
        return signal_block!(builder, name, "constant", String[]; value=result)
    end
    return signal_block!(builder, name, "gain", [result]; k=1.0)
end

# 식의 값: 수이면 `Float64`, 신호이면 그 이름.
function expression_signal!(builder, block, expression, signals, next_name)
    recurse(part) = expression_signal!(builder, block, part, signals, next_name)
    as_signal(part) = part isa Real ? constant_signal!(builder, part) : part
    if expression isa Real
        return Float64(expression)
    elseif expression === :u
        return only(signals)
    elseif expression isa Symbol
        value = try_value(string(expression), block_names(builder.netlist, block.path), builder.netlist.folder;
            builder.netlist.workspace)
        if !isa(value, Real)
            throw(UnsupportedBlock(block.path, "Fcn 식의 이름 $expression"))
        end
        return Float64(value)
    elseif !isa(expression, Expr) || expression.head != :call
        throw(UnsupportedBlock(block.path, "Fcn 식 $(block.parameters["Expr"])"))
    end
    operator = expression.args[1]
    if operator === :u
        return signals[expression.args[2]]
    end
    operands = recurse.(expression.args[2:end])
    if all(operand -> operand isa Real, operands)
        return Float64(getfield(Base, operator)(operands...))
    elseif operator in (:+, :-)
        signs = operator === :+ ? fill(1, length(operands)) : length(operands) == 1 ? [-1] : [1, -1]
        return signal_block!(builder, next_name(), "sum", as_signal.(operands); signs)
    elseif operator === :*
        return signal_block!(builder, next_name(), "product", as_signal.(operands); inputs=length(operands))
    elseif operator === :/
        return signal_block!(builder, next_name(), "divide", as_signal.(operands))
    elseif operator === :^ && operands[2] == 2
        return signal_block!(builder, next_name(), "math_function", operands[1:1]; fcn_choice="square")
    elseif operator === :abs
        return signal_block!(builder, next_name(), "abs", operands)
    elseif operator in (:>, :>=, :<, :<=, :(==))
        difference = operands[2] isa Real ? operands[1] :
            signal_block!(builder, next_name(), "sum", as_signal.(operands); signs=[1, -1])
        limit = operands[2] isa Real ? operands[2] : 0.0
        if operator === :(==)
            above = comparison!(builder, next_name(), ">", difference, limit - 1e-6)
            below = comparison!(builder, next_name(), "<", difference, limit + 1e-6)
            return signal_block!(builder, next_name(), "product", [above, below]; inputs=2)
        end
        return comparison!(builder, next_name(), string(operator), difference, limit)
    end
    throw(UnsupportedBlock(block.path, "Fcn 식의 $operator"))
end

const SIMULINK_BLOCKS = Dict{String, Any}(
    "Constant" => (b, block, name, inputs, value) -> signal_block!(b, name, "constant", inputs; value=value("Value")),
    "Gain" => (b, block, name, inputs, value) -> signal_block!(b, name, "gain", inputs; k=value("Gain")),
    "Bias" => (b, block, name, inputs, value) -> signal_block!(b, name, "bias", inputs; bias=value("Bias")),
    "Sum" => (b, block, name, inputs, value) ->
        signal_block!(b, name, "sum", inputs; signs=sum_signs(block.parameters["Inputs"])),
    "Product" => product_block!,
    "Step" => step_block!,
    "Sin" => sine_block!,
    "DiscretePulseGenerator" => pulse_block!,
    "TransferFcn" => transfer_function_block!,
    "StateSpace" => state_space_block!,
    "Integrator" => integrator_block!,
    "Saturate" => (b, block, name, inputs, value) -> signal_block!(b, name, "saturation", inputs;
        upper_limit=value("UpperLimit"), lower_limit=value("LowerLimit")),
    "Abs" => (b, block, name, inputs, value) -> signal_block!(b, name, "abs", inputs),
    "UnaryMinus" => (b, block, name, inputs, value) -> signal_block!(b, name, "gain", inputs; k=-1.0),
    "Signum" => (b, block, name, inputs, value) -> signal_block!(b, name, "sign", inputs),
    "MinMax" => minmax_block!,
    "Switch" => switch_block!,
    "Lookup_n-D" => lookup_block!,
    "LookupNDDirect" => direct_lookup_block!,
    "Quantizer" => quantizer_block!,
    "Math" => math_block!,
    "Trigonometry" => math_block!,
    "Sqrt" => math_block!,
    "Logic" => logic_block!,
    "Rounding" => (b, block, name, inputs, value) -> signal_block!(b, name, block.parameters["Operator"], inputs),
    "RelationalOperator" => relational_block!,
    "Polyval" => polyval_block!,
    "FromWorkspace" => table_signal_block!,
    "FromFile" => table_signal_block!,
    "Fcn" => expression_block!,
    "Clock" => (b, block, name, inputs, value) -> signal_block!(b, name, "gain", [time_signal!(b)]; k=1.0),
    "DigitalClock" => (b, block, name, inputs, value) -> signal_block!(b, name, "gain", [time_signal!(b)]; k=1.0),
    "ZeroOrderHold" => (b, block, name, inputs, value) -> signal_block!(b, name, "discrete_state_space", inputs;
        D=[[1.0]], sample_time=sample_time(block, value)),
    "UnitDelay" => (b, block, name, inputs, value) -> signal_block!(b, name, "discrete_state_space", inputs;
        A=[[0.0]], B=[[1.0]], C=[[1.0]], D=[[0.0]], x0=[value("InitialCondition")], sample_time=sample_time(block, value)),
    "DiscreteTransferFcn" => discrete_transfer_function_block!,
    "Relay" => relay_block!,
    "MultiPortSwitch" => multiport_switch_block!,
    "ManualSwitch" => manual_switch_block!,
    "TransportDelay" => (b, block, name, inputs, value) -> signal_block!(b, name, "constant_delay", inputs;
        DelayTime=value("DelayTime"), InputHistory=value("InitialOutput")),
)

single_output!(builder, block, port) =
    (name = safe_name(builder, block.path); builder.outputs[(block.path, port)] = ["$name:1"]; name)

function ramp_library!(builder, block, port)
    name = single_output!(builder, block, port)
    value(key) = parameter(builder, block, key)
    return signal_block!(builder, name, "ramp", String[]; slope=value("slope"), start_time=value("start"),
        initial_output=value("InitialOutput"))
end

function repeating_library!(builder, block, port)
    name = single_output!(builder, block, port)
    times = vec(parameter(builder, block, "rep_seq_t"))
    values = vec(parameter(builder, block, "rep_seq_y"))
    return signal_block!(builder, name, "repeating_sequence", String[]; durations=diff(times), y_start=values[1:end-1],
        y_end=values[2:end])
end

# 표본 시각마다 다음 값으로 바뀌는 신호. 끝나면 처음부터 되풀이한다.
function stair_library!(builder, block, port)
    name = single_output!(builder, block, port)
    values = vec(parameter(builder, block, "OutValues"))
    interval = parameter(builder, block, "tsamp")
    if !isa(interval, Real) || !isfinite(interval) || interval <= 0 || isempty(values)
        throw(UnsupportedBlock(block.path, "계단 신호에는 양의 표본 간격과 값이 필요합니다"))
    end
    if length(values) <= 100
        # 표본 시각은 n × Ts다. Ts를 되풀이해 더하면 같은 주기의 제어기가 한 표본 전의 값을 읽을 수 있다.
        boundaries_s = (0:length(values)) .* interval
        return signal_block!(builder, name, "repeating_sequence", String[]; durations=diff(boundaries_s),
            y_start=values, y_end=values)
    end
    # 같은 높이가 이어지는 구간은 시작과 끝이 같다. 원래 표본 번호로 길이를 구한다.
    # 첫 값과 마지막 값이 같아도 주기의 경계는 그대로 둔다.
    starts = [1]
    for i in 2:length(values)
        if !isequal(values[i], values[i - 1])
            push!(starts, i)
        end
    end
    if length(starts) > 100
        throw(UnsupportedBlock(block.path, "계단 신호의 서로 이어지는 구간이 100개를 넘습니다"))
    end
    boundaries_s = (vcat(starts, length(values) + 1) .- 1) .* interval
    durations = diff(boundaries_s)
    levels = values[starts]
    return signal_block!(builder, name, "repeating_sequence", String[]; durations, y_start=levels, y_end=levels)
end

function compare_library!(builder, block, port)
    limit = title(block) == "Compare To Zero" ? 0.0 : parameter(builder, block, "const")
    return elementwise!(builder, block, port) do i, name, inputs
        comparison!(builder, name, strip(block.parameters["relop"]), inputs[1], element(limit, i))
    end
end

# 연속 PID: P + I/s + D N s/(s + N). Ideal 형식은 P (1 + I/s + D N s/(s + N))이고, P를 합 뒤에 곱한다. 그래서 적분기의
# 처음 값과 되감기 (back-calculation)의 신호에도 P가 곱해진다.
function pid_library!(builder, block, port)
    text(key) = get(block.parameters, key, "")
    if text("TimeDomain") != "Continuous-time"
        throw(UnsupportedBlock(block.path, "이산 PID 제어기"))
    elseif text("InitialConditionSource") != "internal" || text("ExternalReset") != "none" || is_on(block, "TrackingMode") ||
            text("ControllerParametersSource") != "internal"
        throw(UnsupportedBlock(block.path, "되돌림, 추종이나 바깥 매개변수가 있는 PID 제어기"))
    end
    name = single_output!(builder, block, port)
    value(key) = parameter(builder, block, key)
    controller = text("Controller")
    P = contains(controller, "P") ? value("P") : 0.0
    integral = contains(controller, "I") ? value("I") : 0.0
    derivative = contains(controller, "D") ? value("D") : 0.0
    ideal = text("Form") == "Ideal"
    error = only(source_signal(builder, block.path, 1))
    parts = [signal_block!(builder, "$name P", "gain", [error]; k=ideal ? 1.0 : P)]
    if derivative != 0
        N = value("N")
        push!(parts, signal_block!(builder, "$name D", "state_space", [error]; A=[[-N]], B=[1.0], C=[-derivative * N^2],
            D=derivative * N, x0=[value("InitialConditionForFilter")]))
    end
    limited = is_on(block, "LimitOutput")
    raw = limited ? "$name sum" : name
    if contains(controller, "I")
        rate = signal_block!(builder, "$name I gain", "gain", [error]; k=integral)
        if limited && text("AntiWindupMode") == "back-calculation"
            rate = signal_block!(builder, "$name windup", "sum", [rate, "$name excess:1"]; signs=[1, 1])
        elseif limited && text("AntiWindupMode") == "clamping"
            rate = clamped_rate!(builder, name, rate)
        end
        limits = is_on(block, "LimitIntegrator") ? (saturation_spec="Both", xu=value("UpperIntegratorSaturationLimit"),
            xl=value("LowerIntegratorSaturationLimit")) : (;)
        push!(parts, signal_block!(builder, "$name I", "integrator", [rate]; x0=value("InitialConditionForIntegrator"), limits...))
    end
    total = signal_block!(builder, ideal ? "$name total" : raw, "sum", parts; signs=fill(1, length(parts)))
    if ideal
        signal_block!(builder, raw, "gain", [total]; k=P)
    end
    if limited
        signal_block!(builder, name, "saturation", ["$raw:1"]; upper_limit=value("UpperSaturationLimit"),
            lower_limit=value("LowerSaturationLimit"))
        excess = signal_block!(builder, "$name difference", "sum", ["$name:1", "$raw:1"]; signs=[1, -1])
        gain = text("AntiWindupMode") == "back-calculation" ? value("Kb") : 1.0
        signal_block!(builder, "$name excess", "gain", [excess]; k=gain)
    end
    return nothing
end

# clamping: 출력이 한계를 넘고 적분 입력이 더 넘는 쪽이면 적분을 멈춘다. (포화 뒤 − 포화 앞) × 적분 입력 < 0이 그 조건이다.
function clamped_rate!(builder, name, rate)
    product = signal_block!(builder, "$name clamp product", "product", [rate, "$name excess:1"]; inputs=2)
    return signal_block!(builder, "$name clamp", "ps_switch", [rate, product, constant_signal!(builder, 0.0)]; Threshold=0.0)
end

# S-R 플립플롭: S − R이 0.5를 넘으면 1, −0.5보다 작으면 0, 둘 다 0이면 앞 값을 지킨다. 둘 다 1인 입력은 뜻이 없다.
function flip_flop_library!(builder, block, port)
    name = safe_name(builder, block.path)
    if !any(entry -> entry["name"] == name, builder.blocks)
        set, reset = only(source_signal(builder, block.path, 1)), only(source_signal(builder, block.path, 2))
        difference = signal_block!(builder, "$name S-R", "sum", [set, reset]; signs=[1, -1])
        signal_block!(builder, name, "relay", [difference]; on_threshold=0.5, off_threshold=-0.5,
            initially_on=parameter(builder, block, "initial_condition") != 0)
    end
    builder.outputs[(block.path, port)] = port == 1 ? ["$name:1"] :
        [signal_block!(builder, "$name inverse", "sum", [constant_signal!(builder, 1.0), "$name:1"]; signs=[1, -1])]
    return nothing
end

include("battery_monitors.jl")
include("converter_controls.jl")
include("scope_recorders.jl")
include("pwm_controller.jl")

const SIMULINK_LIBRARY = Dict{String, Any}("Ramp" => ramp_library!, "Repeating Sequence" => repeating_library!,
    "Repeating Sequence Stair" => stair_library!,
    "Compare To Constant" => compare_library!, "Compare To Zero" => compare_library!, "PID Controller" => pid_library!,
    "PWM Generator" => pwm_library!,
    DISCRETE_PI_TITLE => discrete_pi_library!,
    "Battery Current Monitoring" => current_monitor!,
    "Battery Temperature Monitoring" => temperature_monitor!,
    "Signal Editor" => signal_editor!, "S-R Flip-Flop" => flip_flop_library!)

include("delayed_uniform.jl")
