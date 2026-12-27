# 난수원 바로 다음의 결정적 속도 전환을 입력과 출력을 받는 블록의 표본 간격으로 구분한다.
function delayed_uniform_source(netlist, block)
    if block.type != "RateTransition" || !is_on(block, "Integrity") || !is_on(block, "Deterministic")
        return nothing
    end
    if get(block.parameters, "OutPortSampleTimeOpt", "") != "Specify" ||
            get(block.parameters, "OutPortSampleTime", "") != "-1"
        return nothing
    end
    from = get(netlist.sources, (block.path, 1), nothing)
    if isnothing(from) || last(from) != 1
        return nothing
    end
    source = get(netlist.blocks, first(from), nothing)
    if isnothing(source) || source.type != "UniformRandomNumber"
        return nothing
    end
    return source
end

# 상속된 출력 주기는 실제로 그 신호를 소비하는 스칼라 입력에서 확인한다.
function uniform_destination(builder, block, interval)
    periods = Float64[]
    netlist = builder.netlist
    for ((path, port), source) in netlist.sources
        if source != (block.path, 1)
            continue
        end
        receiver = get(netlist.blocks, path, nothing)
        if isnothing(receiver)
            throw(UnsupportedBlock(block.path, "신호를 받는 블록을 확인할 수 없음"))
        elseif receiver.type in ("Mux", "Scope", "Terminator", "ToWorkspace")
            # 출력 주기를 정하지 않는 관찰용 가지다.
            continue
        elseif is_input_converter(receiver) || receiver.type == "Integrator"
            push!(periods, 0.0)
        elseif receiver.type == "UnitDelay"
            push!(periods, sample_time(receiver, key -> parameter(builder, receiver, key)))
        elseif receiver.library == "BatteryProtection/Battery Current Monitoring"
            push!(periods, monitor_scalar(builder, receiver, "Ts"))
        else
            throw(UnsupportedBlock(block.path, "난수 속도 전환의 출력 주기를 정할 수 없음"))
        end
    end
    if isempty(periods) || !all(value -> isfinite(value) && value >= 0.0, periods)
        throw(UnsupportedBlock(block.path, "속도 전환의 출력 주기를 확인할 수 없음"))
    end
    if all(value -> value < interval, periods)
        for period in periods
            if period > 0 && !isinteger(interval / period)
                throw(UnsupportedBlock(block.path, "입력과 출력 표본 간격이 정수배가 아님"))
            end
        end
        return :delay, 0.0
    end
    period = first(periods)
    if !all(==(period), periods) || !isinteger(period / interval)
        throw(UnsupportedBlock(block.path, "출력 표본 간격이 서로 다르거나 입력의 정수배가 아님"))
    end
    return period == interval ? (:direct, period) : (:hold, period)
end

function delayed_uniform!(builder, block, port)
    source = delayed_uniform_source(builder.netlist, block)
    if isnothing(source) || port != 1
        throw(UnsupportedBlock(block.path, "표본을 한 주기 보관할 난수원을 확인할 수 없음"))
    end
    value(key) = parameter(builder, source, key)
    interval = sample_time(source, value)
    seed = value("Seed")
    low = value("Minimum")
    high = value("Maximum")
    initial = parameter(builder, block, "InitialCondition")
    if !all(item -> isa(item, Real) && isfinite(item), (interval, seed, low, high, initial)) ||
            !isinteger(seed) || seed < 0 || seed >= 32768 || high <= low || !isfinite(high - low)
        throw(UnsupportedBlock(block.path, "지연된 균등분포 난수의 시드, 구간 또는 초깃값이 범위 밖임"))
    end
    mode, period = uniform_destination(builder, block, interval)
    name = single_output!(builder, block, port)
    if mode == :direct
        return signal_block!(builder, name, "uniform_random_number", String[];
            minimum=low, maximum=high, initial_seed=Int64(seed), sample_time=interval)
    end
    random = signal_block!(builder, "$name samples", "uniform_random_number", String[];
        minimum=low, maximum=high, initial_seed=Int64(seed), sample_time=interval)
    if mode == :hold
        return signal_block!(builder, name, "discrete_state_space", [random];
            D=[[1.0]], sample_time=period, record_current_sample=true)
    end
    return signal_block!(builder, name, "discrete_state_space", [random];
        A=[[0.0]], B=[[1.0]], C=[[1.0]], D=[[0.0]], x0=[initial], sample_time=interval)
end
