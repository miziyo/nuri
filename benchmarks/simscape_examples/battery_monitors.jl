# 전류와 온도 제한을 벗어난 시간과 복귀한 시간을 이산 표본으로 센다.
function monitor_scalar(builder, block, key)
    value = parameter(builder, block, key)
    if !isa(value, Real) || value isa Bool || !isfinite(value)
        throw(UnsupportedBlock(block.path, "$key 값은 유한한 실수여야 함"))
    end
    return Float64(value)
end

function monitor_input(builder, block, port)
    if !haskey(builder.netlist.sources, (block.path, port))
        throw(UnsupportedBlock(block.path, "보호 신호 입력 $port 연결이 없음"))
    end
    wires = source_signal(builder, block.path, port)
    if length(wires) != 1
        throw(UnsupportedBlock(block.path, "보호 신호는 스칼라 입력만 지원함"))
    end
    return only(wires)
end

# 정수 표본만 다룬다. Q / Ts와 D / Ts가 정수가 아닌 설정은 별도 검증이 필요하다.
function monitor_periods(builder, block, suffix)
    interval = monitor_scalar(builder, block, "Ts")
    if interval <= 0
        throw(UnsupportedBlock(block.path, "보호 신호의 양의 표본 간격을 지정해야 함"))
    end
    activation = monitor_scalar(builder, block, "QualTime$suffix") / interval
    recovery = monitor_scalar(builder, block, "DisqualTime$suffix") / interval
    if !isinteger(activation) || activation < 1 || !isinteger(recovery) || recovery < 0
        throw(UnsupportedBlock(block.path, "감지와 해제 시간은 표본 간격의 정수배이고 감지 시간은 양수여야 함"))
    end
    if activation * max(1, recovery) > 2.0^50
        throw(UnsupportedBlock(block.path, "보호 시간을 정수 표본으로 셀 수 없음"))
    end
    return (; interval, activation, recovery)
end

# 이상이면 1/q씩 늘고 정상이면 1/d씩 준다. d = 0이면 상한에 닿은 경보를 유지한다.
# 부동소수점 누적을 피하려고 q * max(1,d)를 상한으로 한 정수 단위로 센다.
function monitor_counter!(builder, name, fault, periods)
    increase = max(1.0, periods.recovery)
    decrease = periods.recovery == 0 ? 0.0 : -periods.activation
    upper = periods.activation * increase
    up = constant_signal!(builder, increase)
    down = constant_signal!(builder, decrease)
    step = signal_block!(builder, "$name delta", "ps_switch", [up, fault, down]; Threshold=0.5)
    previous = signal_block!(builder, "$name previous", "discrete_state_space", ["$name clipped:1"];
        A=[[0.0]], B=[[1.0]], C=[[1.0]], D=[[0.0]], x0=[0.0], sample_time=periods.interval)
    total = signal_block!(builder, "$name sum", "sum", [previous, step]; signs=[1, 1])
    signal_block!(builder, "$name clipped", "saturation", [total]; lower_limit=0.0, upper_limit=upper)
    # 표본 k에서 읽은 값은 k+1의 출력에 처음 반영된다. 두 끝 사이에서는 직전 출력을 유지한다.
    return signal_block!(builder, name, "relay", [previous];
        on_threshold=upper - 0.25, off_threshold=0.25, initially_on=false)
end

function current_monitor!(builder, block, port)
    if block.library != "BatteryProtection/Battery Current Monitoring" || port != 1 ||
            monitor_scalar(builder, block, "ErrorLimit") != 0.0 ||
            get(block.parameters, "DataType", "") != "Inherit: auto"
        throw(UnsupportedBlock(block.path, "전류 오차 한계가 0인 기본 감지만 지원함"))
    end
    periods = monitor_periods(builder, block, "")
    name = safe_name(builder, block.path)
    current = monitor_input(builder, block, 1)
    charge = monitor_input(builder, block, 2)
    discharge = monitor_input(builder, block, 3)
    above = signal_block!(builder, "$name above", "sum", [current, charge]; signs=[1, -1])
    below = signal_block!(builder, "$name below", "sum", [discharge, current]; signs=[1, -1])
    high = comparison!(builder, "$name high", ">=", above, 0.0)
    low = comparison!(builder, "$name low", ">=", below, 0.0)
    fault = signal_block!(builder, "$name fault", "sum", [high, low]; signs=[1, 1])
    alarm = monitor_counter!(builder, name, fault, periods)
    builder.outputs[(block.path, port)] = [alarm]
    return nothing
end

function temperature_monitor!(builder, block, port)
    if block.library != "BatteryProtection/Battery Temperature Monitoring" || port ∉ (1, 2) ||
            get(block.parameters, "MinMaxFlag", "") != "off" ||
            get(block.parameters, "DataType", "") != "Inherit: auto"
        throw(UnsupportedBlock(block.path, "하나의 온도 신호를 기본 자료형으로 읽는 감지만 지원함"))
    end
    low = monitor_scalar(builder, block, "UndertemperatureLimit")
    high = monitor_scalar(builder, block, "OvertemperatureLimit")
    if low >= high
        throw(UnsupportedBlock(block.path, "온도 하한이 상한보다 작아야 함"))
    end
    suffix = port == 1 ? "Undertemp" : "Overtemp"
    periods = monitor_periods(builder, block, suffix)
    name = "$(safe_name(builder, block.path)) $suffix"
    temperature = monitor_input(builder, block, 1)
    if port == 1
        fault = comparison!(builder, "$name low", "<=", temperature, low)
    else
        fault = comparison!(builder, "$name high", ">=", temperature, high)
    end
    alarm = monitor_counter!(builder, name, fault, periods)
    builder.outputs[(block.path, port)] = [alarm]
    return nothing
end
