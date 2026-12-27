# 일시 과부하를 허용하는 전동기 제어기. 마스크의 물리량만 읽고 MATLAB 코드는 실행하지 않는다.

function drive_limit_mask(builder, block)
    mask = get(builder.netlist.blocks, parent_path(block.path), nothing)
    if isnothing(mask)
        return nothing
    end
    required = ("MaxContinuousTorque", "RPM", "RecoveryTime", "FirstLimitDuration", "SecondLimitDuration",
        "ThirdLimitDuration", "FirstLimitPercentOvertorque", "SecondLimitPercentOvertorque",
        "ThirdLimitPercentOvertorque")
    if !all(key -> haskey(mask.parameters, key), required)
        return nothing
    end
    return mask
end

# 허용 시간은 각 구간을 누적한다. 4번째 구간은 연속 토크 자체다.
function drive_limit_parameter(builder, block, text)
    column = match(r"^baselineLimit\(1,:\)\.\*envelopes\(2,([1-4])\)$", text)
    if isnothing(column) && text ∉ ("baselineLimit(2,:)", "resetTime")
        return nothing
    end
    mask = drive_limit_mask(builder, block)
    if isnothing(mask)
        return nothing
    end
    if text == "resetTime"
        # 회복 계시기도 과부하 시작과 함께 돈다. 세 구간이 끝난 뒤에 회복 시간을 더한다.
        return last(drive_duration_bounds(builder, mask)) + parameter(builder, mask, "RecoveryTime")
    elseif text == "baselineLimit(2,:)"
        return parameter(builder, mask, "RPM")
    end
    index = parse(Int, column[1])
    continuous = parameter(builder, mask, "MaxContinuousTorque")
    if index == 4
        return continuous
    end
    prefix = ("First", "Second", "Third")[index]
    excess = parameter(builder, mask, prefix * "LimitPercentOvertorque")
    return continuous .* (1 + excess / 100)
end

function drive_duration_bounds(builder, mask)
    durations = [parameter(builder, mask, prefix * "LimitDuration") for prefix in ("First", "Second", "Third")]
    if !all(duration -> isfinite(duration) && duration > 0, durations)
        throw(UnsupportedBlock(mask.path, "과부하 지속 시간은 양수여야 합니다"))
    end
    return cumsum(durations)
end

function drive_limit_function!(builder, block)
    mask = drive_limit_mask(builder, block)
    if isnothing(mask)
        return false
    end
    signature = block.parameters["#function"]
    if occursin(r"=\s*chooser\s*\(", signature) && input_ports(builder, block.path) == collect(1:4)
        drive_requested_band!(builder, block)
    elseif occursin(r"=\s*executive\s*\(", signature) && input_ports(builder, block.path) == collect(1:5)
        drive_allowed_band!(builder, block, mask)
    else
        return false
    end
    return true
end

# 요구 토크가 한계와 같으면 그보다 높은 과부하 구간을 고른다.
function drive_requested_band!(builder, block)
    name = safe_name(builder, block.path)
    demand = only(source_signal(builder, block.path, 1))
    selected = constant_signal!(builder, 1.0)
    for index in 2:4
        limit = only(source_signal(builder, block.path, 6 - index))
        difference = signal_block!(builder, "$name 차이 $index", "sum", [demand, limit]; signs=[1, -1])
        lower = constant_signal!(builder, Float64(index))
        selected = signal_block!(builder, "$name 구간 $index", "ps_switch", [selected, difference, lower];
            Threshold=0.0)
    end
    builder.outputs[(block.path, 1)] = [selected]
    return nothing
end

function drive_allowed_band!(builder, block, mask)
    path = block.path
    name = safe_name(builder, path)
    source, port = builder.netlist.sources[(path, 5)]
    table = builder.netlist.blocks[source]
    if port != 1 || table.type != "Constant" || get(table.parameters, "Value", "") != "envelopes"
        throw(UnsupportedBlock(path, "시간 한계 입력이 마스크의 과부하 표가 아닙니다"))
    end
    # 경과 시간의 되먹임을 펼치기 전에 출력 다섯 자리부터 정한다.
    for index in 1:5
        builder.outputs[(path, index)] = ["$name $index:1"]
    end
    recovery = only(source_signal(builder, path, 1))
    elapsed = only(source_signal(builder, path, 2))
    requested = only(source_signal(builder, path, 3))
    required = only(source_signal(builder, path, 4))
    zero_value = constant_signal!(builder, 0.0)
    one = constant_signal!(builder, 1.0)
    bounds = drive_duration_bounds(builder, mask)
    allowed = constant_signal!(builder, 4.0)
    # 가장 큰 허용 토크부터 우선하므로 바깥 스위치를 마지막에 만든다.
    for index in 3:-1:1
        active = comparison!(builder, "$name 요청 $index", "<=", requested, Float64(index))
        valid = comparison!(builder, "$name 시간 $index", "<", elapsed, bounds[index])
        both = signal_block!(builder, "$name 가능 $index", "product", [active, valid]; inputs=2)
        level = constant_signal!(builder, Float64(index))
        allowed = signal_block!(builder, "$name 한계 $index", "ps_switch", [level, both, allowed]; Threshold=0.5)
    end
    # 과부하 중에는 회복 계시기를 초기화하고, 회복을 마치면 과부하 계시기를 초기화한다.
    excess = comparison!(builder, "$name 3", "<", allowed, 4.0)
    signal_block!(builder, "$name 2", "gain", [excess]; k=1.0)
    difference = signal_block!(builder, "$name 회복 시간 차이", "sum", [recovery, required]; signs=[1, -1])
    recovered = comparison!(builder, "$name 4", ">=", difference, 0.0)
    stop = signal_block!(builder, "$name 회복 정지", "product", [recovered, excess]; inputs=2)
    signal_block!(builder, "$name 1", "ps_switch", [zero_value, stop, one]; Threshold=0.5)
    signal_block!(builder, "$name 5", "gain", [allowed]; k=1.0)
    return nothing
end
