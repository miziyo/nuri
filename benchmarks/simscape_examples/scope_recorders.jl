# 추출기는 SpecifiedOutputTimes에 이산 표본이 겹칠 때만 그 값을 기록한다.
# 그 두 시각 사이의 신호는 ZOH로 채운다. 실제 제어기와 회로에는 이 기록 신호를 연결하지 않는다.
function common_recording_period(times_s, sample_s)
    if length(times_s) < 2 || !iszero(first(times_s)) || !isfinite(sample_s) || sample_s <= 0
        return nothing
    end
    interval_s = last(times_s) / (length(times_s) - 1)
    if !isfinite(interval_s) || interval_s <= 0
        return nothing
    end
    period_s = nothing
    for (i, time_s) in enumerate(times_s)
        if !isfinite(time_s) || !isapprox(time_s, (i - 1) * interval_s; rtol=1e-10, atol=0)
            return nothing
        end
        if i == 1
            continue
        end
        multiple = time_s / sample_s
        if !isfinite(multiple) || multiple >= 2.0^50
            return nothing
        end
        hit = round(multiple) >= 1 && abs(multiple - round(multiple)) <= 1e-12 * multiple
        if hit && isnothing(period_s)
            period_s = (i - 1) * interval_s
        end
        if !isnothing(period_s)
            expected = time_s / period_s
            if hit != (abs(expected - round(expected)) <= 1e-12 * expected)
                return nothing
            end
        end
    end
    if isnothing(period_s) || period_s <= interval_s
        return nothing
    end
    return period_s
end

# 가상 배선 앞의 명시적인 이산 주기만 읽는다. 상속, 오프셋과 혼합 벡터는 추측하지 않는다.
function scope_input_periods(builder, receiver, input, visiting=Set{Tuple{String, Int}}())
    source = get(builder.netlist.sources, (receiver, input), nothing)
    if isnothing(source) || source in visiting
        return Float64[]
    end
    push!(visiting, source)
    try
        block = get(builder.netlist.blocks, first(source), nothing)
        if !isnothing(block)
            if block.type == "RateTransition" && get(block.parameters, "OutPortSampleTimeOpt", "") == "Specify"
                period = parameter(builder, block, "OutPortSampleTime")
                if isa(period, Real) && !isa(period, Bool) && isfinite(period) && period > 0
                    return [Float64(period)]
                end
                return Float64[]
            elseif block.library == DISCRETE_PI_LIBRARY
                return [controller_scalar(builder, block, "Ts")]
            elseif block.type == "Mux"
                periods = Float64[]
                for port in input_ports(builder, block.path)
                    branch = scope_input_periods(builder, block.path, port, visiting)
                    if isempty(branch)
                        return Float64[]
                    end
                    append!(periods, branch)
                end
                return periods
            end
        end
        kind, path, port = resolve_virtual(builder, source...)
        if kind == :follow
            return scope_input_periods(builder, path, port, visiting)
        end
        return Float64[]
    finally
        delete!(visiting, source)
    end
end

function scope_recorders!(builder, path, port, signals, times_s)
    if isempty(times_s)
        return signals
    end
    periods = scope_input_periods(builder, path, port)
    if length(periods) != length(signals)
        return signals
    end
    recorded = copy(signals)
    for (i, period_s) in enumerate(periods)
        interval_s = common_recording_period(times_s, period_s)
        if isnothing(interval_s)
            continue
        end
        name = "scope log $(length(builder.blocks) + 1)"
        recorded[i] = signal_block!(builder, name, "discrete_state_space", [signals[i]];
            D=[[1.0]], sample_time=interval_s, record_current_sample=true)
    end
    return recorded
end
