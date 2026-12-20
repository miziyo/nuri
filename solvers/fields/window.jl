# 속도와 압력 시점은 단계 끝, 검사체적 힘의 시점은 단계 중앙이다.
# 지정 시각 이후 표본이 없을 때 기동 구간이 조용히 포함되는 일을 막는다.
function requested_start(model)
    time = get(model.params,"time",Dict())
    finish = get(time,"end_time","auto")
    # 자동 종료 시각은 원래 풀이기가 결정한 직후 다시 확인한다.
    return Flow.checked_statistics_start(time, finish == "auto" ? floatmax(Float64) : finish)
end

function add_force_window!(data,model,result)
    planar = result isa PlaneFlowResult
    native = planar ? result.native : result
    recorder = native.history
    start = requested_start(model)
    method = get(get(model.params,"report",Dict()),"force_method","control_volume")
    if recorder === nothing
        if haskey(get(model.params,"time",Dict()),"statistics_start")
            throw(ArgumentError("힘 이력이 없는 해석에는 통계 시작 시각을 적용할 수 없습니다."))
        end
        return data
    end
    if method == "surface"
        times = recorder.surface_times
        forces = recorder.surface_forces
    else
        times = recorder.times
        forces = recorder.forces
    end
    time = get(model.params,"time",Dict())
    finish = Inf
    if haskey(time,"statistics_start")
        finish = get(time,"end_time","auto")
        if finish == "auto"
            finish = only(d.value for d in native.decisions.decisions if d.name == "time.end_time")
        end
        data["statistics_end_s"] = Float64(finish)
    end
    indices = Flow.force_window_indices(times, forces, start, finish)
    data["statistics_method"] = String(method)
    data["statistics_start_s"] = start
    data["statistics_first_s"] = times[first(indices)]
    data["statistics_last_s"] = times[last(indices)]
    data["statistics_samples"] = length(indices)
    scale = planar ? result.domain.thickness_m/result.domain.span_m : 1.0
    directions = planar ? ("x","y") : ("x","y","z")
    for (axis,direction) in enumerate(directions)
        values = [forces[i][axis]*scale for i in indices]
        if !all(isfinite,values)
            throw(ErrorException("통계 구간에 유한하지 않은 힘이 있습니다."))
        end
        largest,peak = findmax(values)
        smallest,low = findmin(values)
        key = "window_"*direction
        data[key*"_max_N"] = largest
        data[key*"_min_N"] = smallest
        data[key*"_max_time_s"] = times[indices[peak]]
        data[key*"_min_time_s"] = times[indices[low]]
        data[key*"_sample_mean_N"] = check_scalar(sum(values)/length(indices),key)
    end
    return data
end
