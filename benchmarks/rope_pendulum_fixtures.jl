# 줄 진자 검증에 쓰는 사건 기준해와 모의 실행 도우미다.

module RopePendulumFixtures

using NuriSystem

export pendulum_system, read_pendulum_events, read_pendulum_kicks,
    pendulum_reference_times_s, pendulum_measured_times_s, pendulum_kick_events

const DATA_DIRECTORY = joinpath(@__DIR__, "data")

function pendulum_system(block=RopePendulum())
    system = BlockSystem()
    add_block!(system, "pendulum", block)
    return system
end

function read_pendulum_events()
    # 행마다 사건 종류에 따라 저장된 상태와 출력의 개수가 다르다.
    return map(Iterators.drop(eachline(joinpath(DATA_DIRECTORY, "c21_pendulum_events.csv")), 1)) do line
        fields = split(line, ',')
        return (kind=fields[1], time_s=parse(Float64, fields[2]), values=parse.(Float64, fields[3:end]))
    end
end

function read_pendulum_kicks()
    return map(Iterators.drop(eachline(joinpath(DATA_DIRECTORY, "c21_pendulum_kick.csv")), 1)) do line
        fields = split(line, ',')
        return (name=fields[1], distance_rad=parse(Float64, fields[2]), factor=parse(Float64, fields[4]))
    end
end

function pendulum_reference_times_s(reference_events, end_s)
    return [event.time_s for event in reference_events
        if event.kind in ("F", "S", "apex") && event.time_s < end_s]
end

function pendulum_measured_times_s(result)
    fall_times_s = event_times(result, "pendulum"; index=1)
    swing_times_s = event_times(result, "pendulum"; index=2)
    apex_times_s = event_times(result, "pendulum"; index=3)
    return vcat(first(fall_times_s, 1), first(swing_times_s, 1), apex_times_s)
end

function pendulum_kick_events(result)
    rate_rad_s = signal(result, "pendulum", 2)
    # 기준 반동 계수는 모두 음수다. 짧은 기록 간격에서 사건 직후 각속도가
    # 역전된 교차를 찾아 실제 반동을 센다. 사건 기록은 적용 전 값이다.
    return filter(result.events) do event
        if event.block != "pendulum" || event.index != 4
            return false
        end
        after = searchsortedlast(result.t, event.time_s) + 1
        if after > length(result.t)
            return false
        end
        rate_before_rad_s = event.outputs["pendulum"][2]
        return rate_before_rad_s * rate_rad_s[after] < 0
    end
end

end
