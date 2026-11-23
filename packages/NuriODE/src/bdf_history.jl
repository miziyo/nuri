# 최신 상태부터 보관한 과거 값을 필요한 간격으로 옮긴다.

function reinterpolate_history!(history, interpolated, count, ratio)
    # 간격을 바꿀 때만 재보간하므로 매 단계 같은 등간격 BDF 공식을 사용할 수 있다.
    # 매 단계 가변 계수를 쓰면 간격 비가 큰 경우 다단계 공식의 안정성이 나빠질 수 있다.
    # 새 마디 s = −(column−1)·ratio에서 모든 라그랑주 기저의 값을 구한다.
    for column in 2:count
        target = -(column - 1) * ratio
        for i in axes(history, 1)
            interpolated[i, column] = 0.0
        end
        for source in 1:count
            weight = 1.0
            for other in 1:count
                if other != source
                    weight *= (target + (other - 1)) / (other - source)
                end
            end
            for i in axes(history, 1)
                interpolated[i, column] += weight * history[i, source]
            end
        end
    end
    # 마디 0의 값은 그대로 두고, 나머지는 모든 보간이 끝난 후 덮어쓴다.
    for column in 2:count
        for i in axes(history, 1)
            history[i, column] = interpolated[i, column]
        end
    end
    return nothing
end

function push_history!(history, count, x)
    for column in count:-1:2
        for i in eachindex(x)
            history[i, column] = history[i, column - 1]
        end
    end
    for i in eachindex(x)
        history[i, 1] = x[i]
    end
    return nothing
end
