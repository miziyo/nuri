# 최신 상태부터 보관한 과거 값을 필요한 간격으로 옮긴다.

function reinterpolate_history!(history, interpolated, count, ratio)
    return reinterpolate_history!(history, interpolated, count, ratio, count - 1)
end

"""
    reinterpolate_history!(history, interpolated, count, ratio, q)

새 간격과 이전 간격의 비 ratio로 이력 마디를 옮긴다.
차수 q의 라그랑주 기저 Lⱼ로 새 마디 s의 상태를 x₀ + Σⱼ≥1 Lⱼ(s)(xⱼ − x₀)로 계산한다.
xⱼ는 이전 마디 상태이며 성분별 SI 단위를 쓴다.
"""
function reinterpolate_history!(history, interpolated, count, ratio, q)
    # 재보간으로 새 등간격 이력을 만들면 매 단계 같은 BDF 계수를 쓸 수 있다.
    # 가변 계수 공식은 서로 이웃한 두 간격의 비가 크면 불안정해질 수 있다.
    # 더 오래된 점까지 쓰는 고차 외삽은 간격 비가 10에 이르면 크게 틀릴 수 있다.
    # 검수 시제품의 MEDAKZO에서 이 때문에 수백 걸음이 거부되었다.
    # 새 마디 s = −(column−1)·ratio에서 최근 q+1개 점의 라그랑주 기저를 구한다.
    # 라그랑주 기저의 합이 1이므로 최근 값은 한 번만 더하고, 작은 차이에만 기저값을 곱한다.
    source_count = q + 1
    for column in 2:count
        target = -(column - 1) * ratio
        for i in axes(history, 1)
            interpolated[i, column] = 0.0
        end
        for source in 2:source_count
            weight = 1.0
            for other in 1:source_count
                if other != source
                    weight *= (target + (other - 1)) / (other - source)
                end
            end
            for i in axes(history, 1)
                interpolated[i, column] += weight * (history[i, source] - history[i, 1])
            end
        end
        for i in axes(history, 1)
            interpolated[i, column] += history[i, 1]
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
