# 오차 노름과 격자 수렴 차수를 계산한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    l2_error(numerical, exact, weights)

가중 평균 제곱근 오차를 계산한다. 반환값은 비교하는 물리량과 같은 단위다.

    E₂ = sqrt(sum(weights .* (numerical - exact).^2) / sum(weights))

# 인자
- `numerical`, `exact`: 같은 SI 단위의 수치해와 기준해 벡터.
- `weights`: 셀 길이 [m] 등 같은 단위의 적분 가중치.
"""
function l2_error(numerical, exact, weights)
    # 셀 크기를 가중치로 쓰면 오차 제곱의 공간 적분을 근사한다.
    # 전체 길이로 정규화하므로 격자를 바꿔도 같은 구간의 평균 오차를 비교한다.
    return sqrt(sum(weights .* (numerical .- exact).^2) / sum(weights))
end

"""
    linf_error(numerical, exact)

최대 절대 오차를 계산한다. 반환값은 비교하는 물리량과 같은 단위다.

    E∞ = maximum(abs.(numerical - exact))

# 인자
- `numerical`, `exact`: 같은 SI 단위의 수치해와 기준해 벡터.
"""
linf_error(numerical, exact) = maximum(abs.(numerical .- exact))

function is_positive_error(error_value)
    return error_value > 0
end

"""
    observed_order(spacings, errors)

인접한 두 격자의 오차 비율로 무차원 관측 수렴 차수를 계산한다.

    order[i] = log(errors[i]/errors[i+1]) / log(spacings[i]/spacings[i+1])

# 인자
- `spacings`: 격자 간격 [m] 또는 시간 간격 [s]. 유한한 양수 벡터.
- `errors`: 같은 SI 단위의 양수 오차 벡터.

길이가 다르거나 2 미만인 입력, 양수가 아닌 오차, 유한한 양수가 아닌 간격,
인접한 동일 간격에는 `ArgumentError`를 던진다.
"""
function observed_order(spacings::AbstractVector, errors::AbstractVector)
    if length(spacings) != length(errors)
        throw(ArgumentError("h and err must have equal lengths"))
    end
    if length(spacings) < 2
        throw(ArgumentError("h and err need at least two entries"))
    end
    if !all(is_positive_error, errors)
        throw(ArgumentError("err must contain only positive values"))
    end
    for spacing in spacings
        if !isfinite(spacing) || spacing <= 0
            throw(ArgumentError("spacings must contain only positive finite values"))
        end
    end
    for i in 1:length(spacings)-1
        if spacings[i] == spacings[i+1]
            throw(ArgumentError("adjacent spacings must differ"))
        end
    end
    # E ≈ C h^p이면 인접 오차의 비는 (h[i]/h[i+1])^p가 된다.
    # 양변의 로그를 취하고 간격 비의 로그로 나누면 p를 구할 수 있다.
    return [log(errors[i] / errors[i+1]) / log(spacings[i] / spacings[i+1]) for i in 1:length(spacings)-1]
end
