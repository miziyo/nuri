# 오차 노름과 격자 수렴 차수를 계산한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
l2_error(numerical, exact, weights)

가중 평균 제곱근 오차를 계산한다.

수식: `E₂ = sqrt(sum(weights .* (numerical - exact).^2) / sum(weights)).`

인자와 단위: numerical과 exact는 같은 물리 단위의 벡터이며 weights는 같은 단위의 가중치다.
반환값: 입력 물리량과 같은 단위의 스칼라 오차를 반환한다.
오류: 별도 검사는 없으며, 배열 크기가 맞지 않으면 배열 연산의 오류가 발생한다.
"""
l2_error(numerical, exact, weights) =
    sqrt(sum(weights .* (numerical .- exact).^2) / sum(weights))

"""
linf_error(numerical, exact)

최대 절대 오차를 계산한다.

수식: `E∞ = maximum(abs.(numerical - exact)).`

인자와 단위: numerical과 exact는 같은 물리 단위의 벡터다.
반환값: 입력 물리량과 같은 단위의 스칼라 오차를 반환한다.
오류: 빈 배열이나 맞지 않는 배열 크기는 해당 배열 연산의 오류를 발생시킨다.
"""
linf_error(numerical, exact) = maximum(abs.(numerical .- exact))

function is_positive_error(error_value)
    return error_value > 0
end

"""
observed_order(spacings, errors)

인접한 격자 사이의 관측 수렴 차수를 계산한다.

수식: `order[i] = log(errors[i]/errors[i+1]) / log(spacings[i]/spacings[i+1]).`

인자와 단위: spacings는 격자 간격 [m], errors는 같은 물리 단위의 양수 오차다.
반환값: 무차원 차수 벡터를 반환한다.
오류: 길이가 다르거나 2 미만이거나 양수가 아닌 오차가 있으면 ArgumentError를 던진다.
"""
function observed_order(spacings::AbstractVector, errors::AbstractVector)
    if !(length(spacings) == length(errors))
        throw(ArgumentError("h and err must have equal lengths"))
    end
    if !(length(spacings) >= 2)
        throw(ArgumentError("h and err need at least two entries"))
    end
    if !(all(is_positive_error, errors))
        throw(ArgumentError("err must contain only positive values"))
    end
    # 오차 E ∝ h^order를 가정하고 인접 격자 비율의 로그로 차수를 구한다.
    return [log(errors[i] / errors[i+1]) / log(spacings[i] / spacings[i+1]) for i in 1:length(spacings)-1]
end
