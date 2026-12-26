# 기준점에서 선형으로 바꾼 대수식의 저장소다. 풀이는 linearized_solve.jl에 있다.

mutable struct NetworkLinearization
    active::Bool
    z::Vector{Float64}           # 기준점의 대수 해
    residual::Vector{Float64}    # 기준점의 F. 반올림만큼 남는다.
    x::Vector{Float64}
    u::Vector{Float64}
    time_s::Float64
    # 부품의 한도 안에 들도록 상태, 입력, 대수 해의 변화를 줄인 비율. 1이면 줄이지 않았다.
    ratio::Float64
    # 줄인 점과 그 점의 값을 담는 자리.
    short_x::Vector{Float64}
    short_u::Vector{Float64}
end

function NetworkLinearization(unknowns, state_count, input_count)
    return NetworkLinearization(false, zeros(unknowns), zeros(unknowns), zeros(state_count), zeros(input_count), NaN,
        1.0, zeros(state_count), zeros(input_count))
end
