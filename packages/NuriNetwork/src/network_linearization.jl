# 기준점에서 선형으로 바꾼 대수식의 저장소다. 풀이는 linearized_solve.jl에 있다.

mutable struct NetworkLinearization
    active::Bool
    z::Vector{Float64}           # 기준점의 대수 해
    residual::Vector{Float64}    # 기준점의 F. 반올림만큼 남는다.
    x::Vector{Float64}
    u::Vector{Float64}
    time_s::Float64
end

function NetworkLinearization(unknowns, state_count, input_count)
    return NetworkLinearization(false, zeros(unknowns), zeros(unknowns), zeros(state_count), zeros(input_count), NaN)
end
