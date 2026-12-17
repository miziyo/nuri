# 격자 위의 정확한 유클리드 거리 변환이다.
# Felzenszwalb–Huttenlocher (2012)의 하한 포물선 방법을 축마다 적용한다. 계산량은 O(점 수)다.

"""
    squared_distance_1d!(output, cost, parabola_sites, boundaries)

1차원 거리 변환. D(p) = min_q ((p − q)² + f(q)). `cost`가 f, 결과는 `output`에 쓴다.
`parabola_sites`와 `boundaries`는 길이 n, n + 1의 작업 배열이다.
f(q) = Inf인 점은 포물선이 없다. 모든 점이 Inf이면 결과도 Inf다.
"""
function squared_distance_1d!(output::AbstractVector{Float64}, cost::AbstractVector{Float64},
                              parabola_sites::Vector{Int}, boundaries::Vector{Float64})
    n = length(cost)
    count = 0
    for q in 1:n
        if cost[q] == Inf
            continue
        end
        # 새 포물선 q가 앞의 포물선을 덮는 동안 앞의 것을 버린다.
        while count > 0
            site = parabola_sites[count]
            crossing = ((cost[q] + q^2) - (cost[site] + site^2)) / (2 * (q - site))
            if crossing <= boundaries[count]
                count -= 1
            else
                break
            end
        end
        count += 1
        parabola_sites[count] = q
        if count == 1
            boundaries[count] = -Inf
        else
            site = parabola_sites[count - 1]
            boundaries[count] = ((cost[q] + q^2) - (cost[site] + site^2)) / (2 * (q - site))
        end
    end
    if count == 0
        fill!(output, Inf)
        return output
    end
    boundaries[count + 1] = Inf
    envelope_index = 1
    for p in 1:n
        while boundaries[envelope_index + 1] < p
            envelope_index += 1
        end
        site = parabola_sites[envelope_index]
        output[p] = (p - site)^2 + cost[site]
    end
    return output
end

"""
    distance_to_set(mask, spacing_m) -> Array{Float64, 3}

각 격자점에서 `mask`가 참인 가장 가까운 격자점까지의 유클리드 거리 (m).
mask가 모두 거짓이면 모든 값이 Inf다.
"""
function distance_to_set(mask::AbstractArray{Bool, 3}, spacing_m::Real)
    dims = size(mask)
    squared = Array{Float64, 3}(undef, dims)
    for index in eachindex(mask)
        squared[index] = mask[index] ? 0.0 : Inf
    end
    longest = maximum(dims)
    line_in = Vector{Float64}(undef, longest)
    line_out = Vector{Float64}(undef, longest)
    sites = Vector{Int}(undef, longest)
    boundaries = Vector{Float64}(undef, longest + 1)
    # 축마다 1차원 변환을 차례로 적용한다: 제곱 거리는 축 성분의 제곱 합이다.
    for axis in 1:3
        n = dims[axis]
        other_axes = Tuple(setdiff(1:3, axis))
        for second in 1:dims[other_axes[2]]
            for first in 1:dims[other_axes[1]]
                for position in 1:n
                    line_in[position] = squared[line_index(axis, position, other_axes, first, second)...]
                end
                squared_distance_1d!(view(line_out, 1:n), view(line_in, 1:n), sites, boundaries)
                for position in 1:n
                    squared[line_index(axis, position, other_axes, first, second)...] = line_out[position]
                end
            end
        end
    end
    distances = similar(squared)
    for index in eachindex(squared)
        distances[index] = sqrt(squared[index]) * spacing_m
    end
    return distances
end

function line_index(axis, position, other_axes, first, second)
    # axis 방향은 position, 나머지 두 축은 first, second다.
    return ntuple(3) do dimension
        if dimension == axis
            position
        elseif dimension == other_axes[1]
            first
        else
            second
        end
    end
end
