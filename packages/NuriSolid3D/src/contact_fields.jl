# 접촉 압력을 부품 표면의 점에서 읽는다. 화면이 접촉 압력을 색으로 그릴 때 쓴다.

"""
    ContactPressureSampler(solution, part)

`ContactSolution`에서 부품 번호 `part`의 표면에 놓인 접촉 압력을 읽는 도구. 접촉의 적분점을 칸으로 나누어 가까운 점만 본다.
"""
struct ContactPressureSampler
    points::Vector{Point3}
    normals::Vector{Point3}       # 이 부품의 바깥 방향
    pressures_pa::Vector{Float64}
    weights_m2::Vector{Float64}
    reach_m::Float64              # 이 거리 안의 적분점을 평균한다.
    cells::Dict{NTuple{3, Int}, Vector{Int}}
end

function ContactPressureSampler(solution::ContactSolution, part::Integer)
    points, normals, pressures_pa, weights_m2 = Point3[], Point3[], Float64[], Float64[]
    reach_m = 0.0
    for summary in solution.contacts
        pair = summary.pair
        if part ∉ (pair.part_a, pair.part_b) || isempty(pair.patches)
            continue
        end
        is_first = part == pair.part_a
        # 적분점의 간격은 A의 요소의 절반보다 작다.
        reach_m = max(reach_m, touching_element_size(solution.parts[pair.part_a], pair.patches, :position_a) / 2)
        for (patch, pressures) in zip(pair.patches, summary.pressures_pa), k in eachindex(pressures)
            push!(points, is_first ? patch.points[k] : add3(patch.points[k], scale3(patch.normals[k], patch.gaps_m[k])))
            push!(normals, is_first ? patch.normals[k] : scale3(patch.normals[k], -1.0))
            push!(pressures_pa, pressures[k])
            push!(weights_m2, patch.weights_m2[k])
        end
    end
    cells = Dict{NTuple{3, Int}, Vector{Int}}()
    for (index, point) in enumerate(points)
        push!(get!(() -> Int[], cells, cell_of(point, reach_m)), index)
    end
    return ContactPressureSampler(points, normals, pressures_pa, weights_m2, reach_m, cells)
end

cell_of(point, size_m) = ntuple(axis -> floor(Int, point[axis] / size_m), 3)

"""
    contact_pressure_at(sampler, point, normal) -> Float64 또는 nothing

표면의 점 (m)과 그 자리의 바깥 방향을 받아, 둘레의 접촉 압력을 가까운 점에 큰 몫을 주어 평균한다 (Pa. 붙임이 당겨지면 음수). 다른 부품과 이어지지 않은 자리면 `nothing`이다.
"""
function contact_pressure_at(sampler::ContactPressureSampler, point::Point3, normal::Point3)
    if isempty(sampler.points)
        return nothing
    end
    center = cell_of(point, sampler.reach_m)
    total, share_sum = 0.0, 0.0
    for shift in Iterators.product(-1:1, -1:1, -1:1), index in get(sampler.cells, center .+ shift, Int[])
        distance_m = norm3(sub3(sampler.points[index], point))
        if distance_m < sampler.reach_m && dot3(sampler.normals[index], normal) > FACING_COSINE
            share = sampler.weights_m2[index] * (1 - distance_m / sampler.reach_m)^2
            total += share * sampler.pressures_pa[index]
            share_sum += share
        end
    end
    return share_sum > 0 ? total / share_sum : nothing
end

"""
    mean_pressure_pa(summary) -> Float64

밀고 있는 자리의 접촉 압력을 넓이로 평균한다. 미는 자리가 없으면 0이다.
"""
function mean_pressure_pa(summary::ContactSummary)
    pushed_n = sum(sum(patch.weights_m2 .* max.(pressures, 0.0)) for (patch, pressures) in zip(summary.pair.patches, summary.pressures_pa); init=0.0)
    return summary.area_m2 > 0 ? pushed_n / summary.area_m2 : 0.0
end

# 접촉 압력이 가장 큰 자리.
function highest_pressure_point(summary::ContactSummary)
    best = argmax(k -> maximum(summary.pressures_pa[k]), eachindex(summary.pressures_pa))
    return summary.pair.patches[best].points[argmax(summary.pressures_pa[best])]
end
