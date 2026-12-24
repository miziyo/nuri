# 고체 부품의 안쪽을 고른 간격으로 잰다. 화면이 표본을 잘라 단면의 응력과 온도를 그리고, result_probe가 안쪽의 값을 읽는다.

const LARGEST_INNER_COUNT = 300_000
# 부품의 가장 얇은 쪽에 놓을 간격의 수. 표본의 수가 한도를 넘으면 줄어든다.
const INNER_STEPS_ACROSS = 24

"""
    InnerSamples

부품을 덮는 고른 간격의 표본. 점 (i, j, k)는 `lower_m + spacing_m · (i−1, j−1, k−1)`에 있다.
`distance_m`은 표면까지의 거리이고 부품 안에서 음수다. `values`의 열 하나가 점 하나의 값이다.
"""
struct InnerSamples
    lower_m::NTuple{3, Float64}
    spacing_m::Float64
    counts::NTuple{3, Int}
    distance_m::Array{Float32, 3}
    values::Array{Float32, 4}
end

"""
    inner_samples(shape, sample, width; largest_count=LARGEST_INNER_COUNT) -> InnerSamples

`sample(point)`은 값 `width`개의 묶음을 준다. 재료가 없는 자리 (지운 작은 특징)면 `nothing`이고, 그 자리는 부품의 바깥으로 본다.
표면 바로 바깥의 점에는, 안쪽 점과 직선으로 이으면 표면에서 맞는 값이 나오는 값을 둔다.
"""
function inner_samples(shape, sample, width::Integer; largest_count::Integer=LARGEST_INNER_COUNT)
    box = NuriGeometry.bounding_box(shape)
    size_m = box.hi .- box.lo
    counts_for(spacing) = ntuple(axis -> ceil(Int, size_m[axis] / spacing) + 3, 3)
    spacing_m = minimum(size_m) / INNER_STEPS_ACROSS
    while prod(counts_for(spacing_m)) > largest_count
        spacing_m *= 1.05
    end
    counts = counts_for(spacing_m)
    samples = InnerSamples(box.lo .- spacing_m, spacing_m, counts, zeros(Float32, counts), zeros(Float32, width, counts...))
    is_known = fill(false, counts)
    Threads.@threads :greedy for layer in 1:counts[3]
        for place in CartesianIndices((counts[1], counts[2]))
            index = CartesianIndex(place, layer)
            point = samples.lower_m .+ (Tuple(index) .- 1) .* spacing_m
            distance = NuriGeometry.signed_distance(shape, point)
            samples.distance_m[index] = distance
            if distance >= 2 * spacing_m
                continue
            end
            found = distance <= 0 ? sample(point) : beyond_surface(shape, sample, point, distance)
            if found === nothing
                samples.distance_m[index] = max(abs(distance), spacing_m / 2)
            else
                samples.values[:, index] .= found
                is_known[index] = true
            end
        end
    end
    fill_from_neighbors!(samples, is_known)
    return samples
end

# 표면 바깥의 점: 가장 가까운 표면의 값 s와, 표면에 비춘 안쪽 점의 값 m에서 2s − m을 쓴다. 안쪽 점이 없으면 (얇은 모서리) s를 쓴다.
function beyond_surface(shape, sample, point, distance)
    outward = steepest_direction(shape, point, distance)
    on_surface = sample(point .- distance .* outward)
    mirrored = point .- 2 * distance .* outward
    inside = NuriGeometry.signed_distance(shape, mirrored) < 0 ? sample(mirrored) : nothing
    return on_surface === nothing || inside === nothing ? on_surface : 2 .* on_surface .- inside
end

# 표면까지의 거리가 가장 빨리 커지는 방향.
function steepest_direction(shape, point, step_m)
    moved(axis, by) = NuriGeometry.signed_distance(shape, Base.setindex(point, point[axis] + by, axis))
    return unit_vector(ntuple(axis -> moved(axis, step_m / 2) - moved(axis, -step_m / 2), 3))
end

# 값이 없는 점이 값이 있는 점과 이웃하면 이웃의 평균을 둔다. 두지 않으면 지운 특징의 자리에서 색이 0으로 흐려진다.
function fill_from_neighbors!(samples::InnerSamples, is_known)
    everywhere = CartesianIndices(is_known)
    around = CartesianIndices((-1:1, -1:1, -1:1))
    for index in everywhere
        if is_known[index]
            continue
        end
        neighbors = [index + shift for shift in around if index + shift in everywhere && is_known[index + shift]]
        if !isempty(neighbors)
            samples.values[:, index] .= sum(neighbor -> samples.values[:, neighbor], neighbors) ./ length(neighbors)
        end
    end
end

inner_part(samples::InnerSamples, rows) = vec(samples.values[rows, :, :, :])

# 화면에 줄 표본의 자리. 처음에는 가장 얇은 방향의 가운데를 자른다.
function volume_record(samples::InnerSamples, shape)
    box = NuriGeometry.bounding_box(shape)
    axis = argmin(box.hi .- box.lo)
    return record(grid_entries(samples)..., "axis" => axis, "place_m" => (box.lo[axis] + box.hi[axis]) / 2)
end

grid_entries(samples::InnerSamples) = ("lower_m" => samples.lower_m, "spacing_m" => samples.spacing_m, "counts" => samples.counts)

# 부품이 여럿이면 표본의 격자도 부품마다 하나다 (`grids`). 배열에는 격자의 순서대로 값을 잇는다.
function volume_record(samples::Vector{InnerSamples}, shapes)
    axis, place_m = widest_cut(NuriGeometry.bounding_box.(shapes))
    return record("grids" => [record(grid_entries(entry)...) for entry in samples], "axis" => axis, "place_m" => place_m)
end

# 처음에 자를 자리: 부품의 가운데 가운데서 가장 많은 부품을 지나는 자리. 수가 같으면 조립품의 얇은 방향을 고른다.
function widest_cut(boxes)
    thickness_m(axis) = maximum(box -> box.hi[axis], boxes) - minimum(box -> box.lo[axis], boxes)
    middle(box, axis) = (box.lo[axis] + box.hi[axis]) / 2
    cut_count((axis, place_m)) = count(box -> box.lo[axis] < place_m < box.hi[axis], boxes)
    places = [(axis, middle(box, axis)) for axis in sort(1:3; by=thickness_m) for box in boxes]
    return places[argmax(cut_count.(places))]
end
