# 면끼리 주고받는 복사열 (공동 복사). 회색이고 고르게 퍼뜨리는 면들이 서로 보며 열을 주고받는다.
#
# 면을 조각으로 나누고, 조각 i에서 나가는 열 J_i와 들어오는 열 H_i (W/m²)를 푼다.
#   J_i = ε_i σ ⟨T⁴⟩_i + (1 − ε_i) H_i,   A_i H_i = Σ_j S_ij J_j + S_i∞ σ T_∞⁴,
#   S_ij = A_i F_ij = ∫∫ cosθ_i cosθ_j / (π r²) dA_i dA_j   (서로 보이는 곳만)
# 면의 점이 받는 순열은 ε_i (H_i − σ T⁴)다. 곧 주위 온도의 4제곱이 H_i / σ인 복사 조건과 같다.
# S는 대칭이므로 면들이 주고받는 열의 합이 0이다.

# 공동 하나의 조각 수의 한도. 넘으면 이웃한 조각을 합친다. 행렬이 꽉 찬 행렬이라서 조각이 2배이면 시간이 약 8배다.
const LARGEST_PATCH_COUNT = 2000
# 두 조각의 거리가 크기의 합의 이 배수보다 멀면 가우스 점끼리의 값으로 잰다.
const FAR_PATCH_DISTANCE = 4.0
# 닫힌 공동에서 아무 면도 보지 못하는 조각이 차지해도 되는 넓이의 비율
const BLIND_AREA_SHARE = 1e-5
# 가까운 조각을 나누는 점의 수의 한도
const PATCH_SAMPLES = 9

"""
    CavityPatch

공동의 조각: 점의 번호 (`RadiationTerms`의 행), 조건의 번호 (부품, 조건), 주위 온도 (닫힌 공동이면 `nothing`), 넓이 (m²), 방사율,
가운데와 법선, 크기 (m), 넓이와 퍼진 정도가 같은 직사각형의 꼭짓점과 2 × 2 가우스 점, 가까운 조각이 막혔는지 볼 때의 점 (자리, 법선, 넓이),
시선을 따라가는 가장 짧은 걸음 (m).
"""
struct CavityPatch
    points::Vector{Int}
    condition::Tuple{Int, Int}
    ambient_K::Any
    area_m2::Float64
    emissivity::Float64
    center::NTuple{3, Float64}
    normal::NTuple{3, Float64}
    radius_m::Float64
    corners::NTuple{4, NTuple{3, Float64}}
    gauss_places::NTuple{4, NTuple{3, Float64}}
    samples::Vector{Tuple{NTuple{3, Float64}, NTuple{3, Float64}, Float64}}
    step_m::Float64
end

"""
    RadiationCavity

공동 하나. 조각마다 들어오는 열은 H / σ = `gather` · ⟨T⁴⟩ + `ambient_gather` · T_∞⁴이다. `exchange_m2`는 S_ij다.
"""
struct RadiationCavity
    name::String
    patches::Vector{CavityPatch}
    exchange_m2::Matrix{Float64}
    gather::Matrix{Float64}
    ambient_gather::Matrix{Float64}
end

"""
    CavityPoint

공동 면의 적분점: `RadiationTerms`의 행, 조건의 번호 (부품, 조건), 조건, 자리, 바깥 법선, 넓이 (m²), 요소의 크기 (m).
"""
struct CavityPoint
    row::Int
    condition_number::Tuple{Int, Int}
    condition::CavityRadiationBC
    place::NTuple{3, Float64}
    normal::NTuple{3, Float64}
    area_m2::Float64
    cell_m::Float64
end

is_closed(cavity::RadiationCavity) = first(cavity.patches).ambient_K === nothing

# 넓이를 가중치로 한 평균
weighted_mean(values, weights) = scale3(reduce(add3, scale3(value, weight) for (value, weight) in zip(values, weights)), 1 / sum(weights))

function unit_vector(vector)
    size = sqrt(dot3(vector, vector))
    return size > 0 ? scale3(vector, 1 / size) : (0.0, 0.0, 0.0)
end

# 점들을 가장 긴 방향의 가운데에서 거듭 나눠 많아야 `count`개의 묶음으로 만든다.
function split_points(places, members, count)
    groups = [members]
    while length(groups) < count
        spans = map(groups) do group
            maximum(axis -> maximum(places[k][axis] for k in group) - minimum(places[k][axis] for k in group), 1:3)
        end
        span, widest = findmax(spans)
        group = groups[widest]
        if span <= 0 || length(group) < 2
            break
        end
        axis = argmax(axis -> maximum(places[k][axis] for k in group) - minimum(places[k][axis] for k in group), 1:3)
        middle = (maximum(places[k][axis] for k in group) + minimum(places[k][axis] for k in group)) / 2
        groups[widest] = filter(k -> places[k][axis] <= middle, group)
        push!(groups, filter(k -> places[k][axis] > middle, group))
    end
    return groups
end

# 적분점은 요소 안에서 표면을 어림한 자리라서 굽은 면에서는 물체 안에 있을 수 있다. 시야를 볼 점은 법선을 따라 진짜 표면으로 옮긴다.
on_surface(shape, place, normal) = sub3(place, scale3(normal, signed_distance(shape, place)))

function cavity_patch(points::Vector{CavityPoint}, shapes, cell_m::Real)
    shape = shapes[first(points).condition_number[1]]
    places, normals, areas_m2 = [point.place for point in points], [point.normal for point in points], [point.area_m2 for point in points]
    mean_place = weighted_mean(places, areas_m2)
    normal = unit_vector(weighted_mean(normals, areas_m2))
    middle = on_surface(shape, mean_place, normal)
    samples = map(split_points(places, collect(eachindex(points)), PATCH_SAMPLES)) do group
        weights = areas_m2[group]
        sample_normal = unit_vector(weighted_mean(normals[group], weights))
        (on_surface(shape, weighted_mean(places[group], weights), sample_normal), sample_normal, sum(weights))
    end
    condition = first(points).condition
    corners = equal_rectangle(places, areas_m2, middle, normal)
    gauss_places = map(corner -> add3(middle, scale3(sub3(corner, middle), 1 / sqrt(3))), corners)
    return CavityPatch([point.row for point in points], first(points).condition_number, condition.ambient_K, sum(areas_m2), condition.emissivity,
                       middle, normal, maximum(place -> norm3(sub3(place, mean_place)), places),
                       corners, gauss_places, samples, 0.1 * cell_m)
end

# 넓이와 두 방향의 분산이 조각과 같은 직사각형. 요소가 좌표축에 나란하므로 변의 방향은 법선에 가장 수직인 좌표축을 따른다.
# 변의 길이가 L인 직사각형의 분산은 L²/12다.
function equal_rectangle(places, areas_m2, center, normal)
    axis = argmin(abs.(normal))
    unit = ntuple(k -> k == axis ? 1.0 : 0.0, 3)
    along = unit_vector(sub3(unit, scale3(normal, normal[axis])))
    across = cross3(normal, along)
    function length_along(direction)
        distances = [dot3(sub3(place, center), direction) for place in places]
        middle = sum(distances .* areas_m2) / sum(areas_m2)
        return sqrt(12 * sum((distances .- middle) .^ 2 .* areas_m2) / sum(areas_m2))
    end
    # 점이 하나이거나 한 줄이면 정사각형으로 본다.
    smallest = 1e-3 * sqrt(sum(areas_m2))
    lengths = (length_along(along), length_along(across))
    if min(lengths...) < smallest
        lengths = (1.0, 1.0)
    end
    scale = sqrt(sum(areas_m2) / prod(lengths)) / 2
    a, b = scale3(along, scale * lengths[1]), scale3(across, scale * lengths[2])
    return (sub3(sub3(center, a), b), sub3(add3(center, a), b), add3(add3(center, a), b), add3(sub3(center, a), b))
end

"""
    cavity_patches(points, shapes) -> Vector{CavityPatch}

적분점을 요소 크기의 칸, 조건, 법선의 방향마다 모아 조각으로 만든다. 조각이 `LARGEST_PATCH_COUNT`보다 많으면 칸을 키운다.
"""
function cavity_patches(points::Vector{CavityPoint}, shapes)
    growth = 1.0
    while true
        found = Dict{Any, Vector{CavityPoint}}()
        for point in points
            cell_m = growth * point.cell_m
            # 칸의 경계에 있는 면이 두 칸으로 갈리지 않도록 법선의 반대쪽 (물체 안)으로 조금 옮긴 자리로 칸을 정한다.
            inside = sub3(point.place, scale3(point.normal, 1e-3 * cell_m))
            key = (point.condition_number, map(value -> floor(Int, value / cell_m), inside), map(value -> round(Int, 2 * value), point.normal))
            push!(get!(() -> CavityPoint[], found, key), point)
        end
        if length(found) <= LARGEST_PATCH_COUNT
            return [cavity_patch(group, shapes, growth * first(group).cell_m) for group in sort!(collect(values(found)); by=group -> first(group).row)]
        end
        growth *= 1.5
    end
end

# cosθ_a cosθ_b / (π r²)
function view_kernel(place_a, normal_a, place_b, normal_b)
    line = sub3(place_b, place_a)
    square = dot3(line, line)
    if square == 0
        return 0.0
    end
    return max(dot3(normal_a, line), 0.0) * max(-dot3(normal_b, line), 0.0) / (pi * square^2)
end

# 여러 형상 가운데 가장 가까운 표면까지의 부호 거리. 형상의 튜플을 차례로 풀어 형마다 번역되게 한다.
nearest_surface(shapes::Tuple{Shape}, place) = signed_distance(shapes[1], place)
nearest_surface(shapes::Tuple, place) = min(signed_distance(shapes[1], place), nearest_surface(Base.tail(shapes), place))

"""
    is_visible(shapes, a, b, step_m) -> Bool

표면의 두 점 사이를 형상이 막지 않는지. 선을 따라 가장 가까운 표면까지의 거리만큼씩 나아간다. `step_m`은 가장 짧은 걸음이다.
"""
function is_visible(shapes, a, b, step_m::Real)
    line = sub3(b, a)
    total = sqrt(dot3(line, line))
    travelled = step_m
    while travelled < total - step_m
        place = add3(a, scale3(line, travelled / total))
        distance = nearest_surface(shapes, place)
        if distance < -0.1 * step_m
            return false
        end
        travelled += max(distance, step_m / 2)
    end
    return true
end

"""
    view_of_polygon(place, normal, corners) -> Float64

점 (`place`, `normal`)에서 평평한 다각형을 보는 비율. 지평선 아래를 자르고 변마다 더한다 (람베르트의 식):

    F = |Σ_k β_k n · (R_k × R_{k+1}) / |R_k × R_{k+1}|| / (2π),   β_k: R_k와 R_{k+1} 사이의 각

"""
function view_of_polygon(place, normal, corners)
    total = 0.0
    first_kept, last_kept = nothing, nothing
    add_edge(a, b) = begin
        side = cross3(a, b)
        size = norm3(side)
        return size > 0 ? atan(size, dot3(a, b)) * dot3(normal, side) / size : 0.0
    end
    for k in eachindex(corners)
        a, b = sub3(corners[k], place), sub3(corners[mod1(k + 1, length(corners))], place)
        height_a, height_b = dot3(normal, a), dot3(normal, b)
        if height_a <= 0 && height_b <= 0
            continue
        end
        # 지평선 위에 남는 부분 (남는 다각형의 꼭짓점의 차례는 그대로다)
        if height_a < 0
            a = add3(a, scale3(sub3(b, a), height_a / (height_a - height_b)))
        elseif height_b < 0
            b = add3(b, scale3(sub3(a, b), height_b / (height_b - height_a)))
        end
        if last_kept !== nothing && last_kept != a
            total += add_edge(last_kept, a)
        end
        first_kept = first_kept === nothing ? a : first_kept
        total += add_edge(a, b)
        last_kept = b
    end
    if first_kept !== nothing && last_kept != first_kept
        total += add_edge(last_kept, first_kept)
    end
    return abs(total) / (2 * pi)
end

# 직사각형의 3 × 3 가우스 점에서 잰 평균 비율. 점이 상대 면의 뒤에 있으면 0이다.
function mean_view(from::CavityPatch, to::CavityPatch)
    (a, b, _, d) = from.corners
    along, across = sub3(b, a), sub3(d, a)
    total = 0.0
    for (u, weight_u) in PATCH_GAUSS, (v, weight_v) in PATCH_GAUSS
        place = add3(a, add3(scale3(along, u), scale3(across, v)))
        if dot3(to.normal, sub3(place, to.center)) > 1e-9 * to.radius_m
            total += weight_u * weight_v * view_of_polygon(place, from.normal, to.corners)
        end
    end
    return total
end

const PATCH_GAUSS = ((0.5 - sqrt(0.15), 5 / 18), (0.5, 8 / 18), (0.5 + sqrt(0.15), 5 / 18))

"""
    patch_exchange(first_patch, second_patch, shapes) -> Float64

두 조각의 S_ij = A_i F_ij (m²).

- 먼 조각: 직사각형의 2 × 2 가우스 점끼리의 평균. 가운데 점끼리 서로 보이는지만 본다.
- 가까운 조각: 같은 직사각형끼리 `mean_view`로 양쪽에서 잰 값의 평균. 조각의 점끼리 서로 보이는 몫을 곱한다.
"""
function patch_exchange(first_patch::CavityPatch, second_patch::CavityPatch, shapes)
    distance = norm3(sub3(second_patch.center, first_patch.center))
    step_m = min(first_patch.step_m, second_patch.step_m)
    if distance > FAR_PATCH_DISTANCE * (first_patch.radius_m + second_patch.radius_m)
        value = 0.0
        for place in first_patch.gauss_places, other_place in second_patch.gauss_places
            value += view_kernel(place, first_patch.normal, other_place, second_patch.normal)
        end
        value *= first_patch.area_m2 * second_patch.area_m2 / 16
        return value > 0 && is_visible(shapes, first_patch.center, second_patch.center, step_m) ? value : 0.0
    end
    value = (first_patch.area_m2 * mean_view(first_patch, second_patch) + second_patch.area_m2 * mean_view(second_patch, first_patch)) / 2
    if value == 0
        return 0.0
    end
    total, visible = 0.0, 0.0
    for (place, normal, area_m2) in first_patch.samples, (other_place, other_normal, other_area_m2) in second_patch.samples
        share = view_kernel(place, normal, other_place, other_normal) * area_m2 * other_area_m2
        if share > 0
            total += share
            visible += is_visible(shapes, place, other_place, step_m) ? share : 0.0
        end
    end
    return total > 0 ? value * visible / total : 0.0
end

"""
    exchange_areas(patches, shapes; is_closed) -> Matrix

`shapes`는 형상의 튜플이다.
S_ij (m²)의 대칭 행렬. 닫힌 공동이면 행의 합이 A_i가 되도록 S_ij ← d_i S_ij d_j로 맞춘다. 대칭이 그대로 남는다.
열린 공동에서는 합이 A_i를 넘는 행만 줄인다.
"""
function exchange_areas(patches::Vector{CavityPatch}, shapes; is_closed::Bool)
    count = length(patches)
    exchange = zeros(count, count)
    Threads.@threads :greedy for i in 1:count
        # 한 조각이 자기 자신을 보는 몫은 넣지 않는다. 오목한 면에서도 조각이 작으면 아주 작다.
        for j in (i + 1):count
            exchange[j, i] = patch_exchange(patches[i], patches[j], shapes)
        end
    end
    exchange .+= transpose(exchange)
    areas = [patch.area_m2 for patch in patches]
    sums = vec(sum(exchange; dims=2))
    if is_closed
        # 영역 도형의 두께 때문에 옆면이 아주 조금 섞여 들어올 수 있다. 그런 조각은 자기 자신만 보게 해서 열을 주고받지 않게 한다.
        blind = findall(iszero, sums)
        if sum(view(areas, blind)) > BLIND_AREA_SHARE * sum(areas)
            place = patches[argmax(k -> areas[k], blind)].center
            throw(ArgumentError("a closed radiation cavity has a surface patch near $(place) m that sees no other surface; give `ambient` for an open cavity"))
        end
        for k in blind
            exchange[k, k] = areas[k]
        end
    end
    scales = ones(count)
    for _ in 1:200
        sums = scales .* (exchange * scales)
        if all(k -> is_closed ? abs(sums[k] / areas[k] - 1) < 1e-10 : sums[k] <= areas[k] * (1 + 1e-10), 1:count)
            break
        end
        scales .*= is_closed ? sqrt.(areas ./ sums) : min.(1.0, sqrt.(areas ./ max.(sums, eps())))
    end
    return scales .* exchange .* transpose(scales)
end

"""
    RadiationCavity(name, patches, shapes)

보는 비율을 재고, 되비친 열까지 모두 더하는 행렬을 만든다. H = F J + f_∞ E_∞이고 J = ε E + (1 − ε) H이므로 (E = ⟨T⁴⟩)
(I − F diag(1 − ε)) H = F diag(ε) E + diag(f_∞) E_∞다.
"""
function RadiationCavity(name::AbstractString, patches::Vector{CavityPatch}, shapes)
    has_ambient = [patch.ambient_K !== nothing for patch in patches]
    if any(has_ambient) && !all(has_ambient)
        throw(ArgumentError("radiation cavity $(repr(name)): give `ambient` on every surface (open cavity) or on none (closed cavity)"))
    end
    exchange = exchange_areas(patches, Tuple(shapes); is_closed=!any(has_ambient))
    factors = exchange ./ [patch.area_m2 for patch in patches]
    emissivities = [patch.emissivity for patch in patches]
    system = lu(I - factors .* transpose(1 .- emissivities))
    open_shares = any(has_ambient) ? max.(1 .- vec(sum(factors; dims=2)), 0.0) : zeros(length(patches))
    return RadiationCavity(String(name), patches, exchange, system \ (factors .* transpose(emissivities)),
                           any(has_ambient) ? system \ Matrix(Diagonal(open_shares)) : zeros(0, 0))
end

# 이름마다 공동을 만든다. `shapes`는 시야를 막을 수 있는 모든 부품이다.
function radiation_cavities(points::Vector{CavityPoint}, shapes)
    names = unique(point.condition.cavity for point in points)
    return [RadiationCavity(name, cavity_patches(filter(point -> point.condition.cavity == name, points), shapes), shapes) for name in names]
end

# 조각마다의 평균 Σ wᵢ fᵢ / Σ wᵢ
patch_means(cavity::RadiationCavity, weights, values) =
    [sum(row -> weights[row] * values[row], patch.points) / sum(row -> weights[row], patch.points) for patch in cavity.patches]

# 조각마다 주위에서 들어오는 열 / σ (K⁴). 닫힌 공동이면 0이다.
function ambient_irradiation(cavity::RadiationCavity, t::Real)
    if is_closed(cavity)
        return zeros(length(cavity.patches))
    end
    return cavity.ambient_gather * [evaluate_data(patch.ambient_K, patch.center, t)^4 for patch in cavity.patches]
end

"""
    solve_nonsymmetric(apply, rhs, preconditioner, start; tolerance=1e-10, restart=60, max_iterations=600) -> (x, LinearSolveStats)

오른쪽에 전처리를 둔 GMRES. 공동 복사의 접선은 대칭이 아니므로 공액 기울기법을 쓸 수 없다. `apply(x)`는 A x를 준다.
"""
function solve_nonsymmetric(apply, rhs::Vector{Float64}, preconditioner::IncompleteCholesky, start::Vector{Float64};
                            tolerance::Real=1e-10, restart::Integer=60, max_iterations::Integer=600)
    x = copy(start)
    goal = tolerance * norm(rhs)
    iterations = 0
    residual = rhs - apply(x)
    while norm(residual) > goal && iterations < max_iterations
        size_now = norm(residual)
        basis = [residual / size_now]
        directions = Vector{Float64}[]
        upper = zeros(restart + 1, restart)
        coefficients = Float64[]
        for column in 1:restart
            iterations += 1
            push!(directions, apply_preconditioner!(similar(residual), preconditioner, basis[column]))
            next = apply(directions[column])
            for row in 1:column
                upper[row, column] = dot(basis[row], next)
                next .-= upper[row, column] .* basis[row]
            end
            upper[column + 1, column] = norm(next)
            target = [size_now; zeros(column)]
            block = upper[1:(column + 1), 1:column]
            coefficients = block \ target
            if norm(target - block * coefficients) <= 0.5 * goal || upper[column + 1, column] <= 1e-14 * size_now
                break
            end
            push!(basis, next / upper[column + 1, column])
        end
        for (coefficient, direction) in zip(coefficients, directions)
            x .+= coefficient .* direction
        end
        residual = rhs - apply(x)
    end
    if norm(residual) > max(goal, 1e-8 * norm(rhs))
        throw(ErrorException("the radiation cavity equations did not converge: relative residual $(norm(residual) / norm(rhs))"))
    end
    return x, LinearSolveStats(iterations, norm(residual) / max(norm(rhs), eps()), preconditioner.shift)
end
