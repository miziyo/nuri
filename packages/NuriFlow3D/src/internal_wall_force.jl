# 내부 유동에서 벽이 받는 힘과 토크. 벽의 삼각형을 칸보다 작게 나누고, 조각마다 가까운 칸의 압력과 속도로 응력을 구한다.

"""
    WallPatch

벽 조각 하나. K는 칸 번호의 형식이다 (균일 격자는 `CartesianIndex{3}`, 옥트리는 풀이 값의 번호 `Int`). `center` (m), `area_vector` = Σ 넓이 × 유체 바깥 법선 (m²), `area_m2` = Σ 넓이.
벽 위의 압력은 Σ `pressure_weights` · p, 벽에서 잰 속도 기울기 ∂(u − v)_d/∂y는 Σ `slope_weights[d]` · u_d − `wall_slope[d]`다.
v는 벽과 함께 움직이는 강체의 속도 U + Ω × (x − c)다. v에는 변형이 없으므로 도는 굽은 벽의 마찰도 이 기울기 하나로 정해진다.
"""
struct WallPatch{K}
    center::NTuple{3, Float64}
    area_vector::NTuple{3, Float64}
    area_m2::Float64
    wall_slope::NTuple{3, Float64}
    pressure_weights::Vector{Pair{K, Float64}}
    slope_weights::NTuple{3, Vector{Pair{K, Float64}}}
end

"""
    WallForceSampler(simulation, faces=nothing; center=(0, 0, 0))

벽 면 `faces` (번호나 이름 목록, `nothing`이면 모든 벽)가 받는 힘을 재는 조각 목록. 토크는 점 `center` (m) 둘레로 잰다.
포트 면과 대칭면은 벽이 아니므로 고를 수 없다.
"""
struct WallForceSampler{K}
    patches::Vector{WallPatch{K}}
    center::NTuple{3, Float64}
end

function WallForceSampler(simulation::AbstractInternalFlow, faces=nothing; center=(0.0, 0.0, 0.0))
    region = simulation.region
    catalog = region.wall_region.catalog
    numbers = faces === nothing ? region.wall_region.numbers : NuriGeometry.face_numbers(catalog, faces)
    for number in numbers
        if number ∉ region.wall_region.numbers
            throw(ArgumentError("face $(number) is a port or a symmetry plane, not a wall"))
        end
    end
    pieces = wall_pieces(simulation, numbers)
    solved = solved_faces(simulation)
    patches = Vector{WallPatch{value_index_type(simulation)}}(undef, length(pieces))
    Threads.@threads for index in eachindex(pieces)
        patches[index] = wall_patch(simulation, solved, pieces[index])
    end
    return WallForceSampler{value_index_type(simulation)}(patches, (Float64(center[1]), Float64(center[2]), Float64(center[3])))
end

# 벽 면의 삼각형을 칸보다 작게 나누고, 같은 칸에 있고 방향이 비슷한 조각을 하나로 모은다: (넓이 × 중심, 넓이 벡터, 넓이)의 목록.
# `cuts`의 (축, 좌표) 평면에서 삼각형을 먼저 자르고, 중심이 `keep`에 맞는 것만 모은다.
function wall_pieces(simulation::AbstractInternalFlow, numbers; cuts=(), keep=Returns(true), clip_cells=false)
    catalog = simulation.region.wall_region.catalog
    chosen = Set(numbers)
    h = smallest_cell_size(simulation)
    groups = Dict{NTuple{8, Int}, Tuple{NTuple{3, Float64}, NTuple{3, Float64}, Float64}}()
    for (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
        if face in chosen
            parts = [Tuple(map(vertex -> Tuple(Float64.(catalog.vertices[vertex])), triangle))]
            for (axis, level) in cuts
                parts = [part for whole in parts for part in cut_triangle(whole, axis, level)]
            end
            for part in parts
                if keep(triangle_center(part))
                    if clip_cells
                        grid = simulation.grid
                        triangle_cells(grid, [(p .- grid.origin) ./ h for p in part]) do i, j, k, polygon
                            points = [grid.origin .+ h .* p for p in polygon]
                            for n in 3:length(points)
                                piece = (points[1], points[n - 1], points[n])
                                collect_wall_area!(Returns(h), groups, piece, face, h, (i, j, k))
                            end
                        end
                    else
                        gather_triangle!(point -> local_cell_size(simulation, point), groups, part, face, h)
                    end
                end
            end
        end
    end
    return [groups[key] for key in sort!(collect(keys(groups)))]
end

triangle_center(triangle) = scale3(add3(add3(triangle[1], triangle[2]), triangle[3]), 1 / 3)

# 삼각형을 평면 (축의 좌표 = level)에서 자른 삼각형의 목록. 도는 방향을 지킨다.
function cut_triangle(triangle, axis::Integer, level::Real)
    heights = map(point -> point[axis] - level, triangle)
    if all(>=(0), heights) || all(<=(0), heights)
        return [triangle]
    end
    # 혼자 다른 쪽에 있거나 평면 위에 있는 꼭짓점을 첫째로 돌린다.
    first_one = something(findfirst(==(0), heights), findfirst(k -> count(j -> sign(heights[j]) == sign(heights[k]), 1:3) == 1, 1:3))
    a, b, c = (triangle[mod1(first_one + k, 3)] for k in 0:2)
    p, q, r = (heights[mod1(first_one + k, 3)] for k in 0:2)
    if p == 0
        middle = add3(b, scale3(sub3(c, b), q / (q - r)))
        return [(a, b, middle), (a, middle, c)]
    end
    toward_b = add3(a, scale3(sub3(b, a), p / (p - q)))
    toward_c = add3(a, scale3(sub3(c, a), p / (p - r)))
    return [(a, toward_b, toward_c), (toward_b, b, c), (toward_b, c, toward_c)]
end

# 격자 종류마다 다른 것: 가장 작은 칸, 어떤 자리의 칸, 풀이 면의 집합, 값의 번호와 읽기
smallest_cell_size(simulation::InternalFlowSimulation) = is_refined(simulation) ? flow_levels(simulation)[end].grid.h : simulation.grid.h
local_cell_size(simulation::InternalFlowSimulation, point) = level_at(simulation, point).grid.h
# 벽 옆을 나눈 격자의 첫 단계에는 가는 면의 평균이 들어 있으므로 열린 면을 모두 읽을 수 있다.
solved_faces(simulation::InternalFlowSimulation) = is_refined(simulation) ? open_face_sets(simulation) : map(Set, simulation.cuts.faces)
open_face_sets(simulation::InternalFlowSimulation) =
    ntuple(d -> Set(cell for cell in interior_cells(simulation.grid) if cell[d] > 2 && simulation.cuts.aperture[cell, d] > 0), 3)
value_index_type(::InternalFlowSimulation) = CartesianIndex{3}
read_velocity(simulation::InternalFlowSimulation, cell::CartesianIndex{3}, d::Integer) = simulation.u[cell, d]

# 가장 긴 변이 칸보다 짧아질 때까지 삼각형을 반으로 나누며 묶음마다 (넓이 × 중심, 넓이 벡터, 넓이)를 더한다.
# `size_at(점)`은 그 자리의 칸 크기다.
function gather_triangle!(size_at, groups, triangle, face::Integer, h::Real)
    lengths = ntuple(k -> norm3(sub3(triangle[mod1(k + 1, 3)], triangle[k])), 3)
    longest = argmax(lengths)
    if lengths[longest] > h
        a, b, c = triangle[longest], triangle[mod1(longest + 1, 3)], triangle[mod1(longest + 2, 3)]
        middle = scale3(add3(a, b), 0.5)
        gather_triangle!(size_at, groups, (a, middle, c), face, h)
        gather_triangle!(size_at, groups, (middle, b, c), face, h)
        return groups
    end
    return collect_wall_area!(size_at, groups, triangle, face, h, nothing)
end

function collect_wall_area!(size_at, groups, triangle, face, h, cell)
    vector = scale3(cross3(sub3(triangle[2], triangle[1]), sub3(triangle[3], triangle[1])), 0.5)
    area = norm3(vector)
    if area == 0
        return groups
    end
    center = triangle_center(triangle)
    local_h = size_at(center)
    indices = isnothing(cell) ? ntuple(d -> floor(Int, center[d] / local_h), 3) : cell
    key = (Int(face), round(Int, log2(local_h / h)), indices..., ntuple(d -> round(Int, 2 * vector[d] / area), 3)...)
    moment, total, total_area = get(groups, key, ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0))
    groups[key] = (add3(moment, scale3(center, area)), add3(total, vector), total_area + area)
    return groups
end

const CUBIC_PENALTY = 3.0
const BEND_PENALTY = 1.0

"""
    wall_patch(simulation, solved, piece) -> WallPatch

벽 조각에서 유체 쪽 2칸 안의 값에 최소 제곱으로 맞춘다. y는 벽까지의 거리, (s, t)는 조각 중심에서 잰 접선 좌표다.

- 속도: u − v = y (a + b y + c y² + e s + f t + g s² + k s t + l t²). a가 벽에서의 기울기다. 벽에서 늘 u = v다.
  y³ 항은 맥동 흐름처럼 벽 근처에서 급히 휘는 속도에 필요하다. 그러나 매끈한 흐름에서는 잡음을 키운다.
  그래서 c에 작은 벌칙 `CUBIC_PENALTY`를 준다.
  s², s t, t² 항은 굽은 벽에 필요하다. 벽을 따라 가면 벽에 나란한 속도의 방향이 돌아간다. 벌칙은 `BEND_PENALTY`다.
- 압력: p = p₀ + p₁ y + p₂ s + p₃ t. p₀가 벽 위의 압력이다.

옥트리에서는 벽 조각이 있는 칸과 그 안쪽 칸의 크기가 다를 수 있다. 그러면 조각과 같은 크기의 칸이 모자란다.
그때는 이웃한 크기의 칸으로도 맞춰 보고 가장 나은 것을 쓴다 (`best_fit`).
"""
function wall_patch(simulation::AbstractInternalFlow, solved, piece)
    moment, area_vector, area = piece
    center = scale3(moment, 1 / area)
    lookups = patch_lookups(simulation, solved, center)
    frame = plane_frame(scale3(area_vector, 1 / norm3(area_vector)))
    slopes = ntuple(d -> best_fit(lookup -> fit_slope(lookup, center, frame, d), lookups), 3)
    pressure = best_fit(lookup -> fit_pressure(lookup, center, frame), lookups)
    reach = WALL_REACH_CELLS * first(lookups).grid.h
    wall = nearest_sliding_wall(simulation.region, sub3(center, scale3(frame[3], simulation.region.nudge_m)), reach)
    wall_slope = ntuple(3) do d
        wall === nothing ? 0.0 : sum(weight * wall_velocity(wall, face_center(slopes[d].lookup.grid, cell, d))[d] for (cell, weight) in slopes[d].weights; init=0.0)
    end
    pressure_values = [pressure_index(pressure.lookup, cell) => weight for (cell, weight) in pressure.weights]
    velocity_values = ntuple(d -> [velocity_index(slopes[d].lookup, cell, d) => weight for (cell, weight) in slopes[d].weights], 3)
    return WallPatch{value_index_type(simulation)}(center, area_vector, area, wall_slope, pressure_values, velocity_values)
end

# 칸이 벽 너머 다른 통로에 있지 않게, 평면에서 잰 높이가 벽까지의 거리와 비슷한 것만 쓴다.
in_reach(height, distance, margin, h) = distance > 0 && height > 0 && abs(height - distance) < margin && distance < 4 * h

# 벽에서의 속도 기울기. 모서리에서는 옆 벽에 더 가까운 점의 속도가 이 벽의 기울기를 흐리므로 더 좁은 한계를 쓴다.
function fit_slope(lookup, center, frame, d::Integer)
    grid = lookup.grid
    return fit_weights(cell -> face_center(grid, cell, d), grid, center, frame, grid.h, :shear) do cell, height
        has_velocity(lookup, cell, d) || return NaN
        distance = patch_distance(lookup, cell, d)
        return in_reach(height, distance, 0.5 * grid.h, grid.h) ? distance : NaN
    end
end

# 벽 위의 압력
function fit_pressure(lookup, center, frame)
    grid = lookup.grid
    return fit_weights(cell -> cell_center(grid, cell), grid, center, frame, grid.h, :value) do cell, height
        has_pressure(lookup, cell) || return NaN
        distance = center_distance(lookup, cell)
        return in_reach(height, distance, 2 * grid.h, grid.h) ? distance : NaN
    end
end

# 칸 중심에서 벽까지의 거리. 여섯 면에서 잰 거리의 평균으로 어림한다.
center_distance(lookup, cell) = sum(patch_distance(lookup, cell, d) + patch_distance(lookup, cell + unit_offset(d), d) for d in 1:3) / 6

const EXACT_FIT_ERROR = 1e-6

# 처음으로 점이 넉넉한 (1차식을 정확히 재는) 격자의 맞춤. 없으면 오차가 가장 작은 것.
function best_fit(fit, lookups)
    best_lookup = first(lookups)
    best_weights, smallest_error = fit(best_lookup)
    for lookup in Iterators.drop(lookups, 1)
        if smallest_error < EXACT_FIT_ERROR
            break
        end
        weights, fit_error = fit(lookup)
        if fit_error < smallest_error
            best_lookup, best_weights, smallest_error = lookup, weights, fit_error
        end
    end
    return (lookup=best_lookup, weights=best_weights)
end

# 벽 조각이 읽는 격자. 벽까지의 거리 (`patch_distance`), 풀이 값이 있는지, 값의 번호를 준다.
# 함수를 담은 묶음이 아니라 구조체로 둔다. 함수를 담으면 Julia가 번역하는 데 20초 가까이 쓴다.
struct UniformLookup{S <: InternalFlowSimulation}
    simulation::S
    solved::NTuple{3, Set{CartesianIndex{3}}}
    grid::StaggeredGrid
end

patch_distance(lookup::UniformLookup, cell, d::Integer) = lookup.simulation.cuts.distance[cell, d]
has_velocity(lookup::UniformLookup, cell, d::Integer) = cell in lookup.solved[d]
has_pressure(lookup::UniformLookup, cell) = has_pressure(lookup.simulation.poisson, cell)
velocity_index(::UniformLookup, cell, ::Integer) = cell
pressure_index(::UniformLookup, cell) = cell

# 읽을 격자들. 먼저 쓸 것부터 적는다.
patch_lookups(simulation::InternalFlowSimulation, solved, center) = [UniformLookup(simulation, solved, simulation.grid)]

# 최소 제곱 첫 계수의 가중치와 그 오차. 오차는 벌칙이 없는 항들을 가중치가 얼마나 틀리게 재는지다 (0이면 정확하다).
# `quantity`는 벽 위의 값 (`:value`) 또는 벽에서의 기울기다. 기울기는 스칼라 (`:slope`, 온도)와 벡터의 성분 (`:shear`, 속도)이 있다. 굽은 벽의 항은 `:shear`에만 쓴다. `:wall_value`는 벽에서의 기울기가 0인 (또는 미리 뺀) 양의 벽 위의 값이다.
# `place(cell)`은 값이 있는 위치다. `distance_at(cell, 평면에서 잰 높이)`는 벽까지의 거리이고, 쓰지 않을 점이면 NaN이다.
# 거리를 찾는 데 시간이 많이 들므로 먼 점은 거리를 묻기 전에 뺀다. 벽에서 1칸 (기울기)이나 1.5칸 (값) 떨어진 점 둘레를 무겁게 센다.
function fit_weights(distance_at, place, grid::StaggeredGrid, center, frame, h::Real, quantity::Symbol)
    is_slope = quantity in (:slope, :shear)
    # 두께에 칸이 하나뿐인 방향 (2D 흐름)으로는 값이 변하지 않으므로 칸의 가운데에서 맞춘다.
    center = ntuple(a -> grid.dims[a] == 1 ? grid.origin[a] + h / 2 : center[a], 3)
    focus = sub3(center, scale3(frame[3], (is_slope ? 1.0 : 1.5) * h))
    # 대칭면 사이에 칸이 몇 개뿐인 축에서는 있는 칸만 읽는다.
    middle = ntuple(3) do a
        lowest, highest = grid.dims[a] >= 5 ? (4, grid.dims[a] - 1) : (2, grid.dims[a] + 1)
        clamp(round(Int, (focus[a] - grid.origin[a]) / h + 1.5), lowest, highest)
    end
    inside = interior_cells(grid)
    cells = CartesianIndex{3}[]
    rows = NTuple{8, Float64}[]
    importance = Float64[]
    for shift in CartesianIndices((-2:2, -2:2, -2:2))
        cell = CartesianIndex(middle) + shift
        if cell ∉ inside
            continue
        end
        position = place(cell)
        range = norm3(sub3(position, focus)) / h
        if range > 2.5
            continue
        end
        offset = sub3(position, center)
        distance = distance_at(cell, -dot3(offset, frame[3]))
        if isnan(distance)
            continue
        end
        y = distance / h
        s, t = dot3(offset, frame[1]) / h, dot3(offset, frame[2]) / h
        push!(cells, cell)
        push!(rows, fit_terms(quantity, y, s, t))
        push!(importance, exp(-range^2 / 2))
    end
    if isempty(cells)
        return Pair{CartesianIndex{3}, Float64}[], 1.0
    end
    penalties = quantity == :shear ? [3 => CUBIC_PENALTY, 6 => BEND_PENALTY, 7 => BEND_PENALTY, 8 => BEND_PENALTY] : [3 => CUBIC_PENALTY]
    column_count = quantity == :shear ? 8 : 5
    matrix = [rows[row][column] for row in eachindex(rows), column in 1:column_count]
    penalty_rows = [column == penalized ? penalty : 0.0 for (penalized, penalty) in penalties, column in 1:column_count]
    root = sqrt.(importance)
    weights = first_coefficient_weights([root .* matrix; penalty_rows])[1:length(cells)] .* root
    fit_error = maximum(column -> abs(dot(weights, view(matrix, :, column)) - (column == 1)), (1, 2, 4, 5))
    if is_slope
        weights = weights ./ h
    end
    return [cell => weight for (cell, weight) in zip(cells, weights)], fit_error
end

# 맞춤 식의 항. 첫 항의 계수가 찾는 값이다.
function fit_terms(quantity::Symbol, y::Float64, s::Float64, t::Float64)
    if quantity in (:slope, :shear)
        return (y, y * y, y * y * y, y * s, y * t, y * s * s, y * s * t, y * t * t)
    end
    return (1.0, quantity == :value ? y : y * y, 0.0, s, t, 0.0, 0.0, 0.0)
end

const WELL_CONDITIONED_LIMIT = 1e5

"""
    first_coefficient_weights(matrix) -> Vector{Float64}

최소 제곱 해의 첫 계수를 재는 가중치. `pinv(matrix; rtol=1e-6)`의 첫 줄과 같다.
열이 서로 독립이면 (조건수의 위 한계가 `WELL_CONDITIONED_LIMIT`보다 작으면) QR 분해로 더 빨리 구한다.
좁은 틈에서 점이 모자라면 `pinv`가 가장 작은 계수를 고른다.
"""
function first_coefficient_weights(matrix::Matrix{Float64})
    row_count, column_count = size(matrix)
    basis = copy(matrix)
    upper = zeros(column_count, column_count)
    independent = row_count >= column_count
    for column in 1:column_count
        # 수정 그람-슈미트. 앞 열의 방향을 하나씩 뺀다.
        for earlier in 1:(column - 1)
            shared = sum(row -> basis[row, earlier] * basis[row, column], 1:row_count)
            upper[earlier, column] = shared
            for row in 1:row_count
                basis[row, column] -= shared * basis[row, earlier]
            end
        end
        size_left = sqrt(sum(row -> basis[row, column]^2, 1:row_count))
        upper[column, column] = size_left
        if size_left == 0
            independent = false
            break
        end
        for row in 1:row_count
            basis[row, column] /= size_left
        end
    end
    if independent
        inverse = inv(UpperTriangular(upper))
        if norm(upper) * norm(inverse) < WELL_CONDITIONED_LIMIT
            return basis * inverse[1, :]
        end
    end
    return pinv(matrix; rtol=1e-6)[1, :]
end

"""
    wall_force(simulation, sampler) -> (pressure, friction, moment)

벽이 유체에서 받는 압력 힘과 마찰 힘 (N), 두 힘이 만드는 토크 (N·m). 압력은 포트에 준 압력과 같은 기준에서 잰다.

    F_압력 = Σ p n A,   F_마찰 = Σ μ ∂(u − v)_접선/∂y A   (n은 유체 바깥 법선, y는 벽에서 유체 쪽 거리)
"""
function wall_force(simulation::AbstractInternalFlow, sampler::WallForceSampler)
    pressure_force = (0.0, 0.0, 0.0)
    friction_force = (0.0, 0.0, 0.0)
    moment = (0.0, 0.0, 0.0)
    for patch in sampler.patches
        normal = scale3(patch.area_vector, 1 / norm3(patch.area_vector))
        pressure = simulation.density * sum(weight * simulation.pressure[cell] for (cell, weight) in patch.pressure_weights; init=0.0)
        push_force = scale3(patch.area_vector, pressure)
        drag_force = scale3(wall_stress(simulation, patch, normal), simulation.density * patch.area_m2)
        pressure_force = add3(pressure_force, push_force)
        friction_force = add3(friction_force, drag_force)
        moment = add3(moment, cross3(sub3(patch.center, sampler.center), add3(push_force, drag_force)))
    end
    return (pressure=pressure_force, friction=friction_force, moment=moment)
end

# 유체가 벽을 끄는 응력을 밀도로 나눈 값 (m²/s²)
wall_stress(simulation::AbstractInternalFlow, patch::WallPatch, normal) = laminar_wall_stress(simulation, patch, normal)
function wall_stress(simulation::InternalFlowSimulation, patch::WallPatch, normal)
    return simulation.turbulence === nothing ? laminar_wall_stress(simulation, patch, normal) : turbulent_wall_stress(level_at(simulation, sub3(patch.center, scale3(normal, simulation.region.nudge_m))), patch.center, normal)
end

function laminar_wall_stress(simulation::AbstractInternalFlow, patch::WallPatch, normal)
    slope = ntuple(d -> sum(weight * read_velocity(simulation, cell, d) for (cell, weight) in patch.slope_weights[d]; init=0.0) - patch.wall_slope[d], 3)
    return scale3(sub3(slope, scale3(normal, dot3(slope, normal))), simulation.nu)
end
