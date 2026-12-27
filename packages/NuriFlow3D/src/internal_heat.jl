# 내부 유동의 온도. 풀어 둔 정상 흐름의 유량으로 칸마다 열의 균형을 세워 정상 온도를 한 번에 푼다.
#   ∇·(ρ c u T) = ∇·(k ∇T),  벽에서 온도, 열유속, 또는 바깥 유체와의 대류
# 온도는 흐름을 바꾸지 않는다 (부력과 물성의 온도 변화는 없다). 점성 마찰의 열도 넣지 않는다.
# 균일 격자와 옥트리를 칸과 면의 목록 (`HeatMesh`)으로 바꿔 같은 식으로 푼다.

abstract type WallHeat end

"""
    FixedWallTemperature(temperature_K)

벽의 온도를 정한다 (K).
"""
struct FixedWallTemperature <: WallHeat
    temperature_K::Float64
end

"""
    WallTemperatureField(temperatures_K)

벽 조각마다 다른 온도 (K). 순서는 `wall_patches`가 주는 조각의 순서다. 고체의 온도를 유체에 넘길 때 쓴다.
"""
struct WallTemperatureField <: WallHeat
    temperatures_K::Vector{Float64}
end

# 온도를 정한 벽. 벽에서는 온도의 기울기를 읽는다.
const GivenWallTemperature = Union{FixedWallTemperature, WallTemperatureField}

"""
    WallHeatFlux(flux_W_m2)

벽에서 유체로 들어가는 열유속을 정한다 (W/m²). 0이면 단열이다.
"""
struct WallHeatFlux <: WallHeat
    flux_W_m2::Float64
end

"""
    WallConvection(h_W_m2K, ambient_K)

벽 바깥이 온도 `ambient_K` (K)인 유체에 닿아 있다. 들어오는 열유속은 h (T_바깥 − T_벽)이다. 벽의 두께는 h에 넣는다.
"""
struct WallConvection <: WallHeat
    h_W_m2K::Float64
    ambient_K::Float64

    function WallConvection(h_W_m2K::Real, ambient_K::Real)
        h_W_m2K >= 0 || throw(ArgumentError("the convection coefficient must not be negative, got $(h_W_m2K)"))
        return new(h_W_m2K, ambient_K)
    end
end

# 온도의 기준점을 `shift_K`만큼 옮긴 조건
move_temperature(condition::FixedWallTemperature, shift_K::Real) = FixedWallTemperature(condition.temperature_K + shift_K)
move_temperature(condition::WallTemperatureField, shift_K::Real) = WallTemperatureField(condition.temperatures_K .+ shift_K)
move_temperature(condition::WallHeatFlux, shift_K::Real) = condition
move_temperature(condition::WallConvection, shift_K::Real) = WallConvection(condition.h_W_m2K, condition.ambient_K + shift_K)

"""
    HeatBoundary(name, faces, condition, within=nothing)

벽 면 `faces` (번호 목록)에 주는 열 조건. 표에 없는 벽은 단열이다. `within`은 상자의 두 모서리 (m)이고, 주면 면에서 그 상자 안에 있는
부분에만 조건을 준다. 같은 면을 `within` 없이 한 번 더 적으면 그 상자들 밖의 나머지에 조건을 준다. 벽을 칸보다 작은 조각으로 나눠 조각의 중심으로 고르므로, 상자의 경계가 칸의 경계와 맞지 않으면 넓이가 조금 다르다.
"""
struct HeatBoundary
    name::String
    faces::Vector{Int}
    condition::WallHeat
    within::Union{Nothing, NTuple{2, NTuple{3, Float64}}}
end

HeatBoundary(name, faces, condition) = HeatBoundary(name, faces, condition, nothing)

is_in_box(box, point) = all(box[1] .<= point .<= box[2])

# 점이 이 조건을 받는 자리인지. 상자가 없는 조건은 같은 면에 있는 다른 조건의 상자를 뺀 나머지다.
function takes_point(boundary::HeatBoundary, boundaries, point)
    if boundary.within !== nothing
        return is_in_box(boundary.within, point)
    end
    return !any(other -> other.within !== nothing && !isdisjoint(other.faces, boundary.faces) && is_in_box(other.within, point), boundaries)
end

# 칸 사이의 면. `position`은 열린 부분의 가운데, `flow_m3_s`는 아래 칸에서 위 칸으로 가는 유량, `mixing_m2_s`는 난류가 열을 섞는 확산 계수
# ν_t/Pr_t (층류에서는 0)이다.
struct HeatFace
    lower::Int
    upper::Int
    axis::Int
    position::NTuple{3, Float64}
    area_m2::Float64
    flow_m3_s::Float64
    mixing_m2_s::Float64
end

# 포트의 칸 면. `inflow_m3_s`는 들어오는 유량이다 (나가면 음수).
struct HeatPortFace
    port::Int
    cell::Int
    position::NTuple{3, Float64}
    inflow_m3_s::Float64
end

"""
    HeatWallPatch

벽 조각 하나. `number`는 조건 `boundary` 안의 순서, `cell`은 열을 받는 칸, `weights`는 벽의 값을 읽는 칸의 무게다: 온도를 정한 벽에서는 기울기 ∂T/∂y = Σ w (T − T_벽),
다른 벽에서는 벽 온도 T_벽 = Σ w T − (∂T/∂y) `mean_distance_m`이다. `normal`은 유체 바깥쪽 단위 벡터다. y는 벽에서 유체 쪽 거리다.
`film_m`은 벽과 칸 사이의 열저항과 같은 저항을 갖는 멈춘 유체의 두께이고, 반복 풀이를 돕는 행렬만 읽는다.

난류에서는 벽 옆의 온도 차이를 온도의 벽 법칙으로 정한다 (`turbulent_patch`). 이때 ∂T/∂y는 실제 기울기가 아니라 (열유속)/k이다.
"""
struct HeatWallPatch
    boundary::Int
    number::Int
    cell::Int
    center::NTuple{3, Float64}
    normal::NTuple{3, Float64}
    area_m2::Float64
    mean_distance_m::Float64
    weights::Vector{Pair{Int, Float64}}
    film_m::Float64
end

"""
    HeatMesh

온도를 푸는 칸과 면의 목록. `gradient_cells`와 `gradient_weights`는 칸마다 (`gradient_start`로 나눈) 이웃 칸과 기울기 무게다:
∇T = Σ w (T_이웃 − T_칸).

벽에 잘려 중심이 벽 속에 있는 칸은 따로 풀지 않는다. 열은 옆의 온전한 칸 `owners`에 합쳐 세고, 온도는 그 칸에서 1차식으로 잇는다.
작은 칸을 따로 풀면 좁은 면으로 많은 열이 지나 온도가 튄다. 온전한 칸은 `owners`가 자기 자신이다.
"""
struct HeatMesh
    centers::Vector{NTuple{3, Float64}}
    sizes::Vector{Float64}
    owners::Vector{Int}
    faces::Vector{HeatFace}
    port_faces::Vector{HeatPortFace}
    patches::Vector{HeatWallPatch}
    gradient_start::Vector{Int}
    gradient_cells::Vector{Int}
    gradient_weights::Vector{NTuple{3, Float64}}
end

"""
    WallHeatSample

벽 조각 하나의 결과: 조건의 번호, 중심 (m), 넓이 (m²), 유체로 들어가는 열유속 (W/m²), 벽 온도 (K).
"""
struct WallHeatSample
    boundary::Int
    center::NTuple{3, Float64}
    area_m2::Float64
    flux_W_m2::Float64
    temperature_K::Float64
end

"""
    HeatSolution

- `temperature`: 온도 (K). 균일 격자는 칸 배열 (유체가 없는 칸은 `NaN`), 벽 옆을 나눈 격자는 `LevelTemperature`, 옥트리는 칸 번호 순서의 목록이다.
- `port_temperatures_K`: 포트마다 유량으로 평균한 온도. 유체가 나가는 포트에서는 풀이 결과, 들어오는 포트에서는 준 값이다.
  유량이 0인 포트에서는 포트 옆 칸의 평균이다.
- `wall_heat_W`: `boundaries` 순서로 유체에 들어가는 열. `wall_temperatures_K`: 벽 온도의 (넓이 평균, 최솟값, 최댓값).
- `wall`: 벽 조각마다 열유속과 온도. `mean_temperature_K`: 포트로 드나드는 유체의 온도를 유량으로 평균한 값.
- `balance_W`: 포트로 나간 열 − 들어온 열 − 벽에서 받은 열 − 기체가 받은 복사. 0에 가까워야 한다.
- `wall_radiation_W`: `boundaries` 순서로 벽이 내보내는 복사 − 받는 복사. 기체의 복사를 풀지 않으면 비어 있다.
"""
struct HeatSolution{T, S <: AbstractInternalFlow}
    simulation::S
    temperature::T
    boundaries::Vector{HeatBoundary}
    port_temperatures_K::Vector{Float64}
    wall_heat_W::Vector{Float64}
    wall_temperatures_K::Vector{NTuple{3, Float64}}
    wall::Vector{WallHeatSample}
    mean_temperature_K::Float64
    conductivity::Float64
    balance_W::Float64
    iterations::Int
    wall_radiation_W::Vector{Float64}
end

# (번호 표, 칸 중심, 칸 크기, 중심이 유체 안인지). 번호 표는 격자의 칸을 온도의 번호로 바꾼다: 균일 격자는 배열, 벽 옆을 나눈 격자는 `LevelNumbers`, 옥트리는 목록
function heat_cells(simulation::InternalFlowSimulation)
    if is_refined(simulation)
        return refined_heat_cells(simulation)
    end
    grid = simulation.grid
    numbers = zeros(Int, array_size(grid))
    cells = [cell for cell in interior_cells(grid) if has_pressure(simulation.poisson, cell)]
    numbers[cells] = 1:length(cells)
    lookup = UniformLookup(simulation, solved_faces(simulation), grid)
    return numbers, [cell_center(grid, cell) for cell in cells], fill(grid.h, length(cells)), [center_distance(lookup, cell) > 0 for cell in cells]
end

function heat_cells(simulation::InternalOctreeSimulation)
    grid = simulation.grid
    numbers = zeros(Int, length(grid.cells))
    selected = findall(grid.active_cells)
    numbers[selected] = 1:length(selected)
    levels = [level_grid(grid, grid.cells[number][1]) for number in selected]
    lookups = [LevelLookup(simulation, level, level_grid(grid, level)) for level in 0:(length(grid.grids) - 1)]
    inside = [center_distance(lookups[grid.cells[number][1] + 1], grid.cells[number][2]) > 0 for number in selected]
    return numbers, [cell_center(level, grid.cells[number][2]) for (level, number) in zip(levels, selected)], [level.h for level in levels], inside
end

# 면의 열린 부분의 가운데
function open_center(grid::StaggeredGrid, distance, cell::CartesianIndex{3}, d::Integer)
    shift = open_part(distance, cell, d, grid.h).shift
    axes = tangent_axes(d)
    center = face_center(grid, cell, d)
    return ntuple(a -> center[a] + (a == axes[1] ? shift[1] : a == axes[2] ? shift[2] : 0.0) * grid.h, 3)
end

function heat_faces(simulation::InternalFlowSimulation, numbers)
    grid, cuts = simulation.grid, simulation.cuts
    flux = face_flux!(simulation.face_flux, simulation, simulation.u)
    faces = HeatFace[]
    for d in 1:3, cell in cuts.faces[d]
        lower, upper = numbers[cell - unit_offset(d)], numbers[cell]
        if lower > 0 && upper > 0
            push!(faces, HeatFace(lower, upper, d, open_center(grid, cuts.distance, cell, d), cuts.aperture[cell, d] * grid.h^2, flux[cell, d] * grid.h^2,
                                  heat_mixing(simulation.turbulence, cell, d)))
        end
    end
    return faces, heat_port_faces(simulation, numbers, flux)
end

function heat_port_faces(simulation::InternalFlowSimulation, numbers, flux)
    grid, cuts = simulation.grid, simulation.cuts
    port_faces = HeatPortFace[]
    for (number, opening) in enumerate(simulation.openings), (cell, face, d, side) in opening_faces(opening)
        push!(port_faces, HeatPortFace(number, numbers[cell], open_center(grid, cuts.distance, face, d), -side * flux[face, d] * grid.h^2))
    end
    return port_faces
end

# 포트의 칸 면마다 (유체 쪽 칸, 면 번호, 축, 바깥 방향)
opening_faces(opening::PortOpening) =
    [(opening.port.side < 0 ? face : face - unit_offset(opening.port.axis), face, opening.port.axis, opening.port.side) for face in opening.faces]
opening_faces(opening::SlantedOpening) = [(inner_cell(face), face.cell, face.axis, face.side) for face in opening.faces]

function heat_faces(simulation::InternalOctreeSimulation, numbers)
    grid = simulation.grid
    net_outflow!(simulation.source, simulation, simulation.u)
    center_of(f) = open_center(level_grid(grid, grid.faces[f][1]), grid.distances[grid.faces[f][1] + 1], grid.faces[f][2], grid.faces[f][3])
    faces = HeatFace[]
    for f in eachindex(grid.faces)
        if grid.solved_faces[f] && grid.aperture[f] > 0
            lower, upper = numbers[grid.lower_cells[f]], numbers[grid.upper_cells[f]]
            push!(faces, HeatFace(lower, upper, grid.faces[f][3], center_of(f), grid.aperture[f] * face_size(grid, f)^2, simulation.face_flux[f], 0.0))
        end
    end
    port_faces = [HeatPortFace(number, numbers[cell], center_of(f), -side * simulation.face_flux[f])
                  for (number, opening) in enumerate(simulation.openings) for (f, side, cell) in zip(opening.faces, opening.sides, opening.cells)]
    return faces, port_faces
end

# 벽 조각의 열을 받는 칸. 조각이 있는 칸을 풀지 않으면 둘레에서 가장 가까운 칸이다.
function patch_cell(simulation::InternalFlowSimulation, numbers, point)
    grid = simulation.grid
    return nearest_solved_cell(grid, point) do cell
        numbers[cell]
    end
end

function patch_cell(simulation::InternalOctreeSimulation, numbers, point)
    grid = simulation.grid
    level = local_level(grid, point)
    return nearest_solved_cell(level_grid(grid, level), point) do cell
        leaf = covering_leaf(grid.tree, grid.grids, level, cell)
        number = leaf isa Tuple ? get(grid.cell_numbers, leaf, 0) : 0
        number == 0 ? 0 : numbers[number]
    end
end

function nearest_solved_cell(number_at, grid::StaggeredGrid, point)
    index = CartesianIndex(ntuple(a -> clamp(floor(Int, (point[a] - grid.origin[a]) / grid.h) + 2, 2, grid.dims[a] + 1), 3))
    if number_at(index) > 0
        return number_at(index)
    end
    best, best_distance = 0, Inf
    for cell in intersect(interior_cells(grid), index - oneunit(index):index + oneunit(index))
        distance = norm3(sub3(cell_center(grid, cell), point))
        if distance < best_distance && number_at(cell) > 0
            best, best_distance = number_at(cell), distance
        end
    end
    return best
end

# 중심이 벽 속인 칸마다 열을 합칠 칸. 열린 면이 가장 넓은 쪽의 온전한 칸이고, 없으면 이미 정한 이웃을 따라간다.
function owner_cells(faces, inside)
    owners = [is_inside ? cell : 0 for (cell, is_inside) in enumerate(inside)]
    while true
        best_area = zeros(length(owners))
        chosen = zeros(Int, length(owners))
        for face in faces, (cell, other) in ((face.lower, face.upper), (face.upper, face.lower))
            if owners[cell] == 0 && owners[other] != 0 && face.area_m2 > best_area[cell]
                best_area[cell], chosen[cell] = face.area_m2, owners[other]
            end
        end
        if all(==(0), chosen)
            break
        end
        owners .= max.(owners, chosen)
    end
    # 온전한 칸과 이어지지 않은 칸은 그대로 푼다.
    return [owner == 0 ? cell : owner for (cell, owner) in enumerate(owners)]
end

# 기울기 무게: 온전한 이웃 칸의 값에 거리로 무게를 준 최소 제곱 1차식. 벽 옆 칸은 이웃이 한쪽에만 있을 수 있으므로 이웃의 이웃도 쓴다.
# 온전하지 않은 칸은 무게가 없다. 합친 칸의 기울기를 그대로 쓴다.
function gradient_table(centers, sizes, owners, faces)
    neighbors = [Int[] for _ in centers]
    sides = zeros(UInt8, length(centers))
    for face in faces
        if owners[face.lower] == face.lower && owners[face.upper] == face.upper
            push!(neighbors[face.lower], face.upper)
            push!(neighbors[face.upper], face.lower)
            sides[face.lower] |= 0x02 << (2 * (face.axis - 1))
            sides[face.upper] |= 0x01 << (2 * (face.axis - 1))
        end
    end
    rows = Vector{Tuple{Vector{Int}, Vector{NTuple{3, Float64}}}}(undef, length(centers))
    Threads.@threads for cell in eachindex(centers)
        chosen = neighbors[cell]
        if sides[cell] != 0x3f
            chosen = setdiff(union(chosen, (neighbors[other] for other in chosen)...), cell)
        end
        rows[cell] = (chosen, gradient_weights(centers, sizes[cell], cell, chosen))
    end
    start = cumsum([1; [length(row[1]) for row in rows]])
    return start, collect(Iterators.flatten(row[1] for row in rows)), collect(Iterators.flatten(row[2] for row in rows))
end

function gradient_weights(centers, h::Real, cell::Integer, chosen)
    if isempty(chosen)
        return NTuple{3, Float64}[]
    end
    offsets = [scale3(sub3(centers[other], centers[cell]), 1 / h) for other in chosen]
    importance = [1 / dot3(offset, offset) for offset in offsets]
    matrix = [sum(importance[k] * offsets[k][a] * offsets[k][b] for k in eachindex(chosen)) for a in 1:3, b in 1:3]
    inverse = pinv(Symmetric(matrix); rtol=1e-6)
    return [ntuple(a -> importance[k] * sum(inverse[a, b] * offsets[k][b] for b in 1:3) / h, 3) for k in eachindex(chosen)]
end

# 조건 하나가 받는 벽 조각. 면 번호의 차례로 놓인다 (`wall_pieces`).
function boundary_pieces(simulation::AbstractInternalFlow, boundaries::Vector{HeatBoundary}, boundary::HeatBoundary, faces=boundary.faces)
    cuts = [(axis, corner[axis]) for other in boundaries if other.within !== nothing for corner in other.within for axis in 1:3]
    # 층류는 칸별로 열유속을 적분한다. 난류는 벽 법칙과 같은 표본을 유지한다.
    return wall_pieces(simulation, faces; cuts, clip_cells=closed_heat_mesh(simulation) && !solves_turbulence(simulation), keep=point -> takes_point(boundary, boundaries, point))
end

"""
    HeatMesh(simulation, boundaries, diffusivity) -> HeatMesh

풀어 둔 흐름의 칸, 면, 벽 조각. `diffusivity`는 유체의 열확산율 k/(ρ c) (m²/s)이고, 난류의 벽 법칙이 읽는다.
"""
function HeatMesh(simulation::AbstractInternalFlow, boundaries::Vector{HeatBoundary}, diffusivity::Real)
    numbers, centers, sizes, inside = heat_cells(simulation)
    faces, port_faces = heat_faces(simulation, numbers)
    owners = owner_cells(faces, inside)
    patches = HeatWallPatch[]
    solved = solved_faces(simulation)
    for (index, boundary) in enumerate(boundaries)
        pieces = boundary_pieces(simulation, boundaries, boundary)
        if isempty(pieces)
            throw(ArgumentError("wall $(repr(boundary.name)) has no surface inside the given box"))
        end
        made = Vector{HeatWallPatch}(undef, length(pieces))
        Threads.@threads for position in eachindex(pieces)
            made[position] = heat_patch(simulation, solved, numbers, (index, position), boundary.condition, pieces[position], diffusivity)
        end
        append!(patches, made)
    end
    return HeatMesh(centers, sizes, owners, faces, port_faces, patches, gradient_table(centers, sizes, owners, faces)...)
end

function heat_patch(simulation::AbstractInternalFlow, solved, numbers, place::Tuple{Int, Int}, condition::WallHeat, piece, diffusivity::Real)
    moment, area_vector, area = piece
    center = scale3(moment, 1 / area)
    frame = plane_frame(scale3(area_vector, 1 / norm3(area_vector)))
    cell = patch_cell(simulation, numbers, sub3(center, scale3(frame[3], simulation.region.nudge_m)))
    if cell == 0
        throw(ArgumentError("no fluid cell next to the wall at $(center); use a smaller cell size"))
    end
    if solves_turbulence(simulation)
        sample = wall_temperature_sample(simulation, solved, numbers, center, frame[3])
        patch = HeatWallPatch(place..., cell, center, frame[3], area, 0.0, copy(sample.weights), 0.0)
        return turbulent_wall_patch(patch, sample, thermal_film(simulation, sample, diffusivity), condition)
    end
    quantity = condition isa GivenWallTemperature ? :slope : :wall_value
    fit = best_fit(lookup -> fit_temperature(lookup, center, frame, quantity), patch_lookups(simulation, solved, center))
    weights = [numbers[pressure_index(fit.lookup, place)] => weight for (place, weight) in fit.weights]
    mean_distance = sum(weight * center_distance(fit.lookup, place) for (place, weight) in fit.weights; init=0.0)
    return HeatWallPatch(place..., cell, center, frame[3], area, mean_distance, weights, local_cell_size(simulation, center) / 2)
end

# 막의 두께가 `film`일 때의 벽 조각. 무게의 목록은 그 자리에서 고친다.
function turbulent_wall_patch(patch::HeatWallPatch, sample::WallTemperatureSample, film::Real, condition::WallHeat)
    share = condition isa GivenWallTemperature ? 1 / film : 1.0
    for (place, (number, weight)) in enumerate(sample.weights)
        patch.weights[place] = number => weight * share
    end
    return HeatWallPatch(patch.boundary, patch.number, patch.cell, patch.center, patch.normal, patch.area_m2, film, patch.weights, film)
end

# 온도의 (벽에서의 기울기 또는 벽 위의 값) 무게
function fit_temperature(lookup, center, frame, quantity::Symbol)
    grid = lookup.grid
    return fit_weights(cell -> cell_center(grid, cell), grid, center, frame, grid.h, quantity) do cell, height
        has_pressure(lookup, cell) || return NaN
        distance = center_distance(lookup, cell)
        return in_reach(height, distance, 0.5 * grid.h, grid.h) ? distance : NaN
    end
end

# 벽 조각에 들어오는 열유속 (W/m²)과 벽 온도 (K)
function patch_heat(patch::HeatWallPatch, condition::GivenWallTemperature, conductivity::Float64, temperature)
    wall = given_temperature(condition, patch)
    slope = sum(weight * (temperature[cell] - wall) for (cell, weight) in patch.weights; init=0.0)
    return -conductivity * slope, wall
end

given_temperature(condition::FixedWallTemperature, patch::HeatWallPatch) = condition.temperature_K
given_temperature(condition::WallTemperatureField, patch::HeatWallPatch) = condition.temperatures_K[patch.number]

function patch_heat(patch::HeatWallPatch, condition::WallHeatFlux, conductivity::Float64, temperature)
    level = sum(weight * temperature[cell] for (cell, weight) in patch.weights; init=0.0)
    return condition.flux_W_m2, level + condition.flux_W_m2 / conductivity * patch.mean_distance_m
end

# h (T_바깥 − T_벽) = q,  T_벽 = S + q Y/k  →  q = h (T_바깥 − S) / (1 + h Y/k)
function patch_heat(patch::HeatWallPatch, condition::WallConvection, conductivity::Float64, temperature)
    level = sum(weight * temperature[cell] for (cell, weight) in patch.weights; init=0.0)
    flux = condition.h_W_m2K * (condition.ambient_K - level) / (1 + condition.h_W_m2K * patch.mean_distance_m / conductivity)
    return flux, level + flux / conductivity * patch.mean_distance_m
end

struct HeatProblem
    mesh::HeatMesh
    boundaries::Vector{HeatBoundary}
    conductivity::Float64
    heat_capacity::Float64                  # ρ c (J/(m³ K))
    port_temperatures::Vector{Float64}      # 들어오는 유체의 온도 (K). NaN이면 조금 되돌아오는 유체는 옆 칸의 온도다.
end

# 칸의 기울기를 구하고, 온전하지 않은 칸의 온도와 기울기를 합친 칸에서 잇는다.
function fill_gradients!(gradients, mesh::HeatMesh, temperature)
    Threads.@threads for cell in eachindex(gradients)
        total = (0.0, 0.0, 0.0)
        @inbounds for entry in mesh.gradient_start[cell]:(mesh.gradient_start[cell + 1] - 1)
            total = add3(total, scale3(mesh.gradient_weights[entry], temperature[mesh.gradient_cells[entry]] - temperature[cell]))
        end
        gradients[cell] = total
    end
    for (cell, owner) in enumerate(mesh.owners)
        if owner != cell
            gradients[cell] = gradients[owner]
            temperature[cell] = temperature[owner] + dot3(gradients[owner], sub3(mesh.centers[cell], mesh.centers[owner]))
        end
    end
    return gradients
end

"""
    face_heat(problem, face, temperature, gradients) -> Float64

면을 지나 아래 칸에서 위 칸으로 가는 열 (W).

- 대류: 면의 온도는 바람 위 칸에서 1차식으로 이은 값과 두 칸 사이를 이은 값의 평균이다. 같은 크기의 칸에서는 QUICK과 같다.
- 전도: 두 칸 중심을 잇는 방향의 기울기에, 중심을 잇는 선이 면의 가운데를 수직으로 지나지 않는 만큼을 칸의 기울기로 고친다.
"""
@inline function face_heat(problem::HeatProblem, face::HeatFace, temperature, gradients)
    mesh = problem.mesh
    a, b, d = face.lower, face.upper, face.axis
    @inbounds begin
        from_lower = sub3(face.position, mesh.centers[a])
        from_upper = sub3(face.position, mesh.centers[b])
        span = from_lower[d] - from_upper[d]
        share = from_lower[d] / span
        low_value = temperature[a] + dot3(gradients[a], from_lower) - gradients[a][d] * from_lower[d]
        high_value = temperature[b] + dot3(gradients[b], from_upper) - gradients[b][d] * from_upper[d]
        middle = (1 - share) * low_value + share * high_value
        upwind = face.flow_m3_s > 0 ? temperature[a] + dot3(gradients[a], from_lower) : temperature[b] + dot3(gradients[b], from_upper)
    end
    return problem.heat_capacity * face.flow_m3_s * (middle + upwind) / 2 - face_conductivity(problem, face) * face.area_m2 * (high_value - low_value) / span
end

face_conductivity(problem::HeatProblem, face::HeatFace) = problem.conductivity + problem.heat_capacity * face.mixing_m2_s

# 두 칸의 중심 사이로 전도되는 열 (W/K)
face_conductance(problem::HeatProblem, face::HeatFace) =
    face_conductivity(problem, face) * face.area_m2 / abs(problem.mesh.centers[face.upper][face.axis] - problem.mesh.centers[face.lower][face.axis])

# 벽 조각이 옆 칸의 온도에 비례해 빼앗는 열 (W/K). 열유속을 정한 벽에서는 0이다.
wall_conductance(problem::HeatProblem, patch::HeatWallPatch) = wall_conductance(problem, patch, problem.boundaries[patch.boundary].condition)
wall_conductance(problem, patch, condition::GivenWallTemperature) = patch.area_m2 * problem.conductivity / patch.film_m
wall_conductance(problem, patch, condition::WallHeatFlux) = 0.0
wall_conductance(problem, patch, condition::WallConvection) = patch.area_m2 * condition.h_W_m2K / (1 + condition.h_W_m2K * patch.film_m / problem.conductivity)

function port_face_temperature(problem::HeatProblem, face::HeatPortFace, temperature, gradients)
    if face.inflow_m3_s > 0
        given = problem.port_temperatures[face.port]
        return isnan(given) ? temperature[face.cell] : given
    end
    return temperature[face.cell] + dot3(gradients[face.cell], sub3(face.position, problem.mesh.centers[face.cell]))
end

# 칸마다 나가는 열 − 들어오는 열 (W). 온도에 대해 1차식이다. 온전하지 않은 칸의 열은 합친 칸에 더하고 0으로 둔다.
# 유량의 균형이 정확히 0이 아니어도 고른 온도가 바뀌지 않게, 남는 유량 × 칸의 온도를 뺀다.
# `storage` (`HeatStorage`)가 있으면 칸이 저장하는 열도 더한다.
function heat_residual!(result, problem::HeatProblem, temperature, gradients, storage=nothing)
    mesh = problem.mesh
    fill_gradients!(gradients, mesh, temperature)
    result .= 0.0
    capacity = problem.heat_capacity
    @inbounds for face in mesh.faces
        heat = face_heat(problem, face, temperature, gradients)
        result[face.lower] += heat - capacity * face.flow_m3_s * temperature[face.lower]
        result[face.upper] -= heat - capacity * face.flow_m3_s * temperature[face.upper]
    end
    for face in mesh.port_faces
        value = port_face_temperature(problem, face, temperature, gradients)
        result[face.cell] -= capacity * face.inflow_m3_s * (value - temperature[face.cell])
    end
    for patch in mesh.patches
        flux, _ = patch_heat(patch, problem.boundaries[patch.boundary].condition, problem.conductivity, temperature)
        result[patch.cell] -= flux * patch.area_m2
    end
    add_storage!(result, storage, temperature)
    for (cell, owner) in enumerate(mesh.owners)
        if owner != cell
            result[owner] += result[cell]
            result[cell] = 0.0
        end
    end
    return result
end

# 반복 풀이를 돕는 간단한 행렬: 바람 위 칸의 온도를 쓰는 대류, 두 점 전도, 벽까지 반 칸의 전도
function simple_heat_matrix(problem::HeatProblem)
    mesh = problem.mesh
    count = length(mesh.centers)
    rows, columns, entries = Int[], Int[], Float64[]
    add(row, column, value) = (push!(rows, mesh.owners[row]); push!(columns, mesh.owners[column]); push!(entries, value))
    for face in mesh.faces
        a, b = face.lower, face.upper
        conductance = face_conductance(problem, face)
        into_upper = conductance + problem.heat_capacity * max(face.flow_m3_s, 0.0)
        into_lower = conductance + problem.heat_capacity * max(-face.flow_m3_s, 0.0)
        add(b, b, into_upper); add(b, a, -into_upper)
        add(a, a, into_lower); add(a, b, -into_lower)
    end
    for face in mesh.port_faces
        add(face.cell, face.cell, problem.heat_capacity * max(face.inflow_m3_s, 0.0))
    end
    for patch in mesh.patches
        add(patch.cell, patch.cell, wall_conductance(problem, patch))
    end
    merged = [cell for (cell, owner) in enumerate(mesh.owners) if owner != cell]
    return sparse([rows; merged], [columns; merged], [entries; ones(length(merged))], count, count)
end

"""
    InternalHeatSolver(simulation, boundaries; conductivity, specific_heat)

풀어 둔 정상 흐름 `simulation`에서 온도를 되풀이해 푸는 준비: 칸과 면의 목록, 벽 조각, 반복 풀이를 돕는 행렬.
흐름이 바뀌면 새로 만든다. 들어오는 유체의 온도와 벽의 값은 풀 때마다 바꿀 수 있다 (`solve_internal_heat`).
`conductivity`는 k (W/(m K)), `specific_heat`는 c (J/(kg K)), 밀도는 흐름의 값이다.
"""
struct InternalHeatSolver{S <: AbstractInternalFlow}
    simulation::S
    mesh::HeatMesh
    boundaries::Vector{HeatBoundary}
    conductivity::Float64
    heat_capacity::Float64
    factors::IncompleteLU
end

function InternalHeatSolver(simulation::AbstractInternalFlow, boundaries::Vector{HeatBoundary}; conductivity::Real, specific_heat::Real)
    if conductivity <= 0 || specific_heat <= 0
        throw(ArgumentError("conductivity and specific heat must be positive, got $(conductivity) and $(specific_heat)"))
    end
    check_heat_boundaries(simulation.region, boundaries)
    capacity = simulation.density * specific_heat
    mesh = HeatMesh(simulation, boundaries, conductivity / capacity)
    problem = HeatProblem(mesh, boundaries, Float64(conductivity), capacity, Float64[])
    return InternalHeatSolver(simulation, mesh, boundaries, Float64(conductivity), capacity, IncompleteLU(simple_heat_matrix(problem)))
end

"""
    wall_patches(solver::InternalHeatSolver, boundary) -> Vector{HeatWallPatch}

벽 조건 `boundary` (번호)의 벽 조각. 조각마다 중심 (`center`), 바깥쪽 방향 (`normal`), 넓이 (`area_m2`)가 있다.
"""
wall_patches(solver::InternalHeatSolver, boundary::Integer) = [patch for patch in solver.mesh.patches if patch.boundary == boundary]

"""
    solve_internal_heat(solver, port_temperatures; conditions=Dict(), tolerance=1e-8) -> HeatSolution

정상 온도를 푼다. `port_temperatures`는 포트마다 들어오는 유체의 온도 (K)다. 유체가 나가는 포트는 `nothing`이어도 된다.
그 포트로 나가는 유량의 1 %보다 많이 거꾸로 들어오면 오류를 낸다. 그보다 적으면 (벽에 잘린 칸의 오차) 옆 칸의 온도로 들어온다고 본다. 포트 면을 지나는 열은 유체가 나르는 것만 센다. `tolerance`는 열 균형의 상대 오차다.
`conditions`는 벽 조건의 번호 → 이번에 쓸 값이다. 온도를 정한 벽에는 온도만, 열유속을 정한 벽에는 열유속만 줄 수 있다.
"""
function solve_internal_heat(solver::InternalHeatSolver, port_temperatures; conditions=Dict{Int, WallHeat}(), tolerance::Real=1e-8)
    simulation, mesh = solver.simulation, solver.mesh
    boundaries = copy(solver.boundaries)
    for (index, condition) in conditions
        boundaries[index] = replaced_condition(solver, index, condition)
    end
    for (index, boundary) in enumerate(boundaries)
        if boundary.condition isa WallTemperatureField && length(boundary.condition.temperatures_K) != length(wall_patches(solver, index))
            throw(ArgumentError("wall $(repr(boundary.name)) needs one temperature for each of its $(length(wall_patches(solver, index))) patches"))
        end
    end
    given = check_port_temperatures(simulation, mesh, port_temperatures)

    # 들어오는 온도의 평균을 0으로 옮겨 푼다. 큰 절대 온도의 반올림이 작은 온도 차이를 가리지 않는다.
    inflows = [face for face in mesh.port_faces if face.inflow_m3_s > 0 && !isnan(given[face.port])]
    start = sum(face.inflow_m3_s * given[face.port] for face in inflows) / sum(face.inflow_m3_s for face in inflows)
    moved_boundaries = [HeatBoundary(boundary.name, boundary.faces, move_temperature(boundary.condition, -start), boundary.within) for boundary in boundaries]
    moved = HeatProblem(mesh, moved_boundaries, solver.conductivity, solver.heat_capacity, given .- start)
    count = length(mesh.centers)
    gradients = fill((0.0, 0.0, 0.0), count)
    constant = heat_residual!(zeros(count), moved, zeros(count), gradients)
    apply!(result, x) = (heat_residual!(result, moved, x, gradients); result .-= constant)
    temperature, iterations, reached = gmres(apply!, -constant, solver.factors; tolerance=tolerance)
    if !reached
        throw(ErrorException("the temperature did not converge in $(iterations) iterations; use a smaller cell size"))
    end
    temperature .+= start
    fill_gradients!(gradients, mesh, temperature)
    problem = HeatProblem(mesh, boundaries, solver.conductivity, solver.heat_capacity, given)
    return heat_solution(simulation, problem, temperature, iterations)
end

# 벽 조각이 읽는 값과 돕는 행렬은 조건의 종류마다 다르므로 같은 종류의 값만 바꾼다.
function replaced_condition(solver::InternalHeatSolver, index::Integer, condition::WallHeat)
    boundary = solver.boundaries[index]
    same = boundary.condition isa GivenWallTemperature ? condition isa GivenWallTemperature :
           boundary.condition isa WallConvection ? condition isa WallConvection && condition.h_W_m2K == boundary.condition.h_W_m2K : condition isa WallHeatFlux
    if !same
        throw(ArgumentError("wall $(repr(boundary.name)) was prepared for $(typeof(boundary.condition)); only its values can change"))
    end
    return HeatBoundary(boundary.name, boundary.faces, condition, boundary.within)
end

"""
    solve_internal_heat(simulation, boundaries; conductivity, specific_heat, port_temperatures, tolerance=1e-8) -> HeatSolution

풀어 둔 정상 흐름 `simulation`의 정상 온도를 한 번 푼다. 인수의 뜻은 `InternalHeatSolver`와 같다.
"""
function solve_internal_heat(simulation::AbstractInternalFlow, boundaries::Vector{HeatBoundary}; conductivity::Real, specific_heat::Real,
                             port_temperatures, tolerance::Real=1e-8)
    solver = InternalHeatSolver(simulation, boundaries; conductivity=conductivity, specific_heat=specific_heat)
    return solve_internal_heat(solver, port_temperatures; tolerance=tolerance)
end

function check_heat_boundaries(region::FluidRegion, boundaries)
    numbers = reduce(vcat, [boundary.faces for boundary in boundaries]; init=Int[])
    whole = reduce(vcat, [boundary.faces for boundary in boundaries if boundary.within === nothing]; init=Int[])
    if !allunique(whole)
        throw(ArgumentError("a wall face can have only one heat condition; give the others a box with within"))
    end
    for number in numbers
        if number ∉ region.wall_region.numbers
            throw(ArgumentError("face $(number) is a port, not a wall; give the temperature of the fluid in [[port]]"))
        end
    end
    return nothing
end

# 유체가 나가는 포트에서 거꾸로 들어와도 되는 유량의 비율
const LARGEST_BACKFLOW = 0.01

function check_port_temperatures(simulation::AbstractInternalFlow, mesh::HeatMesh, port_temperatures)
    if length(port_temperatures) != length(simulation.region.ports)
        throw(ArgumentError("port_temperatures needs one value for each port"))
    end
    if isempty(port_temperatures)
        throw(ArgumentError("the temperature needs at least one port with an inflow"))
    end
    return map(enumerate(port_temperatures)) do (number, value)
        entering = sum(max(face.inflow_m3_s, 0.0) for face in mesh.port_faces if face.port == number; init=0.0)
        leaving = sum(max(-face.inflow_m3_s, 0.0) for face in mesh.port_faces if face.port == number; init=0.0)
        if value === nothing && entering > LARGEST_BACKFLOW * leaving
            throw(ArgumentError("fluid enters through port $(repr(simulation.region.ports[number].name)); give its temperature"))
        end
        value === nothing ? NaN : Float64(value)
    end
end

function heat_solution(simulation::AbstractInternalFlow, problem::HeatProblem, temperature, iterations::Integer)
    mesh, boundaries = problem.mesh, problem.boundaries
    gradients = fill_gradients!(fill((0.0, 0.0, 0.0), length(temperature)), mesh, temperature)
    ports = length(simulation.region.ports)
    carried, passed = zeros(ports), zeros(ports)
    beside, faces = zeros(ports), zeros(Int, ports)
    for face in mesh.port_faces
        carried[face.port] += face.inflow_m3_s * port_face_temperature(problem, face, temperature, gradients)
        passed[face.port] += face.inflow_m3_s
        beside[face.port] += temperature[face.cell]
        faces[face.port] += 1
    end
    heat, area = zeros(length(boundaries)), zeros(length(boundaries))
    mean, lowest, highest = zeros(length(boundaries)), fill(Inf, length(boundaries)), fill(-Inf, length(boundaries))
    samples = WallHeatSample[]
    for patch in mesh.patches
        index = patch.boundary
        flux, value = patch_heat(patch, boundaries[index].condition, problem.conductivity, temperature)
        push!(samples, WallHeatSample(index, patch.center, patch.area_m2, flux, value))
        heat[index] += flux * patch.area_m2
        area[index] += patch.area_m2
        mean[index] += value * patch.area_m2
        lowest[index] = min(lowest[index], value)
        highest[index] = max(highest[index], value)
    end
    walls = [(mean[index] / area[index], lowest[index], highest[index]) for index in eachindex(boundaries)]
    # 막힌 포트는 유량으로 평균할 수 없으므로 포트 옆 칸의 온도를 평균한다.
    closed = abs.(passed) .<= 1e-9 * maximum(abs, passed; init=0.0)
    temperatures = [closed[port] ? beside[port] / faces[port] : carried[port] / passed[port] for port in 1:ports]
    # 포트가 없는 통에서는 온전한 칸의 평균이다.
    kept = [cell for (cell, owner) in enumerate(mesh.owners) if owner == cell]
    middle = ports == 0 ? sum(temperature[cell] * mesh.sizes[cell]^3 for cell in kept) / sum(mesh.sizes[cell]^3 for cell in kept) :
             sum(sign.(passed) .* carried) / sum(abs, passed)
    return HeatSolution(simulation, spread_temperature(simulation, mesh, temperature, samples), boundaries, temperatures, heat, walls,
                        samples, middle, problem.conductivity, -problem.heat_capacity * sum(carried; init=0.0) - sum(heat; init=0.0), Int(iterations), Float64[])
end

# 결과로 주는 칸 온도. 중심이 벽 속인 칸의 풀이 값은 벽 너머로 이은 값이라 벽보다 뜨거울 수 있다.
# 그래서 그 칸이 닿은 벽의 온도와 옆의 온전한 칸의 온도 사이로 자른다.
function spread_temperature(simulation::AbstractInternalFlow, mesh::HeatMesh, temperature, samples)
    lowest = [temperature[owner] for owner in mesh.owners]
    highest = copy(lowest)
    for (patch, sample) in zip(mesh.patches, samples)
        lowest[patch.cell] = min(lowest[patch.cell], sample.temperature_K)
        highest[patch.cell] = max(highest[patch.cell], sample.temperature_K)
    end
    shown = [owner == cell ? temperature[cell] : clamp(temperature[cell], lowest[cell], highest[cell]) for (cell, owner) in enumerate(mesh.owners)]
    numbers = heat_cells(simulation)[1]
    return place_values(simulation, numbers, shown)
end

place_values(simulation::AbstractInternalFlow, numbers, values) = map(number -> number == 0 ? NaN : values[number], numbers)

"""
    thermal_layer_cells(solution, index) -> Float64

벽 근처에서 온도가 변하는 층의 두께에 칸이 몇 개 있는지: k |T_벽 − T_유체| / (q h). T_유체는 `mean_temperature_K`, 나머지는 벽 조각의
넓이 평균이다. 2보다 작으면 열전달을 믿기 어렵다. 열이 흐르지 않는 벽이면 `Inf`다.
"""
function thermal_layer_cells(solution::HeatSolution, index::Integer)
    samples = [sample for sample in solution.wall if sample.boundary == index]
    loss = sum(abs(sample.flux_W_m2) * local_cell_size(solution.simulation, sample.center) * sample.area_m2 for sample in samples)
    difference = sum(abs(sample.temperature_K - solution.mean_temperature_K) * sample.area_m2 for sample in samples)
    return loss == 0 ? Inf : solution.conductivity * difference / loss
end

"""
    write_flow_vtk(path, solution::HeatSolution) -> path

흐름의 결과 파일에 온도 `temperature` (K)를 더해 쓴다. 균일 격자에서 유체가 없는 칸에는 `mean_temperature_K`를 쓴다.
"""
function write_flow_vtk(path::AbstractString, solution::HeatSolution)
    write_flow_vtk(path, solution.simulation)
    open(path, "a") do io
        println(io, "SCALARS temperature double 1")
        println(io, "LOOKUP_TABLE default")
        for cell in shown_cells(solution.simulation)
            value = solution.temperature[cell]
            println(io, isnan(value) ? solution.mean_temperature_K : value)
        end
    end
    return path
end

shown_cells(simulation::InternalFlowSimulation) = interior_cells(simulation.grid)
shown_cells(simulation::InternalOctreeSimulation) = findall(simulation.grid.active_cells)

"""
    temperature_at(solution, point) -> Float64

점의 온도 (K). 둘레의 유체 칸에 1차식을 맞춰 읽는다.
"""
function temperature_at(solution::HeatSolution, point)
    simulation, temperature = temperature_level(solution, point)
    lookups = patch_lookups(simulation, solved_faces(simulation), point)
    for lookup in lookups
        grid = lookup.grid
        middle = CartesianIndex(ntuple(a -> clamp(floor(Int, (point[a] - grid.origin[a]) / grid.h) + 2, 2, grid.dims[a] + 1), 3))
        near = intersect(interior_cells(grid), middle - oneunit(middle):middle + oneunit(middle))
        cells = [cell for cell in near if has_pressure(lookup, cell) && center_distance(lookup, cell) > 0]
        if length(cells) >= 8 || lookup === last(lookups) && !isempty(cells)
            weights = linear_fit_weights([scale3(sub3(cell_center(grid, cell), point), 1 / grid.h) for cell in cells])
            return sum(weight * temperature[pressure_index(lookup, cell)] for (cell, weight) in zip(cells, weights))
        end
    end
    throw(ArgumentError("no fluid cell near $(point)"))
end
