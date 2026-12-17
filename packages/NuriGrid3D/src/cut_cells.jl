# 잘린 칸: 칸을 안·밖·경계로 나누고, 형상 안 부피 비율을 계산하고, 작은 조각 칸을 이웃과 합친다.

"""
    CutCellGrid

형상에 맞춘 배경 격자.

- `cells`: 잎 칸 (정렬됨), `index`: 칸 → 번호.
- `state`: `:inside`, `:outside`, `:cut`.
- `volume_fraction`: 칸 부피 가운데 형상 안의 비율 θ ∈ [0, 1].
- `aggregate_root`: 합침 뿌리 번호. 안 칸과 큰 조각 칸은 자기 자신, 작은 조각 칸은 합쳐진 이웃,
  밖 칸과 합칠 곳이 없는 고립 조각은 0.
- `aggregation_threshold`: 이 비율보다 작은 조각 칸을 합친다.
"""
struct CutCellGrid
    tree::Octree
    cells::Vector{OctreeKey}
    index::Dict{OctreeKey, Int}
    state::Vector{Symbol}
    volume_fraction::Vector{Float64}
    aggregate_root::Vector{Int}
    aggregation_threshold::Float64
end

"""
    cell_volume_fraction(shape, tree, key; samples_per_axis=8) -> Float64

칸 안의 형상 부피 비율. 중심 판정으로 확실히 안 (φ(c) < −(√3/2)h)이면 1, 확실히 밖이면 0이다.
그 밖에는 칸을 m³개 작은 칸으로 나눠 중점 규칙으로 센다: θ ≈ (1/m³) Σ [φ(x_q) ≤ 0].
"""
function cell_volume_fraction(shape::Shape, tree::Octree, key::OctreeKey; samples_per_axis::Integer=8)
    h = cell_size(tree, key)
    center = cell_center(tree, key)
    phi = signed_distance(shape, center)
    half_diagonal = sqrt(3.0) / 2 * h
    if phi < -half_diagonal
        return 1.0
    end
    if phi > half_diagonal
        return 0.0
    end
    corner = cell_lower_corner(tree, key)
    sub_size = h / samples_per_axis
    inside_count = 0
    for sub_k in 1:samples_per_axis
        for sub_j in 1:samples_per_axis
            for sub_i in 1:samples_per_axis
                point = (corner[1] + (sub_i - 0.5) * sub_size,
                         corner[2] + (sub_j - 0.5) * sub_size,
                         corner[3] + (sub_k - 0.5) * sub_size)
                if signed_distance(shape, point) <= 0
                    inside_count += 1
                end
            end
        end
    end
    return inside_count / samples_per_axis^3
end

"""
    cut_cell_grid(shape, tree; samples_per_axis=8, aggregation_threshold=0.25) -> CutCellGrid

모든 잎 칸의 상태와 부피 비율을 계산하고 작은 조각을 합친다 (`aggregate_small_cells`).
"""
function cut_cell_grid(shape::Shape, tree::Octree; samples_per_axis::Integer=8, aggregation_threshold::Real=0.25)
    if samples_per_axis < 1
        throw(ArgumentError("samples_per_axis must be positive, got $(samples_per_axis)"))
    end
    if isnan(aggregation_threshold) || aggregation_threshold < 0 || aggregation_threshold >= 1
        throw(ArgumentError("aggregation_threshold must be in [0, 1), got $(aggregation_threshold)"))
    end
    cells = leaf_keys(tree)
    index = Dict{OctreeKey, Int}()
    for (cell_number, key) in enumerate(cells)
        index[key] = cell_number
    end
    fractions = Vector{Float64}(undef, length(cells))
    states = Vector{Symbol}(undef, length(cells))
    for (cell_number, key) in enumerate(cells)
        fraction = cell_volume_fraction(shape, tree, key; samples_per_axis=samples_per_axis)
        fractions[cell_number] = fraction
        if fraction == 1.0
            states[cell_number] = :inside
        elseif fraction == 0.0
            states[cell_number] = :outside
        else
            states[cell_number] = :cut
        end
    end
    roots = aggregate_small_cells(tree, cells, index, states, fractions, Float64(aggregation_threshold))
    return CutCellGrid(tree, cells, index, states, fractions, roots, Float64(aggregation_threshold))
end

"""
    aggregate_small_cells(tree, cells, index, states, fractions, threshold) -> Vector{Int}

작은 조각 칸 (θ < `threshold`)을 이웃 칸과 합친다 (셀 합치기, aggregated cut-cell 방식).

1. 안 칸과 θ ≥ threshold인 조각 칸은 자기 자신이 뿌리다.
2. 남은 작은 조각 칸마다, 뿌리가 정해진 면 이웃 가운데 θ가 가장 큰 칸의 뿌리를 받는다.
   같으면 번호가 작은 칸. 바뀌는 칸이 없을 때까지 층마다 되풀이한다.
3. 끝까지 뿌리가 없는 칸 (형상 조각이 고립됨)은 0으로 남긴다.

작은 조각 칸은 강성 행렬의 대각이 θ에 비례해 작아져 풀이가 불안정해진다. 합치면 이 문제를 피한다.
"""
function aggregate_small_cells(tree, cells, index, states, fractions, threshold)
    roots = zeros(Int, length(cells))
    pending = Int[]
    for cell_number in eachindex(cells)
        if states[cell_number] == :inside
            roots[cell_number] = cell_number
        elseif states[cell_number] == :cut && fractions[cell_number] >= threshold
            roots[cell_number] = cell_number
        elseif states[cell_number] == :cut
            push!(pending, cell_number)
        end
    end
    while !isempty(pending)
        assigned = Tuple{Int, Int}[]
        for cell_number in pending
            best_neighbor = 0
            best_fraction = -1.0
            for axis in 1:3
                for side in (-1, 1)
                    for neighbor in face_neighbors(tree, cells[cell_number], axis, side)
                        neighbor_number = index[neighbor]
                        if roots[neighbor_number] == 0
                            continue
                        end
                        fraction = fractions[neighbor_number]
                        if fraction > best_fraction || (fraction == best_fraction && neighbor_number < best_neighbor)
                            best_fraction = fraction
                            best_neighbor = neighbor_number
                        end
                    end
                end
            end
            if best_neighbor != 0
                push!(assigned, (cell_number, roots[best_neighbor]))
            end
        end
        if isempty(assigned)
            break
        end
        # 한 층에서 정한 뿌리를 한꺼번에 적용해 결과가 칸 순서에 기대지 않게 한다.
        for (cell_number, root) in assigned
            roots[cell_number] = root
        end
        pending = [cell_number for cell_number in pending if roots[cell_number] == 0]
    end
    return roots
end

"""
    active_volume(grid) -> Float64

형상 안 부피의 근사 Σ θ_c h_c³ (m³).
"""
function active_volume(grid::CutCellGrid)
    total = 0.0
    for (cell_number, key) in enumerate(grid.cells)
        total += grid.volume_fraction[cell_number] * cell_size(grid.tree, key)^3
    end
    return total
end

"""
    count_states(grid) -> NamedTuple

칸 수: inside, cut, outside, small (합친 작은 조각), isolated (뿌리 없는 조각).
"""
function count_states(grid::CutCellGrid)
    inside = count(==(:inside), grid.state)
    cut = count(==(:cut), grid.state)
    outside = count(==(:outside), grid.state)
    small = 0
    isolated = 0
    for cell_number in eachindex(grid.cells)
        if grid.state[cell_number] != :cut
            continue
        end
        if grid.aggregate_root[cell_number] == 0
            isolated += 1
        elseif grid.aggregate_root[cell_number] != cell_number
            small += 1
        end
    end
    return (inside=inside, cut=cut, outside=outside, small=small, isolated=isolated)
end
