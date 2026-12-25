# 벽 옆을 가늘게 나눈 격자에서 이웃한 두 단계 사이에 값을 옮기는 목록 만들기 (`LevelExchange`)

# 대칭면 바깥의 자리를 안쪽의 같은 자리로 바꾼다. 결과: (자리, 부호). `d`는 속도의 방향이고 칸의 값이면 0이다. 대칭면에 수직인 속도는 부호가 바뀐다.
function mirrored_place(plan::PatchPlan, node::CartesianIndex{3}, d::Integer)
    place, sign = Tuple(node), 1.0
    for plane in plan.region.symmetry
        a = plane.axis
        # 칸은 2부터 n + 1까지이고, 대칭면 위의 면은 2 또는 n + 2이다.
        mirror = plane.side < 0 ? (a == d ? 4 : 3) : 2 * plan.grid.dims[a] + (a == d ? 4 : 3)
        if plane.side < 0 ? place[a] < 2 : 2 * place[a] > mirror
            place = Base.setindex(place, mirror - place[a], a)
            sign = a == d ? -sign : sign
        end
    end
    return CartesianIndex(place), sign
end

is_inside(plan::PatchPlan, place::CartesianIndex{3}) = all(a -> 1 <= place[a] <= array_size(plan.grid)[a], 1:3)

# 단계의 배열에서 값이 있는 칸: 푸는 칸, 나눈 칸, 둘레의 칸
has_value(plan::PatchPlan, cell::CartesianIndex{3}) = is_inside(plan, cell) && (plan.is_near[cell] || plan.is_covered[cell])
has_fluid(plan::PatchPlan, cell::CartesianIndex{3}) = has_value(plan, cell) && plan.is_solved[cell]
has_velocity(plan::PatchPlan, cell::CartesianIndex{3}, d::Integer) =
    is_inside(plan, cell) && plan.cuts.aperture[cell, d] > 0 && (has_value(plan, cell) || has_value(plan, cell - unit_offset(d)))

# 유체가 있는 칸: 열린 면이 하나라도 있는 칸
function open_cells(grid::StaggeredGrid, aperture)
    is_open = falses(array_size(grid))
    for cell in interior_cells(grid)
        is_open[cell] = any(d -> aperture[cell, d] > 0 || aperture[cell + unit_offset(d), d] > 0, 1:3)
    end
    return is_open
end

# 굵은 단계의 값 여러 개로 가는 자리의 값을 나타낸다. 결과: (굵은 자리 => 무게)의 목록. `is_usable(자리)`가 거짓인 자리는 쓰지 않는다.
# 2차식으로 보간하고, 쓸 수 없는 자리가 끼어 있으면 1차식의 무게를 남은 자리에 다시 나눈다. `keeps_sign`이면 처음부터 1차식을 써서 무게가 모두 양수다.
function coarse_nodes(is_usable, plan::PatchPlan, base::CartesianIndex{3}, places, d::Integer; keeps_sign::Bool=false)
    for quadratic in (keeps_sign ? (false,) : (true, false))
        nodes = map(tensor_nodes(base, places, quadratic)) do (node, weight)
            place, sign = mirrored_place(plan, node, d)
            return place => sign * weight
        end
        usable = [is_usable(node) for (node, _) in nodes]
        if quadratic && all(usable)
            return nodes
        elseif !quadratic
            total = sum(abs(weight) for ((_, weight), is_used) in zip(nodes, usable) if is_used; init=0.0)
            return total > 0 ? [node => weight / total for ((node, weight), is_used) in zip(nodes, usable) if is_used] : empty(nodes)
        end
    end
end

"""
    LevelExchange(coarse, fine) -> LevelExchange

`coarse` 단계와 그 칸을 나눈 `fine` 단계 사이의 목록.
"""
function LevelExchange(coarse::PatchPlan, fine::PatchPlan)
    coarse_index, fine_index = LinearIndices(array_size(coarse.grid)), LinearIndices(array_size(fine.grid))
    coarse_faces, fine_faces = LinearIndices((array_size(coarse.grid)..., 3)), LinearIndices((array_size(fine.grid)..., 3))
    coarse_aperture, fine_aperture = coarse.cuts.aperture, fine.cuts.aperture

    mean_velocity, mean_flux, mean_cells, mean_viscosity = ntuple(_ -> TransferEntry[], 4)
    covered = findall(coarse.is_covered)
    for face in unique(CartesianIndex(cell + shift * unit_offset(d), d) for cell in covered for d in 1:3 for shift in 0:1)
        cell, d = CartesianIndex(face[1], face[2], face[3]), face[4]
        children = [child for child in face_children(fine.low, cell, d) if fine_aperture[child, d] > 0]
        if isempty(children)
            continue
        end
        total = sum(child -> fine_aperture[child, d], children)
        push!(mean_velocity, coarse_faces[face] => [fine_faces[child, d] => fine_aperture[child, d] / total for child in children])
        push!(mean_flux, coarse_faces[face] => [fine_faces[child, d] => 0.25 for child in children])
    end
    for cell in covered
        children = [child for child in cell_children(fine.low, cell) if fine.is_solved[child]]
        if isempty(children) || !coarse.is_solved[cell]
            continue
        end
        entry = coarse_index[cell] => [fine_index[child] => 1 / length(children) for child in children]
        push!(mean_cells, entry)
        if !uses_wall_law(coarse, cell)
            push!(mean_viscosity, entry)
        end
    end

    halo_velocity, halo_pressure, halo_cells, halo_viscosity = ntuple(_ -> TransferEntry[], 4)
    in_halo(cell) = fine.is_near[cell] && !fine.is_own[cell]
    for cell in interior_cells(fine.grid)
        base = parent_cell(fine.low, cell)
        side = ntuple(a -> iseven(cell[a]) ? -1 : 1, 3)
        for d in 1:3
            before = cell - unit_offset(d)
            if fine_aperture[cell, d] == 0 || cell[d] == 2 || fine.is_own[cell] || fine.is_own[before] || !(in_halo(cell) || in_halo(before))
                continue
            end
            places = ntuple(a -> a == d ? (iseven(cell[a]) ? 0 : :middle) : side[a], 3)
            nodes = coarse_nodes(node -> has_velocity(coarse, node, d), coarse, base, places, d)
            if !isempty(nodes)
                push!(halo_velocity, fine_faces[cell, d] => [coarse_faces[node, d] => weight for (node, weight) in nodes])
            end
        end
        if !in_halo(cell) || !fine.is_solved[cell]
            continue
        end
        is_usable(node) = has_fluid(coarse, node)
        nodes = coarse_nodes(is_usable, coarse, base, side, 0)
        if length(nodes) < 27
            nodes = fitted_pressure_nodes(coarse, base, side)
        end
        push!(halo_pressure, fine_index[cell] => [coarse_index[node] => weight for (node, weight) in nodes])
        entry = fine_index[cell] => [coarse_index[node] => weight for (node, weight) in coarse_nodes(is_usable, coarse, base, side, 0; keeps_sign=true)]
        push!(halo_cells, entry)
        if !uses_wall_law(fine, cell)
            push!(halo_viscosity, entry)
        end
    end
    return LevelExchange(map(Transfer, (mean_velocity, mean_flux, mean_cells, mean_viscosity, halo_velocity, halo_pressure, halo_cells, halo_viscosity))..., side_matches(coarse, fine))
end

# 이 단계가 벽 법칙으로 ν_t를 정하는 칸
function uses_wall_law(plan::PatchPlan, cell::CartesianIndex{3})
    distance = plan.cuts.distance
    return plan.is_near[cell] && sum(d -> distance[cell, d] + distance[cell + unit_offset(d), d], 1:3) / 6 < WALL_LAYER_CELLS * plan.grid.h
end

# 벽 옆에서는 유체가 있는 둘레의 칸에 1차식을 맞춰 압력을 읽는다.
function fitted_pressure_nodes(coarse::PatchPlan, base::CartesianIndex{3}, side)
    nodes = [mirrored_place(coarse, base + shift, 0)[1] => ntuple(a -> shift[a] - side[a] / 4, 3) for shift in vec(collect(CartesianIndices((-1:1, -1:1, -1:1))))]
    filter!(node -> has_fluid(coarse, node.first), nodes)
    return first.(nodes) .=> linear_fit_weights(last.(nodes))
end

function take_finer_flux!(flux, level::Union{Nothing, RefinedLevel})
    if level !== nothing && level.finer !== nothing
        fill_from!(flux, level.exchange.mean_flux, level.finer.turbulence.flux)
    end
    return flux
end

# 굵은 단계와 맞닿은 면의 운동량 칸은 절반이 굵은 단계에 있다. 그쪽 옆면의 유량을 고쳐, 운동량 칸으로 들어온 유량과 나간 유량을 맞춘다.
function balance_border_flux!(model::TurbulenceModel, level::Union{Nothing, RefinedLevel})
    if level === nothing
        return model
    end
    side_flux = model.side_flux
    for (cell, d, is_own_above) in level.border_faces
        gained = sum(e -> e == d ? 0.0 : side_flux[cell, d, e] - side_flux[cell + unit_offset(e), d, e], 1:3)
        ahead = cell + unit_offset(d)
        if is_own_above
            side_flux[cell, d, d] = side_flux[ahead, d, d] - gained
        else
            side_flux[ahead, d, d] = side_flux[cell, d, d] + gained
        end
    end
    return model
end
