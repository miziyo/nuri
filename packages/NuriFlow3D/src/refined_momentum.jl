# 크기가 다른 칸 사이의 옆면에서 운동량을 맞춘다.
#
# 굵은 운동량 칸과 가는 운동량 칸이 옆으로 맞닿은 면에서 두 단계가 마찰과 대류를 따로 세면 값이 다르다. 그 차이만큼 운동량이 저절로 생기거나 사라져서,
# 곧은 관에서도 압력 기울기가 벽 마찰보다 커진다. 그래서 굵은 칸은 자기 값 대신 가는 칸이 센 값의 합을 받는다.

"""
    side_matches(coarse, fine) -> Vector{SideMatch}

가는 운동량 칸은 d 방향으로 굵은 것의 절반이다. 굵은 칸의 옆면은 같은 자리의 가는 칸 하나와 앞뒤의 가는 칸 절반씩에 닿으므로 몫은 1/2, 1/4, 1/4이다.
옆면의 반만 나눈 칸에 닿으면, 나머지 반은 단계의 경계에 있는 가는 칸 (굵은 칸의 가운데까지 뻗는다)에 닿는다.
"""
function side_matches(coarse::PatchPlan, fine::PatchPlan)
    matches = SideMatch[]
    touched = [Dict(cell => bits for (cell, bits) in zip(fine.cuts.faces[d], fine.cuts.open_neighbors[d])) for d in 1:3]
    for d in 1:3, (position, cell) in enumerate(coarse.cuts.faces[d]), e in 1:3, side in (-1, 1)
        is_open = coarse.cuts.open_neighbors[d][position] & (0x01 << (2 * e - (side < 0 ? 2 : 1))) != 0
        neighbor = cell + side * unit_offset(e)
        if e == d || !is_open || !is_inside(coarse, neighbor)
            continue
        end
        is_lower_fine, is_upper_fine = coarse.is_covered[neighbor - unit_offset(d)], coarse.is_covered[neighbor]
        if !is_lower_fine && !is_upper_fine
            continue
        end
        parts = side_parts(fine, touched[d], neighbor, d, e, side, is_lower_fine, is_upper_fine)
        if parts !== nothing
            push!(matches, SideMatch(cell, d, e, side, position, parts))
        end
    end
    return matches
end

# 굵은 속도 면 (`neighbor`, d)를 나눈 가는 면 가운데 옆면에 닿은 것. 풀지 않거나 벽에 막힌 면이 끼어 있으면 `nothing`이다.
function side_parts(fine::PatchPlan, touched, neighbor::CartesianIndex{3}, d::Integer, e::Integer, side::Integer, is_lower_fine::Bool, is_upper_fine::Bool)
    ahead, beside, along = unit_offset(e), unit_offset(6 - d - e), unit_offset(d)
    base = first_child(fine.low, neighbor)
    row = side < 0 ? base + ahead : base
    middle_share = is_lower_fine && is_upper_fine ? 0.5 : 0.75
    parts = Tuple{CartesianIndex{3}, Float64, Bool}[]
    for (shift, share) in ((-along, is_lower_fine ? 0.25 : 0.0), (zero(base), middle_share), (along, is_upper_fine ? 0.25 : 0.0)), across in (zero(base), beside)
        if share == 0
            continue
        end
        face = row + shift + across
        bits = get(touched, face, 0x00)
        # 옆면 쪽의 이웃이 열려 있어야 한다.
        if bits & (0x01 << (2 * e - (side < 0 ? 1 : 2))) == 0
            return nothing
        end
        push!(parts, (side < 0 ? face + ahead : face, share / 2, bits == 0x3f))
    end
    return parts
end

# 속도 면 (cell, d)의 운동량 칸이 e 방향 아래 옆면으로 받는 유량과, 그 유량이 나르는 운동량에 마찰을 더한 값 (둘 다 넓이로 나눈 값)
@inline function side_momentum(simulation::InternalFlowSimulation, cell, d, e, is_free::Bool)
    model, u, h = simulation.turbulence, simulation.u, simulation.grid.h
    before = cell - unit_offset(e)
    @inbounds begin
        flux = model.side_flux[cell, d, e]
        slope = u[cell, d] - u[before, d]
        if is_free
            slope += u[cell, e] - u[cell - unit_offset(d), e]
        end
        carried = flux * fluid_face_value(model, simulation.scheme, u, cell, d, e, flux, array_size(simulation.grid)[e])
        return flux, carried - model.side_viscosity[cell, d, e] * slope / h
    end
end

"""
    match_side_momentum!(simulation, result, dt, viscosity)

`advance_stage!`이 구한 굵은 단계의 속도 `result`에서, 가는 단계와 닿은 옆면의 운동량을 가는 단계가 센 값으로 바꾼다.
가는 단계가 센 유량의 합은 굵은 유량과 조금 다르다. 고른 흐름에 힘이 생기지 않게 굵은 칸의 속도에 대한 차이만 가는 유량으로 센다.
"""
match_side_momentum!(simulation, result, dt::Real, viscosity) = nothing
function match_side_momentum!(simulation::InternalFlowSimulation, result, dt::Real, model::TurbulenceModel)
    if simulation.refined === nothing || simulation.refined.finer === nothing
        return nothing
    end
    finer, cuts, u, h = simulation.refined.finer, simulation.cuts, simulation.u, simulation.grid.h
    for match in simulation.refined.exchange.side_matches
        cell, d, e, position = match.cell, match.d, match.e, match.position
        scale = cuts.diffusion_scale[d][position]
        place = match.side < 0 ? cell : cell + unit_offset(e)
        flux, own = side_momentum(simulation, place, d, e, cuts.open_neighbors[d][position] == 0x3f)
        wanted = flux * u[cell, d]
        for (part, share, is_free) in match.parts
            part_flux, part_momentum = side_momentum(finer, part, d, e, is_free)
            wanted += share * (part_momentum - part_flux * u[cell, d])
        end
        force = -match.side * (wanted - own) * scale[e] / h
        wall = model.wall_viscosity[cell, d] * cuts.friction[d][position] / h^2
        result[cell, d] += dt * force / (1 + dt * side_damping(model, cell, d, scale, h) + dt * wall)
    end
    return nothing
end
