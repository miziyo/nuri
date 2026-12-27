# 내부 유동의 난류 (균일 격자, 정상 흐름). 모형의 상수와 벽 법칙은 `turbulence_model.jl`에 있다.
#   ∂k/∂t + u·∇k = ∇·((ν + ν_t/σ_k) ∇k) + ν_t S² − ε
#   ∂ε/∂t + u·∇ε = ∇·((ν + ν_t/σ_ε) ∇ε) + C₁ S ε − C₂ ε²/(k + √(ν ε))        (Realizable)
#   ∂ε/∂t + u·∇ε = ∇·((ν + ν_t/σ_ε) ∇ε) + C₁ (ε/k) ν_t S² − C₂ ε²/k           (표준, ν_t = 0.09 k²/ε)
# 벽에서 1칸 안의 ε은 벽 법칙으로 정하고, k는 생기고 사라지는 양만 벽 법칙으로 정한다 (`advance_wall_energy!`).

"""
    start_turbulence!(simulation, intensity, mixing_length, is_standard=false, is_shear_stress=false) -> simulation

난류 모형을 켠다. `InternalFlowSimulation(...; turbulence=true)`가 부른다.
k와 ε은 관 유동의 평균쯤에서 시작한다. 들어오는 흐름에 난류가 거의 없으면 그 값에서 시작한다 (`calm_inlet`).
"""
function start_turbulence!(simulation, intensity, mixing_length, is_standard::Bool=false, is_shear_stress::Bool=false)
    grid, cuts = simulation.grid, simulation.cuts
    h = grid.h
    level = simulation.refined
    distance = fill(-1.0, array_size(grid))
    free_cells = CartesianIndex{3}[]
    wall_cells = Tuple{CartesianIndex{3}, NTuple{3, Float64}, NTuple{3, Float64}}[]
    halo_wall_cells = empty(wall_cells)
    for cell in interior_cells(grid)
        if !has_pressure(simulation.poisson, cell)
            continue
        end
        pairs = ntuple(d -> (cuts.distance[cell, d], cuts.distance[cell + unit_offset(d), d]), 3)
        mean_distance = sum(sum, pairs) / 6
        # 중심이 벽 속에 있는 칸도 열린 면이 있으면 유체다.
        distance[cell] = max(mean_distance, SMALLEST_CELL_GAP * h)
        is_solved_here = level === nothing || level.is_own[cell]
        if mean_distance >= WALL_LAYER_CELLS * h && is_solved_here
            push!(free_cells, cell)
            # SST는 벽까지의 정확한 거리를 쓴다. 먼 칸의 `mean_distance`는 어림값이다.
            if is_shear_stress && mean_distance > (WALL_REACH_CELLS - 1) * h
                distance[cell] = max(wall_distance(simulation.region, cell_center(grid, cell), WALL_REACH_CELLS * h), WALL_LAYER_CELLS * h)
            end
        end
        if mean_distance < FRICTION_VELOCITY_CELLS * h && (level === nothing || level.is_near[cell])
            slope = map(pair -> pair[2] - pair[1], pairs)
            normal = scale3(slope, 1 / max(norm3(slope), 1e-6 * h))
            sample = add3(cell_center(grid, cell), scale3(normal, WALL_SAMPLE_CELLS * h - mean_distance))
            push!(is_solved_here ? wall_cells : halo_wall_cells, (cell, normal, sample))
        end
    end
    speed, length_scale = simulation.reference_velocity, simulation.reference_length
    k = fill(0.0, array_size(grid))
    epsilon = fill(0.0, array_size(grid))
    for cell in interior_cells(grid)
        if distance[cell] > 0
            k[cell] = 0.0025 * speed^2
            epsilon[cell] = LOG_LAYER_CMU * k[cell]^2 / (0.0025 * speed * length_scale)
        end
    end
    pockets = side_pockets(grid, cuts)
    near_cells = cells_near_fluid(cuts.distance, h)
    if level !== nothing
        filter!(index -> level.is_near[index[1], index[2], index[3]], pockets)
        filter!(cell -> level.is_near[cell], near_cells)
    end
    pocket_velocity = fill(NaN, (array_size(grid)..., 3))
    pocket_velocity[pockets] .= 0.0
    model = TurbulenceModel(intensity, mixing_length, k, epsilon, copy(k), copy(epsilon), zeros(array_size(grid)), zeros(array_size(grid)), zeros(array_size(grid)), distance,
                            free_cells, near_cells, wall_cells, halo_wall_cells, side_areas(grid, cuts), fill(simulation.nu, (array_size(grid)..., 3, 3)), fill(simulation.nu, (array_size(grid)..., 3)),
                            [], copy(simulation.u), (cuts.aperture .> 0) .| (cuts.distance .> 0), area_jumps(grid, simulation.region, cuts),
                            flux_shares(cuts.aperture), zeros(array_size(grid)..., 3, 3),
                            pockets, pocket_velocity, is_standard, is_shear_stress ? FrequencyModel(array_size(grid)) : nothing, nothing, nothing)
    for opening in simulation.openings
        push!(model.inlets, brings_turbulence(opening.port) ? inlet_turbulence(simulation, opening, model) : open_turbulence(simulation, opening))
    end
    calm = calm_inlet(simulation, model)
    if calm !== nothing
        k[distance .> 0] .= calm.k
        epsilon[distance .> 0] .= calm.epsilon
    end
    simulation.turbulence = model
    if level !== nothing && level.finer !== nothing
        start_turbulence!(level.finer, intensity, mixing_length, is_standard, false)
        if calm !== nothing
            is_fluid = level.finer.turbulence.wall_distance .> 0
            level.finer.turbulence.k[is_fluid] .= calm.k
            level.finer.turbulence.epsilon[is_fluid] .= calm.epsilon
        end
    end
    foreach(close_outside!, simulation.openings)
    match_frequency!(model, model.frequency)
    update_viscosity!(simulation, model)
    return simulation
end

# 들어오는 난류의 점성이 유체의 점성보다 작으면 (고른 바람 속의 평판 등) 그 (k, ε), 아니면 nothing. 이때 관의 난류에서 시작하면
# 벽에서 먼 곳에 큰 난류 점성이 오래 남아 흐름이 정상에 늦게 닿는다. 벽 옆의 난류는 벽 마찰이 곧 만든다.
function calm_inlet(simulation, model::TurbulenceModel)
    inlets = incoming_turbulence(simulation, model)
    is_calm = !isempty(inlets) && all(inlet -> inlet.epsilon > 0 && LOG_LAYER_CMU * inlet.k^2 / inlet.epsilon < simulation.nu, inlets)
    return is_calm ? inlets[argmax([inlet.k for inlet in inlets])] : nothing
end

# 유입 면마다 지금 들어오는 (k, ε). 흐르지 않는 포트는 뺀다.
incoming_turbulence(simulation, model::TurbulenceModel) =
    [(k=k * inlet_speed(simulation, opening)^2, epsilon=epsilon * inlet_speed(simulation, opening)^3)
     for (opening, entries) in zip(simulation.openings, model.inlets) if brings_turbulence(opening.port) && inlet_speed(simulation, opening) > 0
     for (_, _, k, epsilon) in entries]

"""
    fill_incoming_turbulence!(simulation) -> simulation

유체 전체의 k와 ε을 들어오는 값의 평균으로 채운다. 멈춘 유체가 흐르기 시작하는 모습을 풀 때의 처음 값이다. 들어오는 값이 없으면 그대로 둔다.
"""
fill_incoming_turbulence!(simulation) = simulation
function fill_incoming_turbulence!(simulation::InternalFlowSimulation)
    model = simulation.turbulence
    inlets = model === nothing ? [] : incoming_turbulence(simulation, model)
    if isempty(inlets)
        return simulation
    end
    is_fluid = model.wall_distance .> 0
    model.k[is_fluid] .= sum(inlet -> inlet.k, inlets) / length(inlets)
    model.epsilon[is_fluid] .= sum(inlet -> inlet.epsilon, inlets) / length(inlets)
    match_frequency!(model, model.frequency)
    update_viscosity!(simulation, model)
    return simulation
end

# 옆면으로 유체가 지나갈 수 있는 칸: 자기나 바로 옆 칸의 속도 면이 벽 속으로 한 칸 (h)보다 깊지 않다. 유령 칸 가운데 위쪽 겹만 넣는다.
function cells_near_fluid(distance, h::Float64)
    sizes = size(distance)[1:3]
    all_cells = CartesianIndices(sizes)
    is_near = falses(sizes)
    for cell in all_cells
        if any(d -> distance[cell, d] > -h, 1:3)
            is_near[intersect(all_cells, cell - oneunit(cell):cell + oneunit(cell))] .= true
        end
    end
    return filter(cell -> is_near[cell], vec(collect(CartesianIndices(map(n -> 2:n, sizes)))))
end

# 속도 면 (cell, d)의 운동량 칸과 e 방향 아래 이웃 칸 사이의 열린 넓이 비율. 두 칸이 같은 값을 쓰므로 주고받는 힘이 같다.
function side_area(distance, aperture, cell::CartesianIndex{3}, d::Integer, e::Integer, h::Float64)
    other = cell - unit_offset(e)
    if aperture[cell, d] == 0 || aperture[other, d] == 0
        return 0.0
    end
    middle = (distance[cell, d] + distance[other, d]) / 2
    if middle >= h
        return 1.0
    end
    slopes = map(axis -> (distance_slope(distance, cell, d, axis, h) + distance_slope(distance, other, d, axis, h)) / 2, tangent_axes(e))
    return open_square(middle / h, slopes...).fraction
end

function side_areas(grid::StaggeredGrid, cuts::WallCuts)
    areas = ones(Float32, (array_size(grid)..., 3, 3))
    threaded_slabs(CartesianIndices(ntuple(a -> 2:array_size(grid)[a], 3))) do cell
        for d in 1:3, e in 1:3
            areas[cell, d, e] = side_area(cuts.distance, cuts.aperture, cell, d, e, grid.h)
        end
    end
    return areas
end

# 이보다 작은 운동량 칸은 이 부피로 센다.
const SMALLEST_VOLUME = 0.005

"""
    wall_balance(grid, region, distance, aperture, cell, d, reach_m) -> (비트, 마찰 계수, Σ w u_벽, 축마다의 w)

난류에서 쓰는 벽 마찰 계수. 뜻은 `wall_friction`과 같다. 속도 면을 둘러싼 칸에서 유체가 있는 부분의 힘의 균형을 센다:

    V ∂u/∂t = Σ_옆면 A τ/h − A_벽 τ_벽/h + V × (압력 힘)

벽의 넓이 A_벽은 옆면의 열린 넓이 차이로 정한다 (가우스 정리). 유체의 부피 V로는 면의 열린 넓이 비율을 쓴다.
그러면 압력이 하는 일의 합이 (유량) × (압력 강하)와 정확히 같아서, 벽에 잘린 칸이 흐름의 에너지를 늘리거나 줄이지 않는다.
부피를 따로 재서 쓰면 비스듬한 관의 압력 강하가 11 % 커진다.
"""
function wall_balance(grid::StaggeredGrid, region::FluidRegion, distance, aperture, cell::CartesianIndex{3}, d::Integer, reach_m::Real)
    h = grid.h
    bits = 0x00
    wall_area = ntuple(3) do axis
        offset = unit_offset(axis)
        if aperture[cell - offset, d] > 0
            bits |= 0x01 << (2 * (axis - 1))
        end
        if aperture[cell + offset, d] > 0
            bits |= 0x01 << (2 * (axis - 1) + 1)
        end
        return side_area(distance, aperture, cell + offset, d, axis, h) - side_area(distance, aperture, cell, d, axis, h)
    end
    own_distance = distance[cell, d]
    if own_distance >= h
        return bits, 0.0, 0.0, (1.0, 1.0, 1.0)
    end
    slopes = ntuple(axis -> distance_slope(distance, cell, d, axis, h), 3)
    scale = 1 / max(aperture[cell, d], SMALLEST_VOLUME)
    gap_m = own_distance > 0 ? own_distance : aperture[cell, d] * h / 4
    friction = norm3(wall_area) * scale / max(gap_m / h, SMALLEST_WALL_GAP)
    touching = sub3(face_center(grid, cell, d), scale3(slopes, gap_m))
    return bits, friction, friction * wall_velocity(region, touching, reach_m)[d], (scale, scale, scale)
end

# 비스듬한 압력 포트의 면은 바깥 유령 면과 운동량을 주고받지 않는다. 계단 모양 바깥 면의 값은 거칠어서, 유속이 빠르면 그 값이 흐름을 흔든다.
close_outside!(opening::FlowOpening) = opening
function close_outside!(opening::SlantedOpening)
    if is_inflow(opening.port)
        return opening
    end
    outside = Set((ghost.cell, ghost.axis) for ghost in opening.ghosts)
    map!(opening.faces, opening.faces) do face
        bits = face.open_neighbors
        for axis in 1:3, (shift, side) in enumerate((-1, 1))
            if (face.cell + side * unit_offset(axis), face.axis) in outside
                bits &= ~(0x01 << (2 * (axis - 1) + shift - 1))
            end
        end
        return PortFace(face.cell, face.axis, face.side, face.velocity, bits, face.friction, face.friction_source, face.diffusion_scale)
    end
    return opening
end

# 벽에 걸친 칸의 거리로 쓰는 가장 작은 값 (칸)
const SMALLEST_CELL_GAP = 0.1

# 포트의 칸 면마다 (바깥 칸, 안쪽 칸)
function port_cells(opening::PortOpening)
    offset = unit_offset(opening.port.axis)
    return [opening.port.side < 0 ? (face - offset, face) : (face, face - offset) for face in opening.faces]
end
port_cells(opening::SlantedOpening) =
    [face.side > 0 ? (face.cell, face.cell - unit_offset(face.axis)) : (face.cell - unit_offset(face.axis), face.cell) for face in opening.faces]

# 바깥에서 난류를 가지고 들어올 수 있는 포트
brings_turbulence(port::FlowPort) = is_inflow(port) || port.is_total_pressure

# 유입 포트의 평균 속도. 값을 바꿀 수 있는 포트는 지금 값으로 잰다.
function inlet_speed(simulation, opening::FlowOpening)
    if !is_inflow(opening.port)
        return entering_speed(simulation, opening)
    end
    return abs(opening.port.velocity * opening.port.time_factor(simulation.time))
end

"""
    inlet_turbulence(simulation, opening, model) -> 목록

유입 포트의 (바깥 칸, 안쪽 칸, k/U², ε/U³). 고른 속도이면 난류 세기 I와 섞임 길이 l로 정한다: k = 1.5 (I U)², ε = 0.09^¾ k^1.5/l.
발달한 속도이면 긴 둥근 관을 이 모형으로 푼 결과에 맞춘 식을 쓴다. x = d/(D/2)는 벽까지의 거리다:
k = u_τ²/0.3 (0.28 + 0.72 (1 − x)²),  ε = u_τ³/(κ d) (0.5 + 0.5 (1 − x²)³).
"""
function inlet_turbulence(simulation, opening::FlowOpening, model::TurbulenceModel)
    port = opening.port
    diameter = hydraulic_diameter(port)
    speed = inlet_speed(simulation, opening)
    reynolds = max(speed > 0 ? speed : simulation.reference_velocity, 1e-12) * diameter / simulation.nu
    if isinf(diameter) && (port.profile != :uniform || model.intensity === nothing || model.mixing_length === nothing)
        throw(ArgumentError("port $(port.name) touches no wall, so its turbulence has no natural size: use profile = \"uniform\" and give [turbulence] intensity and mixing_length"))
    end
    if port.profile == :uniform
        intensity = something(model.intensity, pipe_turbulence_intensity(reynolds))
        k = 1.5 * intensity^2
        epsilon = LOG_LAYER_CMU^0.75 * k^1.5 / something(model.mixing_length, 0.07 * diameter)
        return [(outer, inner, k, epsilon) for (outer, inner) in port_cells(opening)]
    end
    friction = sqrt(smooth_pipe_friction(max(reynolds, PIPE_TRANSITION_REYNOLDS)) / 8)
    return map(port_cells(opening)) do (outer, inner)
        distance = max(model.wall_distance[inner], SMALLEST_CELL_GAP * simulation.grid.h)
        x = min(2 * distance / diameter, 1.0)
        k = friction^2 / sqrt(LOG_LAYER_CMU) * (0.28 + 0.72 * (1 - x)^2)
        epsilon = friction^3 / (KARMAN * distance) * (0.5 + 0.5 * (1 - x^2)^3)
        return (outer, inner, k, epsilon)
    end
end

# 유입 포트의 유량이 바뀌면 레이놀즈 수로 정한 속도의 모양과 k, ε을 다시 구한다.
# 비스듬한 포트의 속도 모양은 벽에 잘린 면과 함께 만들어서 처음 모양을 그대로 쓴다. 로그 법칙의 모양은 레이놀즈 수에 천천히 바뀐다.
function refresh_inlet!(simulation, number::Integer)
    opening = simulation.openings[number]
    if !is_slanted(opening.port)
        profile = turbulent_profile(simulation.nu, opening.port, inlet_speed(simulation, opening))
        opening = port_opening(simulation.grid, simulation.region, simulation.cuts, opening.port, simulation.nu; wall_profile=profile)
        simulation.openings[number] = opening
    end
    simulation.turbulence.inlets[number] = inlet_turbulence(simulation, opening, simulation.turbulence)
    return simulation
end

# 압력 포트에서는 바깥 칸이 안쪽 칸과 같다. 들어오는 값은 없다 (NaN).
open_turbulence(simulation, opening::FlowOpening) = [(outer, inner, NaN, NaN) for (outer, inner) in port_cells(opening)]

"""
    turbulent_profile(nu, port, speed) -> (벽까지의 거리 -> 속도 모양)

난류에서 완전히 발달한 속도의 모양: 벽 법칙 u⁺(d u_τ/ν). u_τ는 매끈한 관의 마찰 계수로 정한다.
"""
function turbulent_profile(nu::Real, port::FlowPort, speed::Real)
    reynolds = max(speed * hydraulic_diameter(port) / nu, PIPE_TRANSITION_REYNOLDS)
    friction = reynolds * nu / hydraulic_diameter(port) * sqrt(smooth_pipe_friction(reynolds) / 8)
    return distance -> distance > 0 ? wall_law(distance * friction / nu) : 0.0
end

function fill_port_turbulence!(simulation, model::TurbulenceModel)
    for (opening, entries) in zip(simulation.openings, model.inlets)
        speed = brings_turbulence(opening.port) ? inlet_speed(simulation, opening) : 0.0
        if speed == 0
            for (outer, inner, _, _) in entries
                model.k[outer] = model.k[inner]
                model.epsilon[outer] = model.epsilon[inner]
            end
            continue
        end
        for (outer, _, k, epsilon) in entries
            model.k[outer] = k * speed^2
            model.epsilon[outer] = epsilon * speed^3
        end
    end
    return model
end

# 점 `x`의 속도. 둘레 8점 가운데 벽 속에 있는 점은 빼고 무게를 다시 나눈다.
function fluid_velocity_at(simulation, x)
    grid, u, distance = simulation.grid, simulation.u, simulation.cuts.distance
    return ntuple(3) do d
        place = ntuple(a -> clamp((x[a] - grid.origin[a]) / grid.h + (a == d ? 2.0 : 1.5), 1.0, grid.dims[a] + 1.999), 3)
        base = map(p -> floor(Int, p), place)
        total, weight_sum = 0.0, 0.0
        for corner in CartesianIndices((0:1, 0:1, 0:1))
            index = CartesianIndex(base) + corner
            if distance[index, d] <= 0
                continue
            end
            weight = prod(a -> corner[a] == 1 ? place[a] - base[a] : 1 - (place[a] - base[a]), 1:3)
            total += weight * u[index, d]
            weight_sum += weight
        end
        return weight_sum > 0 ? total / weight_sum : 0.0
    end
end

# 벽에서 `cells`칸 떨어진 점 `sample`에서 벽에 나란한 상대 속도
function sliding_speed(simulation, normal, sample, cells::Real=WALL_SAMPLE_CELLS)
    region, h = simulation.region, simulation.grid.h
    velocity = fluid_velocity_at(simulation, sample)
    if !isempty(region.walls)
        velocity = sub3(velocity, wall_velocity(region, sub3(sample, scale3(normal, cells * h)), WALL_REACH_CELLS * h))
    end
    return sub3(velocity, scale3(normal, dot3(velocity, normal)))
end

# 지금 속도의 유량을 `model.flux`에 쓴다. 비스듬한 포트의 바깥 면은 풀이에서 넓이가 0이므로 형상에서 잰 넓이를 쓴다.
function measure_flux!(model::TurbulenceModel, simulation)
    face_flux!(model.flux, simulation, simulation.u)
    for opening in simulation.openings
        if isa(opening, SlantedOpening)
            for ghost in opening.ghosts
                area = open_fraction(simulation.cuts.distance, ghost.cell, ghost.axis, simulation.grid.h)
                model.flux[ghost.cell, ghost.axis] = area * simulation.u[ghost.cell, ghost.axis]
            end
        end
    end
    subtract_frame_flux!(model.flux, simulation.rotating_frame)
    take_finer_flux!(model.flux, simulation.refined)
    share_flux!(model)
    balance_border_flux!(model, simulation.refined)
    mix_pockets!(model, simulation.u)
    return nothing
end

"""
    flux_shares(aperture) -> Array

칸의 e 방향 면을 지나는 유량을 그 칸의 d 방향 두 속도 면 (아래, 위)의 운동량 칸에 나누는 비율 가운데 아래쪽 몫 [칸, d, e].
면 양쪽의 두 칸에서 더 좁은 쪽의 열린 넓이에 비례한다. 둘이 같으면 절반이다. 막힌 면에는 유량이 가지 않는다.

절반씩 나누면 관이 넓은 통으로 나오는 자리에서, 통 쪽 큰 칸의 유량이 관 끝의 좁은 면에 실린다. 그러면 관 벽을 따라 흐름이 거꾸로 들어오고
제트가 좁아져서, 관-통-관의 압력 강하가 17 % 커진다.
"""
function flux_shares(aperture::Array{Float64, 4})
    sizes = size(aperture)[1:3]
    share = fill(0.5, (sizes..., 3, 3))
    for cell in CartesianIndices(map(n -> 2:(n - 1), sizes)), d in 1:3, e in 1:3
        if d == e
            continue
        end
        ahead, below = cell + unit_offset(d), cell - unit_offset(e)
        lower = min(aperture[cell, d], aperture[below, d])
        upper = min(aperture[ahead, d], aperture[ahead - unit_offset(e), d])
        if lower + upper > 0
            share[cell, d, e] = lower / (lower + upper)
        end
    end
    return share
end

# `flux`를 운동량 칸의 옆면 유량으로 나눈다. d 방향 옆면은 압력 칸의 가운데이고, 그 유량은 운동량 칸마다 유량의 합이 0이 되게 정한다.
function share_flux!(model::TurbulenceModel)
    flux, share, side_flux = model.flux, model.lower_share, model.side_flux
    sizes = size(flux)[1:3]
    Threads.@threads for cell in model.near_cells
        @inbounds for d in 1:3
            before = cell - unit_offset(d)
            lower_part, upper_part = 0.0, 0.0
            for e in 1:3
                if e == d
                    continue
                end
                side_flux[cell, d, e] = share[cell, d, e] * flux[cell, e] + (1 - share[before, d, e]) * flux[before, e]
                next = before + unit_offset(e)
                if next[e] <= sizes[e]
                    lower_part += share[before, d, e] * flux[before, e] - share[next, d, e] * flux[next, e]
                    upper_part += (1 - share[before, d, e]) * flux[before, e] - (1 - share[next, d, e]) * flux[next, e]
                end
            end
            side_flux[cell, d, d] = 0.5 * (flux[before, d] + lower_part + flux[cell, d] - upper_part)
        end
    end
    return model
end

# 유체 쪽으로 튀어나온 날카로운 모서리에서 두 칸 안에 있는 속도 면
const SHARP_EDGE_BEND = 0.3
const SHARP_EDGE_REACH = 2
function near_sharp_edges(grid::StaggeredGrid, region::FluidRegion, distance)
    h = grid.h
    found = falses(array_size(grid)..., 3)
    limits = CartesianIndices(array_size(grid))
    for d in 1:3, cell in interior_cells(grid)
        if abs(distance[cell, d]) < h && maximum(wall_bends(distance, cell, d, h)) > SHARP_EDGE_BEND && !near_port_plane(region, face_center(grid, cell, d), 2 * h)
            found[intersect(limits, cell - SHARP_EDGE_REACH * oneunit(cell):cell + SHARP_EDGE_REACH * oneunit(cell)), :] .= true
        end
    end
    return found
end

# 날카로운 모서리의 둘레에서, 속도 면 (칸, d)와 d 방향 바로 앞의 면의 열린 넓이가 이보다 많이 다른 자리.
# 매끈한 벽에서도 계단처럼 넓이가 바뀌지만, 거기서 바람 위쪽 값을 쓰면 비스듬한 관의 압력 강하가 커진다.
const AREA_JUMP = 0.1
function area_jumps(grid::StaggeredGrid, region::FluidRegion, cuts::WallCuts)
    found = near_sharp_edges(grid, region, cuts.distance)
    for index in findall(found)
        cell, d = CartesianIndex(index[1], index[2], index[3]), index[4]
        found[index] = cell[d] > 1 && abs(cuts.aperture[cell, d] - cuts.aperture[cell - unit_offset(d), d]) > AREA_JUMP
    end
    return found
end

# 막힌 속도 면 가운데 둘러싼 칸의 옆면으로 유체가 지나갈 수 있는 것
function side_pockets(grid::StaggeredGrid, cuts::WallCuts)
    aperture = cuts.aperture
    return filter(vec(collect(CartesianIndices((interior_cells(grid).indices..., 1:3))))) do index
        cell, d = CartesianIndex(index[1], index[2], index[3]), index[4]
        if aperture[index] > 0
            return false
        end
        back = unit_offset(d)
        return any(1:3) do e
            offset = unit_offset(e)
            any(>(0), (aperture[cell, e], aperture[cell - back, e], aperture[cell + offset, e], aperture[cell + offset - back, e]))
        end
    end
end

"""
    mix_pockets!(model, u) -> model

막힌 속도 면 (`pockets`)을 부피가 없는 칸으로 보고, 들어온 유체가 섞여 그대로 나간다고 본다. 섞인 속도는 들어온 유량으로 무게를 준 평균이다.
막힌 면이 이어져 있으면 앞 단계의 섞인 속도를 읽으므로, 정상 해에서 받은 운동량과 준 운동량이 같다.
"""
function mix_pockets!(model::TurbulenceModel, u)
    mixed = model.pocket_velocity
    for index in model.pockets
        cell, d = CartesianIndex(index[1], index[2], index[3]), index[4]
        inflow, momentum = 0.0, 0.0
        @inbounds for e in 1:3, side in (0, 1)
            face = cell + side * unit_offset(e)
            entering = (1 - 2 * side) * model.side_flux[face, d, e]
            if entering > 0
                neighbor = CartesianIndex(cell + (2 * side - 1) * unit_offset(e), d)
                inflow += entering
                momentum += entering * (isnan(mixed[neighbor]) ? u[neighbor] : mixed[neighbor])
            end
        end
        mixed[index] = inflow > 0 ? momentum / inflow : 0.0
    end
    return model
end

"""
    update_viscosity!(simulation, model) -> model

지금 속도, k, ε에서 마찰 속도, 벽 층의 k와 ε, ν_t, 면 사이의 점성을 구한다.
"""
function update_viscosity!(simulation, model::TurbulenceModel)
    if simulation.refined !== nothing
        return update_refined_viscosity!(simulation, model)
    end
    update_cell_viscosity!(simulation, model)
    return update_face_viscosity!(simulation, model)
end

# 칸마다의 ν_t와, 벽 층의 마찰 속도와 ε
function update_cell_viscosity!(simulation, model::TurbulenceModel)
    settle_wall_layer!(simulation, model, model.wall_cells)
    settle_wall_layer!(simulation, model, model.halo_wall_cells)
    fill_port_turbulence!(simulation, model)
    if model.frequency === nothing
        h = simulation.grid.h
        Threads.@threads for cell in model.free_cells
            k, epsilon = model.k[cell], model.epsilon[cell]
            cmu = model.is_standard ? LOG_LAYER_CMU : realizable_cmu(strain_measures(simulation.u, cell, h), k / epsilon)
            model.eddy_viscosity[cell] = cmu * k^2 / epsilon
        end
    else
        update_frequency!(simulation, model, model.frequency)
    end
    for (opening, entries) in zip(simulation.openings, model.inlets), (outer, inner, _, _) in entries
        is_entering = brings_turbulence(opening.port) && inlet_speed(simulation, opening) > 0
        model.eddy_viscosity[outer] = is_entering ? LOG_LAYER_CMU * model.k[outer]^2 / max(model.epsilon[outer], floatmin()) :
                                      model.eddy_viscosity[inner]
    end
    return model
end

# 벽 근처의 칸 `cells`에서 마찰 속도와 벽 응력을 구하고, 벽에서 1칸 안의 ε과 ν_t를 벽 법칙으로 정한다.
function settle_wall_layer!(simulation, model::TurbulenceModel, cells)
    nu = simulation.nu
    h = simulation.grid.h
    floor_speed = 1e-4 * simulation.reference_velocity
    Threads.@threads for (cell, normal, sample) in cells
        speed = law_speed(simulation, model.frequency, normal, sample, sliding_speed(simulation, normal, sample))
        scale, stress = wall_scales(speed, WALL_SAMPLE_CELLS * h, max(model.k[cell], floor_speed^2), nu)
        model.friction_velocity[cell] = max(scale, floor_speed)
        model.wall_stress[cell] = max(stress, floor_speed^2)
        distance = model.wall_distance[cell]
        if distance < WALL_LAYER_CELLS * h
            used = model.friction_velocity[cell]
            if model.frequency === nothing
                model.epsilon[cell] = used^3 / (KARMAN * distance)
                model.eddy_viscosity[cell] = KARMAN * used * distance
            else
                omega = wall_frequency(used, distance, nu)
                model.epsilon[cell] = LOG_LAYER_CMU * model.k[cell] * omega
                model.eddy_viscosity[cell] = model.k[cell] / omega
            end
        end
    end
    return model
end

# 벽 위의 점 `center`에서 가장 가까운 유체 칸의 난류 에너지
function wall_energy(simulation, center)
    cell = wall_energy_cell(simulation, center)
    return cell === nothing ? 0.0 : simulation.turbulence.k[cell]
end

function wall_energy_cell(simulation, center)
    grid, model = simulation.grid, simulation.turbulence
    middle = CartesianIndex(ntuple(a -> floor(Int, (center[a] - grid.origin[a]) / grid.h) + 2, 3))
    near = intersect(interior_cells(grid), middle - oneunit(middle):middle + oneunit(middle))
    cells = [cell for cell in near if model.wall_distance[cell] > 0]
    return isempty(cells) ? nothing : argmin(cell -> norm3(sub3(cell_center(grid, cell), center)), cells)
end

# 벽에서 1칸 안의 k. 대류와 확산은 다른 칸과 같고 (벽으로는 확산하지 않는다), 만들어지는 양과 사라지는 양은 벽 법칙으로 정한다:
# 응력²/(κ d u*)와 u*³/(κ d). 중심이 벽에 아주 가까운 칸에서는 d로 반 칸을 쓴다. 벽을 따라 고르게 흐르면 k = u_τ²/0.3이 된다.
function advance_wall_energy!(simulation, model::TurbulenceModel, carrier, dt::Real, k_floor::Real)
    nu, h = simulation.nu, simulation.grid.h
    upper = array_size(simulation.grid)
    mixing = energy_mixing(model)
    Threads.@threads for (cell, _, _) in model.wall_cells
        if model.wall_distance[cell] >= WALL_LAYER_CELLS * h
            continue
        end
        k = model.k[cell]
        production, decay = wall_energy_sources(model, model.frequency, cell, max(model.wall_distance[cell], h / 2), nu)
        rate = transport_rate(model.k, model, carrier, cell, h, nu, mixing, upper) + production
        weight = 1 + dt * transport_damping(model, cell, h, nu, mixing)
        model.k_next[cell] = max((weight * k + dt * rate) / (weight + dt * decay), k_floor)
    end
    return model
end

# 벽 옆 칸에서 k가 만들어지는 양 (m²/s³)과 사라지는 비율 (1/s)
function wall_energy_sources(model::TurbulenceModel, ::Nothing, cell, distance::Real, nu::Real)
    scale, height = model.friction_velocity[cell], KARMAN * distance
    return model.wall_stress[cell]^2 / (height * scale), scale^3 / (height * model.k[cell])
end

# SST: 점성층에서는 응력의 대부분을 점성이 나르므로 ν_t (응력/(ν + ν_t))²으로 센다. 로그 층에서는 위와 같다.
function wall_energy_sources(model::TurbulenceModel, ::FrequencyModel, cell, distance::Real, nu::Real)
    omega = wall_frequency(model.friction_velocity[cell], distance, nu)
    eddy = model.k[cell] / omega
    return eddy * (model.wall_stress[cell] / (nu + eddy))^2, LOG_LAYER_CMU * omega
end

"""
    strain_measures(u, cell, h) -> (S, U*, W)

칸 중심의 변형률 크기 S = √(2 S_ij S_ij), U* = √(S_ij S_ij + Ω_ij Ω_ij) (1/s), W = S_ij S_jk S_ki/(S_ij S_ij)^1.5.
"""
@inline function strain_measures(u, cell, h::Float64)
    slope(i, j) = @inbounds begin
        if i == j
            (u[cell + unit_offset(i), i] - u[cell, i]) / h
        else
            along, across = unit_offset(i), unit_offset(j)
            (u[cell + across, i] + u[cell + across + along, i] - u[cell - across, i] - u[cell - across + along, i]) / (4 * h)
        end
    end
    a, b, c = slope(1, 1), slope(2, 2), slope(3, 3)
    g12, g21, g13, g31, g23, g32 = slope(1, 2), slope(2, 1), slope(1, 3), slope(3, 1), slope(2, 3), slope(3, 2)
    p, q, r = (g12 + g21) / 2, (g13 + g31) / 2, (g23 + g32) / 2
    strain = a^2 + b^2 + c^2 + 2 * (p^2 + q^2 + r^2)
    rotation = ((g12 - g21)^2 + (g13 - g31)^2 + (g23 - g32)^2) / 2
    # 대칭 행렬에서 S_ij S_jk S_ki = tr S³
    cube = a^3 + b^3 + c^3 + 3 * (a * (p^2 + q^2) + b * (p^2 + r^2) + c * (q^2 + r^2)) + 6 * p * q * r
    return (sqrt(2 * strain), sqrt(strain + rotation), strain > 0 ? cube / strain^1.5 : 0.0)
end

@inline function realizable_cmu(strain, time_scale::Float64)
    _, rate, shape = strain
    angle = acos(clamp(sqrt(6.0) * shape, -1.0, 1.0)) / 3
    return 1 / (REALIZABLE_A0 + sqrt(6.0) * cos(angle) * rate * time_scale)
end

# 벽 마찰량은 값이 있는 칸끼리 평균한다. 아래쪽 바깥 칸의 면에는 저장된 칸이 하나뿐이다.
# 첫 번째 바깥 칸에서 한 번 더 내려가면 배열 밖이므로 두 번째 값을 읽기 전에 구분한다.
@inline function wall_face_mean(field, cell::CartesianIndex{3}, direction::Integer)
    first_value = field[cell]
    if cell[direction] == firstindex(field, direction)
        return first_value
    end
    second_value = field[cell - unit_offset(direction)]
    if first_value == 0
        return second_value
    elseif second_value == 0
        return first_value
    end
    return (first_value + second_value) / 2
end

function update_face_viscosity!(simulation, model::TurbulenceModel)
    grid, cuts, nu = simulation.grid, simulation.cuts, simulation.nu
    h = grid.h
    lowest_speed = 1e-6 * simulation.reference_velocity
    # 벽에 가까운 면의 거리와 마찰 속도 (두 칸의 평균)
    face_gap(cell, d) = @inbounds begin
        distance = cuts.distance[cell, d]
        distance > 0 ? distance : cuts.aperture[cell, d] * h / 4
    end
    # e 방향 아래 이웃과의 사이 점성
    Base.@propagate_inbounds function between(cell, d, e)
        other = cell - unit_offset(e)
        first_gap, second_gap = face_gap(cell, d), face_gap(other, d)
        nearest = min(first_gap, second_gap)
        if 0 < nearest < WALL_LAYER_CELLS * h
            speed = (wall_face_mean(model.friction_velocity, cell, d) + wall_face_mean(model.friction_velocity, other, d)) / 2
            if speed > lowest_speed
                return layer_viscosity(speed, first_gap, second_gap, cuts.distance[other, d] - cuts.distance[cell, d], nu, h)
            end
        end
        eddy = model.eddy_viscosity
        # 이웃 면과의 사이는 d = e이면 칸 하나, 아니면 모서리에서 만나는 칸 넷의 평균이다.
        if d == e
            return nu + eddy[other]
        end
        back = unit_offset(d)
        return nu + (eddy[cell] + eddy[other] + eddy[cell - back] + eddy[other - back]) / 4
    end
    Threads.@threads for cell in model.near_cells
        @inbounds for d in 1:3
            if cuts.distance[cell, d] <= -h
                continue
            end
            for e in 1:3
                area = model.side_area[cell, d, e]
                if area == 0
                    model.side_viscosity[cell, d, e] = 0.0
                else
                    model.side_viscosity[cell, d, e] = area * between(cell, d, e)
                end
            end
            gap = face_gap(cell, d)
            if 0 < gap < FRICTION_VELOCITY_CELLS * h
                speed = wall_face_mean(model.friction_velocity, cell, d)
                model.wall_viscosity[cell, d] = speed > lowest_speed ? stress_viscosity(speed, wall_face_mean(model.wall_stress, cell, d), gap, face_speed(simulation, cell, d), nu) : nu
            end
        end
    end
    return model
end

# 벽과 점 사이의 점성: 점의 속도 `speed`에서 벽 응력이 `stress`가 된다. 벽에서 멀어지면 응력이 줄어서 벽 옆의 속도는 벽 법칙보다
# 조금 크다. 벽 법칙의 속도로 점성을 정하면 그만큼 벽 응력이 커지므로 실제 속도를 쓴다. 벽 법칙과 두 배 넘게 다르면 거기서 멈춘다.
function stress_viscosity(friction::Float64, stress::Float64, gap::Float64, speed::Float64, nu::Float64)
    expected = stress / friction * wall_law(gap * friction / nu)
    return stress * gap / clamp(speed, expected / 2, 2 * expected)
end

# 속도 면 (cell, d)의 가운데에서 벽에 대한 속도의 크기. 다른 방향의 속도는 둘레의 열린 면에서 평균한다.
# 막힌 면의 0을 넣으면 속도가 작게, 벽 응력이 크게 나온다 (비스듬한 관에서 10 %).
function face_speed(simulation, cell::CartesianIndex{3}, d::Integer)
    u, region, grid, aperture = simulation.u, simulation.region, simulation.grid, simulation.cuts.aperture
    velocity = ntuple(3) do e
        if e == d
            return u[cell, d]
        end
        across, along = unit_offset(e), unit_offset(d)
        total, count_open = 0.0, 0
        for face in (cell, cell + across, cell - along, cell - along + across)
            if aperture[face, e] > 0
                total += u[face, e]
                count_open += 1
            end
        end
        return count_open > 0 ? total / count_open : 0.0
    end
    if !isempty(region.walls)
        velocity = sub3(velocity, wall_velocity(region, face_center(grid, cell, d), 2 * WALL_REACH_CELLS * grid.h))
    end
    return norm3(velocity)
end

# 벽 법칙의 속도 차이가 응력 u_τ²을 내는 점성: u_τ Δd / (u⁺(d₂) − u⁺(d₁)). `change`는 두 점의 거리 차이 Δd다.
# 중심이 벽 속에 있는 면에서는 거리 대신 열린 부분의 가운데를 쓰므로 Δd가 d₂ − d₁과 다를 수 있다.
function layer_viscosity(friction::Float64, first_gap::Float64, second_gap::Float64, change::Float64, nu::Float64, h::Float64)
    local_viscosity(gap) = nu / wall_law_slope(gap * friction / nu)
    if (second_gap - first_gap) * change <= (1e-3 * h)^2
        return local_viscosity((first_gap + second_gap) / 2)
    end
    viscosity = friction * change / (wall_law(second_gap * friction / nu) - wall_law(first_gap * friction / nu))
    return min(viscosity, 2 * local_viscosity(max(first_gap, second_gap)))
end

"""
    advance_turbulence!(simulation, model, dt) -> model

k와 ε을 한 단계 전진하고 점성을 새로 구한다. 대류와 확산은 앞 단계 값으로, 사라지는 항은 음해법으로 계산한다. 확산이 시간 단계를
줄이지 않게 변화를 `transport_damping`만큼 줄인다 (정상 해는 같다). 그래서 두 값이 늘 양수다.
"""
function advance_turbulence!(simulation, model::TurbulenceModel, dt::Real)
    advance_scalars!(simulation, model, dt)
    return update_viscosity!(simulation, model)
end

function advance_scalars!(simulation, model::TurbulenceModel, dt::Real)
    u, nu, h = simulation.u, simulation.nu, simulation.grid.h
    k_floor = 1e-10 * simulation.reference_velocity^2
    epsilon_floor = 1e-10 * simulation.reference_velocity^3 / simulation.reference_length
    upper = array_size(simulation.grid)
    sigma_epsilon = model.is_standard ? STANDARD_SIGMA_EPSILON : REALIZABLE_SIGMA_EPSILON
    carrier = carrying_velocity(u, simulation.rotating_frame)
    if model.frequency !== nothing
        advance_frequency!(simulation, model, model.frequency, carrier, dt, k_floor)
    end
    Threads.@threads for cell in (model.frequency === nothing ? model.free_cells : CartesianIndex{3}[])
        @inbounds begin
            k, epsilon = model.k[cell], model.epsilon[cell]
            strain, _, _ = strain_measures(u, cell, h)
            production = model.eddy_viscosity[cell] * strain^2
            if model.is_standard
                growth = STANDARD_C1 * epsilon / k * production
                decay = STANDARD_C2 * epsilon / k
            else
                eta = strain * k / epsilon
                growth = max(0.43, eta / (eta + 5)) * strain * epsilon
                decay = REALIZABLE_C2 * epsilon / (k + sqrt(nu * epsilon))
            end
            k_rate = transport_rate(model.k, model, carrier, cell, h, nu, SIGMA_K, upper) + production
            epsilon_rate = transport_rate(model.epsilon, model, carrier, cell, h, nu, sigma_epsilon, upper) + growth
            k_weight = 1 + dt * transport_damping(model, cell, h, nu, SIGMA_K)
            epsilon_weight = 1 + dt * transport_damping(model, cell, h, nu, sigma_epsilon)
            model.k_next[cell] = max((k_weight * k + dt * k_rate) / (k_weight + dt * epsilon / k), k_floor)
            model.epsilon_next[cell] = max((epsilon_weight * epsilon + dt * epsilon_rate) / (epsilon_weight + dt * decay), epsilon_floor)
        end
    end
    advance_wall_energy!(simulation, model, carrier, dt, k_floor)
    if model.sweeps !== nothing || model.march !== nothing
        sweep_turbulence!(simulation, model, dt)
    end
    for (cell, _, _) in model.wall_cells
        if model.wall_distance[cell] < WALL_LAYER_CELLS * h
            model.k[cell] = model.k_next[cell]
        end
    end
    Threads.@threads for cell in model.free_cells
        @inbounds model.k[cell] = model.k_next[cell]
        if model.frequency === nothing
            @inbounds model.epsilon[cell] = model.epsilon_next[cell]
        else
            @inbounds model.frequency.omega[cell] = model.frequency.omega_next[cell]
        end
    end
    return model
end

# 이웃 칸과의 확산 계수의 합 (1/s)
@inline transport_damping(model::TurbulenceModel, cell, h::Float64, nu::Float64, sigma) =
    sum(d -> 2 * nu + scalar_mixing(model, sigma, cell) + (scalar_mixing(model, sigma, cell + unit_offset(d)) + scalar_mixing(model, sigma, cell - unit_offset(d))) / 2, 1:3) / h^2

# 대류와 확산: −∇·(u φ) + φ ∇·u + ∇·((ν + ν_t/σ) ∇φ)
@inline function transport_rate(field, model::TurbulenceModel, u, cell, h::Float64, nu::Float64, sigma, upper)
    total = 0.0
    value = @inbounds field[cell]
    @inbounds for d in 1:3, side in (-1, 1)
        neighbor = cell + side * unit_offset(d)
        if model.wall_distance[neighbor] < 0 && field[neighbor] == 0
            continue
        end
        face = side > 0 ? neighbor : cell
        velocity = side * u[face, d]            # 나가는 쪽이 양수
        carried = velocity > 0 ? limited_value(field, cell, side * unit_offset(d), upper) : limited_value(field, neighbor, -side * unit_offset(d), upper)
        total -= velocity * (carried - value) / h
        total += (nu + (scalar_mixing(model, sigma, cell) + scalar_mixing(model, sigma, neighbor)) / 2) * (field[neighbor] - value) / h^2
    end
    return total
end

# 상류 칸 `cell`에서 `step` 쪽 면으로 나르는 값 (van Leer). 상류의 상류 칸에 유체가 없으면 상류 값을 쓴다.
@inline function limited_value(field, cell, step, upper)
    @inbounds begin
        value = field[cell]
        behind = cell - step
        if any(a -> !(1 <= behind[a] <= upper[a]), 1:3) || field[behind] == 0
            return value
        end
        ahead_change, behind_change = field[cell + step] - value, value - field[behind]
        product = ahead_change * behind_change
        return product > 0 ? value + product / (ahead_change + behind_change) : value
    end
end

"""
    turbulent_wall_stress(simulation, center, outward) -> NTuple{3, Float64}

벽 위의 점 `center`에서 유체가 벽을 끄는 응력을 밀도로 나눈 값 (m²/s²): 크기는 `wall_scales`로 정하고, 방향은 벽에 나란한 속도의 방향이다.
"""
function turbulent_wall_stress(simulation, center, outward)
    inward = scale3(outward, -1.0)
    sample = add3(center, scale3(inward, WALL_SAMPLE_CELLS * simulation.grid.h))
    sliding = sliding_speed(simulation, inward, sample)
    speed = norm3(sliding)
    if speed == 0
        return (0.0, 0.0, 0.0)
    end
    near_wall = law_speed(simulation, simulation.turbulence.frequency, inward, sample, sliding)
    _, stress = wall_scales(near_wall, WALL_SAMPLE_CELLS * simulation.grid.h, wall_energy(simulation, center), simulation.nu)
    return scale3(sliding, stress / speed)
end

"""
    wall_y_plus(simulation) -> y⁺

벽 법칙을 읽은 점의 y⁺ (벽 넓이의 가운데 값). `LOG_LAYER_START`보다 작으면 k-ε 모형의 정확도가 낮다.
"""
function wall_y_plus(simulation)
    # 칸마다 칸 크기 × 마찰 속도와 벽 넓이. 넓이로 무게를 준 가운데 값을 읽는다.
    values = sort([level.grid.h * level.turbulence.friction_velocity[cell] => level.grid.h^2
                   for level in flow_levels(simulation) for (cell, _, _) in level.turbulence.wall_cells])
    half = sum(last, values) / 2
    middle = findfirst(>=(half * (1 - 1e-9)), cumsum(last.(values)))
    return WALL_SAMPLE_CELLS * first(values[middle]) / simulation.nu
end

# 점 하나의 점성 (ν + ν_t). 검사 체적의 힘이 읽는다.
viscosity_at(simulation::InternalFlowSimulation, position) =
    simulation.nu + (solves_turbulence(simulation) ? trilinear(simulation.turbulence.eddy_viscosity, simulation.grid, position, 0, nothing) : 0.0)
