# 시간에 따라 변하는 유체 온도를 푸는 데 필요한 것: 칸이 저장하는 열과, 유량에 따라 바뀌는 흐름.
# 흐름은 그 순간의 유량에 맞는 정상 흐름이다. 유량이 유체의 점성 시간보다 천천히 변할 때 맞다.

"""
    HeatStorage(capacities_J_K, rate_1_s, history_K_s)

칸이 저장하는 열의 변화율 C (`rate_1_s` T − `history_K_s`) (W). 시간 적분 식이 두 값을 정한다. 예를 들어 후방 오일러는 1/Δt와 Tⁿ/Δt다.
"""
struct HeatStorage
    capacities_J_K::Vector{Float64}
    rate_1_s::Float64
    history_K_s::Vector{Float64}
end

add_storage!(result, ::Nothing, temperature) = result

function add_storage!(result, storage::HeatStorage, temperature)
    @inbounds for cell in eachindex(result)
        result[cell] += storage.capacities_J_K[cell] * (storage.rate_1_s * temperature[cell] - storage.history_K_s[cell])
    end
    return result
end

# 닫힌 삼각형 표면이 격자 칸 안에서 둘러싼 부피. 좌표는 칸 크기로 나눈다.
function slab_pieces(visit, polygon, axis, count)
    low, high = extrema(point -> point[axis], polygon)
    first_index = clamp(floor(Int, low) + 1, 1, count)
    last_index = clamp(ceil(Int, high), first_index, count)
    for index in first_index:last_index
        part = NuriGrid3D.clip_polygon(polygon, [index - 1 - p[axis] for p in polygon])
        part = NuriGrid3D.clip_polygon(part, [p[axis] - index for p in part])
        if length(part) >= 3
            visit(index, part)
        end
    end
end

function triangle_cells(visit, grid, triangle)
    dims = grid.dims
    slab_pieces(triangle, 1, dims[1]) do i, strip
        slab_pieces(strip, 2, dims[2]) do j, column
            slab_pieces(column, 3, dims[3]) do k, part
                visit(i, j, k, part)
            end
        end
    end
end

# 발산 정리에서 벡터장의 z 성분을 clamp(z - 칸 바닥, 0, 1)로 둔다.
# 같은 기둥에서 조각 아래 칸에는 투영 넓이를, 걸친 칸에는 높이의 1차 모멘트를 더한다.
function thermal_cell_fractions(grid, catalog)
    dims = grid.dims
    volume = zeros(dims)
    projected = zeros(dims)
    points = [(p .- grid.origin) ./ grid.h for p in catalog.vertices]
    for (a, b, c) in catalog.triangles
        triangle = [points[a], points[b], points[c]]
        if cross3(sub3(points[b], points[a]), sub3(points[c], points[a]))[3] == 0
            continue
        end
        triangle_cells(grid, triangle) do i, j, k, part
            first_point = part[1]
            for n in 3:length(part)
                left, right = part[n - 1], part[n]
                area = cross3(sub3(left, first_point), sub3(right, first_point))[3] / 2
                projected[i, j, k] += area
                volume[i, j, k] += area * ((first_point[3] + left[3] + right[3]) / 3 - (k - 1))
            end
        end
    end
    for j in 1:dims[2], i in 1:dims[1]
        above = 0.0
        for k in dims[3]:-1:1
            volume[i, j, k] += above
            above += projected[i, j, k]
        end
    end
    return volume
end

# 계산할 칸이 없는 벽의 작은 조각은 벽 열유속과 같이 가장 가까운 유체 칸에 합친다.
function physical_volumes(simulation, numbers)
    grid = simulation.grid
    fractions = thermal_cell_fractions(grid, simulation.region.wall_region.catalog)
    volumes = zeros(maximum(numbers))
    shift = CartesianIndex(1, 1, 1)
    # 격자 좌표로 바꿀 때 생기는 끝자리 오차만 허용한다.
    tolerance = 128 * eps(Float64) * maximum(grid.dims)
    for index in CartesianIndices(fractions)
        fraction = fractions[index]
        if !isfinite(fraction) || fraction < -tolerance || fraction > 1 + tolerance
            throw(ArgumentError("invalid fluid volume fraction $fraction at $index; check the closed surface"))
        end
        if fraction <= tolerance
            continue
        end
        cell = index + shift
        number = numbers[cell]
        if number == 0
            number = nearest_solved_cell(grid, cell_center(grid, cell)) do neighbor
                fractions[neighbor - shift] > tolerance ? numbers[neighbor] : 0
            end
        end
        if number == 0
            throw(ArgumentError("no thermal cell near $cell; use a finer grid"))
        end
        volumes[number] += min(fraction, 1.0) * grid.h^3
    end
    return volumes
end

# 포트를 연장한 부력 풀이의 바깥 칸은 시간 전진에 필요하므로 닫힌 유체에서만 물리 부피를 바로 쓴다.
closed_heat_mesh(simulation) = !is_refined(simulation) && isempty(simulation.region.ports) &&
                               isempty(simulation.region.other_shapes) && simulation.region.wall_region !== nothing

"""
    heat_cell_volumes(simulation) -> Vector{Float64}

온도 칸의 유체 부피 V = ∫ 1 dV (m³). 균일 격자는 닫힌 삼각형 표면으로 적분하며 포트 연장부는 제외한다.
옥트리와 혼합 형상에서는 기존의 열린 면 기반 근사를 쓴다. 벽 옆 세분 격자는 정상 온도만 지원한다.
"""
function heat_cell_volumes(simulation::AbstractInternalFlow)
    if is_refined(simulation)
        throw(ArgumentError("a grid refined at the walls gives only the steady temperature"))
    end
    region = simulation.region
    if simulation isa InternalFlowSimulation && isempty(region.other_shapes) && region.wall_region !== nothing
        return physical_volumes(simulation, heat_cells(simulation)[1])
    end
    _, centers, sizes, _ = heat_cells(simulation)
    volumes = [volume * share_inside_ports(region, center, h) for (volume, center, h) in zip(open_volumes(simulation), centers, sizes)]
    # 면 번호가 없는 도형이 섞이면 형상의 부피를 삼각형에서 구할 수 없다.
    if isempty(region.other_shapes)
        is_cut = volumes .< 0.999 .* sizes .^ 3
        catalog = region.wall_region.catalog
        missing_volume = NuriGeometry.enclosed_volume(NuriGeometry.TriangleMesh(catalog.vertices, catalog.triangles)) - sum(volumes)
        scale = 1 + missing_volume / sum(volumes[is_cut]; init=0.0)
        if 1 / LARGEST_VOLUME_CORRECTION < scale < LARGEST_VOLUME_CORRECTION
            volumes[is_cut] .*= scale
        end
    end
    return volumes
end

# 이보다 많이 고쳐야 하면 형상의 부피를 잘못 읽은 것으로 보고 (예: 겹친 입체) 어림값을 그대로 쓴다.
const LARGEST_VOLUME_CORRECTION = 1.5

# 칸 가운데 포트 면 안쪽에 있는 비율. 비스듬한 포트에서는 칸의 중심이 안쪽이면 1이다.
function share_inside_ports(region::FluidRegion, center, h::Real)
    for port in region.ports
        beside = all(d -> d == port.axis || port.lower[d] - h <= center[d] <= port.upper[d] + h, 1:3)
        if !is_slanted(port) && beside
            share = clamp(0.5 - port.side * (center[port.axis] - port.plane_m) / h, 0.0, 1.0)
            if share < 1
                return share
            end
        end
    end
    return inside_port_plane(region, center, h) == center ? 1.0 : 0.0
end

open_volumes(simulation::InternalFlowSimulation) = open_volumes(simulation, heat_cells(simulation)[1])
function open_volumes(simulation::InternalFlowSimulation, numbers)
    grid = simulation.grid
    return [open_volume(simulation.cuts, cell) * grid.h^3 for cell in interior_cells(grid) if numbers[cell] > 0]
end

function open_volumes(simulation::InternalOctreeSimulation)
    grid = simulation.grid
    numbers, _, sizes, _ = heat_cells(simulation)
    volumes = zeros(length(sizes))
    for f in eachindex(grid.faces), cell in (grid.lower_cells[f], grid.upper_cells[f])
        number = cell > 0 ? numbers[cell] : 0
        if number > 0
            volumes[number] += grid.aperture[f] * face_size(grid, f)^2 * sizes[number] / 6
        end
    end
    return volumes
end

"""
    FlowPattern

정상 흐름의 모양: 칸 사이의 면과 포트의 면마다, 들어오는 유량에 대한 유량의 비. `resistance_Pa_s_m3`는 압력 강하를 유량으로 나눈 값이다.
"""
struct FlowPattern
    face_shares::Vector{Float64}
    port_shares::Vector{Float64}
    resistance_Pa_s_m3::Float64
end

"""
    flow_pattern(simulation, inlet) -> FlowPattern

지금 정상 흐름의 모양. `inlet`은 유입 포트의 번호다. 포트는 둘이어야 한다.
"""
function flow_pattern(simulation::AbstractInternalFlow, inlet::Integer)
    if length(simulation.openings) != 2
        throw(ArgumentError("the flow pattern needs exactly two ports, got $(length(simulation.openings))"))
    end
    faces, port_faces = heat_faces(simulation, heat_cells(simulation)[1])
    flow_rate = sum(face.inflow_m3_s for face in port_faces if face.port == inlet)
    if flow_rate <= 0
        throw(ArgumentError("the flow pattern needs an inflow through port $(inlet), got $(flow_rate) m^3/s"))
    end
    drop = port_pressure(simulation, inlet) - port_pressure(simulation, 3 - inlet)
    return FlowPattern([face.flow_m3_s / flow_rate for face in faces], [face.inflow_m3_s / flow_rate for face in port_faces], drop / flow_rate)
end

# 두 모양 사이. 두 흐름 모두 칸마다 유량의 합이 0이므로 사이의 흐름도 0이다.
function blend_patterns(first_pattern::FlowPattern, second_pattern::FlowPattern, share::Real)
    if share == 0
        return first_pattern
    end
    between(a, b) = (1 - share) .* a .+ share .* b
    return FlowPattern(between(first_pattern.face_shares, second_pattern.face_shares), between(first_pattern.port_shares, second_pattern.port_shares),
                       between(first_pattern.resistance_Pa_s_m3, second_pattern.resistance_Pa_s_m3))
end

"""
    with_flow(mesh::HeatMesh, pattern::FlowPattern, flow_rate_m3_s) -> HeatMesh

칸과 벽은 그대로 두고 면의 유량만 바꾼 목록. 난류의 섞임은 유량에 따라 바뀌므로 층류에서만 맞다.
"""
function with_flow(mesh::HeatMesh, pattern::FlowPattern, flow_rate_m3_s::Real)
    faces = [HeatFace(face.lower, face.upper, face.axis, face.position, face.area_m2, share * flow_rate_m3_s, face.mixing_m2_s) for (face, share) in zip(mesh.faces, pattern.face_shares)]
    port_faces = [HeatPortFace(face.port, face.cell, face.position, share * flow_rate_m3_s) for (face, share) in zip(mesh.port_faces, pattern.port_shares)]
    return HeatMesh(mesh.centers, mesh.sizes, mesh.owners, faces, port_faces, mesh.patches, mesh.gradient_start, mesh.gradient_cells, mesh.gradient_weights)
end

# 반복 풀이를 돕는 행렬에 저장하는 열을 더한다. 온전하지 않은 칸의 열은 합친 칸에 더한다.
function simple_heat_matrix(problem::HeatProblem, storage::HeatStorage)
    owners = problem.mesh.owners
    return simple_heat_matrix(problem) + sparse(owners, owners, storage.rate_1_s .* storage.capacities_J_K, length(owners), length(owners))
end
