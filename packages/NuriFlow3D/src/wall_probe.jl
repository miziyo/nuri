# 표면 가까이에서는 고체 안의 압력이나 BDIM 전이층의 감쇠된 속도를 직접 외삽하지 않는다.
# 벽 바깥쪽에서 이웃 칸들을 모은다. 길이 단위는 점을 담는 칸의 h다.
function wall_samples(simulation, cell, wall, normal, h, radius)
    mesh = simulation.mesh
    pending = [cell]
    seen = Set(pending)
    samples = Int[]
    while !isempty(pending)
        current = pop!(pending)
        center = mesh.centers[current]
        offset = ntuple(i -> (center[i] - wall[i]) / h, 3)
        distance = sqrt(sum(abs2, offset))
        if distance > radius + sqrt(3.0) * mesh.sizes[current] / h
            continue
        end
        # 접평면 바깥쪽의 완전한 유체 칸만 쓴다. 벽의 반대편이나 가려진 칸은 배제한다.
        if distance <= radius && simulation.fluid_fraction[current] == 1 && dot(offset, normal) > 0
            if visible_from_wall(simulation.shape, wall, center, h)
                push!(samples, current)
            end
        end
        for (face, side) in mesh.cell_faces[current]
            neighbor = side > 0 ? mesh.face_upper[face] : mesh.face_lower[face]
            if neighbor != 0 && neighbor ∉ seen
                push!(seen, neighbor)
                push!(pending, neighbor)
            end
        end
    end
    return samples
end

function visible_from_wall(shape, wall, center, h)
    # 좁은 틈에서 다른 물체를 건너뛰는 것을 줄이기 위해 선분을 1/4 칸 간격 이하로 확인한다.
    distance = sqrt(sum((center[i] - wall[i])^2 for i in 1:3))
    intervals = max(1, ceil(Int, 4 * distance / h))
    for index in 1:(intervals - 1)
        point = ntuple(i -> wall[i] + (index / intervals) * (center[i] - wall[i]), 3)
        if signed_distance(shape, point) < -sqrt(eps(Float64)) * h
            return false
        end
    end
    return true
end

"""
    fluid_side_state(simulation, point)

정지 물체 표면부터 바깥 한 칸까지의 유속 (m/s), 운동학 압력 (m²/s²)과 벽 전단률 벡터 (1/s).
완전한 유체 칸으로부터 p = a + b⋅(x−x벽)/h, u = (d/h) [c + D (x−x벽)/h]를
가중 최소제곱으로 맞춘다. d는 유체 쪽이 양수인 부호 거리다. 점착 조건 u(0)=0이 성립한다.
접평면이 정해지지 않거나 충분한 표본을 얻지 못하면 오류를 낸다. 계산된 유동장은 바꾸지 않는다.
"""
function fluid_side_state(simulation::OctreeFlowSimulation, point)
    if !simulation.has_body
        throw(ArgumentError("a stationary body is required for a wall probe"))
    end
    mesh = simulation.mesh
    if length(point) != 3 || !all(isfinite, point)
        throw(ArgumentError("a wall probe needs three finite coordinates"))
    end
    for axis in 1:3
        upper = mesh.origin[axis] + mesh.root_size_m * mesh.root_dims[axis]
        if point[axis] < mesh.origin[axis] || point[axis] > upper
            throw(ArgumentError("wall probe is outside the fluid domain"))
        end
    end
    cell = locate_cell(mesh, point)
    h = mesh.sizes[cell]
    shape = simulation.shape
    distance = signed_distance(shape, point)
    roundoff = 64 * eps(Float64) * max(h, maximum(abs, point))
    if distance < -roundoff || distance > h + roundoff
        throw(ArgumentError("wall probe must lie between the wall and one cell into the fluid"))
    end
    normal = distance_gradient(shape, point, h / 8)
    wall = ntuple(i -> point[i] - distance * normal[i], 3)
    if sum(abs2, normal) < 0.5 || abs(signed_distance(shape, wall)) > 0.01 * h
        throw(ArgumentError("cannot determine a unique wall point and normal"))
    end
    for radius in (2.5, 3.5, 4.5)
        cells = wall_samples(simulation, cell, wall, normal, h, radius)
        if length(cells) < 6
            continue
        end
        design = zeros(length(cells), 4)
        data = zeros(length(cells), 4)
        reference = simulation.pressure[first(cells)]
        for (row, neighbor) in enumerate(cells)
            center = mesh.centers[neighbor]
            offset = ntuple(i -> (center[i] - wall[i]) / h, 3)
            distance_h = signed_distance(shape, center) / h
            # 거리 제곱의 역수로 각 행을 가중한다. 압력 기준값을 빼고 계산해 상수에 무관하게 한다.
            weight = 1 / (1 + sum(abs2, offset))
            design[row, 1] = weight
            data[row, 1] = weight * (simulation.pressure[neighbor] - reference)
            for axis in 1:3
                design[row, axis + 1] = weight * offset[axis]
                data[row, axis + 1] = weight * simulation.u[neighbor, axis] / distance_h
            end
        end
        # 정상 방정식은 조건수를 제곱시키므로 풀지 않는다. 독립인 네 열이 필요하다.
        conditioning = cond(design)
        if !isfinite(conditioning) || conditioning > inv(sqrt(eps(Float64)))
            continue
        end
        coefficients = qr(design) \ data
        offset = ntuple(i -> (point[i] - wall[i]) / h, 3)
        values = ntuple(4) do column
            coefficients[1, column] + sum(offset[i] * coefficients[i + 1, column] for i in 1:3)
        end
        velocity = ntuple(i -> max(0.0, distance) * values[i + 1] / h, 3)
        slope = ntuple(i -> coefficients[1, i + 1] / h, 3)
        shear = ntuple(i -> slope[i] - dot(slope, normal) * normal[i], 3)
        return (velocity=velocity, pressure=reference + values[1], shear_rate_s_1=shear,
                normal=normal, samples=length(cells), condition=conditioning, radius_m=radius * h)
    end
    throw(ArgumentError("insufficient independent fluid samples for a one-sided wall probe"))
end
