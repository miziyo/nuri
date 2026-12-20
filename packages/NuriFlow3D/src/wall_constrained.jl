# 정지하고 매끈한 벽의 비압축성 조건을 이용하는 표본 복원이다. 풀이기의 시간 단계는 바꾸지 않는다.
# 접선 기저를 법선 사이의 최소 회전으로 옮겨 좌표축에 따른 차이를 줄인다.
function wall_frame(normal)
    axis = argmin(abs.(normal))
    base = zeros(3)
    base[axis] = 1.0
    first = normalize(cross(collect(normal),base))
    second = cross(collect(normal),first)
    return (Tuple(first),Tuple(second))
end

function rotate_tangent(tangent,normal,target)
    factor = dot(tangent,target) / (1.0+dot(normal,target))
    return ntuple(i -> tangent[i] - factor*(normal[i]+target[i]),3)
end

function wall_coordinates(simulation,point)
    if !simulation.has_body
        throw(ArgumentError("a stationary body is required for a wall probe"))
    end
    mesh = simulation.mesh
    if length(point) != 3 || !all(isfinite,point)
        throw(ArgumentError("a wall probe needs three finite coordinates"))
    end
    for axis in 1:3
        upper = mesh.origin[axis] + mesh.root_size_m*mesh.root_dims[axis]
        if point[axis] < mesh.origin[axis] || point[axis] > upper
            throw(ArgumentError("wall probe is outside the fluid domain"))
        end
    end
    cell = locate_cell(mesh,point)
    h = mesh.sizes[cell]
    shape = simulation.shape
    distance = signed_distance(shape,point)
    roundoff = 64 * eps(Float64) * max(h,maximum(abs,point))
    if distance < -roundoff || distance > h + roundoff
        throw(ArgumentError("wall probe must lie between the wall and one cell into the fluid"))
    end
    # 표본 반경과 별도로 미분 간격을 정해 곡면의 법선 편향을 줄인다.
    increment = max(cbrt(eps(Float64))*h,sqrt(eps(Float64))*maximum(abs,point))
    normal = distance_gradient(shape,point,increment)
    wall = ntuple(i -> point[i]-distance*normal[i],3)
    if sum(abs2,normal) < 0.5 || abs(signed_distance(shape,wall)) > 0.01*h
        throw(ArgumentError("cannot determine a unique wall point and normal"))
    end
    # 점착 조건의 미분을 쓸 수 없는 모서리와 꼭짓점을 거른다.
    for tangent in wall_frame(normal)
        for sign in (-1,1)
            neighbor = ntuple(i -> wall[i]+sign*8*increment*tangent[i],3)
            if dot(normal,distance_gradient(shape,neighbor,increment)) < 1.0-1.e-5
                throw(ArgumentError("a smooth stationary wall is required for a constrained fit"))
            end
        end
    end
    return (cell=cell,h=h,normal=normal,wall=wall,distance=max(0.0,distance),increment=increment)
end

function constrained_coefficients(simulation,cells,frame,coordinates)
    normal = coordinates.normal
    h = coordinates.h
    wall = coordinates.wall
    shape = simulation.shape
    # s=d/h, ξ₁·ξ₂는 두 무차원 접선 좌표다. 표면점의 접선 기저에서
    # uᵢ/s = aᵢ + Bᵢ₁ξ₁ + Bᵢ₂ξ₂ + bᵢs, uₙ/s = c s, 2c = −(B₁₁+B₂₂).
    design = zeros(3*length(cells),8)
    data = zeros(3*length(cells))
    plane = zeros(length(cells),3)
    pressures = zeros(length(cells))
    gaps = zeros(length(cells))
    reference = simulation.pressure[first(cells)]
    count = 0
    for cell in cells
        position = simulation.mesh.centers[cell]
        local_normal = distance_gradient(shape,position,coordinates.increment)
        if dot(normal,local_normal) <= 0.0
            continue
        end
        gap = signed_distance(shape,position)/h
        if gap <= 0.0
            continue
        end
        offset = ntuple(i -> (position[i]-wall[i])/h,3)
        weight = 1 / (1+sum(abs2,offset))
        location = ntuple(i -> offset[i]-gap*local_normal[i],3)
        first_coordinate = dot(location,frame[1])
        second_coordinate = dot(location,frame[2])
        count += 1
        row = 3*(count-1)
        speed = ntuple(i -> simulation.u[cell,i]/gap,3)
        for axis in 1:2
            basis = rotate_tangent(frame[axis],normal,local_normal)
            start = 4*(axis-1)
            design[row+axis,start+1] = weight
            design[row+axis,start+2] = weight * first_coordinate
            design[row+axis,start+3] = weight * second_coordinate
            design[row+axis,start+4] = weight * gap
            data[row+axis] = weight * dot(speed,basis)
        end
        design[row+3,2] = -0.5*gap*weight
        design[row+3,7] = -0.5*gap*weight
        data[row+3] = weight * dot(speed,local_normal)
        plane[count,1] = weight
        plane[count,2] = weight * first_coordinate
        plane[count,3] = weight * second_coordinate
        pressures[count] = weight * (simulation.pressure[cell]-reference)
        gaps[count] = weight * gap
    end
    if count < 6
        return nothing
    end
    conditioning = max(cond(design),cond(plane))
    if !isfinite(conditioning) || conditioning > inv(sqrt(eps(Float64)))
        return nothing
    end
    velocity = qr(design) \ data
    normal_coefficient = -0.5*(velocity[2]+velocity[7])
    # 정지 벽에서 ∂ₙ(p/ρ)=ν n⋅Δu=2νc/h². 상수와 접선 기울기만 압력 표본으로 구한다.
    pressure_slope = 2*simulation.nu*normal_coefficient/h
    pressure = qr(plane) \ (pressures .- pressure_slope .* gaps)
    return (coefficients=velocity,normal=normal_coefficient,pressure=reference+pressure[1],
            slope=pressure_slope,count=count,condition=conditioning)
end

"""
    constrained_wall_state(simulation, point)

정지한 매끄러운 점착벽에서 유체 쪽 한 칸 안의 속도 (m/s), 운동학 압력 (m²/s²),
접선 전단률 (1/s)을 복원한다. ∇⋅u=0의 첫 항, ∂ₙ(p/ρ)=ν n⋅Δu를 구속한다.
벽에서 체적 가속도가 없을 때만 쓴다. 코너, 운동 물체, 미끄럼 경계에는 적용하지 않는다.
"""
function constrained_wall_state(simulation::OctreeFlowSimulation,point)
    coordinates = wall_coordinates(simulation,point)
    normal = coordinates.normal
    frame = wall_frame(normal)
    h = coordinates.h
    for radius in (2.5,3.5,4.5)
        cells = wall_samples(simulation,coordinates.cell,coordinates.wall,normal,h,radius)
        if length(cells)<6
            continue
        end
        fit = constrained_coefficients(simulation,cells,frame,coordinates)
        if fit === nothing
            continue
        end
        gap = coordinates.distance/h
        coeff = fit.coefficients
        shear = ntuple(i -> (coeff[1]*frame[1][i]+coeff[5]*frame[2][i])/h,3)
        velocity = ntuple(3) do axis
            tangent = (coeff[1]+gap*coeff[4])*frame[1][axis] + (coeff[5]+gap*coeff[8])*frame[2][axis]
            gap * (tangent + gap * fit.normal * normal[axis])
        end
        return (velocity=velocity,pressure=fit.pressure+gap*fit.slope,shear_rate_s_1=shear,
                normal=normal,samples=fit.count,condition=fit.condition,radius_m=radius*h,
                normal_pressure_gradient=fit.slope/h,normal_curvature=2*fit.normal/h^2)
    end
    throw(ArgumentError("insufficient independent fluid samples for a constrained probe"))
end
