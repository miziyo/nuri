# 정지 물체의 옥트리 경계 처리. 기존 방법은 별도 배열을 만들지 않는다.
abstract type OctreeWallScheme end

struct CellBDIM <: OctreeWallScheme end

struct WallFace
    index::Int
    weight::Float64
    moment::NTuple{3,Float64}
end

struct FaceBDIM <: OctreeWallScheme
    faces::Vector{WallFace}
    velocity::Vector{Float64}
end

# 코사인 커널의 분산은 ε²(1/3−2/π²)이다. 폭 h인 균일 상자 평균의 분산 h²/12와 맞춘다.
function wall_width(h, model)
    if model == :cell_bdim
        return h
    end
    return h / sqrt(12 * (1 / 3 - 2 / pi^2))
end

function face_stencils(mesh,shape,cells,apertures)
    stencils = WallFace[]
    for face in eachindex(apertures)
        lower = mesh.face_lower[face]
        upper = mesh.face_upper[face]
        if lower == 0 || upper == 0
            continue
        end
        if cells[lower] == 1 && cells[upper] == 1 && apertures[face] == 1
            continue
        end
        width = wall_width(sqrt(mesh.face_area[face]),:face_bdim)
        center = mesh.face_center[face]
        normal = distance_gradient(shape,center,width/4)
        moment = width * smoothing_kernel_first(signed_distance(shape,center)/width)
        push!(stencils,WallFace(face,face_interpolation_weight(mesh,face),ntuple(i -> moment*normal[i],3)))
    end
    return FaceBDIM(stencils,zeros(length(stencils)))
end

# 칸에서 거른 값을 다시 보간하면 압력 연산자에서 막힌 면에도 유량이 생긴다.
# 몸 근처 면에서는 거르기 전의 속도와 기울기를 먼저 보간하고 그 면의 BDIM을 한 번 적용한다.
function predict_wall_faces!(wall::FaceBDIM,simulation,field,corrector,dt)
    mesh = simulation.mesh
    for (slot,stencil) in enumerate(wall.faces)
        face = stencil.index
        axis = mesh.face_axis[face]
        lower = mesh.face_lower[face]
        upper = mesh.face_upper[face]
        weight = stencil.weight
        velocity = simulation.face_fraction[face] * (weight * field[lower,axis] + (1-weight) * field[upper,axis])
        for direction in 1:3
            low = simulation.gradient[lower,axis,direction]
            high = simulation.gradient[upper,axis,direction]
            velocity += stencil.moment[direction] * (weight * low + (1-weight) * high)
        end
        if corrector
            # 예측 단계의 투영된 면 속도를 절반만큼 사용한다.
            velocity = 0.5 * (simulation.face_velocity[face] + velocity)
        end
        wall.velocity[slot] = velocity
    end
    return nothing
end

# 평면 벽에서 선형 점착 전단 S⋅max(d,0)를 이산 고정점으로 만드는 잔차 보정.
# 셀마다 벽을 접평면으로 근사한다. 다른 성분과 곡률에 따른 가속도는 원래 차분으로 남긴다.
struct ShearStencil
    cell::Int
    normal::NTuple{3,Float64}
    profile_m::Float64
    laplacian_inv_m::Float64
    samples::Vector{Tuple{Int,Float64}}
end

function plane_laplacian(distance, normal, h)
    total = 0.0
    for axis in 1:3
        total += max(distance + h * normal[axis],0.0) + max(distance - h * normal[axis],0.0) - 2*max(distance,0.0)
    end
    return total / h^2
end

# 면을 공유하는 바깥 칸의 u ≈ d S를 거리 가중 최소제곱으로 맞춘다. 다음 층도 찾는다.
function shear_samples(mesh, cell, shape, normal, distance, h)
    samples = Tuple{Int,Float64}[]
    foot = ntuple(i -> mesh.centers[cell][i] - distance * normal[i],3)
    layer = [cell]
    seen = Set(layer)
    total = 0.0
    for depth in 1:3
        outside = Int[]
        for inside in layer
            for (face, sign) in mesh.cell_faces[inside]
                axis = mesh.face_axis[face]
                if sign * normal[axis] <= 0
                    continue
                end
                neighbor = sign > 0 ? mesh.face_upper[face] : mesh.face_lower[face]
                if neighbor == 0 || neighbor in seen
                    continue
                end
                push!(seen,neighbor)
                position = mesh.centers[neighbor]
                offset = ntuple(i -> (position[i]-foot[i])/h,3)
                axial = sum(offset[i] * normal[i] for i in 1:3)
                side2 = max(0.0,sum(abs2,offset) - axial^2)
                gap = signed_distance(shape,position)
                if gap >= mesh.sizes[neighbor] && axial > 0.5
                    weight = 1 / (1 + side2 + (axial - 1)^2)^2
                    total += weight * gap^2
                    push!(samples,(neighbor,weight*gap))
                else
                    push!(outside,neighbor)
                end
            end
        end
        if !isempty(samples)
            break
        end
        layer = outside
    end
    return [(index,value/total) for (index,value) in samples]
end

function shear_stencils(mesh, shape, fractions, moments)
    stencils = ShearStencil[]
    if shape === nothing
        return stencils
    end
    for cell in eachindex(fractions)
        h = mesh.sizes[cell]
        position = mesh.centers[cell]
        distance = signed_distance(shape,position)
        if distance >= h || fractions[cell] == 0
            continue
        end
        normal = distance_gradient(shape,position,h/4)
        samples = shear_samples(mesh,cell,shape,normal,distance,h)
        if isempty(samples)
            continue
        end
        # B가 이미 잘린 선형장에 가하는 변화량과 한 간격 동안의 점성 잔차를 분리해 둔다.
        profile_m = (1 - fractions[cell])*max(distance,0.)
        laplacian_inv_m = fractions[cell]*plane_laplacian(distance,normal,h)
        for axis in 1:3
            upper = distance + h*normal[axis]
            lower = distance - h*normal[axis]
            profile_m -= moments[cell,axis]*(max(upper,0.)-max(lower,0.))/(2*h)
            upper_lap = plane_laplacian(upper,normal,h)
            lower_lap = plane_laplacian(lower,normal,h)
            laplacian_inv_m += moments[cell,axis]*(upper_lap-lower_lap)/(2*h)
        end
        push!(stencils,ShearStencil(cell,normal,profile_m,laplacian_inv_m,samples))
    end
    return stencils
end

function preserve_linear_shear!(simulation, field, dt)
    for stencil in simulation.wall.shear
        cell = stencil.cell
        slope = ntuple(3) do axis
            value = 0.0
            for (neighbor,weight) in stencil.samples
                value += weight * field[neighbor,axis]
            end
            value
        end
        normal = stencil.normal
        normal_slope = sum(normal[i]*slope[i] for i in 1:3)
        scale_m = stencil.profile_m - dt * simulation.nu * stencil.laplacian_inv_m
        for axis in 1:3
            if simulation.fluid_fraction[cell] == 1
                simulation.corrected[cell,axis] = field[cell,axis]
            end
            tangent = slope[axis] - normal_slope*normal[axis]
            simulation.corrected[cell,axis] += scale_m * tangent
        end
    end
    for stencil in simulation.wall.shear
        for axis in 1:3
            field[stencil.cell,axis] = simulation.corrected[stencil.cell,axis]
        end
    end
end

struct LinearShearBDIM <: OctreeWallScheme
    faces::Vector{Tuple{Int,Float64}}
    shear::Vector{ShearStencil}
end

# 칸의 유체 비율을 보간한 값과 압력 행렬이 쓰는 면 유체 비율을 맞춘다.
# 벽에 평행한 선형 전단에서는 같은 높이 두 칸의 비율과 면의 비율이 같다.
function shear_face_factors(mesh,fraction,face_fraction)
    factors = Tuple{Int,Float64}[]
    for face in eachindex(face_fraction)
        lower = mesh.face_lower[face]
        upper = mesh.face_upper[face]
        if lower == 0 || upper == 0
            continue
        end
        aperture = face_fraction[face]
        if aperture == 1 && fraction[lower] == 1 && fraction[upper] == 1
            continue
        end
        weight = face_interpolation_weight(mesh, face)
        interpolated = weight * fraction[lower] + (1-weight) * fraction[upper]
        factor = interpolated > 0 ? aperture / interpolated : 0.0
        push!(factors,(face,factor))
    end
    return factors
end

# 선형 전단의 잔차를 칸과 면에서 각각 계산한다.
# 이동하지 않는 벽 근처에서 u_t = S max(d,0)를 보존하는 면 속도 증분이다.
struct FaceShearCorrection
    slot::Int
    face::Int
    normal::NTuple{3,Float64}
    profile_m::Float64
    laplacian_inv_m::Float64
    samples::Vector{Tuple{Int,Float64}}
end

function filtered_profile(distance,normal,h,fraction,first_moment)
    velocity = fraction * max(distance,0.0)
    viscosity = fraction * plane_laplacian(distance,normal,h)
    for axis in 1:3
        lower = distance - h * normal[axis]
        upper = distance + h * normal[axis]
        velocity += first_moment[axis]*(max(upper,0.0)-max(lower,0.0))/(2h)
        viscosity += first_moment[axis]*(plane_laplacian(upper,normal,h) - plane_laplacian(lower,normal,h))/(2h)
    end
    return velocity,viscosity
end

function face_shear_corrections(mesh,shape,apertures,stencils)
    corrections = FaceShearCorrection[]
    for (slot,stencil) in enumerate(stencils)
        face = stencil.index
        if apertures[face] == 0.0
            continue
        end
        point = mesh.face_center[face]
        h = sqrt(mesh.face_area[face])
        normal = distance_gradient(shape,point,h/4)
        distance = signed_distance(shape,point)
        speed = max(distance,0.0)
        viscous = 0.0
        samples = Tuple{Int,Float64}[]
        total = 0.0
        for (cell,weight) in ((mesh.face_lower[face],stencil.weight),(mesh.face_upper[face],1-stencil.weight))
            offset = sum(normal[i]*(mesh.centers[cell][i]-point[i]) for i in 1:3)
            gap = distance + offset
            filtered,lap = filtered_profile(gap,normal,mesh.sizes[cell],apertures[face],stencil.moment)
            speed -= weight*filtered
            viscous += weight*lap
            terms = shear_samples(mesh,cell,shape,normal,gap,mesh.sizes[cell])
            if !isempty(terms)
                total += weight
                for (neighbor,coefficient) in terms
                    push!(samples,(neighbor,weight*coefficient))
                end
            end
        end
        if total > 0.0
            normalized = [(index,value/total) for (index,value) in samples]
            push!(corrections,FaceShearCorrection(slot,face,normal,speed,viscous,normalized))
        end
    end
    return corrections
end

struct BalancedShearBDIM <: OctreeWallScheme
    base::FaceBDIM
    shear::Vector{ShearStencil}
    face_shear::Vector{FaceShearCorrection}
end

function predict_wall_faces!(wall::Union{CellBDIM,LinearShearBDIM},simulation,field,corrector,dt)
    return nothing
end

function predict_wall_faces!(wall::BalancedShearBDIM,simulation,field,corrector,dt)
    predict_wall_faces!(wall.base,simulation,field,false,dt)
    for correction in wall.face_shear
        face = correction.face
        normal = correction.normal
        axis = simulation.mesh.face_axis[face]
        slope = 0.0
        for (cell,weight) in correction.samples
            normal_speed = sum(field[cell,i]*normal[i] for i in 1:3)
            slope += weight * (field[cell,axis]-normal[axis]*normal_speed)
        end
        residual = correction.profile_m - dt * simulation.nu * correction.laplacian_inv_m
        wall.base.velocity[correction.slot] += residual * slope
    end
    if corrector
        for (slot,stencil) in enumerate(wall.base.faces)
            previous = simulation.face_velocity[stencil.index]
            wall.base.velocity[slot] = 0.5*(previous+wall.base.velocity[slot])
        end
    end
    return nothing
end

function transfer_wall_faces!(wall::BalancedShearBDIM,simulation,from_stage)
    transfer_wall_faces!(wall.base,simulation,from_stage)
    return nothing
end

function make_wall_scheme(mesh,shape,fraction,moment,face_fraction,model)
    if model == :cell_bdim || shape === nothing
        return CellBDIM()
    elseif model == :face_bdim
        return face_stencils(mesh,shape,fraction,face_fraction)
    elseif model == :balanced_shear
        base = face_stencils(mesh,shape,fraction,face_fraction)
        shear = shear_stencils(mesh,shape,fraction,moment)
        face_shear = face_shear_corrections(mesh,shape,face_fraction,base.faces)
        return BalancedShearBDIM(base,shear,face_shear)
    end
    factors = shear_face_factors(mesh,fraction,face_fraction)
    stencils = shear_stencils(mesh,shape,fraction,moment)
    return LinearShearBDIM(factors,stencils)
end

function transfer_wall_faces!(wall::CellBDIM,simulation,from_stage)
    return nothing
end

function transfer_wall_faces!(wall::FaceBDIM,simulation,from_stage)
    for (slot,stencil) in enumerate(wall.faces)
        if from_stage
            simulation.face_velocity[stencil.index] = wall.velocity[slot]
        elseif simulation.face_fraction[stencil.index] == 0
            # 별도 보간 요청에서는 이전 시간 단계의 보관값을 재사용하지 않는다.
            simulation.face_velocity[stencil.index] = 0.0
        end
    end
    return nothing
end

function transfer_wall_faces!(wall::LinearShearBDIM,simulation,from_stage)
    for (face,factor) in wall.faces
        simulation.face_velocity[face] *= factor
    end
    return nothing
end
