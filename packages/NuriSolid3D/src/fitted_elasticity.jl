# 직교 STL의 면에 정확히 맞춘 정육면체 Q2 격자. 절단부에 가상 강성을 넣지 않는다.
struct FittedSolution
    mesh::SolidMesh
    material::LinearElastic
    displacement::Vector{Float64}
    reaction::Vector{Float64}
    applied::Vector{Float64}
    clamped::BitVector
    iterations::Int
    residual::Float64
end

function fitted_faces(mesh)
    strides = (1,mesh.dims[1],mesh.dims[1]*mesh.dims[2])
    faces = NTuple{3,Int}[]
    for element in mesh.active_elements
        position = element_indices(mesh,element)
        for axis in 1:3, side in (-1,1)
            adjacent = position[axis]+side
            if adjacent<0 || adjacent>=mesh.dims[axis] || mesh.state[element+side*strides[axis]]==:outside
                push!(faces,(element,axis,side))
            end
        end
    end
    return faces
end

# 방향 번호 ±1, ±2, ±3은 각 축의 경계 상자 최소·최대 평면이다.
function fitted_side(mesh,face)
    element,axis,side = face
    position = element_indices(mesh,element)[axis]
    if position==(side<0 ? 0 : mesh.dims[axis]-1)
        return side*axis
    end
    return 0
end

function fitted_mesh(shell::ClosedSTL,h)
    mesh = solid_mesh(shell,h)
    if any(==(:cut),mesh.state)
        throw(ArgumentError("STL 잘린 요소가 남아 강성 계산을 중단했습니다"))
    end
    if abs(length(mesh.active_elements)*h^3/shell.volume_m3-1)>1e-8
        throw(ArgumentError("STL 격자 체적 불일치"))
    end
    if abs(length(fitted_faces(mesh))*h^2/shell.area_m2-1)>1e-8
        throw(ArgumentError("STL 격자 자유 표면 또는 구멍 면적 불일치"))
    end
    if last(solid_components(mesh))!=1
        throw(ArgumentError("분리된 구조 성분의 자유 강체 운동"))
    end
    return mesh
end

# 한 변의 Q2 라그랑주 함수 적분은 h(1,4,1)/6이다.
function face_weights(mesh,selector)
    weights = zeros(mesh.node_count)
    for face in fitted_faces(mesh)
        if fitted_side(mesh,face)!=selector
            continue
        end
        element,axis,side = face
        for (index,node) in enumerate(element_nodes(mesh,element))
            local_index = ntuple(i->((index-1)÷3^(i-1))%3,3)
            if local_index[axis]==1+side
                factor = 1.0
                for i in 1:3
                    if i!=axis
                        factor *= local_index[i]==1 ? 4/6 : 1/6
                    end
                end
                weights[node] += mesh.element_size_m^2*factor
            end
        end
    end
    if sum(weights)<=0
        throw(ArgumentError("선택한 STL 외곽면의 면적이 0입니다"))
    end
    return weights
end

function fixed_dofs(mesh,selector)
    weights = face_weights(mesh,selector)
    mask = BitVector(repeat(weights .> 0,inner=3))
    return mask
end

# u=b+ω×(x−x₀)의 여섯 열이 모두 고정 절점에서 독립이어야 한다.
function rigid_rank(mesh,mask)
    coordinates = node_coordinates(mesh)
    origin = mesh.origin
    span = maximum(mesh.dims)*mesh.element_size_m
    gram = zeros(6,6)
    for node in 1:mesh.node_count
        x,y,z = (coordinates[node,:] .- collect(origin)) ./ span
        rows = ((1.,0.,0.,0.,z,-y),(0.,1.,0.,-z,0.,x),(0.,0.,1.,y,-x,0.))
        for component in 1:3
            if mask[3node-3+component]
                row = rows[component]
                for i in 1:6, j in 1:6
                    gram[i,j] += row[i]*row[j]
                end
            end
        end
    end
    return rank(gram)
end

# 모든 요소의 접선이 같으므로 81×81 강성을 한 번 계산하고 원소별로 모아 곱한다.
function apply_fitted!(target,values,stiffness,dofs,gathered,images)
    @inbounds for i in eachindex(dofs)
        gathered[i] = values[dofs[i]]
    end
    mul!(images,stiffness,gathered)
    fill!(target,0.0)
    @inbounds for i in eachindex(dofs)
        target[dofs[i]] += images[i]
    end
end

"""
    solve_fitted(mesh, material, force, mask; max_iterations=2000)

영 변위 자유도를 제거한 K_ff u_f = f_f를 대각 전처리 CG로 푼다.
반력(N)은 구속 자유도에서의 (K u − f)이다. force는 절점별 x,y,z 순서다.
"""
function solve_fitted(mesh::SolidMesh,material::LinearElastic,force::Vector{Float64},mask::BitVector;
                      max_iterations::Integer=2000, resolve_small_load::Bool=false)
    if length(force)!=3mesh.node_count || length(mask)!=length(force) || !all(isfinite,force)
        throw(ArgumentError("절점 힘 또는 구속 크기 오류"))
    end
    if !(mesh.shape isa ClosedSTL) || any(==(:cut),mesh.state) || last(solid_components(mesh))!=1
        throw(ArgumentError("단일 면 정렬 STL 구조 격자가 필요합니다"))
    end
    modes = rigid_rank(mesh,mask)
    if modes!=6
        throw(ArgumentError("구속 부족으로 강체 운동 $(6-modes)개가 남습니다"))
    end
    rule = element_quadrature(mesh,first(mesh.active_elements))
    _,stiffness = element_force_and_tangent(material,rule,zeros(27,3),false)
    dofs = reduce(hcat,[element_dof_list(mesh,e) for e in mesh.active_elements])
    gathered = zeros(size(dofs))
    images = similar(gathered)
    diagonal = zeros(length(force))
    for element in axes(dofs,2), i in 1:81
        diagonal[dofs[i,element]] += stiffness[i,i]
    end
    residual = copy(force)
    residual[mask] .= 0
    scale = norm(residual)
    if !isfinite(scale) || scale<=0 || any(x->!isfinite(x) || x<=0,diagonal)
        throw(ArgumentError("자유 절점 하중 또는 강성 대각이 유효하지 않습니다"))
    end
    displacement = zeros(length(force))
    image = similar(displacement)
    weighted = residual ./ diagonal
    direction = copy(weighted)
    product = dot(weighted,residual)
    # 큰 열등가력에 작은 압력이 더해질 때만 더 엄격한 상대 잔차를 쓴다.
    target = resolve_small_load ? 1e-13 : 1e-10
    for iteration in 1:max_iterations
        apply_fitted!(image,direction,stiffness,dofs,gathered,images)
        image[mask] .= 0
        curvature = dot(direction,image)
        if !isfinite(curvature) || curvature<=0
            throw(ArgumentError("PCG 양의 강성 상실, 반복 $iteration"))
        end
        step = product/curvature
        @. displacement += step*direction
        @. residual -= step*image
        if norm(residual)<=target*scale
            apply_fitted!(image,displacement,stiffness,dofs,gathered,images)
            image .-= force
            relative = norm(image[.!mask])/scale
            if !isfinite(relative) || relative>1e-9
                throw(ArgumentError("재계산한 자유 절점 잔차 초과 $relative"))
            end
            image[.!mask] .= 0
            return FittedSolution(mesh,material,displacement,image,force,mask,iteration,relative)
        end
        @. weighted = residual/diagonal
        updated = dot(weighted,residual)
        @. direction = weighted+(updated/product)*direction
        product = updated
    end
    throw(ArgumentError("구조 PCG 미수렴, 반복 $max_iterations, 상대 잔차 $(norm(residual)/scale)"))
end
