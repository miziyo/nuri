# 모든 거리 검사는 상자 길이를 1로 정규화한 좌표에서 한다.
# 실제 경계는 부호 거리의 영등위면으로 근사하지 않고 원래 삼각형을 유지한다.
"""
    ClosedSTL(mesh::TriangleMesh)

한 개의 폐합 유향 표면을 확인하고 면적(m²), 체적(m³)을 계산한다.
V = Σ (a-o)⋅((b-a)×(c-a))/6. 구멍이 관통한 경계도 한 성분일 수 있다.
"""
struct ClosedSTL <: Shape
    mesh::TriangleMesh
    normals::Vector{Point3}
    volume_m3::Float64
    area_m2::Float64
    clearance_m::Float64
    convex::Bool
    function ClosedSTL(mesh::TriangleMesh)
        normals, volume, area, gap, convex = inspect_shell(mesh)
        return new(mesh, normals, volume, area, gap, convex)
    end
end

bounding_box(shell::ClosedSTL) = bounding_box(shell.mesh)
signed_distance(shell::ClosedSTL, x) = signed_distance(shell.mesh, x)
surface_patch_count(shell::ClosedSTL, x, tolerance_m::Real) = surface_patch_count(shell.mesh,x,tolerance_m)
patch_curvature(shell::ClosedSTL, x, tolerance_m::Real) = nothing

function connected_faces(neighbors, group)
    reached = Set{Int}()
    pending = [first(group)]
    while !isempty(pending)
        current = pop!(pending)
        if current in reached
            continue
        end
        push!(reached,current)
        for other in neighbors[current]
            if other in group && !(other in reached)
                push!(pending,other)
            end
        end
    end
    return length(reached)==length(group)
end

function check_shell_links(mesh)
    owner = Dict{Tuple{Int,Int},Int}()
    around = [Int[] for _ in mesh.vertices]
    neighbors = [Int[] for _ in mesh.triangles]
    for (index,face) in enumerate(mesh.triangles)
        for i in 1:3
            edge = (face[i],face[mod1(i+1,3)])
            if haskey(owner,edge)
                throw(ArgumentError("STL 중복 또는 방향 불일치 모서리 $edge"))
            end
            owner[edge] = index
            push!(around[face[i]],index)
        end
    end
    for (edge,index) in owner
        if !haskey(owner,reverse(edge))
            throw(ArgumentError("열린 STL 모서리 $edge"))
        end
        push!(neighbors[index],owner[reverse(edge)])
    end
    for group in around
        if isempty(group) || !connected_faces(neighbors,group)
            throw(ArgumentError("분리된 꼭짓점 또는 비다양체 STL"))
        end
    end
    if !connected_faces(neighbors,eachindex(neighbors))
        throw(ArgumentError("분리 또는 겹침 가능성이 있는 복수 셸 STL"))
    end
end

# 교차점이 공유 꼭짓점과 공유 모서리에만 있는 경우를 허용한다.
# 평행 또는 동일 평면이면 꼭짓점-면, 모서리-모서리 거리로 검사한다.
function crossing_edges(points, face, other, normal)
    origin = points[other[1]]
    for i in 1:3
        start = points[face[i]]
        stop = points[face[mod1(i+1,3)]]
        left = dot3(sub3(start,origin),normal)
        right = dot3(sub3(stop,origin),normal)
        if left*right < 0 && !(face[i] in other || face[mod1(i+1,3)] in other)
            hit = add3(start,scale3(sub3(stop,start),left/(left-right)))
            near = closest_point_on_triangle(hit,origin,points[other[2]],points[other[3]])
            if norm3(sub3(hit,near)) <= 1e-10
                throw(ArgumentError("STL 삼각형 자기 교차 $face / $other"))
            end
        end
    end
end

function shell_clearance(points, faces, normals)
    gap = Inf
    for (index,face) in enumerate(faces)
        for (vertex,point) in enumerate(points)
            if !(vertex in face)
                near = closest_point_on_triangle(point,points[face[1]],points[face[2]],points[face[3]])
                gap = min(gap,norm3(sub3(near,point)))
            end
        end
        for j in 1:index-1
            crossing_edges(points,face,faces[j],normals[j])
            crossing_edges(points,faces[j],face,normals[index])
        end
    end
    # 서로 만나지 않는 선분의 내부끼리 최근접일 때의 거리.
    edges = [(f[i],f[mod1(i+1,3)]) for f in faces for i in 1:3 if f[i]<f[mod1(i+1,3)]]
    for (index,edge) in enumerate(edges)
        origin = points[edge[1]]
        first_dir = sub3(points[edge[2]],origin)
        for j in 1:index-1
            other = edges[j]
            if other[1] in edge || other[2] in edge
                continue
            end
            second_dir = sub3(points[other[2]],points[other[1]])
            separation = sub3(points[other[1]],origin)
            normal = cross3(first_dir,second_dir)
            squared = dot3(normal,normal)
            if squared > 0
                first_param = dot3(cross3(separation,second_dir),normal)/squared
                second_param = dot3(cross3(separation,first_dir),normal)/squared
                if 0 <= first_param <= 1 && 0 <= second_param <= 1
                    gap = min(gap,abs(dot3(normal,separation))/sqrt(squared))
                end
            end
        end
    end
    if gap <= 1e-8
        throw(ArgumentError("STL 자기 교차, 면 겹침 또는 구별하기 어려운 간극"))
    end
    return gap
end

function inspect_shell(mesh)
    if length(mesh.triangles)>256 || length(mesh.vertices)>768
        throw(ArgumentError("폐합 검사 한도는 STL 삼각형 256개입니다"))
    end
    check_shell_links(mesh)
    scale = maximum(box_extent(mesh.box))
    if !isfinite(scale) || scale < 1e-9 || scale > 1e6 || maximum(abs,mesh.box.lo)>1e5*scale
        throw(ArgumentError("STL 척도 또는 좌표 원점 범위를 확인하세요"))
    end
    points = [point3((vertex .- mesh.box.lo) ./ scale) for vertex in mesh.vertices]
    volume = 0.0
    area = 0.0
    convex = true
    normals = Point3[]
    for face in mesh.triangles
        origin = points[face[1]]
        vector = cross3(sub3(points[face[2]],origin),sub3(points[face[3]],origin))
        size = norm3(vector)
        if size <= 1e-12
            throw(ArgumentError("퇴화 STL 삼각형 $face"))
        end
        area += size/2
        volume += dot3(origin,vector)/6
        normal = scale3(vector,1/size)
        push!(normals,normal)
        if any(point->dot3(sub3(point,origin),normal)>1e-10,points)
            convex = false
        end
    end
    gap = shell_clearance(points,mesh.triangles,normals)
    if volume <= 1e-12
        throw(ArgumentError("STL 부호 체적이 너무 작거나 음수입니다. 바깥 방향을 확인하세요"))
    end
    return normals, volume*scale^3, area*scale^2, gap*scale, convex
end
