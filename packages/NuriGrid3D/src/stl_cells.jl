# STL을 한 칸의 국소 좌표 ξ=(x−corner)/h 에서 자른다.
# 부피 분할용 무한 평면과 물리 경계인 유한 삼각형을 분리한다.
const STLPolygon = Vector{Point3}
const STLPolyhedron = Vector{STLPolygon}
const STLTriangle = NTuple{3,Point3}
const STLTet = NTuple{4,Point3}
const STL_SNAP = 1e-10

struct STLCell
    full::Bool
    tetrahedra::Vector{STLTet}
    boundary::Vector{Tuple{STLTriangle,Point3}}
end

function cell_polygon(points,normal,level)
    kept = Point3[]
    start = last(points)
    left = dot3(start,normal)-level
    for stop in points
        right = dot3(stop,normal)-level
        if (left < -STL_SNAP && right > STL_SNAP) || (left > STL_SNAP && right < -STL_SNAP)
            push!(kept,add3(start,scale3(sub3(stop,start),left/(left-right))))
        end
        if right <= STL_SNAP
            push!(kept,stop)
        end
        start = stop
        left = right
    end
    return kept
end

function axis_vector(axis)
    return ntuple(i -> i==axis ? 1.0 : 0.0,3)
end

function reference_cube()
    faces = STLPolygon[]
    for axis in 1:3, side in (0.0,1.0)
        origin = scale3(axis_vector(axis),side)
        first_dir = axis_vector(mod1(axis+1,3))
        second_dir = axis_vector(mod1(axis+2,3))
        push!(faces,[origin,add3(origin,first_dir),add3(origin,add3(first_dir,second_dir)),add3(origin,second_dir)])
    end
    return faces
end

function average_vertices(points)
    total = (0.0,0.0,0.0)
    count = 0
    for point in points
        total = add3(total,point)
        count += 1
    end
    return scale3(total,1.0/count)
end

# 볼록 다면체의 절단면은 볼록 다각형이다. 그 중심을 기준으로 꼭짓점을 순환 정렬한다.
function bisect_cell!(pieces,faces,normal,level)
    lower,upper = extrema(dot3(point,normal)-level for face in faces for point in face)
    if lower >= -STL_SNAP || upper <= STL_SNAP
        push!(pieces,faces)
        return
    end
    cap = Point3[]
    below = STLPolygon[]
    above = STLPolygon[]
    for face in faces
        left = cell_polygon(face,normal,level)
        right = cell_polygon(face,scale3(normal,-1.0),-level)
        if length(left)>=3
            push!(below,left)
        end
        if length(right)>=3
            push!(above,right)
        end
        for point in left
            if abs(dot3(point,normal)-level)<=STL_SNAP && all(x->norm3(sub3(x,point))>STL_SNAP,cap)
                push!(cap,point)
            end
        end
    end
    if length(cap)<3
        throw(ArgumentError("STL 절단면 정밀도 부족"))
    end
    center = average_vertices(cap)
    first_dir = cross3(normal,axis_vector(argmin(abs.(normal))))
    second_dir = cross3(normal,first_dir)
    sort!(cap,by=point->atan(dot3(sub3(point,center),second_dir),dot3(sub3(point,center),first_dir)))
    push!(below,cap)
    push!(above,cap)
    push!(pieces,below,above)
end

function shell_interior(shell,point)
    turn = winding_number(shell.mesh,point)
    if abs(turn-1.0)<1e-5
        return true
    elseif abs(turn)<1e-5
        return false
    end
    throw(ArgumentError("STL 감김수 판정 불안정 $turn"))
end

function clipped_facet(shell,index,corner,h)
    face = shell.mesh.triangles[index]
    vertices = ntuple(i->scale3(sub3(shell.mesh.vertices[face[i]],corner),1/h),3)
    normal = shell.normals[index]
    for axis in 1:3
        low,high = extrema(point[axis] for point in vertices)
        if low>1+STL_SNAP || high < -STL_SNAP
            return Point3[]
        end
        # 격자면과 일치할 때에는 재료 쪽 칸만 실제 면적을 소유한다.
        if (high<=STL_SNAP && normal[axis]>0) || (low>=1-STL_SNAP && normal[axis]<0)
            return Point3[]
        end
    end
    points = collect(vertices)
    for axis in 1:3
        points = cell_polygon(points,axis_vector(axis),1.0)
        if length(points)<3
            return Point3[]
        end
        points = cell_polygon(points,scale3(axis_vector(axis),-1.0),0.0)
        if length(points)<3
            return Point3[]
        end
    end
    return points
end

function tet_fraction(tet)
    return abs(dot3(sub3(tet[2],tet[1]),cross3(sub3(tet[3],tet[1]),sub3(tet[4],tet[1]))))/6
end

"""
    stl_cell(shell, corner, h)

한 잎 칸에서 삼각형의 지지 평면으로 볼록 조각을 만들고 감김수 1인 조각만 남긴다.
체적은 h³ Σ |det|/6 이고 경계는 원본 삼각형과 칸의 교집합이다.
"""
function stl_cell(shell::ClosedSTL,corner::Point3,h::Float64)
    if !isfinite(h) || h<=0
        throw(ArgumentError("STL 격자 간격은 유한한 양수여야 합니다"))
    end
    boundary = Tuple{STLTriangle,Point3}[]
    planes = Tuple{Point3,Float64}[]
    for index in eachindex(shell.mesh.triangles)
        normal = shell.normals[index]
        polygon = clipped_facet(shell,index,corner,h)
        previous = length(boundary)
        for i in 2:length(polygon)-1
            triangle = (polygon[1],polygon[i],polygon[i+1])
            area = norm3(cross3(sub3(triangle[2],triangle[1]),sub3(triangle[3],triangle[1])))/2
            if area>1e-14
                push!(boundary,(triangle,normal))
            end
        end
        if length(boundary)==previous
            continue
        end
        level = dot3(normal,polygon[1])
        lower = sum(min.(normal,0.0))
        upper = sum(max.(normal,0.0))
        if lower+STL_SNAP < level < upper-STL_SNAP
            if !any(pair->norm3(sub3(pair[1],normal))<STL_SNAP && abs(pair[2]-level)<STL_SNAP,planes)
                push!(planes,(normal,level))
            end
        end
    end
    tetrahedra = STLTet[]
    if isempty(planes)
        full = shell_interior(shell,corner .+ 0.5h)
        if !full && !isempty(boundary)
            throw(ArgumentError("STL 경계 소유 칸 판정 실패"))
        end
        return STLCell(full,tetrahedra,boundary)
    end
    if length(planes)>10
        throw(ArgumentError("한 칸에 STL 절단 평면이 10개를 초과합니다"))
    end
    pieces = [reference_cube()]
    for (normal,level) in sort!(planes)
        next_pieces = STLPolyhedron[]
        for faces in pieces
            bisect_cell!(next_pieces,faces,normal,level)
        end
        if length(next_pieces)>48
            throw(ArgumentError("STL 칸당 절단 조각 예산 초과"))
        end
        pieces = next_pieces
    end
    total = 0.0
    for faces in pieces
        center = average_vertices(Iterators.flatten(faces))
        inside = shell_interior(shell,add3(corner,scale3(center,h)))
        for face in faces, i in 2:length(face)-1
            tet = (center,face[1],face[i],face[i+1])
            fraction = tet_fraction(tet)
            total += fraction
            if inside && fraction>1e-14
                push!(tetrahedra,tet)
            end
        end
    end
    if abs(total-1)>1e-8 || isempty(tetrahedra)
        throw(ArgumentError("STL 칸의 체적 분할 또는 미세 조각 판정 실패"))
    end
    return STLCell(false,tetrahedra,boundary)
end

function cell_volume_fraction(shell::ClosedSTL,tree::Octree,key::OctreeKey; samples_per_axis::Integer=8)
    cell = stl_cell(shell,cell_lower_corner(tree,key),cell_size(tree,key))
    if cell.full
        return 1.0
    end
    return min(1.0,sum(tet_fraction,cell.tetrahedra;init=0.0))
end
