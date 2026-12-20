# 선택형 2:1 보정. 굵은 면 하나와 그 위의 네 가는 면을 한 묶음으로 다룬다.
# 네 칸 평균은 접선 방향의 일차항을 소거한다. 면 유속과 행렬이 같은 연산을 써야 한다.
const TransitionFaces = Dict{Int,NTuple{4,Int}}

# 대각선 맞은편 둘을 평균하면 접선 일차 모드만 제거되고 교차 모드는 유지된다.
const PairedFaces = Dict{Int,NTuple{2,Int}}

function opposite_pairs(mesh, groups)
    pairs = PairedFaces()
    for (face, fine) in groups
        lower = mesh.face_lower[face]
        upper = mesh.face_upper[face]
        cell = mesh.sizes[lower] < mesh.sizes[upper] ? lower : upper
        # 실제 위치의 반올림에 의존하지 않고, 면을 공유하지 않는 유일한 형제를 찾는다.
        opposite = 0
        for other in fine
            if other == cell
                continue
            end
            adjacent = false
            for (link, side) in mesh.cell_faces[cell]
                neighbor = side == 1 ? mesh.face_upper[link] : mesh.face_lower[link]
                if neighbor == other
                    adjacent = true
                    break
                end
            end
            if !adjacent
                if opposite != 0
                    throw(ArgumentError("ambiguous opposite cell on transition face"))
                end
                opposite = other
            end
        end
        if opposite == 0
            throw(ArgumentError("missing opposite cell on transition face"))
        end
        # 두 면에서 같은 덧셈 순서를 쓴다.
        pairs[face] = minmax(cell, opposite)
    end
    return pairs
end

function transition_faces(mesh, fraction, scheme)
    if scheme === :two_point
        return nothing
    elseif scheme !== :grouped && scheme !== :paired
        throw(ArgumentError("pressure_scheme must be :two_point, :grouped or :paired"))
    end
    groups = Dict{Tuple{Int,Int,Int},Vector{Int}}()
    for f in 1:face_count(mesh)
        lo,hi = mesh.face_lower[f],mesh.face_upper[f]
        if lo==0 || hi==0 || mesh.sizes[lo]==mesh.sizes[hi]
            continue
        end
        coarse = mesh.sizes[lo]>mesh.sizes[hi] ? lo : hi
        side = lo==coarse ? 1 : -1
        key = (coarse,mesh.face_axis[f],side)
        push!(get!(Vector{Int},groups,key),f)
    end
    map = TransitionFaces()
    for ((coarse,axis,side),faces) in groups
        if length(faces)!=4
            throw(ArgumentError("expected four subfaces on a balanced 2:1 interface"))
        end
        fine = ntuple(i->side==1 ? mesh.face_upper[faces[i]] : mesh.face_lower[faces[i]],4)
        if !all(c->2mesh.sizes[c]==mesh.sizes[coarse],fine)
            throw(ArgumentError("pressure transition requires a 2:1 mesh"))
        end
        # BDIM 차단면이나 끊긴 접선 연결을 넘어 압력을 섞지 않는다.
        if any(f->fraction[f]!=1.0,faces)
            continue
        end
        links = 0
        for c in fine
            for (f,sign) in mesh.cell_faces[c]
                if sign==1 && mesh.face_axis[f]!=axis && mesh.face_upper[f] in fine && fraction[f]==1.0
                    links += 1
                end
            end
        end
        if links==4
            for f in faces
                map[f]=fine
            end
        end
    end
    return scheme === :paired ? opposite_pairs(mesh, map) : map
end

# 모든 가는 칸에서 같은 순서로 차를 더해 게이지 이동의 영향을 줄인다.
@inline function octree_normal_gradient(mesh,groups,values,f)
    lo,hi = mesh.face_lower[f],mesh.face_upper[f]
    if groups!==nothing && mesh.sizes[lo]!=mesh.sizes[hi] && haskey(groups,f)
        fine = groups[f]
        coarse_below = mesh.sizes[lo]>mesh.sizes[hi]
        coarse = coarse_below ? lo : hi
        jump = 0.0
        for c in fine
            jump += values[c]-values[coarse]
        end
        return (coarse_below ? jump : -jump)/(length(fine) * mesh.face_distance[f])
    end
    (values[hi]-values[lo])/mesh.face_distance[f]
end

# 가는 칸에서 법선 방향으로 반 칸 이동한 압력이다. 짝 또는 묶음의 평균은 굵은 칸에서
# 같은 기울기로 반 칸 이동한 값과 같다. 따라서 양쪽 칸의 압력 힘을 같은 면에서 센다.
@inline function octree_pressure_trace(mesh,groups,values,f)
    lo,hi = mesh.face_lower[f],mesh.face_upper[f]
    if groups!==nothing && mesh.sizes[lo]!=mesh.sizes[hi] && haskey(groups,f)
        gradient = octree_normal_gradient(mesh,groups,values,f)
        if mesh.sizes[lo]<mesh.sizes[hi]
            return values[lo]+mesh.sizes[lo]*gradient/2
        end
        return values[hi]-mesh.sizes[hi]*gradient/2
    end
    weight = face_interpolation_weight(mesh,f)
    weight*values[lo]+(1-weight)*values[hi]
end
