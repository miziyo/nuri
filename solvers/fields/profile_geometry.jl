# 닫힌 유체 셸의 두 평면과 단일 단순 다각형 외곽을 인증한다.
const ProfilePoint = NTuple{2,Float64}
const ProfileFace = NTuple{3,Int}
profile_cross(p,q) = p[1]*q[2]-p[2]*q[1]
orient(p,q,r) = profile_cross(q.-p,r.-p)
profile_edges(t) = ((t[1],t[2]),(t[2],t[3]),(t[3],t[1]))

function profile_gap(point,p,q)
    d = q.-p
    t = clamp(dot(point.-p,d)/dot(d,d),0.,1.)
    norm(point.-p.-t.*d)
end

function profile_polygon(points,tol)
    n = length(points)
    area = perimeter = 0.
    moment = (0.,0.)
    for i in 1:n
        p,q = points[i],points[mod1(i+1,n)]
        if norm(q.-p)<20tol
            invalid("외곽 변이 좌표 정밀도에 비해 짧습니다")
        end
        weight = profile_cross(p,q)/2
        area += weight
        moment = moment .+ weight.*(p.+q)./3
        perimeter += norm(q.-p)
        for j in 1:n
            if j==i || j==mod1(i+1,n)
                continue
            end
            r,s = points[j],points[mod1(j+1,n)]
            if profile_gap(r,p,q)<5tol ||
               (orient(p,q,r)*orient(p,q,s)<0 && orient(r,s,p)*orient(r,s,q)<0)
                invalid("단면 외곽이 교차하거나 거의 접합니다")
            end
        end
    end
    if area<=0 || perimeter^2>180area
        invalid("감김 방향, 면적 또는 지나치게 가늘고 복잡한 단면을 확인하세요")
    end
    return area,perimeter,moment./area
end

# 끝면 내부의 보조 꼭짓점은 허용한다. 옆면 삼각형마다 같은 끝에 속한 변이 하나 있다.
function profile_caps(x,faces,side)
    caps = (ProfileFace[],ProfileFace[])
    lateral = ProfileFace[]
    rings = (Set{Int}(),Set{Int}())
    for face in faces
        group = count(i->side[i],face)
        if group==0 || group==3
            push!(caps[1+(group==3)],face)
        else
            push!(lateral,face)
            for i in face
                push!(rings[1+side[i]],i)
            end
        end
    end
    n = length(first(rings))
    if n<3 || n>128 || length(last(rings))!=n || length(lateral)!=2n || any(isempty,caps)
        invalid("양끝 외곽 3~128점, 옆면 한 구간의 합동 압출만 허용합니다")
    end
    center(ring) = sum(sort(x[collect(ring)];by=Tuple))/n
    a,b = center.(rings)
    axis = normalize(b-a)
    return (;caps,lateral,rings,a,b,axis,n)
end

function profile_fit(x,faces,side,cad,tol)
    data = profile_caps(x,faces,side)
    (;caps,lateral,rings,a,b,axis,n) = data
    L = norm(b-a)
    if !(.001<=L<=50.) || tol>1e-4L
        invalid("축 길이 또는 좌표 정밀도 오류. m/mm와 원점 위치를 확인하세요")
    end
    if haskey(cad,"flow_direction") && dot(axis,frame_direction(cad["flow_direction"],"flow_direction"))<cosd(15)
        invalid("flow_direction은 관축과 15도 이내여야 합니다")
    end
    if haskey(cad,"expected_length_m") && abs(positive(cad,"expected_length_m")-L)>max(2tol,1e-5L)
        invalid("예상 길이 불일치. STL 단위를 확인하세요")
    end
    planar = maximum(abs(dot(p-(side[i] ? b : a),axis)) for (i,p) in pairs(x))
    if planar>tol
        invalid("두 평면에 수직인 직선 압출만 가능합니다. 경사·휨·중간 단면을 확인하세요")
    end
    # 옆면의 아래 변이 정방향 외곽을 이룬다.
    successor = Dict{Int,Int}()
    for face in lateral, (i,j) in profile_edges(face)
        if !side[i] && !side[j]
            successor[i] = j
        end
    end
    start = first(sort(collect(rings[1]);by=i->Tuple(x[i])))
    loop = Int[]
    id = start
    for i in 1:n
        push!(loop,id)
        id = get(successor,id,0)
    end
    if id!=start || !allunique(loop) || length(successor)!=n
        invalid("무공 단일 외곽만 지원합니다. 구멍, 복수 채널 또는 옆면 연결을 확인하세요")
    end
    ids = Dict(i=>k for (k,i) in pairs(loop))
    mismatch = 0.
    for i in rings[2]
        dist,k = findmin([norm((x[i]-b)-(x[j]-a)) for j in loop])
        mismatch = max(mismatch,dist)
        ids[i] = k
    end
    if mismatch>tol || length(Set(ids[i] for i in rings[2]))!=n
        invalid("양끝이 합동이 아닙니다. 테이퍼·비틀림·단차를 확인하세요")
    end
    # 원점과 회전, 면 나열에 무관한 시작점을 고른다. 동점은 순환하는 변 길이로 푼다.
    radial = [norm(x[i]-a) for i in loop]
    width = maximum(radial)
    signature = [(round(Int,1e5*radial[i]/width),
                  round(Int,1e5*norm(x[loop[i]]-x[loop[mod1(i+1,n)]])/width)) for i in 1:n]
    first_index = argmax([circshift(signature,1-i) for i in 1:n])
    loop = circshift(loop,1-first_index)
    start = first(loop)
    # 같은 두 끝을 잇는 사각형마다 빠진 두 모서리점은 서로 반대쪽이어야 한다.
    groups = [Int[] for _ in 1:n]
    for face in lateral
        pair = sort(unique(ids[i] for i in face))
        if length(pair)!=2
            invalid("옆면이 맞은편 외곽과 연결되지 않았습니다")
        end
        i,j = pair
        if j-i==n-1 && n>2
            i,j = j,i
        end
        if mod1(i+1,n)!=j
            invalid("옆면 삼각형이 인접 외곽을 건너뜁니다")
        end
        push!(groups[i],10-sum(1+Int(ids[k]==j)+2Int(side[k]) for k in face))
    end
    if !all(g->length(g)==2 && sum(g)==5,groups)
        invalid("압출 옆면이 겹치거나 누락됐습니다")
    end
    # 평면 직교기저. 입구 외곽이 계산 영역이며 반대쪽은 검증용이다.
    seed = x[loop[2]]-x[start]
    ey = normalize(cross(axis,seed))
    ex = cross(ey,axis)
    localxy(p) = (dot(p-a,ex),dot(p-a,ey))
    raw = localxy.(x[loop])
    area,perimeter,centroid = profile_polygon(raw,tol)
    diameter = 4area/perimeter
    if !(.0002<=diameter<=2.) || !(0.1<=L/diameter<=2000) || tol>1e-4diameter
        invalid("수력직경·길이 비 또는 좌표 정밀도가 범위 밖입니다. 단위와 원점을 확인하세요")
    end
    origin = a+centroid[1]*ex+centroid[2]*ey
    poly = [p.-centroid for p in raw]
    hit = false
    point = haskey(cad,"inlet_point_m") ? vector3(cad["inlet_point_m"],"inlet_point_m") : nothing
    if !isnothing(point)
        if abs(dot(point-a,axis))>max(tol,1e-5diameter) ||
           minimum(profile_gap(localxy(point),raw[i],raw[mod1(i+1,n)]) for i in 1:n)<=5tol
            invalid("입구점은 끝면 내부에 있어야 합니다. 가장자리를 피하고 전역 m를 쓰세요")
        end
    end
    for (k,cap) in pairs(caps)
        caparea = 0.
        for face in cap
            p,q,r = map(i->localxy(x[i]),face)
            weight = (k==1 ? -1 : 1)*orient(p,q,r)/2
            if weight<=0
                invalid("끝면이 뒤집혔거나 퇴화했습니다")
            end
            caparea += weight
            if !isnothing(point) && k==1
                t = localxy(point)
                hit |= max(orient(p,q,t),orient(q,r,t),orient(r,p,t))<=1e-12area
            end
        end
        if abs(caparea-area)>2perimeter*tol
            invalid("끝면 넓이와 압출 단면 불일치")
        end
    end
    if !isnothing(point) && !hit
        invalid("기준 입구점이 단면 밖입니다. 유체 내부 좌표를 m로 지정하세요")
    end
    return (;poly,axis,origin,ex,ey,L,area,perimeter,diameter,planar,mismatch,tol)
end

function profile_geometry(file,cad)
    allowed(cad,("stl","length_unit","inlet_point_m","flow_direction","expected_length_m"))
    unit = get(cad,"length_unit",nothing)
    if unit ∉ ("mm","m")
        invalid("STL 단위 length_unit을 m 또는 mm로 명시하세요")
    end
    if haskey(cad,"inlet_point_m")==haskey(cad,"flow_direction")
        invalid("inlet_point_m 또는 flow_direction 하나만 지정하세요")
    end
    direction = haskey(cad,"flow_direction") ? frame_direction(cad["flow_direction"],"flow_direction") : nothing
    point = isnothing(direction) ? vector3(cad["inlet_point_m"],"inlet_point_m") : nothing
    mesh,binary = tube_read(file,unit=="mm" ? .001 : 1.)
    x = collect.(mesh.vertices)
    faces = mesh.triangles
    if length(faces)>768 || length(x)>386
        invalid("단면 판정 비용 상한 768면, 386점 초과")
    end
    mag = maximum(p->maximum(abs,p),x)
    rel = [p-x[1] for p in x]
    span = maximum(norm,rel)
    tol = max(2e-9span,(binary ? 8eps(Float32) : 128eps(Float64))*mag)
    normals = [cross(x[j]-x[i],x[k]-x[i]) for (i,j,k) in faces]
    if minimum(norm,normals)<=0
        invalid("면적이 0인 삼각형")
    end
    seen = Set{BitVector}()
    reason = "압출 끝면을 찾지 못했습니다. 입구 위치·방향, 굽힘과 단차를 확인하세요"
    for i in sortperm(norm.(normals);rev=true)
        normal = normalize(normals[i])
        if !isnothing(direction) && dot(direction,normal)<cosd(16)
            continue
        end
        h = [dot(p,normal) for p in rel]
        low,high = extrema(h)
        gap = high-low
        if gap<=0 || maximum(min(t-low,high-t) for t in h)>0.002gap
            continue
        end
        if !isnothing(point) && abs(dot(point-x[1],normal)-low)>0.002gap
            continue
        end
        side = h .> (low+high)/2
        if side in seen
            continue
        end
        push!(seen,side)
        if length(seen)>12
            invalid("끝면 후보가 너무 많습니다. 내보내기 정밀도를 확인하세요")
        end
        try
            geom = profile_fit(x,faces,side,cad,tol)
            return merge(geom,(;binary,facets=length(faces)))
        catch err
            if !(err isa ArgumentError)
                rethrow()
            end
            reason = err.msg
        end
    end
    throw(ArgumentError(reason))
end
