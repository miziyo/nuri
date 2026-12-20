# 좌표와 법선은 STL 파일의 facet normal 대신 실제 유향 삼각형에서 구한다.
function frame_scale(options)
    allowed(options,("stl_unit","x_hint","z_hint"))
    unit = get(options,"stl_unit",nothing)
    unit in ("mm","m") || invalid("frame.stl_unit은 mm 또는 m입니다. 위치와 관측점은 항상 m입니다")
    return unit=="mm" ? 0.001 : 1.0
end

function frame_read(path,scale)
    path isa String && isfile(path) && 0<filesize(path)<=262144 || invalid("폐합 STL 파일 경로 또는 크기")
    mesh = Geo.read_stl(path;scale)
    all(v->all(isfinite,v),mesh.vertices) || invalid("STL 좌표가 유한하지 않습니다")
    body = Geo.ClosedSTL(mesh)
    span = maximum(Geo.box_extent(mesh.box))
    magnitude = maximum(v->maximum(abs,v),mesh.vertices)
    binary = Geo.is_binary_stl(read(path))
    precision = binary ? 2eps(Float32) : 128eps(Float64)
    tol = max(1e-12span,precision*max(span,magnitude))
    tol<=2e-6span || invalid("STL 좌표 정밀도 부족. 원점 가까이 옮기거나 고정밀 ASCII STL을 쓰세요")
    return (;body,span,tol,binary)
end

function frame_direction(value,label)
    v = vector3(value,label)
    isfinite(norm(v)) && norm(v)>0 || invalid("$label 방향이 0이거나 비유한 값입니다")
    return normalize(v)
end

# 동일 평면의 삼각형 경계는 허용하되 법선이 다른 모서리는 방향을 주더라도 거부한다.
function anchor_normal(raw,anchor,label)
    allowed(anchor,("at_m","normal"))
    point = Tuple(vector3(get(anchor,"at_m",nothing),"$label.at_m 전역 위치"))
    mesh = raw.body.mesh
    ids = findall(eachindex(mesh.triangles)) do i
        corners = map(j->mesh.vertices[j],mesh.triangles[i])
        Geo.norm3(Geo.closest_point_on_triangle(point,corners...).-point)<=max(4raw.tol,1e-9raw.span)
    end
    isempty(ids) && invalid("$label 위치가 면 위에 없습니다. 전역 m 좌표와 STL 단위를 확인하세요")
    normals = [collect(raw.body.normals[i]) for i in ids]
    n = normalize(sum(normals))
    all(v->norm(v-n)<max(1e-9,16raw.tol/raw.span),normals) ||
        invalid("$label 위치가 모서리로 모호합니다. 한 면 안쪽의 점을 고르세요")
    if haskey(anchor,"normal")
        dot(n,frame_direction(anchor["normal"],label))>=cosd(1) || invalid("$label 바깥 법선 불일치")
    end
    return n
end

function frame_axes(raw,options,inlet,contact)
    hasx,hasz = haskey(options,"x_hint"),haskey(options,"z_hint")
    hasx==hasz || invalid("방향이 모호합니다. x_hint와 z_hint를 함께 지정하세요")
    if hasx
        x = frame_direction(options["x_hint"],"x_hint")
        z = frame_direction(options["z_hint"],"z_hint")
        abs(dot(x,z))<=1e-8 || invalid("x_hint와 z_hint는 서로 직교해야 합니다")
    else
        inlet isa AbstractDict && contact isa AbstractDict ||
            invalid("대칭 형상의 방향을 결정할 수 없습니다. 입구와 접촉면의 at_m 또는 x_hint와 z_hint를 지정하세요")
        x = -anchor_normal(raw,inlet,"입구")
        z = anchor_normal(raw,contact,"접촉면")
    end
    # 두 표지는 부호와 순서를 정한다. 실제 축은 면적 가중 삼각형 법선으로 맞춘다.
    function aligned(hint)
        mesh = raw.body.mesh
        terms = NTuple{3,Float64}[]
        for ids in mesh.triangles
            a,b,c = map(i->mesh.vertices[i],ids)
            v = Geo.cross3(b.-a,c.-a)
            projection = dot(hint,collect(v))
            if abs(projection)>cosd(10)*Geo.norm3(v)
                push!(terms,sign(projection).*v)
            end
        end
        isempty(terms) && invalid("지시 방향과 10도 이내로 대응하는 직교 STL 면이 없습니다")
        return normalize(sum(collect,sort!(terms)))
    end
    u,w = aligned(x),aligned(z)
    abs(dot(u,w))<=max(1e-9,12raw.tol/raw.span) || invalid("두 기준면이 평행하거나 비직교입니다. 입구·전열면과 방향을 확인하세요")
    v = normalize(cross(w,u))
    return hcat(u,v,cross(u,v))
end

frame_world(f,p) = f.origin + f.R*collect(p)
frame_local(f,p) = f.R'*(collect(p)-f.origin)
function frame_fit(raw,options,inlet=nothing,contact=nothing)
    R = frame_axes(raw,options,inlet,contact)
    vertices = raw.body.mesh.vertices
    ref = collect(minimum(vertices))
    lower = reduce((a,b)->min.(a,b),[R'*(collect(p)-ref) for p in vertices])
    origin = ref+R*lower
    return (;R,origin,scale=frame_scale(options),mode=haskey(options,"x_hint") ? "axes" : "anchors")
end

# 한 평면을 나타내는 정밀도 이내 좌표만 합친다. 유체·고체가 같은 원점을 쓴다.
function local_shell(raw,f)
    mesh = raw.body.mesh
    angle = max(1e-10,16raw.tol/raw.span)
    for n in raw.body.normals
        d = f.R' * collect(n)
        axis = argmax(abs.(d))
        norm(d[setdiff(1:3,axis)])<=angle || invalid("곡면·비직교 면 또는 다른 자세의 STL입니다. 직교 평면만 지원합니다")
    end
    coords = [frame_local(f,p) for p in mesh.vertices]
    before = deepcopy(coords)
    for j in 1:3
        order = sortperm([p[j] for p in coords])
        i = 1
        while i<=length(order)
            k = i
            low = coords[order[i]][j]
            while k<length(order) && coords[order[k+1]][j]-low<=4raw.tol
                k += 1
            end
            mid = (low+coords[order[k]][j])/2
            value = abs(mid)<=4raw.tol ? 0.0 : round(mid;sigdigits=13)
            for id in order[i:k]
                coords[id][j] = value
            end
            i = k+1
        end
    end
    residual = maximum(norm.(coords.-before))
    residual<=5raw.tol || invalid("직교 좌표 복원 오차가 STL 정밀도를 초과합니다")
    length(Set(Tuple.(coords)))==length(coords) || invalid("구분되지 않는 꼭짓점 또는 퇴화 면입니다")
    shell = Geo.ClosedSTL(Geo.TriangleMesh(Tuple.(coords),mesh.triangles))
    patches = mixed_patches(shell)
    return (;shell,patches,residual)
end

function frame_select(raw,part,f,spec,label)
    if spec isa AbstractDict
        normal = anchor_normal(raw,spec,label)
        p = frame_local(f,vector3(spec["at_m"],label))
        ids = mixed_hits(part.shell,part.patches,Tuple(p),max(10raw.tol,2e-9raw.span))
        length(ids)==1 || invalid("$label 위치가 모호합니다. 한 면의 내부를 지정하세요")
        names = intersect(part.patches[only(ids)].aliases,AUTO_FACES)
        length(names)==1 || invalid("$label 외곽 평면을 하나만 선택하세요")
        name = only(names)
        dot(normal,f.R[:,abs(plane_selector(name))]*sign(plane_selector(name)))>0.999999 ||
            invalid("$label 면 방향이 일치하지 않습니다")
    else
        f.mode=="axes" || invalid("$label 면에 전역 at_m 위치를 지정하세요. 지역 면 이름은 x_hint·z_hint가 필요합니다")
        plane_selector(spec)
        name = spec
    end
    ids = findall(p->name in p.aliases,part.patches)
    length(ids)==1 || invalid("$label 면이 없거나 여러 패치입니다. 외곽 평면 하나가 필요합니다")
    patch = part.patches[only(ids)]
    a = patch.direction
    return name,Dict("local_face"=>name,"center_m"=>frame_world(f,patch.center_m),
        "outward"=>sign(a)*f.R[:,abs(a)],"area_m2"=>patch.area_m2)
end

function frame_info(f)
    return Dict{String,Any}("origin_m"=>f.origin,"axes_columns"=>[f.R[:,a] for a in 1:3],
        "method"=>f.mode,"stl_scale"=>f.scale,"coordinates"=>"local SI → world SI",
        "orthogonal_error"=>norm(f.R'*f.R-I),"determinant"=>det(f.R))
end

function world_flow(f,checks)
    return Dict("probe_m"=>frame_world(f,checks["probe_m"]),
        "probe_velocity_m_s"=>f.R*checks["probe_velocity_m_s"])
end

# 기존 flow3d / stl_duct 입력의 선택 경로. 임시 STL은 격자 구성 직후 폐기한다.
function prepare_frame_duct(model,params,options)
    input = deepcopy(params)
    spec = pop!(input,"frame")
    scale = frame_scale(spec)
    g = get(input,"geometry",Dict())
    allowed(g,("stl","stl_scale"))
    haskey(g,"stl_scale") && positive(g,"stl_scale")!=scale && invalid("stl_scale과 stl_unit 불일치")
    raw = frame_read(get(g,"stl",nothing),scale)
    f = frame_fit(raw,spec)
    part = local_shell(raw,f)
    for b in get(input,"boundary",[])
        if haskey(b,"at")
            b["at"] = frame_local(f,vector3(b["at"],"at"))
        end
    end
    if haskey(input,"probe")
        p = input["probe"]
        p["point"] = frame_local(f,vector3(get(p,"point",nothing),"probe.point"))
    end
    return mktempdir() do dir
        file = joinpath(dir,"duct.stl")
        Geo.write_stl(file,part.shell.mesh)
        input["geometry"] = Dict{String,Any}("stl"=>file,"stl_scale"=>1.0)
        prepared = prepare_stl_duct(model,input,options)
        info = frame_info(f)
        info["max_projection_m"] = part.residual
        prepared.plan["frame"] = info
        for patch in prepared.plan["patches"]
            patch["world_center_m"] = frame_world(f,patch["center_m"])
            patch["world_normal"] = f.R*patch["normal"]
        end
        return merge(prepared,(;frame=f))
    end
end
