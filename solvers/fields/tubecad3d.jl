# 두 환형 끝면과 각각 하나의 축 구간을 갖는 정다각형 관벽만 인증한다.
const TUBE_BYTES = 1048576
const TUBE_MAX_N = 256

function tube_read(path,scale)
    isfile(path) && 0<filesize(path)<=TUBE_BYTES || invalid("STL이 없거나 파일 크기가 1 MiB를 초과합니다")
    bytes = open(io->read(io,TUBE_BYTES+1),path)
    length(bytes)<=TUBE_BYTES || invalid("STL 크기 한도 초과")
    binary = Geo.is_binary_stl(bytes)
    if binary
        n = (length(bytes)-84)÷50
        n<=8TUBE_MAX_N || invalid("이진 STL 삼각형 한도 2048개 초과")
        for i in 0:n-1
            pos = 85+50i
            all(isfinite,reinterpret(Float32,bytes[pos:pos+11])) || invalid("비유한 이진 법선")
        end
        corners = Geo.binary_stl_corners(bytes)
    else
        text = String(bytes)
        isvalid(text) && !occursin('\0',text) || invalid("이진 STL의 길이 또는 삼각형 수를 확인하세요")
        lines = [strip(l) for l in eachline(IOBuffer(text)) if !isempty(strip(l))]
        2<=length(lines)<=2+7*8TUBE_MAX_N && (length(lines)-2)%7==0 ||
            invalid("ASCII STL은 삼각형당 7행, 최대 2048개입니다. 잘린 파일을 확인하세요")
        first(split(lines[1]))=="solid" && first(split(lines[end]))=="endsolid" || invalid("ASCII STL 시작·끝 오류")
        corners = Geo.Point3[]
        for i in 2:7:length(lines)-1
            split(lines[i+1])==["outer","loop"] && lines[i+5]=="endloop" && lines[i+6]=="endfacet" ||
                invalid("ASCII STL facet 형식 오류")
            for j in (0,2,3,4)
                words=split(lines[i+j])
                prefix=j==0 ? ["facet","normal"] : ["vertex"]
                length(words)==length(prefix)+3 && words[1:end-3]==prefix || invalid("STL 법선 또는 꼭짓점 형식 오류")
                values=tryparse.(Float64,words[end-2:end])
                all(v->!isnothing(v) && isfinite(v),values) || invalid("비유한 STL 수치")
                j>0 && push!(corners,Tuple(values))
            end
        end
    end
    isempty(corners) && invalid("빈 STL입니다")
    points = Geo.Point3[]
    ids = Dict{Geo.Point3,Int}()
    faces = NTuple{3,Int}[]
    for i in 1:3:length(corners)
        face=ntuple(3) do j
            vertex=map(x->iszero(x) ? 0. : scale*x,corners[i+j-1])
            all(isfinite,vertex) && maximum(abs,vertex)<=1e5 || invalid("STL 좌표와 m/mm 단위를 확인하세요")
            get!(ids,vertex) do
                push!(points,vertex)
                length(points)
            end
        end
        allunique(face) || invalid("퇴화 삼각형입니다. 중복 꼭짓점을 확인하세요")
        push!(faces,face)
    end
    mesh=Geo.TriangleMesh(points,faces)
    Geo.check_shell_links(mesh)
    return mesh,binary
end

# 후보 평면 법선에 수직인 두 평면으로 모든 꼭짓점이 분리되어야 한다.
# 이 예비 검사 이후 훨씬 엄격한 치수·각도·연결 검사를 따로 적용한다.
function tube_planes(vertices,faces,n)
    ref=vertices[1]
    coords=[p-ref for p in vertices]
    for face in faces
        p,q,r=map(i->coords[i],face)
        normal=cross(q-p,r-p)
        norm(normal)>0 || invalid("면적이 0인 삼각형입니다")
        v=normalize(normal)
        h=[dot(x,v) for x in coords]
        lo,hi=extrema(h)
        gap=hi-lo
        if gap>0 && all(t->min(t-lo,hi-t)<.002gap,h)
            side = h .> (hi+lo)/2
            count(side)==2n && return side
        end
    end
    invalid("평행한 두 끝면을 찾지 못했습니다. 굽힘·계단·중간 단면을 제거한 직관을 사용하세요")
end

function tube_direction(centers,vertices,side,cad)
    p,q=centers
    axis=normalize(q-p)
    if haskey(cad,"flow_direction")
        h=frame_direction(cad["flow_direction"],"flow_direction")
        s=dot(axis,h)
        abs(s)>=cosd(15) || invalid("유동 방향이 모호합니다. 입구에서 출구로 향하는 축을 15도 이내로 지정하세요")
        return s>0
    end
    point=vector3(cad["inlet_point_m"],"inlet_point_m 전역 m")
    r=minimum(norm(x-p) for x in vertices[.!side])
    hits=map(centers) do o
        vec=point-o
        abs(dot(vec,axis))<=min(.01r,.01norm(q-p)) && norm(vec-dot(vec,axis)*axis)<.95r
    end
    count(hits)==1 || invalid("입구점 불일치. 한쪽 구멍 중심의 전역 m 좌표와 STL 길이 단위를 확인하세요")
    return first(hits)
end

function tube_geometry(path,cad)
    allowed(cad,("stl","length_unit","inlet_point_m","flow_direction","expected_length_m"))
    unit=get(cad,"length_unit",nothing)
    unit in ("mm","m") || invalid("STL은 단위가 없습니다. cad.length_unit에 mm 또는 m을 명시하세요")
    count(k->haskey(cad,k),("inlet_point_m","flow_direction"))==1 ||
        invalid("양끝을 구별하려면 inlet_point_m 또는 flow_direction 중 하나만 입력하세요")
    mesh,binary=tube_read(path,unit=="mm" ? .001 : 1.)
    x=collect.(mesh.vertices)
    faces=mesh.triangles
    n=length(x)÷4
    length(x)==4n && length(faces)==8n || invalid("내·외벽과 양 끝 고리 4개만 허용합니다. 중간 단면·다중 채널을 확인하세요")
    24<=n<=TUBE_MAX_N || invalid("원주를 24~256 등분한 관벽 STL을 내보내세요")
    side=tube_planes(x,faces,n)
    # 정다각형 두 링의 공통 중심은 두 링 꼭짓점 전체의 평균이다.
    center(v)=sum(sort(v;by=Tuple))/length(v)
    centers=(center(x[.!side]),center(x[side]))
    if !tube_direction(centers,x,side,cad)
        side=.!side
        centers=reverse(centers)
    end
    inlet,outlet=centers
    L=norm(outlet-inlet)
    axis=normalize(outlet-inlet)
    offsets=[p-centers[1+side[i]] for (i,p) in enumerate(x)]
    radial=[v-dot(v,axis)*axis for v in offsets]
    radius=norm.(radial)
    order=sortperm(radius)
    inner=order[1:2n];outer=order[2n+1:end]
    a,b=sum(radius[inner])/(2n),sum(radius[outer])/(2n)
    .0001<=a<b<=1. && .001<=L<=50. && .01b<=b-a && b<=L<=200b ||
        invalid("치수 범위 오류. STL의 m/mm, 길이, 관벽 두께를 확인하세요")
    mag=maximum(p->maximum(abs,p),x)
    tol=max(2e-6b,(binary ? 6eps(Float32) : 128eps(Float64))*mag)
    tol<=min(.0005a,.002*(b-a),.0001L,.02a*2π/n) ||
        invalid("STL 정밀도가 부족합니다. 원점 가까이 옮기거나 고정밀 ASCII로 내보내세요")
    if haskey(cad,"expected_length_m")
        abs(positive(cad,"expected_length_m")-L)<=max(2tol,1e-5L) ||
            invalid("예상 길이와 복원 길이가 다릅니다. m/mm를 확인하세요")
    end
    isouter=falses(length(x));isouter[outer].=true
    rings=1 .+ Int.(isouter) .+ 2 .* Int.(side)
    all(r->count(==(r),rings)==n,1:4) || invalid("두 끝의 내·외경 분할 불일치 또는 테이퍼입니다")
    ref=normalize(first(sort(radial[inner];by=Tuple)))
    ortho=cross(axis,ref)
    index=Int[]
    worst=0.
    for i in eachindex(x)
        θ=atan(dot(radial[i],ortho),dot(radial[i],ref))
        k=mod(round(Int,n*θ/(2π)),n)
        v=(isouter[i] ? b : a)*(cospi(2k/n)*ref+sinpi(2k/n)*ortho)
        worst=max(worst,norm(v-offsets[i]))
        push!(index,k)
    end
    worst<=tol && length(Set(zip(rings,index)))==4n ||
        invalid("동심 정원·일정 반경·정렬 검사 실패 (최대 편차 $worst m, 한계 $tol m). 편심·타원·테이퍼·뒤틀림을 확인하세요")
    # 각 인접 각도 구간의 사각형 4종을 두 삼각형이 정확히 덮는지 검사한다.
    groups=Dict{Tuple{Int,Int},Vector{Int}}()
    area=zeros(4)
    volume=0.
    for face in faces
        pair=sort(unique([rings[i] for i in face]))
        kind=findfirst(==(pair),([1,2],[3,4],[1,3],[2,4]))
        isnothing(kind) && invalid("환형 끝면 또는 내·외벽을 건너는 잘못된 삼각형입니다")
        angles=sort(unique([index[i] for i in face]))
        length(angles)==2 || invalid("삼각형 각도 구간 불일치")
        k,l=angles
        if l-k==n-1
            k,l=l,k
        end
        l==mod(k+1,n) || invalid("인접하지 않은 각도를 잇는 STL 삼각형입니다")
        corners=[1+Int(index[i]==l)+2Int(rings[i]==last(pair)) for i in face]
        missing_corner=10-sum(corners)
        push!(get!(groups,(kind,k),Int[]),missing_corner)
        p,q,r=map(i->x[i]-inlet,face)
        N=cross(q-p,r-p)
        outward=kind==1 ? -axis : kind==2 ? axis : (kind==3 ? -1 : 1)*normalize(sum(radial[i] for i in face))
        dot(N,outward)>.97norm(N) || invalid("뒤집힌 면 또는 퇴화 면입니다. 관벽 재료 바깥을 향하게 하세요")
        area[kind]+=norm(N)/2
        volume+=dot(p,N)/6
    end
    length(groups)==4n && all(g->length(g)==2 && sum(g)==5,values(groups)) ||
        invalid("면 누락·겹침 또는 잘못된 대각선입니다")
    model_volume=π*(b^2-a^2)*L
    model_area=[π*(b^2-a^2),π*(b^2-a^2),2π*a*L,2π*b*L]
    volume>0 && all(>(0),area) || invalid("STL 부호 체적 오류")
    fit=Dict{String,Any}("format"=>binary ? "binary" : "ASCII","length_unit"=>unit,
        "facets"=>length(faces),"segments"=>n,"inlet_center_m"=>inlet,"outlet_center_m"=>outlet,
        "axis"=>axis,"length_m"=>L,"inner_radius_m"=>a,"outer_radius_m"=>b,
        "vertex_fit_max_m"=>worst,"vertex_limit_m"=>tol,"nominal_outer_sagitta_m"=>b*(1-cospi(1/n)),
        "wall_mesh_volume_m3"=>volume,"wall_model_volume_m3"=>model_volume,
        "area_order"=>"inlet, outlet, inner, outer","mesh_area_m2"=>area,"model_area_m2"=>model_area,
        "area_relative"=>area./model_area.-1,"total_area_relative"=>sum(area)/sum(model_area)-1,
        "volume_relative"=>volume/model_volume-1,"selection"=>haskey(cad,"inlet_point_m") ? "inlet_point_m" : "flow_direction",
        "warning"=>"삼각망의 꼭짓점에 맞춘 매끈한 원관의 축대칭 해석입니다. 다각형 영역을 직접 풀지 않습니다.")
    xy=[[dot(radial[i],ref),dot(radial[i],ortho)] for i in eachindex(x)]
    profile=[xy[sort(findall(==(ring),rings);by=i->index[i])] for ring in 1:2]
    return (;fit,profile,pipe=Dict("length_unit"=>"m","start"=>inlet,"axis"=>axis,
        "length"=>L,"inner_diameter"=>2a,"outer_diameter"=>2b))
end
