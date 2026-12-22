# 직선 외곽 변을 수직으로 이동하고 두 직선의 교점에서 벽 모서리를 잇는다.
struct ConjugateWall
    thickness::Float64
    conductivity::Float64
    flux::Float64
    film::Float64
    ambient::Float64
end

function wall_settings(input)
    thermal = get(input,"thermal",nothing)
    allowed(thermal,("conductivity_W_mK","capacity_J_kgK","inlet_K"))
    k = positive(thermal,"conductivity_W_mK")
    cp = positive(thermal,"capacity_J_kgK")
    tin = positive(thermal,"inlet_K")
    wall = get(input,"wall",nothing)
    allowed(wall,("thickness_m","conductivity_W_mK"))
    t = positive(wall,"thickness_m")
    ks = positive(wall,"conductivity_W_mK")
    if !(1e-6<=k<=1e4 && 1<=cp<=1e6 && 1<=tin<=5000 && 1e-6<=ks<=1e4 && 1e-6<=t<=1.)
        invalid("열전도율, 두께(m), 열용량과 온도 범위를 확인하세요")
    end
    ext = get(input,"external",nothing)
    allowed(ext,("inward_W_m2","film_W_m2K","ambient_K"))
    if haskey(ext,"inward_W_m2")
        flux = number(ext,"inward_W_m2")
        if length(ext)!=1 || !(1e-6<=abs(flux)<=1e7)
            invalid("외벽의 비영 열유속만 지정하거나 외기 온도와 대류계수를 지정하세요")
        end
        body = ConjugateWall(t,ks,flux,0.,tin)
    else
        film = positive(ext,"film_W_m2K")
        ambient = positive(ext,"ambient_K")
        if !(1e-4<=film<=1e6 && 1<=ambient<=5000 && abs(ambient-tin)>=1e-5)
            invalid("외기 온도차와 대류계수 범위를 확인하세요")
        end
        body = ConjugateWall(t,ks,0.,film,ambient)
    end
    return (;k,cp,tin,body)
end

function wall_offset(g,body)
    t = body.thickness
    if t<max(20g.tol,.005g.diameter) || t>.4g.diameter
        invalid("벽 두께는 수력직경의 0.5~40%이며 좌표 정밀도 한계의 20배 이상이어야 합니다")
    end
    n = length(g.poly)
    normal = ProfilePoint[]
    for i in 1:n
        dx,dy = g.poly[mod1(i+1,n)].-g.poly[i]
        push!(normal,(dy,-dx)./hypot(dx,dy))
    end
    outer = ProfilePoint[]
    for i in 1:n
        a,b = normal[mod1(i-1,n)],normal[i]
        if 1+dot(a,b)<.2
            invalid("뾰족한 꼭짓점의 두께 오프셋은 지원하지 않습니다")
        end
        push!(outer,g.poly[i].+t.*(a.+b)./(1+dot(a,b)))
    end
    area,perimeter,_ = profile_polygon(outer,g.tol)
    for i in 1:n
        k = mod1(i+1,n)
        p,q = outer[i],outer[k]
        if dot(q.-p,g.poly[k].-g.poly[i])<=0
            invalid("벽 두께로 인해 변이 소멸합니다. 더 얇은 벽을 선택하세요")
        end
        for j in 1:n
            a,b = g.poly[j],g.poly[mod1(j+1,n)]
            if min(profile_gap(a,p,q),profile_gap(p,a,b))<=5g.tol ||
                (orient(a,b,p)*orient(a,b,q)<0 && orient(p,q,a)*orient(p,q,b)<0)
                invalid("외벽이 유로와 교차하거나 접합니다. 두께를 줄이세요")
            end
        end
    end
    if area<=g.area || !isfinite(area)
        invalid("관벽 단면적 오류")
    end
    return (;outer,perimeter,area=area-g.area)
end

# 유체의 모든 경계 절점에서 대응하는 외벽까지 선을 잇는다.
function wall_strip(mesh,g,offset,layers)
    n = length(g.poly)
    nf = length(mesh.points)
    nw = length(mesh.wall)
    if nw*layers>5000 || nf+nw*layers>10000
        invalid("벽 절점 5000개 또는 열 절점 10000개 상한 초과")
    end
    successor = Dict(i=>j for (i,j) in mesh.wall)
    ring = Int[]
    endpoints = ProfilePoint[]
    for i in 1:n
        j = mod1(i+1,n)
        d = g.poly[j].-g.poly[i]
        index = i
        while index!=j
            if length(ring)>=nw
                invalid("내벽 외곽 순서가 올바르지 않습니다")
            end
            fraction = dot(mesh.points[index].-g.poly[i],d)/dot(d,d)
            push!(ring,index)
            push!(endpoints,offset.outer[i].+fraction.*(offset.outer[j].-offset.outer[i]))
            index = successor[index]
        end
    end
    if length(ring)!=nw || !allunique(ring)
        invalid("벽 경계 절점 수 오류")
    end
    points = copy(mesh.points)
    wallcells = ProfileFace[]
    node(i,l) = l==0 ? ring[i] : nf+(l-1)*nw+i
    for l in 1:layers
        for i in 1:nw
            p = mesh.points[ring[i]]
            push!(points,p.+(l/layers).*(endpoints[i].-p))
        end
        for i in 1:nw
            j = mod1(i+1,nw)
            a,b,c,d = node(i,l-1),node(i,l),node(j,l),node(j,l-1)
            if norm(points[c].-points[a])<=norm(points[d].-points[b])
                push!(wallcells,(a,b,c),(a,c,d))
            else
                push!(wallcells,(a,b,d),(b,c,d))
            end
        end
    end
    exterior = [(node(i,layers),node(mod1(i+1,nw),layers)) for i in 1:nw]
    return (;points,ring,wallcells,exterior,nf,layers)
end

function wall_matrices(strip,offset,body)
    size = length(strip.points)
    rows,cols,vals = Int[],Int[],Float64[]
    area = 0.
    for tri in strip.wallcells
        weight,grad = profile_gradient(strip.points,tri)
        area += weight
        for i in 1:3, j in 1:3
            push!(rows,tri[i])
            push!(cols,tri[j])
            push!(vals,body.conductivity*weight*dot(grad[i],grad[j]))
        end
    end
    solid = sparse(rows,cols,vals,size,size)
    outer = zeros(size)
    empty!(rows)
    empty!(cols)
    empty!(vals)
    for edge in strip.exterior
        a,b = edge
        width = norm(strip.points[b].-strip.points[a])
        outer[a] += width/2
        outer[b] += width/2
        for i in edge, j in edge
            push!(rows,i)
            push!(cols,j)
            push!(vals,body.film*width*(i==j ? 2 : 1)/6)
        end
    end
    if max(abs(sum(outer)/offset.perimeter-1),abs(area/offset.area-1))>1e-9
        invalid("외벽 길이 또는 고체 단면적 보존 실패")
    end
    film = sparse(rows,cols,vals,size,size)
    return (;solid,outer,film)
end
