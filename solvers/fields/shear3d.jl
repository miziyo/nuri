# 직선 벽 위 이차 요소의 법선 미분은 선형이다. 중점에서 각 변을 정확히 적분한다.
function reflex_vertices(g)
    n = length(g.poly)
    return [i for i in 1:n if orient(g.poly[mod1(i-1,n)],g.poly[i],g.poly[mod1(i+1,n)]) < -g.tol*g.diameter]
end

# 오목 꼭짓점에서 뻗는 변만 이등분한다. 맞은편 변은 유지해 매달린 점이 없다.
function shear_grade(mesh::ProfileMesh,corner)
    points = copy(mesh.points)
    cells = ProfileFace[]
    wall = Tuple{Int,Int}[]
    cache = Dict{Int,Int}()
    function half(j)
        get!(cache,j) do
            push!(points,(points[corner].+points[j])./2)
            length(points)
        end
    end
    for t in mesh.cells
        index = findfirst(==(corner),t)
        if isnothing(index)
            push!(cells,t)
            continue
        end
        i = t[mod1(index+1,3)]
        j = t[mod1(index+2,3)]
        a,b = half(i),half(j)
        push!(cells,(corner,a,b))
        if norm(points[a].-points[j])<norm(points[b].-points[i])
            push!(cells,(a,i,j),(a,j,b))
        else
            push!(cells,(a,i,b),(i,j,b))
        end
    end
    for (i,j) in mesh.wall
        if i==corner || j==corner
            m = half(i==corner ? j : i)
            push!(wall,(i,m),(m,j))
        else
            push!(wall,(i,j))
        end
    end
    return ProfileMesh(points,cells,wall)
end

function graded_section(mesh,corners,depth)
    if length(corners)>8
        invalid("재진입점이 8개를 넘습니다. 단면을 단순화하세요")
    end
    for _ in 1:depth, i in corners
        mesh = shear_grade(mesh,i)
        if length(mesh.cells)>8192
            invalid("세분 격자 예산 8192개 초과")
        end
    end
    return mesh
end

const SHEAR_GAUSS = ((.5,.5,0.),(0.,.5,.5),(.5,0.,.5))
function quadratic_gradient(grad,l)
    vertex(i) = (4l[i]-1).*grad[i]
    edge(i,j) = 4 .* (l[i].*grad[j].+l[j].*grad[i])
    return (vertex(1),vertex(2),vertex(3),edge(1,2),edge(2,3),edge(3,1))
end

function shear_system(mesh)
    fine = profile_refine(mesh)
    count = length(fine.points)
    if count>18000
        invalid("이차 절점 18000개 초과")
    end
    load = zeros(count)
    fixed = falses(count)
    for (i,j) in fine.wall
        fixed[i] = fixed[j] = true
    end
    rows,cols,vals = Int[],Int[],Float64[]
    elements = NTuple{6,Int}[]
    for (id,tri) in pairs(mesh.cells)
        # 기존 세분 함수의 네 번째 삼각형이 세 변의 중점이다.
        nodes = (tri...,fine.cells[4id]...)
        push!(elements,nodes)
        area,basis = profile_gradient(mesh.points,tri)
        for i in 4:6
            load[nodes[i]] += area/3
        end
        grads = map(l->quadratic_gradient(basis,l),SHEAR_GAUSS)
        for i in 1:6, j in 1:6
            push!(rows,nodes[i])
            push!(cols,nodes[j])
            push!(vals,area/3*sum(dot(v[i],v[j]) for v in grads))
        end
    end
    matrix = sparse(rows,cols,vals,count,count)
    dropzeros!(matrix)
    w,reaction,residual,stats = duct_linear(matrix,load,fixed,1.,1e-10,500)
    return (;w,reaction,residual,stats,fixed,load,elements,points=fine.points)
end

# 전달받은 속도와 동적 점도, 기하량으로 벽력을 구한다.
function direct_traction(mesh,elements,u,mu)
    boundary = Set(mesh.wall)
    shear = Dict{Tuple{Int,Int},Float64}()
    diss = 0.
    for nodes in elements
        tri = (nodes[1],nodes[2],nodes[3])
        area,basis = profile_gradient(mesh.points,tri)
        edges = profile_edges(tri)
        for k in 1:3
            gradients = quadratic_gradient(basis,SHEAR_GAUSS[k])
            gu = ntuple(d->sum(u[nodes[i]]*gradients[i][d] for i in 1:6),2)
            diss += mu*area/3*dot(gu,gu)
            if edges[k] in boundary
                a,b = edges[k]
                dx,dy = mesh.points[b].-mesh.points[a]
                shear[edges[k]] = mu*(gu[1]*dy-gu[2]*dx)/hypot(dx,dy)
            end
        end
    end
    return [shear[e] for e in mesh.wall],diss
end

# 재진입점의 첫 변 평균은 국소 점값이 아니다.
function corner_diagnostics(mesh,corners,tau,lengths)
    width = Inf
    peak = 0.
    for c in corners
        for (m,(i,j)) in pairs(mesh.wall)
            if c==i || c==j
                width = min(width,lengths[m])
                peak = max(peak,abs(tau[m]))
            end
        end
    end
    return isempty(corners) ? 0. : width,peak
end

function shear_level(mesh,g,f,corners)
    sys = shear_system(mesh)
    conductance = dot(sys.load,sys.w)/(g.L*f.mu)
    dp = f.pressure ? f.value : f.value/conductance
    u = (dp/(f.mu*g.L)).*sys.w
    q = dot(sys.load,u)
    re = abs(q)*g.diameter*f.rho/(g.area*f.mu)
    if !(0<re<=1800) || !(isfinite(dp*q) && dp*q>0)
        invalid("압력 구동 또는 층류 범위 오류. 0 < Re ≤ 1800을 확인하세요")
    end
    shear,diss = direct_traction(mesh,sys.elements,u,f.mu)
    lengths = [norm(mesh.points[i].-mesh.points[j]) for (i,j) in mesh.wall]
    direct = g.L*dot(shear,lengths)
    reactions = dp.*sys.reaction
    wall = sum(reactions[sys.fixed])
    pressure = dp*g.area
    balance = abs(wall+pressure)/abs(pressure)
    energy = abs(dp*q-diss*g.L)/(dp*q)
    if maximum((balance,energy,abs(sum(sys.load)/g.area-1),abs(q/(conductance*dp)-1)))>1e-8
        invalid("전단 해의 면적·유량·반력 또는 일 수지 실패")
    end
    width,peak = corner_diagnostics(mesh,corners,shear,lengths)
    row = Dict{String,Any}("cells"=>length(mesh.cells),"nodes"=>length(u),
        "conductance_m3_s_Pa"=>conductance,"pressure_drop_Pa"=>dp,"flow_m3_s"=>q,"Re"=>re,
        "pressure_force_N"=>pressure,"direct_N"=>direct,"direct_relative"=>abs(direct+pressure)/abs(pressure),
        "reaction_N"=>wall,"reaction_relative"=>balance,"power_W"=>dp*q,"dissipation_W"=>diss*g.L,
        "energy_relative"=>energy,"wall_slip_m_s"=>maximum(abs,u[sys.fixed]),
        "first_edge_m"=>width,"corner_first_abs_Pa"=>peak,"peak_edge_abs_Pa"=>maximum(abs,shear),
        "iterations"=>sys.stats.iterations,"linear_relative"=>sys.residual)
    return (;row,mesh,sys,shear,lengths,reactions,u)
end

"""
    solve_shear3d(path,input)

단면에서 −μΔu = Δp/L을 이차 요소로 풀고 벽의 μ∂u/∂n을 직접 적분한다.
"""
function solve_shear3d(path,input)
    allowed(input,("model","units","cad","fluid","thermal"))
    if get(input,"model","")!="shear_stl" || get(input,"units","")!="SI"
        invalid("model=shear_stl 및 units=SI가 필요합니다")
    end
    return solve_section3d(path,input,nothing)
end

function solve_section3d(path,input,cht)
    f = profile_conditions(get(input,"fluid",nothing))
    cad = get(input,"cad",nothing)
    if !(cad isa AbstractDict) || !(get(cad,"stl",nothing) isa String) || !endswith(lowercase(cad["stl"]),".stl")
        invalid("[cad]의 유체 STL 경로를 확인하세요")
    end
    file = normpath(joinpath(dirname(abspath(path)),cad["stl"]))
    g = profile_geometry(file,cad)
    corners = reflex_vertices(g)
    heat = isnothing(cht) && haskey(input,"thermal") ? graetz_input(input["thermal"],f) : nothing
    offset = isnothing(cht) ? nothing : wall_offset(g,cht.body)
    mesh = profile_initial(g)
    levels = Dict{String,Any}[]
    final = thermal = nothing
    for i in 1:3
        if i>1
            mesh = profile_refine(mesh)
        end
        # 270°에서 첫 모드는 r^(2/3)이다. 바깥 h를 반으로 줄일 때
        # 꼭짓점 주변 h는 1/8로 줄여 첫 변의 적분 규모를 1/4로 만든다.
        depth = isempty(corners) ? 0 : 2i
        mesh = graded_section(mesh,corners,2)
        final = shear_level(mesh,g,f,corners)
        final.row["depth"] = depth
        if !isnothing(cht)
            thermal = wall_temperature(final,g,f,cht,offset,2^i,24*2^(i-1))
            final.row["thermal"] = thermal.row
        elseif !isnothing(heat)
            thermal = graetz(final,g,f,heat,24*2^(i-1))
            final.row["thermal"] = thermal.row
        end
        push!(levels,final.row)
    end
    changes = abs.(diff([r["conductance_m3_s_Pa"] for r in levels]))./final.row["conductance_m3_s_Pa"]
    stable = changes[2]<=.015 && changes[2]<=max(changes[1],1.e-9)
    errors = [r["direct_relative"] for r in levels]
    shear_ok = errors[3]<.01 && errors[3]<=max(errors[2],1.e-9)
    heat_ok = isnothing(cht) ? (isnothing(heat) || graetz_stable(levels)) : wall_stable(levels)
    ok = stable && shear_ok && heat_ok
    checks = Dict{String,Any}("input"=>input,"source"=>basename(path),"levels"=>levels,"conductance_stable"=>stable,
        "direct_stable"=>shear_ok,"thermal_stable"=>heat_ok,"local_certified"=>false,
        "state"=>ok ? "integrals_stable" : "refinement_required","relative_changes"=>changes,
        "geometry"=>Dict("reflex_nodes"=>corners,"origin_m"=>g.origin,"axis"=>g.axis,"ex"=>g.ex,"ey"=>g.ey,
            "flow_direction"=>sign(f.value)*g.axis,"length_m"=>g.L,"perimeter_m"=>g.perimeter,
            "area_m2"=>g.area,"hydraulic_diameter_m"=>g.diameter))
    if !isnothing(cht)
        # 기존 수지와 격자 판정에는 외삽값을 사용하지 않는다.
        checks["gradient_extrapolation"] = wall_gradient_estimates(levels)
    end
    return (;checks,final,thermal,ok,g,f)
end
