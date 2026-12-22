# P1 삼각형에서 -Δw = 1, 벽에서 w = 0. 실제 u = Δp w/(μ L).
function profile_gradient(points,t)
    p,q,r = map(i->points[i],t)
    twice = orient(p,q,r)
    if twice<=0
        invalid("양의 넓이를 가진 삼각형만 가능합니다")
    end
    basis(a,b) = ((a[2]-b[2])/twice,(b[1]-a[1])/twice)
    return twice/2,(basis(q,r),basis(r,p),basis(p,q))
end

function profile_system(mesh::ProfileMesh)
    count = length(mesh.points)
    weights = zeros(count)
    fixed = falses(count)
    for (i,j) in mesh.wall
        fixed[i] = fixed[j] = true
    end
    rows,cols,entries = Int[],Int[],Float64[]
    for tri in mesh.cells
        area,grad = profile_gradient(mesh.points,tri)
        for i in 1:3
            weights[tri[i]] += area/3
            for j in 1:3
                push!(rows,tri[i])
                push!(cols,tri[j])
                push!(entries,area*dot(grad[i],grad[j]))
            end
        end
    end
    matrix = sparse(rows,cols,entries,count,count)
    w,reaction,residual,stats = duct_linear(matrix,weights,fixed,1.,1e-10,500)
    if minimum(w)<-1e-10maximum(w) || maximum(w)<=0
        invalid("단면 내부에 비물리적인 역방향 값이 있습니다")
    end
    return (;w,reaction,residual,stats,fixed,weights)
end

function profile_level(mesh,g,f)
    sys = profile_system(mesh)
    conductance = dot(sys.weights,sys.w)/(f.mu*g.L)
    dp = f.pressure ? f.value : f.value/conductance
    factor = dp/(g.L*f.mu)
    u = factor.*sys.w
    reaction = (dp/g.L).*sys.reaction
    # 경계 반력과 독립인 요소별 소산 및 벽 기울기 적분.
    dissipation = flux = kinetic = 0.
    center = nothing
    normal_shear = Dict{Tuple{Int,Int},Float64}()
    for tri in mesh.cells
        area,grad = profile_gradient(mesh.points,tri)
        vel = map(i->u[i],tri)
        gu = ntuple(d->sum(vel[i]*grad[i][d] for i in 1:3),2)
        dissipation += f.mu*g.L*area*dot(gu,gu)
        for (a,b,weight) in Heat.TRIANGLE_RULE, i in 1:3
            speed = b*sum(vel)+(a-b)*vel[i]
            flux += area*weight*speed
            kinetic += area*weight*speed^3
        end
        for (i,j) in profile_edges(tri)
            if sys.fixed[i] && sys.fixed[j]
                dx,dy = mesh.points[j].-mesh.points[i]
                normal_shear[(i,j)] = f.mu*dot(gu,(dy,-dx))/hypot(dx,dy)
            end
        end
        p,q,r = map(i->mesh.points[i],tri)
        bary = (profile_cross(q,r),profile_cross(r,p),profile_cross(p,q))./(2area)
        if minimum(bary)>=-1e-10
            center = dot(bary,vel)
        end
    end
    shear = [normal_shear[e] for e in mesh.wall]
    rawforce = g.L*sum(shear[m]*norm(mesh.points[j].-mesh.points[i]) for (m,(i,j)) in pairs(mesh.wall))
    force = sum(reaction[sys.fixed])*g.L
    work = dp*flux
    mean = flux/g.area
    reynolds = abs(mean)*g.diameter*f.rho/f.mu
    error_energy = abs(work-dissipation)/work
    error_force = abs(force+dp*g.area)/abs(dp*g.area)
    if !(0<reynolds<=1800) || !isfinite(work) || work<=0 || !isfinite(kinetic/mean^3)
        invalid("유속·일률 범위 또는 Re=$reynolds 오류. 0 < Re ≤ 1800 범위로 조정하세요")
    end
    if maximum((error_energy,error_force,abs(sum(sys.weights)/g.area-1),abs(flux/(conductance*dp)-1)))>1e-8
        invalid("면적·유량·일 또는 힘 수지 실패")
    end
    row = Dict{String,Any}("cells"=>length(mesh.cells),"nodes"=>length(u),"iterations"=>sys.stats.iterations,
        "relative_residual"=>sys.residual,"flow_m3_s"=>flux,"mean_m_s"=>mean,"pressure_drop_Pa"=>dp,
        "conductance_m3_s_Pa"=>conductance,"Re"=>reynolds,"peak_abs_m_s"=>maximum(abs,u),
        "mass_flow_kg_s"=>f.rho*flux,"kinetic_factor"=>kinetic/(g.area*mean^3),
        "wall_force_N"=>force,"wall_mean_Pa"=>force/(g.L*g.perimeter),"gradient_wall_force_N"=>rawforce,
        "gradient_relative"=>abs(rawforce+dp*g.area)/abs(dp*g.area),"power_W"=>work,"dissipation_W"=>dissipation,
        "work_relative"=>error_energy,"force_relative"=>error_force,"pressure_force_N"=>dp*g.area,
        "wall_slip_m_s"=>maximum(abs,u[sys.fixed]),"has_centroid"=>!isnothing(center))
    if !isnothing(center)
        row["centroid_m_s"] = center
    end
    return (;row,mesh,u,reaction,shear,weights=sys.weights,fixed=sys.fixed)
end

function profile_conditions(fluid)
    allowed(fluid,("density_kg_m3","viscosity_Pa_s","pressure_drop_Pa","flow_m3_s","allow_reverse"))
    rho = positive(fluid,"density_kg_m3")
    mu = positive(fluid,"viscosity_Pa_s")
    pressure = haskey(fluid,"pressure_drop_Pa")
    if pressure==haskey(fluid,"flow_m3_s")
        invalid("압력차 pressure_drop_Pa 또는 유량 flow_m3_s 하나만 지정하세요")
    end
    value = number(fluid,pressure ? "pressure_drop_Pa" : "flow_m3_s")
    reverse_ok = get(fluid,"allow_reverse",false)
    if !(reverse_ok isa Bool) || value==0 || (value<0 && !reverse_ok)
        invalid("양의 구동을 사용하세요. 기준축 반대 방향이면 입구를 바꾸거나 allow_reverse=true와 음수를 쓰세요")
    end
    if !(1e-5<=rho<=1e5 && 1e-9<=mu<=1e4 && 1e-18<=abs(value)<=1e10)
        invalid("밀도·동적 점도·구동 수치 범위를 확인하세요")
    end
    return (;rho,mu,pressure,value)
end

"""
    solve_profile3d(path, input)

단일 압출 다각형 위의 -μ Δu = Δp/L을 풀어 Q = ∫u dA를 계산한다.
유량을 지정하면 같은 선형 관계로 압력차를 복원한다. 입력과 출력은 SI다.
"""
function solve_profile3d(path,input)
    allowed(input,("model","units","cad","fluid"))
    if get(input,"units","")!="SI" || get(input,"model","")!="profile_stl"
        invalid("model=profile_stl, units=SI 입력이 필요합니다")
    end
    f = profile_conditions(get(input,"fluid",nothing))
    cad = get(input,"cad",nothing)
    if !(cad isa AbstractDict) || !(get(cad,"stl",nothing) isa String) || !endswith(lowercase(cad["stl"]),".stl")
        invalid("[cad] stl 항목에 닫힌 유체 STL을 지정하세요")
    end
    file = normpath(joinpath(dirname(abspath(path)),cad["stl"]))
    g = profile_geometry(file,cad)
    mesh = profile_initial(g)
    levels = Dict{String,Any}[]
    final = profile_level(mesh,g,f)
    push!(levels,final.row)
    for stage in 2:3
        mesh = profile_refine(mesh)
        final = profile_level(mesh,g,f)
        push!(levels,final.row)
    end
    # 유량 고정일 때도 불변인 지정값 대신 단면 컨덕턴스 변화를 검사한다.
    conduct = [row["conductance_m3_s_Pa"] for row in levels]
    change = diff(conduct)./last(conduct)
    if minimum(change)<-1e-9
        invalid("중첩 격자의 단면 전도도 단조성 실패")
    end
    ok = change[2]<=0.015 && change[2]<=max(change[1],1e-9)
    actual = f.value>0 ? g.axis : -g.axis
    tip = g.origin+g.L*g.axis
    checks = Dict("source"=>basename(path),"input"=>input,"levels"=>levels,"local_certified"=>false,
        "state"=>ok ? "conductance_stable" : "refinement_required","relative_changes"=>change,
        "observed_order"=>log2(max(change[1],1e-15)/max(change[2],1e-15)),
        "geometry"=>Dict("area_m2"=>g.area,"perimeter_m"=>g.perimeter,"hydraulic_diameter_m"=>g.diameter,
            "reference_axis"=>g.axis,"ex"=>g.ex,"ey"=>g.ey,"origin_m"=>g.origin,"length_m"=>g.L,
            "flow_direction"=>actual,"inlet_centroid_m"=>f.value>0 ? g.origin : tip,
            "outlet_centroid_m"=>f.value>0 ? tip : g.origin,"plane_error_m"=>g.planar,"pair_error_m"=>g.mismatch,
            "tolerance_m"=>g.tol,"facets"=>g.facets,"binary"=>g.binary,"corners"=>length(g.poly)))
    return (;checks,g,f,final,ok)
end
