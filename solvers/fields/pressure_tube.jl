# 동심 관 1/4 영역만 다룬다. 하중이나 구속을 형상으로부터 추정하지 않는다.
function tube_boundaries(params)
    supports = get(params,"fixed",[])
    required = Dict("x_min"=>"x","y_min"=>"y","z_min"=>"z")
    if !(supports isa AbstractVector)
        invalid("fixed 목록 필요")
    end
    for row in supports
        allowed(row,("face","components"))
        face = get(row,"face","")
        if !haskey(required,face) || get(row,"components",[]) != [required[face]]
            invalid("중복 또는 과구속입니다. 두 대칭면과 바닥은 법선 성분만 구속하세요")
        end
        delete!(required,face)
    end
    if !isempty(required)
        invalid("강체 운동 방지에 필요한 구속 누락")
    end
    loads = get(params,"load",[])
    if !(loads isa AbstractVector)
        invalid("load 목록 필요")
    end
    values = Dict{String,Float64}()
    for row in loads
        if !(row isa AbstractDict)
            invalid("load 표 필요")
        end
        side = get(row,"surface","")
        if side ∉ ("inner","outer","z_max") || haskey(values,side)
            invalid("하중면 이름 또는 중복")
        end
        key = side=="z_max" ? "traction_z" : "pressure"
        allowed(row,("surface",key))
        v = number(row,key)
        if side!="z_max" && v<0
            invalid("압력은 음수일 수 없습니다")
        end
        values[side]=v
    end
    if length(values)!=3
        invalid("내압, 외압, 위 단면 축방향 표면력을 0까지 명시하세요")
    end
    values
end

function tube_probes(params,spec)
    rows = get(params,"probe",[])
    if !(rows isa AbstractVector) || length(rows) ∉ 1:32
        invalid("내부 관측점 1~32개 필요")
    end
    names = Set{String}()
    for row in rows
        allowed(row,("name","radius","angle_deg","height"))
        name = get(row,"name","")
        if !(name isa String) || isempty(strip(name)) || name in names
            invalid("관측점 이름 누락 또는 중복")
        end
        push!(names,name)
        radius,angle,height = number(row,"radius"),number(row,"angle_deg"),number(row,"height")
        if radius<=spec.inner || radius>=spec.outer || angle<=0 || angle>=90 || height<=0 || height>=2*spec.half
            invalid("관측점은 구멍과 경계를 제외한 1/4 관 내부여야 합니다")
        end
    end
    rows
end

function tube_mesh!(plan,log,mesh,spec)
    allowed(mesh,("element_size",))
    a,b,L = spec.inner,spec.outer,2*spec.half
    aligned(x) = isfinite(x) && abs(round(x)-x)<1e-10
    step = NuriCore.decide_setting!(log,mesh,"element_size";name="mesh.element_size") do
        n = findfirst(1:plan["max_cells"]) do i
            h = b/i
            i>=6 && (b-a)/h>=3-1e-10 && L/h>=2-1e-10 && aligned(a/h) && aligned(L/h)
        end
        if isnothing(n)
            invalid("예산 안에서 내외경과 높이에 맞는 격자가 없습니다")
        end
        (b/n,"외반경 6칸, 벽 3칸, 높이 2칸 이상이며 두 반경과 높이를 정수 칸으로 분할")
    end
    mesh["element_size"]=step
    h = positive(mesh,"element_size")
    if !all(aligned,(a/h,b/h,L/h)) || round(a/h)<1 || round((b-a)/h)<2 || round(L/h)<2
        invalid("두 반경과 길이는 정수 칸, 관벽과 높이는 두 칸 이상 필요")
    end
    dims = round.((b/h,b/h,L/h))
    cell_budget!(plan,dims)
    dims = Int.(dims)
    dofs = 3prod(2 .* dims .+ 1)
    if dofs>12000
        invalid("구조 자유도 상한 12000 초과")
    end
    plan["dof_bound"]=dofs
    plan["grid_m"]=h
    h,dims
end

function prepare_pressure_tube(model,params,options)
    allowed(params,("geometry","material","analysis","load","fixed","mesh","probe","body"))
    allowed(get(params,"geometry",Dict()),("shapes",))
    parts = get(get(params,"geometry",Dict()),"shapes",[])
    if !(parts isa AbstractVector) || length(parts)!=2 || !all(row->row isa AbstractDict,parts)
        invalid("두 원통의 형상 표가 필요합니다")
    end
    spec = surface_geometry(params)
    if spec.kind!="tube"
        invalid("동심 원통의 관통 차집합만 지원합니다")
    end
    loads = tube_boundaries(params)
    probes = tube_probes(params,spec)
    mat = get(params,"material",Dict())
    allowed(mat,("youngs_modulus","poisson_ratio","density"))
    E,nu = positive(mat,"youngs_modulus"),number(mat,"poisson_ratio")
    if nu<=-0.9 || nu>0.45
        invalid("이 관 경로의 포아송비 범위는 -0.9 초과 0.45 이하입니다")
    end
    density = haskey(mat,"density") ? positive(mat,"density") : 0.0
    gravity = zeros(3)
    if haskey(params,"body")
        body = params["body"]
        allowed(body,("gravity",))
        gravity = vector3(get(body,"gravity",nothing),"gravity")
        if !iszero(gravity[1]) || !iszero(gravity[2]) || density<=0
            invalid("대칭관 중력은 축 방향만 가능하며 밀도가 필요합니다")
        end
    end
    if all(iszero,values(loads)) && iszero(gravity[3])
        invalid("모든 외력이 0입니다")
    end
    material = Solid.LinearElastic(E,nu;density_kg_m3=density)
    analysis = get(params,"analysis",Dict())
    allowed(analysis,("geometric_nonlinearity","nonlinearity_tolerance","residual_tolerance"))
    mode = get(analysis,"geometric_nonlinearity","auto")
    if mode ∉ ("off","auto")
        invalid("변형에 따라 바뀌는 압력과 큰 변형은 지원하지 않습니다")
    end
    tol = haskey(analysis,"nonlinearity_tolerance") ? positive(analysis,"nonlinearity_tolerance") : 0.01
    rtol = haskey(analysis,"residual_tolerance") ? positive(analysis,"residual_tolerance") : 1e-8
    if tol>0.01 || rtol>1e-8
        invalid("선형성 또는 평형 기준을 완화할 수 없습니다")
    end
    cap = AUTO_LIMIT[model.solver]
    limit = get(options,"max_cells",cap)
    if !(limit isa Integer) || limit isa Bool || limit ∉ 1:cap
        invalid("max_cells 범위 1~$cap")
    end
    plan = Dict{String,Any}("case"=>model.name,"solver"=>model.solver,"max_cells"=>limit,
        "method"=>"1/4 대칭관 Q2 선형 탄성","units"=>"SI","unit_detail"=>"m, Pa, kg/m³, m/s², N, N·m",
        "method_reason"=>"원래 원통면에서 압력을 적분하고 작은 변형 가정을 검사합니다. 좌굴은 평가하지 않습니다.",
        "loads_Pa"=>loads,"gravity_m_s2"=>gravity,"material"=>mat,"fixed"=>params["fixed"],
        "probe"=>probes,"defeaturing"=>"off","geometric_nonlinearity"=>mode,
        "nonlinearity_threshold"=>tol,"residual_tolerance"=>rtol,
        "radii_m"=>[spec.inner,spec.outer],"length_m"=>2*spec.half,"center_m"=>collect(spec.center))
    log = NuriCore.DecisionLog()
    h,dims = tube_mesh!(plan,log,get(params,"mesh",Dict{String,Any}()),spec)
    if maximum(abs,spec.center)*eps(Float64)>1e-10*h
        invalid("격자에 비해 좌표가 너무 큽니다. 중심을 원점 가까이 옮기세요")
    end
    plan["settings"]=settings_trace(log)
    tube = (;spec,material,gravity,loads,probes,h,dims,tol,rtol,mode)
    (;model,plan,log,tube)
end

# 원호가 격자선을 지나는 곳에서 분할한다. 각 구간의 가상일 ∫ Nᵀ(-p n) R dθ dz를
# 체적 강성에 쓰인 같은 Q2 자유도에 조립한다. 내벽의 재료 바깥 법선은 -eᵣ이다.
function tube_pressure(locator,radius,radial_pa)
    problem = locator.problem
    mesh = problem.mesh
    h = mesh.element_size_m
    f = zeros(length(problem.external_force))
    cuts = [0.0,π/2]
    for i in 1:round(Int,radius/h)-1
        push!(cuts,acos(i*h/radius),asin(i*h/radius))
    end
    sort!(cuts)
    ξ,w = Solid.gauss_legendre(3)
    for (lo,hi) in zip(cuts,cuts[2:end])
        if hi-lo<=1e-13
            continue
        end
        parts = ceil(Int,(hi-lo)/(π/32))
        span = (hi-lo)/parts
        for segment in 0:parts-1, q in eachindex(ξ)
            angle = lo + (segment+(1+ξ[q])/2)*span
            s,c = sincos(angle)
            x,y = radius*c/h,radius*s/h
            i,j = floor(Int,x),floor(Int,y)
            for k in 0:mesh.dims[3]-1
                e = Solid.element_number(mesh.dims,i,j,k)
                pos = get(locator.position_of,e,0)
                if pos<=0
                    invalid("곡면을 덮지 못한 격자입니다. 요소 크기를 변경하세요")
                end
                dofs = problem.element_dofs[pos]
                for z in eachindex(ξ)
                    N,_ = Solid.q2_shape(2*(x-i)-1,2*(y-j)-1,ξ[z],h)
                    weight = radial_pa*radius*span*h*w[q]*w[z]/4
                    for a in eachindex(N)
                        f[dofs[3a-2]] += weight*N[a]*c
                        f[dofs[3a-1]] += weight*N[a]*s
                    end
                end
            end
        end
    end
    f
end

# 원호로 잘린 열을 축 방향으로 압출한다. 바깥쪽 좌표를 종속변수로 골라
# 접선 부근의 제곱근 특이성을 피한다. 체적과 끝면에 동일한 단면 적분을 쓴다.
function tube_section(i,j,t)
    h = t.h
    left,bottom = min(i,j)*h,max(i,j)*h
    right,upper = left+h,bottom+h
    a,b = t.spec.inner,t.spec.outer
    cuts = [left,right]
    for radius in (a,b), y in (bottom,upper)
        crossing = sqrt(max(0.0,radius^2-y^2))
        if left<crossing<right
            push!(cuts,crossing)
        end
    end
    sort!(cuts)
    nodes = Solid.FITTING_NODES
    low,high = (322-13sqrt(70))/900,(322+13sqrt(70))/900
    weights = (low,high,128/225,high,low)
    points = Tuple{Float64,Float64,Float64,Bool}[]
    for (lo,hi) in zip(cuts,cuts[2:end])
        if hi-lo<1e-13*h
            continue
        end
        for q in eachindex(nodes)
            x = lo + (hi-lo)*(1+nodes[q])/2
            inner = clamp(sqrt(max(0.,a^2-x^2)),bottom,upper)
            outer = clamp(sqrt(max(0.,b^2-x^2)),bottom,upper)
            for (lower,top,inside) in ((bottom,inner,false),(inner,outer,true),(outer,upper,false))
                if top<=lower
                    continue
                end
                for v in eachindex(nodes)
                    y = lower + (top-lower)*(1+nodes[v])/2
                    area = weights[q]*weights[v]*(hi-lo)*(top-lower)/4
                    xi,eta = 2*(x-left)/h-1,2*(y-bottom)/h-1
                    if i>j
                        xi,eta = eta,xi
                    end
                    if i==j && (sqrt(2)*left<a || sqrt(2)*right>b)
                        # 대각선의 잘린 단면은 x, y를 바꿔도 같다.
                        # 두 적분 순서에 각각 반씩 배분해 대칭성을 보존한다.
                        push!(points,(xi,eta,area/2,inside))
                        push!(points,(eta,xi,area/2,inside))
                    else
                        push!(points,(xi,eta,area,inside))
                    end
                end
            end
        end
    end
    rule = Solid.ElementQuadrature()
    for (xi,eta,area,inside) in points, z in eachindex(nodes)
        volume = area*h*weights[z]/2
        # 가상 영역은 강성 안정화에만 사용한다. 질량과 하중에서 제외한다.
        Solid.add_point!(rule,(xi,eta,nodes[z]),inside ? volume : 1e-6*volume,inside,h)
    end
    rule,points
end

function tube_volume!(problem,t)
    mesh = problem.mesh
    body = zeros(length(problem.external_force))
    top = zeros(length(body))
    cache = Dict{Tuple{Int,Int},Tuple{Solid.ElementQuadrature,Vector{Tuple{Float64,Float64,Float64,Bool}}}}()
    for (position,element) in enumerate(mesh.active_elements)
        i,j,k = Solid.element_indices(mesh,element)
        rule,points = get!(cache,(i,j)) do
            tube_section(i,j,t)
        end
        problem.rules[position] = rule
        dofs = problem.element_dofs[position]
        if t.gravity[3]!=0
            for q in eachindex(rule.weights_m3)
                if rule.is_physical[q]
                    weight = t.material.density_kg_m3*t.gravity[3]*rule.weights_m3[q]
                    for a in eachindex(rule.shape_values[q])
                        body[dofs[3a]] += weight*rule.shape_values[q][a]
                    end
                end
            end
        end
        if k==mesh.dims[3]-1 && t.loads["z_max"]!=0
            for (xi,eta,area,inside) in points
                if inside
                    N,_ = Solid.q2_shape(xi,eta,1.,t.h)
                    for a in eachindex(N)
                        top[dofs[3a]] += t.loads["z_max"]*area*N[a]
                    end
                end
            end
        end
    end
    body,top
end

function tube_problem(t)
    g = t.spec
    x,y,z = g.center
    b,L = g.outer,2*g.half
    origin = (x,y,z-g.half)
    shape = Geo.ShapeIntersection(g.shape,Geo.Box((x+b,y+b,z),(2b,2b,2L)))
    mesh = Solid.solid_mesh(shape,t.h;origin)
    if mesh.dims!=t.dims
        invalid("격자 범위가 계획과 다릅니다")
    end
    face(name) = Solid.face_quadrature(mesh,Solid.bounding_face(shape,name);subdivisions=3,max_depth=4)
    supports = [Solid.FixedSupport(face(name),[axis],(0.,0.,0.))
        for (axis,name) in enumerate(("x_min","y_min","z_min"))]
    # 기존 강체 모드 검사와 벌칙 행렬을 쓰고, 첫 조립 전에 적분 규칙 전체를 교체한다.
    problem = Solid.SolidProblem(mesh,t.material;supports,subdivision_depth=0)
    locator = Solid.FieldLocator(problem)
    body,top = tube_volume!(problem,t)
    inner = tube_pressure(locator,g.inner,t.loads["inner"])
    outer = tube_pressure(locator,b,-t.loads["outer"])
    problem.external_force .+= inner .+ outer .+ top .+ body
    force_norm = norm(problem.external_force)
    if !isfinite(force_norm) || iszero(force_norm)
        invalid("외력 수치 범위")
    end
    problem,locator,Dict("inner"=>inner,"outer"=>outer,"z_max"=>top,"body"=>body)
end

function tube_reading(row,locator,u)
    s,c = sincosd(row["angle_deg"])
    er,et = [c,s,0.],[-s,c,0.]
    position = collect(locator.problem.mesh.origin) + row["radius"]*er + [0.,0.,row["height"]]
    field = Solid.field_at(locator,u,Tuple(position))
    if isnothing(field)
        invalid("관측점을 포함한 요소가 없습니다")
    end
    v,grad = field
    stress = Solid.linear_stress(locator.problem.material,grad)
    if !all(isfinite,v) || !all(isfinite,stress)
        invalid("관측값 수치 오류")
    end
    Dict{String,Any}("name"=>row["name"],"point_m"=>position,
        "radial_Pa"=>dot(er,stress*er),"hoop_Pa"=>dot(et,stress*et),
        "axial_Pa"=>stress[3,3],"shear_rt_Pa"=>dot(et,stress*er),
        "ur_m"=>dot(er,v),"ut_m"=>dot(et,v),"uz_m"=>v[3])
end

function tube_balance(problem,u,forces)
    xyz = Solid.node_coordinates(problem.mesh)
    origin = collect(problem.mesh.origin)
    forces["reaction"] = problem.penalty_force - problem.penalty_stiffness*u
    forces["external"] = problem.external_force
    rows = Dict{String,Any}()
    for (key,f) in forces
        M = zeros(3)
        for i in axes(xyz,1)
            M .+= cross(xyz[i,:]-origin,f[3i-2:3i])
        end
        F = [sum(@view f[j:3:end]) for j in 1:3]
        if !all(isfinite,M) || !all(isfinite,F)
            invalid("합력 또는 모멘트 수치 오류")
        end
        rows[key]=Dict("force_N"=>F,"moment_Nm"=>M)
    end
    rows
end

function solve_pressure_tube(prepared)
    t,log = prepared.tube,prepared.log
    problem,locator,forces = tube_problem(t)
    linear,factor = Solid.solve_linear(problem)
    if Solid.negative_pivot_count(factor)!=0
        invalid("선형 강성의 음의 피벗")
    end
    _,internal = Solid.assemble_system(problem,linear.u,false)
    residual = norm(internal-problem.external_force)/norm(problem.external_force)
    if !isfinite(residual) || residual>t.rtol
        invalid("평형 잔차 $residual 초과, 수렴 실패")
    end
    assessment = Solid.assess_geometric_nonlinearity(linear;tolerance=t.tol)
    if assessment.needed || !isfinite(assessment.estimate) || !isfinite(assessment.max_strain) ||
        !isfinite(assessment.max_rotation_rad) || assessment.max_strain>0.01 || assessment.max_rotation_rad>0.01
        invalid("작은 변형 또는 접선 안정성 검사 실패. 추종 압력 미지원. η=$(assessment.estimate), 변형률=$(assessment.max_strain), 회전(rad)=$(assessment.max_rotation_rad)")
    end
    push!(log,NuriCore.SettingDecision("analysis.geometric_nonlinearity","off",
        t.mode=="auto" ? :auto : :user,assessment.reason;estimate=assessment.estimate))
    result = Solid.StaticResult(linear,linear,assessment,nothing,log)
    checks = solver_checks(result)
    delete!(checks,"max_displacement_m") # 가상 영역까지 포함한 최댓값을 물리량으로 제시하지 않는다.
    rows = tube_balance(problem,linear.u,forces)
    checks["balance"]=rows
    checks["grid_m"]=t.h
    checks["active_dofs"]=Solid.dof_count(problem)
    checks["moment_origin_m"]=collect(problem.mesh.origin)
    checks["net_moment_Nm"]=rows["external"]["moment_Nm"]+rows["reaction"]["moment_Nm"]
    force_scale = sum(norm(rows[key]["force_N"]) for key in ("inner","outer","body","z_max"))
    moment_scale = force_scale*max(t.spec.outer,2*t.spec.half)
    if norm(checks["net_force_N"])>1e-8*force_scale || norm(checks["net_moment_Nm"])>1e-8*moment_scale
        invalid("외력과 반력의 합력 또는 모멘트 수지 실패")
    end
    checks["relative_residual"]=residual
    checks["correction_ratio"]=assessment.estimate
    checks["max_strain"]=assessment.max_strain
    checks["max_rotation_rad"]=assessment.max_rotation_rad
    checks["settings"]=settings_trace(log)
    checks["tube_probes"]=[tube_reading(row,locator,linear.u) for row in t.probes]
    checks["state"]="linear_equilibrium"
    checks["scope"]="원형 관 1/4, 기준 형상 압력, 내부점 응력. 구속부 최대응력과 좌굴 안전성은 평가하지 않습니다."
    (;result,checks,plan=prepared.plan)
end
