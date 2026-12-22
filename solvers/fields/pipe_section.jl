# 직선 원관과 동심 환상관의 완전발달 층류 전용 단면 해석.
# 유체 형상 전체를 입력받는다. 고체 장애물로 해석하는 외부 유동과 구분한다.
function duct_geometry(params)
    geometry = get(params,"geometry",Dict())
    allowed(geometry,("shapes",))
    parts = get(geometry,"shapes",[])
    if !(parts isa AbstractVector) || length(parts) ∉ (1,2)
        invalid("원통 하나 또는 동심 원통 두 개의 차집합이 필요합니다")
    end
    for row in parts
        allowed(row,("type","center","axis","radius","length","operation"))
        if get(row,"type","")!="cylinder"
            invalid("직선 원통만 지원합니다")
        end
        primitive_check(row;operation=true)
    end
    shape = Geo.shape_from_table(geometry)
    outer = Geo.primitive_from_table(first(parts))
    if outer.axis!=(0.,0.,1.)
        invalid("두 압력면에 수직인 +z 축 원통이 필요합니다")
    end
    inner_m = 0.0
    if length(parts)==2
        cavity = Geo.primitive_from_table(last(parts))
        if get(last(parts),"operation","")!="difference" || cavity.center!=outer.center ||
            cavity.axis!=outer.axis || cavity.half_length_m<=outer.half_length_m
            invalid("같은 축과 중심으로 끝을 관통하는 동심 차집합이 필요합니다")
        end
        inner_m = cavity.radius_m
    end
    outer_m = outer.radius_m
    length_m = 2*outer.half_length_m
    gap_m = outer_m-inner_m
    if gap_m<=0 || !isfinite(length_m*gap_m*outer_m) || length_m*gap_m*outer_m<=0
        invalid("반경, 간극 또는 길이 범위 오류")
    end
    center = outer.center
    if eps(max(maximum(abs,center),outer_m,length_m))>1e-9*min(gap_m,length_m)
        invalid("형상 척도에 비해 좌표 정밀도가 부족합니다")
    end
    # 매우 얇은 환상부는 상자 안의 균일한 표본으로 놓칠 수 있다.
    midpoint = (center[1]+inner_m+gap_m/2,center[2],center[3])
    if Geo.signed_distance(shape,midpoint)>=0
        invalid("유체 단면 내부를 확인할 수 없습니다")
    end
    (;shape,inner_m,outer_m,gap_m,length_m,center)
end

function duct_conditions(params,geom)
    flow = get(params,"flow",Dict())
    expected = Dict("mode"=>"steady","regime"=>"laminar","incompressible"=>true,"fully_developed"=>true)
    allowed(flow,keys(expected))
    for (key,value) in expected
        if !isequal(get(flow,key,nothing),value) || (value isa Bool && flow[key]!==true)
            invalid("단면 축약은 flow.$key = $value 명시가 필요합니다")
        end
    end
    fluid = get(params,"fluid",Dict())
    allowed(fluid,("density","viscosity"))
    density = positive(fluid,"density")
    nu = positive(fluid,"viscosity")
    Flow.check_flow_scales(params,nu,density)
    mu = density*nu
    boundary = get(params,"boundary",Dict())
    walls = geom.inner_m>0 ? ["outer","inner"] : ["outer"]
    allowed(boundary,["z_min","z_max",walls...])
    for wall in walls
        if get(boundary,wall,"")!="wall"
            invalid("$wall 에 정지 무미끄럼 벽이 필요합니다")
        end
    end
    function pressure_pa(key)
        face = get(boundary,key,Dict())
        allowed(face,("type","pressure"))
        if get(face,"type","")!="pressure"
            invalid("$key 단면 정압을 Pa 단위로 명시하세요")
        end
        number(face,"pressure")
    end
    lower_pa = pressure_pa("z_min")
    upper_pa = pressure_pa("z_max")
    delta_pa = lower_pa-upper_pa
    drive = delta_pa/geom.length_m
    if !isfinite(mu) || mu<=0 || !isfinite(drive) || (delta_pa!=0 && drive==0)
        invalid("점도 또는 압력 구배 수치 범위 오류")
    end
    (;density,nu,mu,lower_pa,upper_pa,delta_pa,drive)
end

function duct_integer(value,min_allowed,max_allowed,name)
    if !(value isa Integer) || value isa Bool || value<min_allowed || value>max_allowed
        invalid("$name 정수 범위 $min_allowed ~ $max_allowed")
    end
    Int(value)
end

function prepare_duct(model,params,options)
    allowed(options,("units","max_cells"))
    allowed(params,("flow","geometry","fluid","boundary","grid","linear"))
    geom = duct_geometry(params)
    fluid = duct_conditions(params,geom)
    cap = duct_integer(get(options,"max_cells",16384),1,16384,"max_cells")
    grid = get(params,"grid",Dict())
    allowed(grid,("radial_cells","azimuthal_cells"))
    log = NuriCore.DecisionLog()
    method = "완전발달 단면 축약, 극좌표 Q1 유한요소, IC(0)-PCG"
    reason = "일정한 원형 또는 동심 환형 단면, 축방향 두 정압과 정지 벽, 정상 비압축성 층류 및 완전발달 가정"
    push!(log,NuriCore.SettingDecision("flow.method",method,:auto,reason))
    radial = NuriCore.decide_setting!(log,grid,"radial_cells";name="grid.radial_cells") do
        (16,"반경 또는 유체 간극을 16등분하는 시작 격자")
    end
    nr = duct_integer(radial,4,256,"radial_cells")
    angular = NuriCore.decide_setting!(log,grid,"azimuthal_cells";name="grid.azimuthal_cells") do
        (max(32,4nr),"원주 주기 연결을 위해 최소 32칸, 반경 칸 수의 4배")
    end
    nt = duct_integer(angular,8,1024,"azimuthal_cells")
    plan = Dict{String,Any}("case"=>model.name,"solver"=>model.solver,"units"=>"SI",
        "method"=>method,"method_reason"=>reason,"max_cells"=>cap,
        "unit_detail"=>"m, Pa, m²/s (동점도), kg/m³, m³/s, W",
        "scope"=>"완전발달 직선관 단면 축약 전용. 입구 발달, 3차원 교란, 난류 및 국부 손실 제외.",
        "radii_m"=>[geom.inner_m,geom.outer_m],"center_m"=>collect(geom.center),"length_m"=>geom.length_m,
        "fluid"=>params["fluid"],"boundary"=>params["boundary"],"flow"=>params["flow"],
        "grid_m"=>geom.gap_m/nr,"angular_step_rad"=>2π/nt,"defeaturing"=>"off")
    cell_budget!(plan,(nr,nt))
    linear = get(params,"linear",Dict())
    allowed(linear,("tolerance","max_iterations"))
    tol = NuriCore.decide_setting!(log,linear,"tolerance";name="linear.tolerance") do
        (1e-10,"선형계 상대 잔차 기준")
    end
    if !(tol isa Real) || tol isa Bool || !isfinite(tol) || tol<1e-13 || tol>1e-8
        invalid("선형 잔차 허용 범위 1e-13 ~ 1e-8")
    end
    steps = NuriCore.decide_setting!(log,linear,"max_iterations";name="linear.max_iterations") do
        (min(500,div(4000000,nr*nt)),"최대 500회, 칸 수와 반복 수의 곱은 400만 이하")
    end
    maxiter = duct_integer(steps,1,1000,"max_iterations")
    if nr*nt*maxiter>4000000
        invalid("칸 수와 반복 수의 곱이 예산을 초과합니다")
    end
    plan["settings"]=settings_trace(log)
    plan["free_dofs"]=geom.inner_m>0 ? (nr-1)*nt : (nr-1)*nt+1
    plan["reynolds_limit"]=1800
    plan["note"]="레이놀즈수는 풀이 뒤 검사합니다. 시작 격자는 오차 보증이 아닙니다."
    duct = (;geom,fluid,nr,nt,tol,maxiter)
    (;model,plan,log,duct)
end

# 각도는 주기적으로 연결한다. 원관 중심의 절점은 각도와 관계없이 한 자유도다.
function duct_nodes(duct)
    nr,nt = duct.nr,duct.nt
    ids = reshape(collect(1:(nr+1)*nt),nr+1,nt)
    if iszero(duct.geom.inner_m)
        ids[1,:] .= 1
        ids[2:end,:] .= reshape(2:1+nr*nt,nr,nt)
    end
    ids
end

function sector_nodes(ids,i,j)
    next = mod1(j+1,size(ids,2))
    (ids[i,j],ids[i+1,j],ids[i+1,next],ids[i,next])
end

# (s,t)는 기준 정사각형 좌표다. 원호를 직선 현으로 바꾸지 않는다.
function sector_basis(s,t,dr,arc)
    values = ((1-s)*(1-t),s*(1-t),s*t,(1-s)*t)
    radial = ((t-1)/dr,(1-t)/dr,t/dr,-t/dr)
    angular = ((s-1)/arc,-s/arc,s/arc,(1-s)/arc)
    values,radial,angular
end

# ∫ μ ∇u·∇v dA = ∫ (Δp/L) v dA. 전체 행을 남겨 벽의 약형 반력을 따로 잰다.
function duct_system(duct,ids)
    dr = duct.geom.gap_m/duct.nr
    angle = 2π/duct.nt
    count = maximum(ids)
    rhs = zeros(count)
    rows,cols,entries = Int[],Int[],Float64[]
    for i in 1:duct.nr
        stiffness = zeros(4,4)
        load = zeros(4)
        for s in Heat.GAUSS_POINTS_UNIT, t in Heat.GAUSS_POINTS_UNIT
            radius = duct.geom.inner_m+(i-1+s)*dr
            arc = radius*angle
            weight = dr*arc/4
            basis,radial,angular = sector_basis(s,t,dr,arc)
            for a in 1:4
                load[a] += duct.fluid.drive*weight*basis[a]
                for b in 1:4
                    stiffness[a,b] += duct.fluid.mu*weight*(radial[a]*radial[b]+angular[a]*angular[b])
                end
            end
        end
        for j in 1:duct.nt
            nodes = sector_nodes(ids,i,j)
            for a in 1:4
                rhs[nodes[a]] += load[a]
                for b in 1:4
                    push!(rows,nodes[a])
                    push!(cols,nodes[b])
                    push!(entries,stiffness[a,b])
                end
            end
        end
    end
    sparse(rows,cols,entries,count,count),rhs
end

# 조립과 다른 적분 차수로 각 단면 유량 및 에너지 소산을 구한다.
function duct_integrals(duct,velocity)
    dr = duct.geom.gap_m/duct.nr
    angle = 2π/duct.nt
    pts,weights = Solid.gauss_legendre(3)
    area = lower_flux = upper_flux = dissipation = 0.0
    for i in 1:duct.nr, j in 1:duct.nt
        next = mod1(j+1,duct.nt)
        v00,v10 = velocity[i,j],velocity[i+1,j]
        v01,v11 = velocity[i,next],velocity[i+1,next]
        for s in Heat.GAUSS_POINTS_UNIT
            radius = duct.geom.inner_m+(i-1+s)*dr
            mean = ((1-s)*(v00+v01)+s*(v10+v11))/2
            lower_flux += mean*radius*dr*angle/2
        end
        for q in eachindex(pts), p in eachindex(pts)
            s,t = (1+pts[q])/2,(1+pts[p])/2
            radius = duct.geom.inner_m+(i-1+s)*dr
            weight = radius*dr*angle*weights[q]*weights[p]/4
            first = (1-t)*v00+t*v01
            last = (1-t)*v10+t*v11
            area += weight
            upper_flux += ((1-s)*first+s*last)*weight
            radial = (last-first)/dr
            angular = ((1-s)*(v01-v00)+s*(v11-v10))/(radius*angle)
            dissipation += weight*duct.fluid.mu*(radial^2+angular^2)*duct.geom.length_m
        end
    end
    (;area,lower_flux,upper_flux,dissipation)
end

# 벽이 유체에 주는 z 방향 전단이다. 내벽과 외벽의 바깥 법선은 서로 반대다.
# 벽부터 유체 쪽 세 절점으로 구한 기울기와 약형 반력을 독립적으로 보고한다.
function duct_wall(duct,ids,velocity,reaction,inner)
    geom = duct.geom
    radius = inner ? geom.inner_m : geom.outer_m
    row = inner ? 1 : duct.nr+1
    offset = inner ? 1 : -1
    dr = geom.gap_m/duct.nr
    arc = radius*2π/duct.nt
    slip = sdf = shear = perimeter = weak = 0.0
    for j in 1:duct.nt
        angle = 2π*(j-0.5)/duct.nt
        s,c = sincos(angle)
        point = geom.center .+ (radius*c,radius*s,0.)
        sdf = max(sdf,abs(Geo.signed_distance(geom.shape,point)))
        slip = max(slip,abs(velocity[row,j]))
        gradient = (-3*velocity[row,j]+4*velocity[row+offset,j]-velocity[row+2offset,j])/(2dr)
        shear -= duct.fluid.mu*gradient*arc
        weak += reaction[ids[row,j]]
        perimeter += arc
    end
    Dict("perimeter_m"=>perimeter,"slip_m_s"=>slip,"sdf_error_m"=>sdf,
        "shear_Pa"=>shear/perimeter,"reaction_shear_Pa"=>weak/perimeter)
end

function duct_linear(matrix,rhs,fixed,drive,tol,maxiter)
    free = findall(!,fixed)
    if drive!=0 && iszero(norm(rhs[free]))
        invalid("압력 하중이 수치 범위보다 작습니다")
    end
    solution,stats = Heat.solve_spd(matrix[free,free],rhs[free];tolerance=tol,max_iterations=maxiter)
    all_nodes = zeros(length(rhs))
    all_nodes[free] = solution
    reaction = matrix*all_nodes-rhs
    residual = iszero(drive) ? norm(reaction) : norm(reaction[free])/norm(rhs[free])
    if !isfinite(residual) || residual>tol
        invalid("단면 평형 잔차 미수렴 $residual")
    end
    return all_nodes,reaction,residual,stats
end

function solve_duct(prepared)
    duct = prepared.duct
    geom,fluid = duct.geom,duct.fluid
    ids = duct_nodes(duct)
    matrix,rhs = duct_system(duct,ids)
    walls = Dict("outer"=>false)
    fixed = falses(length(rhs))
    fixed[ids[end,:]] .= true
    if geom.inner_m>0
        walls["inner"]=true
        fixed[ids[1,:]] .= true
    end
    all_nodes,reaction,residual,stats = duct_linear(matrix,rhs,fixed,fluid.delta_pa,duct.tol,duct.maxiter)
    velocity = all_nodes[ids]
    data = duct_integrals(duct,velocity)
    wall = Dict(name=>duct_wall(duct,ids,velocity,reaction,inner) for (name,inner) in walls)
    perimeter = sum(row["perimeter_m"] for row in values(wall))
    diameter = 4*data.area/perimeter
    mean_speed = data.upper_flux/data.area
    reynolds = abs(mean_speed)*diameter/fluid.nu
    if !isfinite(reynolds) || reynolds>prepared.plan["reynolds_limit"]
        invalid("단면 평균 속도 기준 Re=$reynolds, 검증용 층류 상한 1800 초과")
    end
    pressure_work = fluid.delta_pa*data.upper_flux
    if fluid.delta_pa!=0 && (pressure_work<=0 || data.dissipation<=0)
        invalid("압력 일률 또는 소산 수치 오류")
    end
    # 압력 입력과 구별하기 위해 벽 기울기에서 운동량 손실을 복원한다.
    inferred = -geom.length_m*sum(w["shear_Pa"]*w["perimeter_m"] for w in values(wall))/data.area
    wall_force = geom.length_m*sum(reaction[fixed])
    checks = Dict{String,Any}("state"=>"fully_developed_section","scope"=>prepared.plan["scope"],
        "area_m2"=>data.area,"hydraulic_diameter_m"=>diameter,"reynolds"=>reynolds,
        "mean_velocity_m_s"=>mean_speed,"flow_m3_s"=>data.upper_flux,
        "z_min_outward_m3_s"=>-data.lower_flux,"z_max_outward_m3_s"=>data.upper_flux,
        "mass_imbalance_kg_s"=>fluid.density*(data.upper_flux-data.lower_flux),
        "pressure_drop_Pa"=>fluid.delta_pa,"wall_gradient_drop_Pa"=>inferred,
        "pressure_power_W"=>pressure_work,"dissipation_W"=>data.dissipation,
        "energy_imbalance_W"=>pressure_work-data.dissipation,
        "wall_reaction_N"=>wall_force,"momentum_imbalance_N"=>fluid.delta_pa*data.area+wall_force,
        "iterations"=>stats.iterations,"relative_residual"=>residual,
        "radius_m"=>collect(range(geom.inner_m,geom.outer_m;length=duct.nr+1)),
        "mean_profile_m_s"=>vec(sum(velocity;dims=2))/duct.nt,
        "angular_spread_m_s"=>maximum(maximum(velocity;dims=2)-minimum(velocity;dims=2)))
    for (key,value) in checks
        check_scalar(value,key)
    end
    for row in values(wall)
        foreach(key->check_scalar(row[key],key),keys(row))
        if row["sdf_error_m"]>1e-8*geom.gap_m
            invalid("곡면과 단면 경계가 일치하지 않습니다")
        end
    end
    checks["walls"]=wall
    checks["settings"]=settings_trace(prepared.log)
    result = (;velocity,decisions=prepared.log)
    (;result,checks,plan=prepared.plan)
end
