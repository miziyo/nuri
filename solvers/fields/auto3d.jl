# [auto3d]가 있는 경우에만 적용하는 보수적인 입력 계약과 자원 상한.
const AUTO_FACES = ("x_min","x_max","y_min","y_max","z_min","z_max")
const AUTO_LIMIT = Dict("heat3d_steady"=>80000,"solid3d_static"=>1200,"flow3d"=>100000)
invalid(message) = throw(ArgumentError("auto3d: " * message))
function allowed(table, names)
    table isa AbstractDict || invalid("표가 필요합니다")
    for key in keys(table)
        key in names || invalid("지원하지 않는 항목 $key")
    end
end
function physics_input(value)
    if value isa AbstractDict
        for (key,item) in value
            if key in ("units","unit") && item != "SI"
                invalid("$key 단위계는 SI만 지원합니다")
            end
            physics_input(item)
        end
    elseif value isa AbstractVector
        foreach(physics_input,value)
    elseif value isa AbstractFloat && !isfinite(value)
        invalid("NaN 또는 Inf 입력")
    end
end
function number(table,key)
    value = get(table,key,nothing)
    value isa Real && !(value isa Bool) && isfinite(value) || invalid("$key 유한한 수가 필요합니다")
    Float64(value)
end
function positive(table,key)
    value = number(table,key)
    value > 0 || invalid("$key 양수가 필요합니다")
    value
end
function vector3(value,key)
    value isa AbstractVector && length(value)==3 && all(x->x isa Real && !(x isa Bool) && isfinite(x),value) ||
        invalid("$key 성분 세 개가 필요합니다")
    Float64.(value)
end
function cell_budget!(plan,dims)
    limit = plan["max_cells"]
    all(x->isfinite(x) && 1<=x<=limit,dims) || invalid("격자 축 크기 또는 예산 초과")
    count = prod(Float64.(dims))
    count <= limit || invalid("격자 상한 $(count)개가 예산 $(limit)개를 넘습니다")
    plan["cell_bound"] = Int(count)
end
function primitive_check(table; operation=false)
    kind = get(table,"type","")
    fields = kind=="box" ? ["size"] : kind=="sphere" ? ["radius"] : ["radius","axis","length"]
    allowed(table,["type","center",fields...,(operation ? ["operation"] : String[])...])
    vector3(get(table,"center",nothing),"center")
    if kind=="box"
        all(>(0),vector3(get(table,"size",nothing),"size")) || invalid("상자 크기")
    else
        positive(table,"radius")
        if kind=="cylinder"
            positive(table,"length")
            norm(vector3(get(table,"axis",nothing),"axis"))>0 || invalid("원기둥 축")
        end
    end
    Geo.primitive_from_table(table)
end
function automatic_shape(params; check_orientation=false)
    table = get(params,"geometry",Dict())
    allowed(table,("shapes","stl","stl_scale"))
    shapes = get(table,"shapes",[])
    length(shapes)<=32 || invalid("도형 개수 초과")
    for item in shapes
        primitive_check(item;operation=true)
    end
    if haskey(table,"stl")
        file = table["stl"]
        isfile(file) && 0<filesize(file)<=262144 || invalid("STL 파일 크기 또는 경로")
        haskey(table,"stl_scale") && positive(table,"stl_scale")
        isempty(shapes) || invalid("STL과 CSG의 혼합은 지원하지 않습니다")
    elseif haskey(table,"stl_scale")
        invalid("STL 파일 누락")
    end
    shape = Geo.shape_from_table(table)
    if shape isa Geo.TriangleMesh
        length(shape.triangles)<=256 || invalid("STL 삼각형 상한 256")
        edges = Set{Tuple{Int,Int}}()
        for (a,b,c) in shape.triangles
            va,vb,vc = (collect(shape.vertices[i]) for i in (a,b,c))
            norm(cross(vb-va,vc-va))>0 || invalid("퇴화 삼각형")
            for edge in ((a,b),(b,c),(c,a))
                edge in edges && invalid("중복 또는 방향 불일치 모서리")
                push!(edges,edge)
            end
        end
        all(edge->reverse(edge) in edges,edges) || invalid("열린 STL")
        shell = Geo.ClosedSTL(shape)
        if check_orientation
            return shell
        elseif !shell.convex
            invalid("비볼록 STL은 정상 열전도의 surface_check=true와 outer 온도 경계가 필요합니다")
        end
    end
    box = Geo.bounding_box(shape)
    extent = Geo.box_extent(box)
    all(x->isfinite(x) && x>0,extent) || invalid("형상 범위")
    maximum(extent)/minimum(extent) <= 500 || invalid("과도하게 얇은 형상")
    any(Geo.signed_distance(shape,box.lo .+ extent .* ((Tuple(index) .- 0.5) ./ 7)) < 0
        for index in CartesianIndices((7,7,7))) || invalid("빈 형상 또는 내부 확인 불가")
    shape
end

function heat_plan!(plan,log,params,options)
    allowed(params,("geometry","material","mesh","source","boundary","probe"))
    material = get(params,"material",Dict())
    allowed(material,("conductivity",))
    conductivity = positive(material,"conductivity")
    source = get(params,"source",Dict("volumetric"=>0.0))
    allowed(source,("volumetric",))
    generation = number(source,"volumetric")
    shape = automatic_shape(params)
    box = Geo.bounding_box(shape)
    extent = Geo.box_extent(box)
    boundaries = get(params,"boundary",[])
    isempty(boundaries) && invalid("온도 경계 누락")
    used_faces = Set{Int}()
    fixed = false
    for entry in boundaries
        kind = get(entry,"kind","")
        field = kind=="temperature" ? "temperature" : "flux"
        allowed(entry,("kind","region",field))
        kind in ("temperature","heat_flux") || invalid("온도 또는 열유속 경계만 지원")
        value = number(entry,field)
        kind=="temperature" && value<0 && invalid("절대온도는 0 K 이상")
        fixed |= kind=="temperature"
        if haskey(entry,"region")
            region = primitive_check(entry["region"])
            faces = [ntuple(i->i==axis ? side[i] : (box.lo[i]+box.hi[i])/2,3)
                     for axis in 1:3 for side in (box.lo,box.hi)]
            selected = findall(point -> abs(Geo.signed_distance(shape,point))<=1e-9*maximum(extent) &&
                               Geo.signed_distance(region,point)<=0,faces)
            length(selected)==1 || invalid("각 경계 영역은 한 외부 면 중앙에 닿아야 합니다")
            only(selected) in used_faces && invalid("같은 면의 경계 중복")
            push!(used_faces,only(selected))
        elseif length(boundaries)>1
            invalid("복수 경계에는 region이 필요합니다")
        end
    end
    fixed || invalid("정상 열전도에는 온도 기준이 필요합니다")
    probe_names = Set{String}()
    for (index, probe) in enumerate(get(params, "probe", []))
        allowed(probe,("name","point"))
        name = get(probe, "name", "probe $index")
        if !(name isa String) || isempty(strip(name)) || name in probe_names
            invalid("관측점 이름 누락 또는 중복")
        end
        push!(probe_names, name)
        point = Tuple(vector3(get(probe,"point",nothing),"probe"))
        Geo.signed_distance(shape,point)<=0 || invalid("형상 외부 관측점")
    end
    params["defeaturing"] = Dict("mode"=>"off")
    push!(log,NuriCore.SettingDecision("defeaturing.mode","off",:auto,"특징의 영향이 검증되지 않아 원래 형상 유지"))
    mesh = get!(params,"mesh",Dict{String,Any}())
    allowed(mesh,("root_cells","surface_level","interior_level","max_level"))
    for (key,value) in mesh
        value=="auto" && continue
        lo,hi = key=="root_cells" ? (1,256) : (0,12)
        value isa Integer && !(value isa Bool) && lo<=value<=hi || invalid("mesh.$key 범위")
    end
    # 열원에 의한 1차원 곡률 몫 |T''| h²/8. 다차원 오차의 보증값은 아니다.
    if haskey(options,"temperature_indicator_K")
        target = positive(options,"temperature_indicator_K")
        abs(generation)>0 || invalid("열원 곡률 지표에는 0이 아닌 발열이 필요합니다")
        trial = Heat.decide_heat3d_mesh!(NuriCore.DecisionLog(),shape,mesh)
        h = sqrt(8*conductivity*target/abs(generation))
        isfinite(h) && h>0 || invalid("온도 지표 크기")
        level = max(trial.surface_level,ceil(Int,log2(trial.root_size_m/h)))
        level<=12 || invalid("온도 지표에 필요한 단계가 너무 큽니다")
        for key in ("surface_level","interior_level")
            if get(mesh,key,"auto")=="auto"
                mesh[key]=level
                push!(log,NuriCore.SettingDecision("mesh."*key,level,:auto,"두께 기준과 |발열| h²/(8k) ≤ $target K 지표 중 더 고운 단계"))
            end
        end
        plan["indicator_target_K"]=target
    end
    settings = Heat.decide_heat3d_mesh!(log,shape,mesh)
    level = max(settings.surface_level,settings.interior_level)
    h = settings.root_size_m/2^level
    # 열전도기는 양쪽 한 칸 여유를 주며 곡률에 한 단계 더 쓸 수 있다.
    roots = ceil.((extent .+ 2h) ./ settings.root_size_m .- 1e-9)
    top = max(level,min(settings.max_level,settings.surface_level+1))
    cell_budget!(plan,roots .* (2.0^top))
    plan["grid_m"] = settings.root_size_m/2^settings.surface_level
    indicator = abs(generation)*(settings.root_size_m/2^min(settings.interior_level,settings.surface_level))^2/(8conductivity)
    plan["source_curvature_indicator_K"] = indicator
    if haskey(plan,"indicator_target_K")
        plan["indicator_met"]=indicator<=plan["indicator_target_K"]
    end
    plan["method"]="Q1 잘린 칸, Nitsche 온도 경계, 불완전 Cholesky 전처리 PCG"
    plan["boundary"]=boundaries
    plan["other_faces"]="단열"
    plan["unit_detail"]="m, K, W/(m K), W/m³, W/m²"
end

function solid_plan!(plan,log,params)
    allowed(params,("geometry","material","fixed","load","analysis","mesh"))
    material = get(params,"material",Dict())
    allowed(material,("youngs_modulus","poisson_ratio"))
    positive(material,"youngs_modulus")
    -1<number(material,"poisson_ratio")<0.5 || invalid("푸아송비 범위")
    shape = automatic_shape(params)
    shape isa Geo.Box || invalid("자동 구조 해석은 직육면체 전체 면 구속과 하중만 지원합니다")
    fixed = get(params,"fixed",[])
    loads = get(params,"load",[])
    length(fixed)==1 && length(loads)==1 || invalid("고정면과 하중면이 각각 하나 필요합니다")
    support,load = only(fixed),only(loads)
    allowed(support,("face",))
    allowed(load,("face","force"))
    for entry in (support,load)
        get(entry,"face","") in AUTO_FACES || invalid("경계 면 이름")
    end
    support["face"] != load["face"] || invalid("하중과 고정면 중복")
    force = vector3(get(load,"force",nothing),"force")
    norm(force)>0 || invalid("0인 하중")
    extent = Geo.box_extent(Geo.bounding_box(shape))
    mesh = get!(params,"mesh",Dict{String,Any}())
    allowed(mesh,("element_size",))
    h = NuriCore.decide_setting!(log,mesh,"element_size";name="mesh.element_size") do
        native,_ = Solid.automatic_element_size(shape)
        (min(native,minimum(extent)/2),"굽힘 단면을 위해 짧은 변에 Q2 요소 두 개 이상, 긴 변에 20개 이상")
    end
    mesh["element_size"]=h
    positive(mesh,"element_size")
    h<=minimum(extent) || invalid("단면보다 큰 요소 크기")
    dims = max.(1,ceil.(extent ./ h .- 1e-9))
    cell_budget!(plan,dims)
    dofs = 3prod(2 .* Int.(dims) .+ 1)
    dofs <= 12000 || invalid("구조 자유도 상한 12000 초과")
    plan["dof_bound"] = dofs
    analysis = get(params,"analysis",Dict())
    allowed(analysis,("geometric_nonlinearity","nonlinearity_tolerance","buckling_check"))
    for key in ("geometric_nonlinearity","buckling_check")
        get(analysis,key,"auto") in ("auto","on","off") || invalid(key)
    end
    threshold = haskey(analysis,"nonlinearity_tolerance") ? positive(analysis,"nonlinearity_tolerance") : 0.01
    plan["nonlinearity_threshold"]=threshold
    plan["geometric_nonlinearity"]=get(analysis,"geometric_nonlinearity","auto")
    plan["buckling_check"]=get(analysis,"buckling_check","auto")
    plan["decision_rule"]="auto는 선형해의 첫 비선형 보정비 η가 문턱을 넘으면 큰 변형으로 다시 풉니다. 실제 판단은 run에서 수행합니다."
    plan["grid_m"]=h
    plan["method"]="Q2 육면체, Skyline LDLᵀ, 기하 비선형 선택 시 증분 Newton"
    plan["fixed"]=fixed
    plan["load"]=loads
    plan["unit_detail"]="m, N, Pa, 무차원 푸아송비"
end

function channel_plan!(plan,log,params,options)
    allowed(params,("domain","fluid","boundary","grid","time"))
    domain = get(params,"domain",Dict())
    allowed(domain,("lower","upper"))
    for key in ("lower","upper")
        vector3(get(domain,key,nothing),key)
    end
    lower,upper,extent = Flow.checked_flow_domain(params)
    fluid = get(params,"fluid",Dict())
    allowed(fluid,("viscosity","density"))
    viscosity = positive(fluid,"viscosity")
    positive(fluid,"density")
    boundary = get(params,"boundary",Dict())
    allowed(boundary,AUTO_FACES)
    all(key->haskey(boundary,key),AUTO_FACES) || invalid("여섯 면의 경계를 모두 지정하세요")
    inlet = boundary["x_min"]
    allowed(inlet,("type","peak_velocity","profile_axes"))
    get(inlet,"type","")=="inflow_parabolic" && get(inlet,"profile_axes",[])==[2] ||
        invalid("x_min에 y 포물선 유입이 필요합니다")
    peak = positive(inlet,"peak_velocity")
    for (key,expected) in zip(AUTO_FACES[2:end],("outflow","wall","wall","slip","slip"))
        boundary[key]==expected || invalid("$key 경계는 $expected 이어야 합니다")
    end
    grid = get!(params,"grid",Dict{String,Any}())
    allowed(grid,("type","cell_size","levels","inflow_quadrature"))
    get(grid,"type","auto") in ("auto","octree") || invalid("자동 채널은 옥트리만 지원합니다")
    grid["type"]=NuriCore.decide_setting!(log,grid,"type";name="grid.type") do
        ("octree","기존 3D 보존형 면 유량과 옥트리 투영 사용")
    end
    get(grid,"levels","auto") in ("auto",0) && !(get(grid,"levels",0) isa Bool) || invalid("채널은 단일 단계입니다")
    grid["levels"]=NuriCore.decide_setting!(log,grid,"levels";name="grid.levels") do
        (0,"내부 물체가 없는 직선 채널이므로 국소 세분화 없음")
    end
    grid["inflow_quadrature"]=NuriCore.decide_setting!(log,grid,"inflow_quadrature";name="grid.inflow_quadrature") do
        ("midpoint","포물선 중점 유량의 해상도 지표를 사용")
    end
    push!(log,NuriCore.SettingDecision("grid.band_cells",0,:auto,"내부 물체가 없어 띠 세분화 없음"))
    grid["band_cells"]=0
    target = haskey(options,"inlet_indicator") ? positive(options,"inlet_indicator") : 0.01
    # 포물선의 합성 중점 적분 유량 상대오차는 정확히 1/(2 Ny²).
    h = NuriCore.decide_setting!(log,grid,"cell_size";name="grid.cell_size") do
        across = max(8.0,ceil(sqrt(0.5/target)),ceil(8*extent[2]/minimum(extent)))
        across<=plan["max_cells"] || invalid("요청한 유량 지표가 격자 예산을 넘습니다")
        # 영역 끝을 움직이지 않고 세 변을 나눌 수 있는 첫 간격을 고른다.
        while true
            trial = extent[2]/across
            counts = round.(extent ./ trial)
            prod(counts)<=plan["max_cells"] || invalid("경계를 보존하는 격자가 예산을 넘습니다")
            if all(isapprox.(counts .* trial,extent;rtol=1e-10,atol=0.0))
                break
            end
            across += 1
        end
        (extent[2]/across,"경계 위치 유지, 방향별 8칸 이상, 포물선 중점 유량 상대오차 1/(2 Ny²) ≤ $target")
    end
    grid["cell_size"]=h
    positive(grid,"cell_size")
    dims = round.(extent ./ h)
    cell_budget!(plan,dims)
    minimum(dims)>=2 || invalid("방향별 두 칸 이상 필요")
    all(isapprox.(dims .* h,extent;rtol=1e-10,atol=0.0)) ||
        invalid("이 해상도는 실제 경계를 이동시킵니다. 세 변을 나누는 cell_size를 지정하세요")
    time = get(params,"time",Dict())
    allowed(time,("mode","scheme","cfl","initial","steady_tolerance","end_time"))
    get(time,"mode","auto") in ("auto","steady") || invalid("자동 채널은 정상 해석용입니다")
    for key in ("cfl","steady_tolerance","end_time")
        get(time,key,"auto")=="auto" || positive(time,key)
    end
    # 예산을 통과한 뒤에만 실제 격자와 경계 조건을 조립한다.
    cfg = Flow.prepare_octree_case(params;log)
    dt = cfg.options.cfl/(sqrt(3)*peak/h + 6viscosity/h^2)
    steps = ceil(cfg.end_time/dt)
    isfinite(steps) && 1<=steps<=20000 && steps*prod(dims)<=20_000_000 ||
        invalid("예상 칸×단계 예산 초과")
    plan["steps_at_dt_ceiling"]=Int(steps)
    plan["cells"]=Flow.cell_count(cfg.mesh)
    plan["grid_m"]=h
    plan["boundary"]=boundary
    plan["unit_detail"]="m, s, m/s, m²/s (동점도), kg/m³, m³/s"
    plan["method"]="단일 단계 옥트리, Heun 투영, "*cfg.scheme_name
    plan["inflow_quadrature"]=String(cfg.options.inflow_quadrature)
    indicator = cfg.options.inflow_quadrature==:integrated ? 0.0 : 0.5/dims[2]^2
    plan["indicator_target"]=target
    plan["inlet_flux_indicator"]=indicator
    plan["indicator_met"]=indicator<=target
    plan["inlet_flux_reference_m3_s"]=2peak*extent[2]*extent[3]/3
end

# 해석기에 전달하려고 채운 값이 사용자의 명시값으로 바뀌어 보이지 않게 한다.
function unique_choices(log)
    seen = Set{String}()
    filter!(log.decisions) do choice
        if choice.mode==:suggest
            return true
        end
        fresh = !(choice.name in seen)
        push!(seen,choice.name)
        fresh
    end
    log
end

"""
    prepare_auto3d(model)

물리 입력과 자원 상한을 검사하고 새 실행 전용 케이스, 계획, 결정 기록을 반환한다.
"""
function prepare_auto3d(model)
    solver = model.solver
    haskey(AUTO_LIMIT,solver) || invalid("지원하지 않는 솔버 $solver")
    if isempty(strip(model.name))
        invalid("해석 이름이 비어 있습니다")
    end
    params = deepcopy(model.params)
    physics_input(params)
    # Julia API 호출자는 셀 크기만 있는 Dict{String,Float64}를 줄 수도 있다.
    # 자동으로 문자열과 정수를 넣기 전, 수정할 하위 표만 이종 자료형으로 복사한다.
    for key in ("grid","mesh")
        if haskey(params,key)
            section = params[key]
            section isa AbstractDict || invalid("$key 표가 필요합니다")
            if !(section isa Dict{String,Any})
                params[key]=Dict{String,Any}(section)
            end
        end
    end
    options = pop!(params,"auto3d",Dict())
    keys = ["units","max_cells"]
    solver=="heat3d_steady" && push!(keys,"temperature_indicator_K")
    solver=="flow3d" && push!(keys,"inlet_indicator")
    if haskey(options,"stl_elasticity")
        if solver!="solid3d_static" || options["stl_elasticity"]!==true
            invalid("stl_elasticity=true는 정적 구조 전용입니다")
        end
        append!(keys,["stl_elasticity","max_pcg_iterations"])
    end
    tube = haskey(options,"pressure_tube")
    if tube
        if solver!="solid3d_static" || options["pressure_tube"]!==true
            invalid("pressure_tube=true는 정적 구조 전용입니다")
        end
        push!(keys,"pressure_tube")
    end
    if haskey(options,"wall_load")
        if solver!="solid3d_static" || options["wall_load"]!==true
            invalid("wall_load=true는 정적 고체 해석 전용입니다")
        end
        append!(keys,["wall_load","max_pcg_iterations","max_memory_MiB","structure_levels"])
    end
    if haskey(options,"thermoelastic")
        if solver!="solid3d_static" || options["thermoelastic"]!==true
            invalid("thermoelastic=true는 정적 구조 전용입니다")
        end
        append!(keys,["thermoelastic","max_pcg_iterations"])
    end
    if haskey(options,"mixed_stl")
        if solver!="heat3d_steady" || options["mixed_stl"]!==true
            invalid("mixed_stl=true는 정상 열전도 전용입니다")
        end
        append!(keys,["mixed_stl","goal_delta_K","max_pcg_iterations"])
    end
    if haskey(options,"stl_duct")
        if solver!="flow3d" || options["stl_duct"]!==true
            invalid("stl_duct=true는 flow3d 전용입니다")
        end
        append!(keys,["stl_duct","max_iterations","max_picard"])
    end
    if haskey(options,"conjugate")
        if solver!="heat3d_steady" || options["conjugate"]!==true
            invalid("conjugate=true는 정상 복합 열전달 전용입니다")
        end
        append!(keys,["conjugate","goal_delta_K","max_iterations","max_memory_MiB"])
    end
    if haskey(options,"duct_energy")
        solver=="heat3d_steady" && options["duct_energy"]===true || invalid("duct_energy=true는 정상 열 수송 전용입니다")
        append!(keys,["duct_energy","goal_delta_K","max_iterations","max_memory_MiB"])
    end
    surface = haskey(options,"surface_check")
    if surface
        solver=="heat3d_steady" && options["surface_check"]===true ||
            invalid("surface_check=true는 정상 열전도에만 지원합니다")
    else
        allowed(options,keys)
    end
    get(options,"units","")=="SI" || invalid("auto3d.units = SI 명시 필요")
    if haskey(params,"case")
        allowed(pop!(params,"case"),("units",))
    end
    haskey(options,"wall_load") && return prepare_wall_load(model,params,options)
    haskey(options,"conjugate") && return prepare_conjugate(model,params,options)
    haskey(options,"duct_energy") && return prepare_transport(model,params,options)
    if haskey(options,"stl_duct")
        return prepare_stl_duct(model,params,options)
    end
    if haskey(options,"thermoelastic")
        return prepare_thermo(model,params,options)
    end
    if haskey(options,"stl_elasticity")
        return prepare_stl_structure(model,params,options)
    end
    if haskey(options,"mixed_stl")
        return prepare_mixed(model,params,options)
    end
    surface && return prepare_surface(model,params,options)
    tube && return prepare_pressure_tube(model,params,options)
    if solver=="flow3d" && haskey(params,"geometry")
        flow = get(params,"flow",Dict())
        if flow isa AbstractDict && get(flow,"fully_developed",nothing)===false
            return prepare_entry_pipe(model,params,options)
        end
        return prepare_duct(model,params,options)
    end
    cap = AUTO_LIMIT[solver]
    limit = get(options,"max_cells",cap)
    limit isa Integer && !(limit isa Bool) && 1<=limit<=cap || invalid("max_cells 범위 1~$cap")
    plan = Dict{String,Any}("case"=>model.name,"solver"=>solver,"units"=>"SI","max_cells"=>limit,
        "defeaturing"=>"off","note"=>"해상도 지표는 해석 오차 인증이 아닙니다. 형상은 삭제하지 않습니다.")
    log = NuriCore.DecisionLog()
    if solver=="heat3d_steady"
        heat_plan!(plan,log,params,options)
    elseif solver=="solid3d_static"
        solid_plan!(plan,log,params)
    else
        channel_plan!(plan,log,params,options)
    end
    unique_choices(log)
    plan["settings"]=settings_trace(log)
    plan["method_reason"] = if solver=="heat3d_steady"
        "정상 전도 방정식의 대칭 양정 선형계와 SDF 경계를 처리합니다."
    elseif solver=="solid3d_static"
        "굽힘 변위를 2차 보간하고 변형이 평형에 미치는 영향을 검사합니다."
    else
        "면 유량을 압력으로 보정해 연속 방정식을 만족시키며 대류 방식은 time.scheme에 기록합니다."
    end
    (;model=NuriCore.Case(model.name,solver,params),plan,log)
end

"""
    solve_auto3d(model; require_finest=false)

계획과 동일한 설정으로 실행하여 원래 해석 결과와 이산 수지를 함께 반환한다.
"""
function solve_auto3d(model; require_finest=false)
    prepared = prepare_auto3d(model)
    if require_finest
        hasproperty(prepared,:stl_duct) || invalid("최종 격자 강제는 STL 관로 유동에만 지원합니다")
        solved = solve_stl_duct(prepared;require_finest=true)
    else
        solved = solve_prepared(prepared, model)
    end
    solved.checks["case"] = model.name
    solved.checks["solver"] = model.solver
    solved.checks["units"] = "SI"
    return solved
end

function solve_prepared(prepared, model)
    hasproperty(prepared,:wall_load) && return solve_wall_load(prepared)
    hasproperty(prepared,:coupled) && return solve_conjugate(prepared)
    hasproperty(prepared,:transport) && return solve_transport(prepared)
    if hasproperty(prepared,:stl_duct)
        return solve_stl_duct(prepared)
    end
    if hasproperty(prepared,:thermo)
        return solve_thermo(prepared)
    end
    if hasproperty(prepared,:mixed)
        return solve_mixed(prepared)
    end
    if hasproperty(prepared,:stl_structure)
        return solve_stl_structure(prepared)
    end
    hasproperty(prepared,:thermal) && return solve_surface(prepared)
    hasproperty(prepared,:tube) && return solve_pressure_tube(prepared)
    if hasproperty(prepared,:entry)
        return solve_entry_pipe(prepared)
    end
    if hasproperty(prepared,:duct)
        return solve_duct(prepared)
    end
    result = NuriCore.run_case(prepared.model)
    prepend!(result.decisions.decisions,prepared.log.decisions)
    unique_choices(result.decisions)
    checks = case_checks(prepared.model,result)
    if result isa Flow.FlowCaseResult
        sim = result.simulation
        mesh = sim.mesh
        for (key,indices) in (("inlet_m3_s",mesh.face_lower),("outlet_m3_s",mesh.face_upper))
            checks[key]=sum(mesh.face_area[i]*sim.face_velocity[i] for i in eachindex(indices)
                if indices[i]==0 && mesh.face_axis[i]==1)
        end
        checks["center_speed_m_s"]=Flow.velocity_at(sim,Tuple((model.params["domain"]["lower"] .+ model.params["domain"]["upper"]) ./ 2))[1]
    elseif result isa Solid.StaticResult
        checks["correction_ratio"]=result.assessment.estimate
        checks["stress_Pa"]=Solid.max_von_mises(result.solution)
    end
    for (key,value) in checks
        check_scalar(value,key)
    end
    (;result,checks,plan=prepared.plan)
end
