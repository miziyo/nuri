# 정상 곡면 열전도. 비슷한 형상을 자동 대체하지 않고 지원하는 입력만 분류한다.
# STL은 기존 모서리 쌍 검사 뒤 각 삼각형의 바깥 방향과 볼록성을 확인한다.
struct ConvexHeatSurface <: Geo.Shape
    mesh::Geo.TriangleMesh
    planes::Vector{Heat.PlaneAtom}
end

Geo.bounding_box(surface::ConvexHeatSurface) = Geo.bounding_box(surface.mesh)
Geo.signed_distance(surface::ConvexHeatSurface,x) = Geo.signed_distance(surface.mesh,x)

# 부호 거리 하나를 모서리 양쪽에서 보간하면 모서리가 깎인다.
# 닫힌 볼록체인 경우에만 각 원래 면의 안쪽 반공간을 교차한다.
function Heat.build_formula!(atoms,surface::ConvexHeatSurface,offset)
    parts = Heat.ImplicitFormula[]
    for plane in surface.planes
        push!(parts,Heat.add_atom!(atoms,Heat.translate_atom(plane,offset)))
    end
    Heat.FormulaAnd(parts)
end

function convex_stl_measures(mesh)
    box = Geo.bounding_box(mesh)
    origin = collect(box.lo)
    length_scale = maximum(Geo.box_extent(box))
    planes = Heat.PlaneAtom[]
    area = 0.0
    volume = 0.0
    for triangle in mesh.triangles
        a,b,c = (collect(mesh.vertices[i]) .- origin for i in triangle)
        normal = cross(b-a,c-a)
        area += norm(normal)/2
        volume += dot(a,normal)/6
    end
    volume > 0 || invalid("STL 부호 체적이 양수가 아닙니다. 바깥 방향으로 꼭짓점 순서를 지정하세요")
    for triangle in mesh.triangles
        a,b,c = (collect(mesh.vertices[i]) for i in triangle)
        normal = normalize(cross(b-a,c-a))
        face = Heat.PlaneAtom(Tuple(normal),dot(normal,a))
        if !any(p->p.normal==face.normal && p.offset_m==face.offset_m,planes)
            push!(planes,face)
        end
        for vertex in mesh.vertices
            dot(normal,collect(vertex)-a)<=1e-10*length_scale ||
                invalid("오목하거나 방향이 섞인 STL은 곡면 검증 대상이 아닙니다")
        end
    end
    length(planes)<=32 || invalid("볼록 STL의 서로 다른 평면은 32개까지 지원합니다")
    (;volume,area,planes)
end

function surface_geometry(params)
    geometry = get(params,"geometry",Dict())
    parts = get(geometry,"shapes",[])
    if haskey(geometry,"stl")
        haskey(geometry,"stl_scale") || invalid("STL은 좌표당 m 단위의 stl_scale을 명시하세요")
    else
        length(parts) in (1,2) || invalid("단일 구 또는 두 도형의 차집합만 지원합니다")
    end
    shape = automatic_shape(params;check_orientation=true)
    extent = Geo.box_extent(Geo.bounding_box(shape))
    span = maximum(extent)
    isfinite(span^3) && span^3>0 || invalid("형상 척도 범위")
    if shape isa Geo.ClosedSTL
        if !shape.convex
            return (;shape,extent,span,kind="stl",center=(0.,0.,0.),outer=0.,inner=0.,half=0.,
                    volume=shape.volume_m3,areas=Dict("outer"=>shape.area_m2),feature=shape.clearance_m)
        end
        shape = shape.mesh
        measures = convex_stl_measures(shape)
        return (;shape=ConvexHeatSurface(shape,measures.planes),extent,span,kind="stl",center=(0.,0.,0.),outer=0.,inner=0.,half=0.,
                volume=measures.volume,areas=Dict("outer"=>measures.area),feature=minimum(extent))
    end
    first_shape = Geo.primitive_from_table(first(parts))
    tube = first_shape isa Geo.Cylinder
    first_shape isa Geo.Sphere || tube || invalid("구 또는 z축 원통만 지원합니다")
    center = first_shape.center
    outer = first_shape.radius_m
    half = tube ? first_shape.half_length_m : 0.0
    inner = 0.0
    if tube
        length(parts)==2 && first_shape.axis==(0.,0.,1.) ||
            invalid("관은 z축 방향 원통 두 개의 차집합으로 지정하세요")
    end
    if length(parts)==2
        get(parts[2],"operation","")=="difference" || invalid("두 번째 도형은 difference여야 합니다")
        cavity = Geo.primitive_from_table(parts[2])
        typeof(cavity)==typeof(first_shape) && cavity.center==center || invalid("같은 종류의 동심 도형만 지원합니다")
        inner = cavity.radius_m
        inner < outer || invalid("내반경이 외반경보다 작아야 합니다")
        if tube
            cavity.axis==first_shape.axis && cavity.half_length_m>half ||
                invalid("관 구멍은 같은 축으로 양 끝을 관통해야 합니다")
        end
    end
    kind = tube ? "tube" : inner>0 ? "shell" : "sphere"
    if tube
        volume = 2half*π*(outer^2-inner^2)
        areas = Dict("outer"=>4π*outer*half,"inner"=>4π*inner*half,"ends"=>2π*(outer^2-inner^2))
    else
        volume = 4π*(outer^3-inner^3)/3
        areas = Dict("outer"=>4π*outer^2)
        inner>0 && (areas["inner"]=4π*inner^2)
    end
    feature = inner==0 ? outer : min(outer-inner,inner)
    (;shape,extent,span,kind,center,outer,inner,half,volume,areas,feature)
end

# 면은 열 경계 적분점의 위치로 고른다. 단열 끝면은 자연 경계다.
function wall_name(spec,x)
    spec.kind=="stl" && return "outer"
    offset = x .- spec.center
    if spec.kind=="tube"
        if abs(abs(offset[3])-spec.half)<=1e-9*spec.span
            return "ends"
        end
        radius = hypot(offset[1],offset[2])
    else
        radius = Geo.norm3(offset)
    end
    spec.inner>0 && radius<(spec.outer+spec.inner)/2 ? "inner" : "outer"
end

function thermal_inputs(params,spec)
    material = get(params,"material",Dict())
    allowed(material,("conductivity",))
    conductivity = positive(material,"conductivity")
    source = get(params,"source",Dict())
    allowed(source,("volumetric",))
    generation = number(source,"volumetric")
    generation>=0 || invalid("곡면 검증에서 체적 발열은 0 이상이어야 합니다")
    entries = get(params,"boundary",[])
    entries isa AbstractVector || invalid("[[boundary]] 배열이 필요합니다")
    seen = Set{String}()
    temperatures = Dict{String,Float64}()
    for entry in entries
        face = get(entry,"surface","")
        face in keys(spec.areas) || invalid("형상에 없는 경계 '$face'")
        face in seen && invalid("중복 경계 $face")
        push!(seen,face)
        if face=="ends"
            allowed(entry,("surface","kind"))
            get(entry,"kind","")=="insulated" || invalid("관 양 끝은 insulated가 필요합니다")
        else
            allowed(entry,("surface","kind","temperature"))
            get(entry,"kind","")=="temperature" || invalid("$face 경계에 실제 온도가 필요합니다")
            temperatures[face]=positive(entry,"temperature")
        end
    end
    missing = setdiff(keys(spec.areas),seen)
    isempty(missing) || invalid("누락된 경계 $(join(missing, ", "))")
    names = String[]
    points = Geo.Point3[]
    for item in get(params,"probe",[])
        allowed(item,("name","point"))
        name = get(item,"name","")
        name isa String && !isempty(strip(name)) && !(name in names) || invalid("관측점 이름 누락 또는 중복")
        point = Tuple(vector3(get(item,"point",nothing),"probe.point"))
        Geo.signed_distance(spec.shape,point)<0 || invalid("관측점 $name 은 재료 내부에 있어야 합니다")
        push!(names,name)
        push!(points,point)
    end
    1<=length(points)<=32 || invalid("온도를 확인할 내부 관측점 1~32개가 필요합니다")
    (;conductivity,generation,temperatures,names,points)
end

function thermal_schedule(params,options,spec,log,limit)
    mesh = get(params,"mesh",Dict())
    allowed(mesh,("root_cells",))
    delta = haskey(options,"goal_delta_K") ? positive(options,"goal_delta_K") : nothing
    # 한 격자 안에서는 균일 단계의 옥트리를 써 비교 위치와 h를 명확히 한다.
    required = max(8.0,ceil(4spec.span/minimum(spec.extent)-1e-10))
    nonconvex = spec.shape isa Geo.ClosedSTL
    if nonconvex
        # 비접속 표면 사이의 보수적 거리보다 격자 간격을 작게 제한한다.
        required = max(required,ceil(1.25spec.span/spec.feature-1e-9))
    end
    if spec.inner>0
        required = max(required,ceil(2spec.span/(spec.outer-spec.inner)-1e-10),
                       ceil(1.5spec.span/spec.inner-1e-10))
    end
    required<=24 || invalid("작은 특징을 해상하려면 24칸을 초과합니다. 특징은 삭제하지 않았습니다")
    count = NuriCore.decide_setting!(log,mesh,"root_cells";name="mesh.root_cells") do
        if nonconvex
            return (2cld(Int(required),2),"최소 8칸, 외곽 두께 4칸, STL 비접속 요소 사이 거리의 0.8배 이하 간격")
        end
        (2cld(Int(required),2),"가장 긴 변에 8칸 이상, 외곽 두께 4칸 이상, 중공 벽 2칸과 안쪽 반경 1.5칸 이상 유지")
    end
    count isa Integer && !(count isa Bool) && required<=count<=24 ||
        invalid("mesh.root_cells는 $(Int(required))~24여야 합니다. 명시값을 변경하지 않았습니다")
    counts = Int[]
    bounds = Int[]
    # 가능하면 첫 격자의 모든 절점을 유지하여 관측점의 보간 위상 변화를 줄인다.
    step = nonconvex ? min(count,(24-count)÷2) : 4
    if step<2
        invalid("비볼록 STL의 세 격자에 필요한 해상도 부족")
    end
    for n in (count,count+step,count+2step)
        n>24 && break
        h = spec.span/n
        dims = ceil.(Int,(spec.extent .+ 2h) ./ h .- 1e-9)
        bound = prod(dims)
        if nonconvex && (bound>limit || bound*length(spec.shape.mesh.triangles)>1500000)
            invalid("비볼록 STL 격자 예산 초과. $bound 칸, 칸×삼각형 한도 150만")
        end
        if !nonconvex && (bound>limit || (spec.kind=="stl" && bound*length(spec.shape.mesh.triangles)>80000))
            isempty(counts) && invalid("곡면 격자 예산 초과 (여유 포함 $bound 칸, STL은 칸×삼각형 80000 이하)")
            break
        end
        push!(counts,n)
        push!(bounds,bound)
        delta===nothing && !nonconvex && break
    end
    if nonconvex && length(counts)<3
        invalid("비볼록 STL의 세 격자에 필요한 해상도 부족")
    end
    delta!==nothing && length(counts)<2 && invalid("온도 변화 비교용 두 번째 격자의 예산 또는 해상도가 부족합니다")
    (;counts,bounds,delta,step)
end

function prepare_surface(model,params,options)
    allowed(options,("units","surface_check","max_cells","protected_surfaces","goal_delta_K","max_pcg_iterations"))
    iterations = get(options,"max_pcg_iterations",nothing)
    if iterations!==nothing && (!(iterations isa Integer) || iterations isa Bool || iterations<1 || iterations>100000)
        invalid("max_pcg_iterations는 1~100000 사이 정수여야 합니다")
    end
    allowed(params,("geometry","material","source","mesh","boundary","probe"))
    cap = AUTO_LIMIT["heat3d_steady"]
    limit = get(options,"max_cells",cap)
    limit isa Integer && !(limit isa Bool) && 1<=limit<=cap || invalid("max_cells 범위 1~$cap")
    spec = surface_geometry(params)
    protected = get(options,"protected_surfaces",String[])
    protected isa AbstractVector && allunique(protected) && all(key->haskey(spec.areas,key),protected) ||
        invalid("보호할 경계 이름을 확인하세요")
    nonconvex = spec.shape isa Geo.ClosedSTL
    automatic_probe = nonconvex && !haskey(params,"probe")
    if automatic_probe
        # 형상만으로 정한 대표 내부점이며 최고 온도 위치를 뜻하지 않는다.
        box = Geo.bounding_box(spec.shape)
        samples = [box.lo .+ spec.extent .* (Tuple(index) ./ 8) for index in CartesianIndices((7,7,7))]
        point = argmin(x->Geo.signed_distance(spec.shape,x),samples)
        params["probe"] = [Dict("name"=>"자동 내부점","point"=>collect(point))]
    end
    if nonconvex && !haskey(params,"source")
        params["source"] = Dict("volumetric"=>0.0)
    end
    inputs = thermal_inputs(params,spec)
    log = NuriCore.DecisionLog()
    schedule = thermal_schedule(params,options,spec,log,limit)
    h = spec.span/first(schedule.counts)
    for (name,point) in zip(inputs.names,inputs.points)
        -Geo.signed_distance(spec.shape,point)>=0.25h || invalid("관측점 $name 이 경계에 너무 가깝습니다. 첫 간격의 1/4 이상 필요합니다")
    end
    push!(log,NuriCore.SettingDecision("defeaturing.mode","off",:auto,"열 경계와 미확인 특징을 모두 보존합니다"))
    push!(log,NuriCore.SettingDecision("mesh.step_cells",schedule.step,:auto,"관측점 변화 비교 시 긴 변의 칸 수를 $(schedule.step)개씩 늘립니다"))
    plan = Dict{String,Any}("case"=>model.name,"solver"=>model.solver,"units"=>"SI",
        "unit_detail"=>"m, K, W/(m K), W/m³, W","geometry"=>spec.kind,
        "method"=>"잘린 옥트리 Q1, Nitsche 등온 경계, IC(0) 전처리 PCG",
        "method_reason"=>"곡면을 격자에 맞춰 옮기지 않고 잘린 영역의 부피와 표면을 적분합니다.",
        "max_cells"=>limit,"cell_bound"=>maximum(schedule.bounds),"candidate_cells"=>schedule.counts,
        "background_bounds"=>schedule.bounds,"grid_m"=>h,"reference_volume_m3"=>spec.volume,
        "reference_area_m2"=>spec.areas,"defeaturing"=>"off","protected_surfaces"=>String.(protected),
        "boundary"=>params["boundary"],"probes"=>params["probe"],"conductivity_W_mK"=>inputs.conductivity,
        "generation_W_m3"=>inputs.generation,"settings"=>settings_trace(log),
        "note"=>"격자 간 온도 변화는 절대오차의 상한이 아닙니다. 목표가 없으면 한 격자만 계산합니다.")
    schedule.delta===nothing || (plan["goal_delta_K"]=schedule.delta)
    if spec.kind=="stl"
        plan["stl_scale"]=params["geometry"]["stl_scale"]
        if nonconvex
            plan["geometry_class"]="nonconvex_closed_stl"
            plan["minimum_clearance_m"]=spec.feature
            plan["automatic_probe"]=automatic_probe
            plan["surface_scope"]="outer는 관통공 내벽을 포함한 전체 표면"
            plan["quadrature_point_limit"]=1500000
            plan["note"]="세 격자의 동일 관측점 변화를 비교합니다. 절대오차와 최고 온도를 보증하지 않습니다."
        else
            plan["supporting_planes"]=length(spec.shape.planes)
        end
        plan["triangles"]=length(spec.shape.mesh.triangles)
    end
    if iterations!==nothing
        plan["max_pcg_iterations"]=iterations
    end
    (;model,plan,log,thermal=(;spec,inputs,schedule,iterations))
end

# 동일한 분류 함수를 영역 선택과 진단에 사용한다. 자연 단열면은 부하를 넣지 않는다.
function surface_problem(spec,inputs)
    conditions = Heat.ThermalBoundaryCondition[]
    for key in ("outer","inner")
        if haskey(inputs.temperatures,key)
            selector = Heat.PredicateSelector(x->wall_name(spec,x)==key)
            push!(conditions,Heat.TemperatureBC(selector,inputs.temperatures[key]))
        end
    end
    Heat.HeatProblem3D(spec.shape;conductivity_W_mK=inputs.conductivity,
        source_W_m3=inputs.generation,boundary_conditions=conditions)
end

function surface_diagnostics(spec,inputs,solution)
    operator = solution.operator
    space = operator.space
    temperature = solution.temperature_K
    all(isfinite,temperature) || invalid("비유한 온도")
    volume = sum(Heat.volume_measure,space.quadratures)
    areas = Dict(key=>0.0 for key in keys(spec.areas))
    raw = copy(areas)
    flux = copy(areas)
    location = copy(areas)
    trace = Dict(key=>0.0 for key in keys(inputs.temperatures))
    cut = 0
    for element in eachindex(space.quadratures)
        rule = space.quadratures[element]
        isempty(rule.surface_points) && continue
        cut += 1
        corner = space.element_corners[element]
        h = space.element_sizes[element]
        nodes = view(space.element_nodes,:,element)
        for i in eachindex(rule.surface_points)
            xi = rule.surface_points[i]
            x = corner .+ h .* xi
            key = wall_name(spec,x)
            area = rule.surface_weights[i]
            areas[key] += area
            location[key] = max(location[key],abs(Geo.signed_distance(spec.shape,x)))
            basis = Heat.q1_shape_values(xi)
            gradients = Heat.q1_shape_gradients(xi,h)
            normal = rule.surface_normals[i]
            value = 0.0
            derivative = 0.0
            for j in 1:8
                value += basis[j]*temperature[nodes[j]]
                derivative += Heat.dot3(gradients[j],normal)*temperature[nodes[j]]
            end
            fourier = -inputs.conductivity*derivative
            raw[key] += area*fourier
            index = operator.surface_conditions[element][i]
            if key=="ends"
                index==0 || invalid("관 끝면 경계 오분류")
                continue
            end
            index>0 || invalid("온도 경계 누락")
            difference = value-inputs.temperatures[key]
            trace[key] = max(trace[key],abs(difference))
            # 시험 함수 1의 이산 외향 열유량. 단순 온도 기울기와 따로 둔다.
            flux[key] += area*(fourier+operator.nitsche_penalty*inputs.conductivity*difference/h)
        end
    end
    ratio = volume/spec.volume-1
    abs(ratio)<=0.1 || invalid("형상 체적 차이 10% 초과. 격자를 확인하세요")
    area_error = Dict(key=>areas[key]/spec.areas[key]-1 for key in keys(areas))
    if spec.shape isa Geo.ClosedSTL
        if abs(ratio)>1e-7 || abs(area_error["outer"])>1e-7 || location["outer"]>1e-7*spec.span
            invalid("STL 체적·면적 또는 경계 위치의 독립 검사 실패")
        end
    end
    for (key,change) in area_error
        abs(change)<=0.15 || invalid("$key 표면 누락 또는 면적 차이 15% 초과")
    end
    generation = inputs.generation*volume
    balance = sum(values(flux))-generation
    scale = max(1.0,generation,sum(abs,values(flux)))
    load = Heat.assemble_load(operator,0.0)
    residual = norm(operator.stiffness*solution.free_temperature_K-load)/max(eps(),norm(load))
    isfinite(residual) && residual<=1e-8 || invalid("선형계 잔차 검사 실패")
    abs(balance)<=1e-5*scale || invalid("열수지 검사 실패: $balance W")
    row = Dict{String,Any}("volume_m3"=>volume,"volume_relative"=>ratio,"area_m2"=>areas,
        "area_relative"=>area_error,"max_surface_distance_m"=>location,"max_trace_error_K"=>trace,
        "power_W"=>generation,"outward_W"=>flux,"gradient_only_W"=>raw,"balance_W"=>balance,
        "relative_residual"=>residual,"pcg_iterations"=>solution.linear_stats.iterations,
        "elements"=>Heat.element_count(space),"surface_elements"=>cut,"dofs"=>Heat.free_count(space))
    for (name,measurement) in row
        if measurement isa AbstractDict
            all(isfinite,Base.values(measurement)) || invalid("비유한 표면 진단 $name")
        else
            check_scalar(measurement,name)
        end
    end
    row
end

function thermal_level(spec,inputs,n,log; iterations=nothing)
    h = spec.span/n
    settings = Heat.Heat3DMeshSettings(h,0,0,0)
    tree = Heat.initial_heat_octree(spec.shape,settings)
    problem = surface_problem(spec,inputs)
    space = Heat.Q1Space(problem,tree)
    solution = try
        Heat.solve_steady(problem,space;max_iterations=iterations)
    catch err
        if err isa ErrorException && occursin("PCG",err.msg)
            invalid("열전도 PCG 미수렴, 격자 $n, " * err.msg)
        end
        rethrow()
    end
    row = surface_diagnostics(spec,inputs,solution)
    probes = Float64[]
    for point in inputs.points
        field = Heat.evaluate_field(space,solution.temperature_K,point)
        field===nothing && invalid("현재 잘린 격자에 관측점이 없습니다")
        isfinite(field[1]) && field[1]>=0 || invalid("물리적으로 잘못된 관측 온도")
        push!(probes,field[1])
    end
    row["root_cells"]=n
    row["h_m"]=h
    row["probe_K"]=probes
    result = Heat.Heat3DCaseResult(problem,space,solution.temperature_K,nothing,nothing,
        Heat.AdaptiveStep[],nothing,inputs.names,probes,log)
    result,row
end

# 관측점 하나라도 유의하게 방향이 바뀌면 마지막 차이만으로 수렴을 선언하지 않는다.
function reversed_changes(first_row,second_row,third_row)
    for (first_value,second_value,third_value) in zip(first_row["probe_K"],second_row["probe_K"],third_row["probe_K"])
        forward = second_value-first_value
        last_change = third_value-second_value
        noise = max(1e-8,1e-9*maximum(abs,(first_value,second_value,third_value)))
        if min(abs(forward),abs(last_change))>noise && signbit(forward)!=signbit(last_change)
            return true
        end
    end
    return false
end

function solve_surface(prepared)
    (;spec,inputs,schedule,iterations) = prepared.thermal
    nonconvex = spec.shape isa Geo.ClosedSTL
    log = prepared.log
    rows = Dict{String,Any}[]
    status = schedule.delta===nothing ? "single_grid" : "goal_unmet"
    if nonconvex && schedule.delta===nothing
        status = "grid_compared"
    end
    result = nothing
    for n in schedule.counts
        result,row = thermal_level(spec,inputs,n,log;iterations=iterations)
        if !isempty(rows)
            delta = maximum(abs.(row["probe_K"] .- last(rows)["probe_K"]))
            row["change_K"]=delta
            reason = isnothing(schedule.delta) ? "같은 위치의 최대 온도 변화(K), 목표 미지정" :
                "같은 위치의 최대 온도 변화(K), 요청 $(schedule.delta) K와 비교"
            push!(log,NuriCore.SettingDecision("mesh.compare_$n",delta,:auto,reason))
            if nonconvex
                if length(rows)==2 && schedule.delta!==nothing && delta<=schedule.delta && delta<=rows[end]["change_K"]+1e-9 && !reversed_changes(rows[1],rows[2],row)
                    status="goal_met"
                end
            elseif delta<=schedule.delta
                status="goal_met"
            end
        end
        push!(rows,row)
        status=="goal_met" && break
    end
    checks = copy(last(rows))
    checks["case"]=prepared.model.name
    checks["solver"]=prepared.model.solver
    checks["state"]=status
    checks["units"]="SI"
    checks["levels"]=rows
    checks["settings"]=settings_trace(log)
    checks["observations"]=case_observations(result)
    checks["protected_surfaces"]=prepared.plan["protected_surfaces"]
    if nonconvex
        checks["geometry_class"]=prepared.plan["geometry_class"]
        checks["probe_points_m"]=[collect(point) for point in inputs.points]
        checks["trend_reversal"]=reversed_changes(rows...)
        checks["delta_decreasing"]=rows[3]["change_K"]<=rows[2]["change_K"]+1e-9
        checks["stl_scale"]=prepared.plan["stl_scale"]
    end
    checks["goal_note"]=status=="grid_compared" ? "세 격자 비교 완료. 허용 온도 차 미지정으로 합격 판정은 보류합니다." :
        status=="single_grid" ? "단일 격자. 온도 수렴 근거가 없습니다." :
        status=="goal_met" ? "격자 간 변화 기준 충족. 절대오차 보증은 없습니다." :
        "격자 간 변화 목표 미달. 마지막 값은 진단용입니다."
    if nonconvex && checks["trend_reversal"]
        checks["goal_note"]="관측 온도 변화 방향이 뒤바뀌어 수렴을 확인할 수 없습니다."
    end
    schedule.delta===nothing || (checks["goal_delta_K"]=schedule.delta)
    (;result,checks,plan=prepared.plan)
end
