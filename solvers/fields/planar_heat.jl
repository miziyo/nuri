# 두께 방향으로 일정한 재료, 체적 발열 및 측면 경계만 허용한다. 두 단면은 단열이다.
struct PlaneHeatResult{S}
    domain::PlaneDomain
    solution::S
    values_K::Vector{Float64}
    z_variation_K::Float64
    probes::Vector{Pair{String,Float64}}
    decisions::NuriCore.DecisionLog
end

function thermal_selector(item,domain,features)
    if haskey(item,"face") == haskey(item,"hole")
        throw(ArgumentError("열 경계는 바깥 면 face 또는 구멍 이름 hole 중 하나로 지정합니다."))
    end
    span = domain.span_m
    scale = max(maximum(abs,domain.lower),maximum(abs,domain.upper),span)
    tolerance = max(1.e-8*domain.h_m,64*eps(scale))
    if haskey(item,"face")
        face = item["face"]
        axis,lower = wall_axis(face)
        edge = lower ? domain.lower[axis] : domain.upper[axis]
        return "face/"*face,Heat.PredicateSelector(x -> abs(x[axis]-edge)<=tolerance)
    end
    name = item["hole"]
    if !isa(name,AbstractString) || isempty(strip(name))
        throw(ArgumentError("구멍 이름은 비어 있지 않은 문자열이어야 합니다."))
    end
    target = findfirst(feature -> get(feature,"name",nothing)==name,features)
    if target === nothing
        throw(ArgumentError("이름이 $(name)인 구멍을 찾을 수 없습니다."))
    end
    for index in eachindex(features)
        if index != target && feature_gap(features[target],features[index]) <= tolerance
            throw(ArgumentError("겹치거나 맞닿은 구멍은 개별 열 경계로 구분할 수 없습니다."))
        end
    end
    function on_hole(point)
        # 계산 두께 양면의 적분점과 사각형 외곽은 구멍의 옆면에 포함하지 않는다.
        if point[3]<=tolerance || point[3]>=span-tolerance
            return false
        end
        for axis in 1:2
            if point[axis]<=domain.lower[axis]+tolerance || point[axis]>=domain.upper[axis]-tolerance
                return false
            end
        end
        # 잘린 요소의 평면 근사에서 적분점은 실제 곡면보다 안쪽에 있을 수 있다.
        # 분리된 경계 중 실제 부호 거리의 절댓값이 가장 작은 것을 고른다.
        closest = argmin(i -> abs(void_distance(features[i],point)),eachindex(features))
        return closest == target
    end
    return "hole/"*name,Heat.PredicateSelector(on_hole)
end

function thermal_boundaries(params, domain)
    features = get(get(params,"geometry",Dict()),"shapes",Any[])
    conditions = Heat.ThermalBoundaryCondition[]
    faces = Set{String}()
    for item in get(params,"boundary",Any[])
        key,selector = thermal_selector(item,domain,features)
        if key in faces
            throw(ArgumentError("$(key) 경계가 두 번 지정됐습니다."))
        end
        push!(faces,key)
        kind = required(item,"kind")
        if kind == "temperature"
            check_keys(item,("face","hole","kind","temperature"),"boundary")
            push!(conditions,Heat.TemperatureBC(selector,finite_number(required(item,"temperature"),"temperature")))
        elseif kind == "heat_flux"
            check_keys(item,("face","hole","kind","flux"),"boundary")
            push!(conditions,Heat.HeatFluxBC(selector,finite_number(required(item,"flux"),"flux")))
        elseif kind == "convection"
            check_keys(item,("face","hole","kind","h","ambient"),"boundary")
            coefficient = positive_number(required(item,"h"),"boundary.h")
            ambient = finite_number(required(item,"ambient"),"ambient")
            push!(conditions,Heat.ConvectionBC(selector,coefficient,ambient))
        else
            throw(ArgumentError("열 경계는 temperature, heat_flux 또는 convection을 선택합니다."))
        end
    end
    return conditions
end

# C는 기존 Q1의 걸린 절점과 작은 조각 보정이다. P는 같은 (x,y)의 자유 절점을 한 열에 묶는다.
# C₂ = C P 로 조립하므로 z 양면의 온도 일치는 사후 평균이 아닌 이산화의 제약이다.
function plane_heat_space(space, domain)
    columns = Dict{Tuple{Int,Int},Int}()
    ids = Int[]
    representatives = Int[]
    for node in space.free_nodes
        point = space.node_positions[node]
        key = ntuple(i -> round(Int,(point[i]-domain.lower[i])/domain.h_m),2)
        if !haskey(columns,key)
            push!(representatives,node)
            columns[key] = length(representatives)
        end
        push!(ids,columns[key])
    end
    projection = sparse(1:length(ids),ids,ones(length(ids)),length(ids),length(representatives))
    constraint = space.constraint * projection
    return Heat.Q1Space(space.tree,space.shape,space.elements,space.element_corners,space.element_sizes,
        space.quadratures,space.volume_fractions,space.element_nodes,space.node_positions,
        constraint,representatives,space.hanging_count,space.extrapolated_count,
        space.aggregation_threshold,space.finest_level,space.element_index)
end

function layer_variation(space, values, domain)
    seen = Dict{Tuple{Int,Int},Float64}()
    error = 0.0
    for (node,point) in enumerate(space.node_positions)
        key = ntuple(i->round(Int,(point[i]-domain.lower[i])/domain.h_m),2)
        reference = get!(seen,key,values[node])
        error = max(error,abs(reference - values[node]))
    end
    return error
end

"""
    solve_heat_plane(params; transient=false)

단열 단면을 가진 Q1 한 겹에서 ρc ∂T/∂t − ∇⋅(k∇T) = q 를 푼다.
시간 적분은 기존 후방 오일러 첫 단계와 BDF2를 사용한다. 온도 단위는 K다.
"""
function solve_heat_plane(params; transient=false)
    check_keys(params,("case","domain","geometry","mesh","material","source","boundary","probe","time","initial"),"heat2d")
    log = NuriCore.DecisionLog()
    domain = plane_domain(params,log,:heat)
    shape = solid_profile(domain,get(get(params,"geometry",Dict()),"shapes",Any[]))
    material = required(params,"material")
    check_keys(material,("conductivity","density","specific_heat"),"material")
    k = positive_number(required(material,"conductivity"),"conductivity")
    generation = get(params,"source",Dict())
    check_keys(generation,("volumetric",),"source")
    source = finite_number(get(generation,"volumetric",0.),"source.volumetric")
    if !transient && (haskey(params,"time") || haskey(params,"initial"))
        throw(ArgumentError("정상 열 해석에는 time, initial을 사용하지 않습니다."))
    end
    capacity = 0.0
    initial = 0.0
    if transient
        density = positive_number(required(material,"density"),"density")
        capacity = density * positive_number(required(material,"specific_heat"),"specific_heat")
        initial_table = required(params,"initial")
        check_keys(initial_table,("temperature",),"initial")
        initial = finite_number(required(initial_table,"temperature"),"initial.temperature")
    end
    conditions = thermal_boundaries(params,domain)
    problem = Heat.HeatProblem3D(shape; conductivity_W_mK=k, source_W_m3=source,
        density_heat_capacity_J_m3K=capacity, initial_temperature_K=initial, boundary_conditions=conditions)
    h = domain.h_m
    tree = Heat.uniform_heat_octree(shape,0;root_size_m=h)
    space = plane_heat_space(Heat.Q1Space(problem,tree),domain)
    if transient
        time = required(params,"time")
        check_keys(time, ("end_time","time_step","save_every"),"time")
        duration = positive_number(required(time,"end_time"),"end_time")
        step = NuriCore.decide_setting!(log,time,"time_step";name="time.time_step") do
            # 확산 시간과 전체 구간으로 정수 시간 단계를 정한다. 안정성 한계가 아닌 정확도용 초기값이다.
            steps = max(20,ceil(Int,duration * k / (capacity*h^2)))
            (duration/steps, "한 칸의 열 확산 시간 ρch²/k 이하로 정수 $(steps)단계를 사용합니다.")
        end
        step = positive_number(step,"time.time_step")
        save_every = get(time,"save_every",max(1,round(Int,duration/step/20)))
        if !isa(save_every, Integer) || save_every isa Bool || save_every < 1
            throw(ArgumentError("save_every는 양의 정수여야 합니다."))
        end
        solution = Heat.solve_transient(problem, space; end_time_s=duration, time_step_s=step, save_every=save_every)
        values = solution.temperatures_K[end]
    else
        solution = Heat.solve_steady(problem,space)
        values = solution.temperature_K
    end
    # 단열 이외의 조건이 격자에서 완전히 사라지면 사용자에게 알린다.
    if !isempty(conditions)
        areas = zeros(length(conditions))
        for (element,entries) in enumerate(solution.operator.surface_conditions)
            for (point,index) in enumerate(entries)
                if index > 0
                    areas[index] += space.quadratures[element].surface_weights[point]
                end
            end
        end
        if any(area -> !isfinite(area) || area <= 0,areas)
            throw(ArgumentError("적분할 면적이 없는 열 경계가 있습니다. 격자 크기와 형상을 확인하세요."))
        end
    end
    variation = layer_variation(space,values,domain)
    result = PlaneHeatResult(domain,solution,values,variation,Pair{String,Float64}[],log)
    for probe in get(params,"probe",Any[])
        check_keys(probe,("name","point"),"probe")
        temperature = thermal_point(result,required(probe,"point")).temperature_K
        push!(result.probes,String(required(probe,"name"))=>temperature)
    end
    return result
end

"""
    thermal_point(result, xy)

최종 온도 T (K)와 면 내 열 유속 −k ∇T (W/m²)를 반환한다.
"""
function thermal_point(result::PlaneHeatResult, xy)
    operator = result.solution.operator
    point = interior_point(result.domain,operator.problem.shape,xy)
    field = Heat.evaluate_field(operator.space,result.values_K,point)
    if field === nothing
        throw(ArgumentError("온도 표본을 담는 활성 요소를 찾을 수 없습니다."))
    end
    temperature, gradient = field
    flux = ntuple(i->-operator.problem.conductivity_W_mK * gradient[i],2)
    return (temperature_K=temperature,heat_flux_W_m2=flux)
end
