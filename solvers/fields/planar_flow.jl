# 폭이 2h인 MAC 격자를 대칭면으로 닫는다. 2차원 문제의 입구 포물선은 면 내 방향에만 적용한다.
struct PlaneFlowResult
    domain::PlaneDomain
    native::Flow.FlowCaseResult
    report::Vector{Pair{String,Float64}}
    layer_difference_m_s::Float64
    span_velocity_m_s::Float64
    decisions::NuriCore.DecisionLog
end

function plane_boundary(entry,face)
    if entry isa AbstractString
        if entry ∉ ("wall","slip","outflow")
            throw(ArgumentError("잘못된 유동 경계 $(entry)"))
        end
        return entry
    end
    axis, lower = wall_axis(face)
    kind = required(entry,"type")
    converted = Dict{String,Any}(entry)
    if kind == "inflow_parabolic"
        check_keys(entry,("type","peak_velocity","time_profile"),face)
        converted["profile_axes"] = [3-axis]
        converted["peak_velocity"] = positive_number(required(entry,"peak_velocity"),"peak_velocity")
    elseif kind == "wall" || kind == "inflow"
        check_keys(entry,("type","velocity"),face)
        velocity = kind == "wall" && !haskey(entry,"velocity") ? (0.,0.,0.) : inplane_vector(entry,"velocity")
        if kind == "wall" && velocity[axis] != 0
            throw(ArgumentError("고정된 채널의 이동 벽에는 접선 방향 속도만 지정합니다."))
        end
        if kind == "inflow" && (lower ? velocity[axis] <= 0 : velocity[axis] >= 0)
            throw(ArgumentError("유입 방향이 해석 영역 안쪽을 향해야 합니다."))
        end
        converted["velocity"] = collect(velocity)
    elseif kind == "outflow" || kind == "slip"
        check_keys(entry,("type",),face)
    else
        throw(ArgumentError("알 수 없는 평면 유동 경계 $(kind)"))
    end
    return converted
end

function plane_flow_geometry(features,domain)
    span = domain.span_m
    shapes = Dict{String,Any}[]
    for item in features
        center = [item["center"]...,span/2]
        if item["type"] == "circle"
            push!(shapes,Dict("type"=>"cylinder","center"=>center,"axis"=>[0.,0.,1.],
                              "radius"=>item["radius"],"length"=>5*span))
        else
            push!(shapes,Dict("type"=>"box","center"=>center,"size"=>[item["size"]...,5*span]))
        end
    end
    return Dict("shapes"=>shapes)
end

function check_planarity(simulation)
    nx,ny,nz = simulation.grid.dims
    if nz != 2
        throw(ErrorException("평면 유동의 계산 두께가 두 칸과 다릅니다."))
    end
    variation = 0.0
    for axis in 1:2
        x_range = 2:(nx+1+(axis==1))
        y_range = 2:(ny+1+(axis==2))
        for j in y_range
            for i in x_range
                difference = simulation.u[i,j,2,axis]-simulation.u[i,j,3,axis]
                variation = max(variation,abs(difference))
            end
        end
    end
    normal = maximum(abs,view(simulation.u,2:nx+1,2:ny+1,2:nz+2,3))
    return variation,normal
end

# 평면 원기둥과 사각 기둥의 내부를 유체 측정점으로 처리하지 않는다. 벽 위의 표본은 허용한다.
function check_fluid_point(domain,features,point)
    if any(axis->point[axis]<domain.lower[axis] || point[axis]>domain.upper[axis],1:2)
        throw(ArgumentError("유동 측정 좌표가 해석 영역 밖입니다."))
    end
    tolerance = 64*eps(Float64)*max(maximum(abs,point),domain.h_m)
    for item in features
        distance = void_distance(item,point)
        if distance < -tolerance
            throw(ArgumentError("유동 측정 좌표가 물체 내부입니다."))
        end
    end
end

function plane_report(params,domain,log)
    features = get(get(params,"geometry",Dict()),"shapes",Any[])
    report = Dict{String,Any}(get(params,"report",Dict()))
    check_keys(report,("reference_velocity","reference_length","force_box_margin","force_method","probes","pressure_differences"),"report")
    method = get(report,"force_method","control_volume")
    if method ∉ ("control_volume","heun_balance")
        throw(ArgumentError("평면 힘 계산은 control_volume 또는 heun_balance를 선택합니다."))
    end
    if method == "heun_balance" && !isdefined(Flow,:MACForceRecorder)
        throw(ArgumentError("평면 heun_balance에는 균일 MAC 힘 기록기 패치가 필요합니다."))
    end
    if haskey(report,"force_box_margin")
        margin = report["force_box_margin"]
        if !isa(margin,Integer) || isa(margin,Bool) || margin < 1
            throw(ArgumentError("검사체적 여유 칸 수는 양의 정수여야 합니다."))
        end
    end
    if haskey(report,"reference_length") || haskey(report,"reference_velocity")
        length_m = positive_number(required(report,"reference_length"),"reference_length")
        report["reference_velocity"] = positive_number(required(report,"reference_velocity"),"reference_velocity")
        report["reference_area"] = length_m*domain.span_m
        push!(log,NuriCore.SettingDecision("report.reference_area",report["reference_area"],:auto,
            "힘 계수의 계산 단면은 기준 길이 × MAC 격자 두께입니다. 실제 힘은 지정 두께로 환산합니다."))
    end
    for (key,coordinates) in (("probes",("point",)),("pressure_differences",("first","second")))
        converted = Dict{String,Any}[]
        for item in get(report,key,Any[])
            check_keys(item,("name",coordinates...),key)
            name = required(item,"name")
            if !isa(name,AbstractString) || isempty(strip(name)) || occursin(r"^force_[xyz]_N(?:_(?:max|min|mean))?$",name)
                throw(ArgumentError("측정점 이름은 비어 있거나 내장 힘 단위 이름과 같으면 안 됩니다."))
            end
            output = Dict{String,Any}("name"=>String(name))
            for field in coordinates
                point = pair_values(required(item,field),field)
                check_fluid_point(domain,features,point)
                output[field] = [point...,domain.span_m/2]
            end
            push!(converted,output)
        end
        report[key] = converted
    end
    return report
end

"""
    solve_flow_plane(params)

∂u/∂t + ∇⋅(u⊗u) = −∇p/ρ + ν∇²u, ∇⋅u = 0인 비압축성 유동을 푼다.
2차원 형상을 z로 관통시킨다. z 양면은 미끄럼 벽이다. 층 사이의 차이와 면 밖 속도도 반환한다.
"""
function solve_flow_plane(params)
    check_keys(params,("case","domain","geometry","grid","fluid","boundary","time","report"),"flow2d")
    log = NuriCore.DecisionLog()
    domain = plane_domain(params,log,:flow)
    if minimum(domain.upper .- domain.lower) < domain.span_m
        throw(ArgumentError("평면 방향마다 적어도 두 MAC 칸이 필요합니다."))
    end
    plain = Dict{String,Any}()
    plain["domain"] = Dict("lower"=>[domain.lower...,0.0],"upper"=>[domain.upper...,domain.span_m])
    features = get(get(params,"geometry",Dict()),"shapes",Any[])
    if !isempty(features)
        plain["geometry"] = plane_flow_geometry(features,domain)
    end
    plain["grid"] = Dict("cell_size"=>domain.h_m,"type"=>"uniform")
    fluid = required(params,"fluid")
    check_keys(fluid, ("viscosity","density"), "fluid")
    plain["fluid"] = Dict("viscosity"=>positive_number(required(fluid,"viscosity"),"viscosity"),
                          "density"=>positive_number(get(fluid,"density",1.),"density"))
    boundaries = required(params,"boundary")
    check_keys(boundaries,SIDES,"boundary")
    adapted = Dict{String,Any}("z_min"=>"slip","z_max"=>"slip")
    for (side,entry) in boundaries
        adapted[side] = plane_boundary(entry,side)
    end
    types = [entry isa AbstractString ? entry : entry["type"] for entry in values(adapted)]
    if any(t->startswith(t,"inflow"),types) && "outflow" ∉ types
        throw(ArgumentError("유입 조건에는 유출 경계가 필요합니다."))
    end
    plain["boundary"] = adapted
    plain["time"] = get(params,"time",Dict())
    check_keys(plain["time"],("mode","scheme","initial","cfl","end_time","steady_tolerance","statistics_start"),"time")
    # 실제 균일 격자의 영역이 달라지면 표본의 유효 범위와 형상 포함 여부도 다시 확인한다.
    _,fit_upper = Flow.fit_grid(plain["domain"]["lower"],plain["domain"]["upper"],domain.h_m,NuriCore.DecisionLog())
    effective = PlaneDomain(domain.lower,(fit_upper[1],fit_upper[2]),domain.thickness_m,domain.h_m,domain.span_m)
    for item in features
        for axis in 1:2
            half_size = item["type"] == "circle" ? item["radius"] : item["size"][axis]/2
            if item["center"][axis]+half_size >= effective.upper[axis]
                throw(ArgumentError("격자에 맞춘 영역 경계가 물체와 만납니다. 더 작은 grid.cell_size를 지정하세요."))
            end
        end
    end
    plain["report"] = plane_report(params,domain,log)
    for key in ("probes","pressure_differences")
        for entry in plain["report"][key]
            for name in ("point","first","second")
                if haskey(entry,name)
                    check_fluid_point(effective,features,entry[name][1:2])
                end
            end
        end
    end
    # 2D 크기 결정 이유를 3D 변환에서 생기는 중복 항목과 분리한다.
    native = Flow.run_flow3d(plain)
    for decision in native.decisions.decisions
        if decision.name != "grid.cell_size"
            push!(log,decision)
        end
    end
    simulation = native.simulation
    variation,normal = check_planarity(simulation)
    ratio = domain.thickness_m/domain.span_m
    report = Pair{String,Float64}[]
    for (name,value) in native.report
        if occursin(r"^force_[xyz]_N(?:_(?:max|min|mean))?$",name)
            value *= ratio
        end
        push!(report,name=>value)
    end
    return PlaneFlowResult(effective,native,report,variation,normal,log)
end
