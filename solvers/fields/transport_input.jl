# 저장장과 직결 계산에 같은 유체 마스크와 입출구 검사를 적용한다.
function transport_boundaries(tables,shell,patches,flow)
    if !(tables isa AbstractVector) || !(3<=length(tables)<=length(patches))
        invalid("열 입구, 출구와 모든 벽을 [[boundary]]에 명시하세요")
    end
    owner = zeros(Int,length(patches))
    names = String[]
    laws = Any[]
    ports = zeros(Int,2)
    for (idx,table) in enumerate(tables)
        if !(table isa AbstractDict)
            invalid("열 경계 표가 필요합니다")
        end
        name = get(table,"name","")
        if !(name isa String) || isempty(strip(name)) || name in names
            invalid("경계 이름 누락 또는 중복")
        end
        kind = get(table,"kind","")
        role = kind=="inlet" ? 1 : kind=="outlet" ? 2 : 3
        if get(table,"surface","")=="remaining" && (idx!=length(tables) || role!=3)
            invalid("remaining은 마지막 벽 조건에만 허용합니다")
        end
        selected = patch_choice(table,patches,shell,flow.base,owner)
        if isempty(selected)
            invalid("빈 열 경계")
        end
        for id in selected
            if owner[id]!=0 || flow.roles[id]!=role
                invalid("열·유동 입출구 방향 또는 벽 불일치, 중복 선택 $name")
            end
            owner[id] = idx
        end
        if role==3
            push!(laws,mixed_law(table))
        else
            ports[role] = idx
            if get(table,"outflow","")!="zero_gradient"
                invalid("유출 시 전도 조건 outflow=zero_gradient를 명시하세요")
            end
            keys = ["name","kind","surface","at","surfaces","outflow"]
            if role==1
                allowed(table,vcat(keys,["temperature","inflow"]))
                positive(table,"temperature")
                if !(get(table,"inflow","") in ("feed","temperature"))
                    invalid("inflow는 feed 또는 temperature입니다")
                end
            else
                if get(table,"backflow","")=="reject"
                    allowed(table,vcat(keys,["backflow"]))
                elseif get(table,"backflow","")=="feed"
                    allowed(table,vcat(keys,["backflow","backflow_temperature"]))
                    positive(table,"backflow_temperature")
                else
                    invalid("출구 역류 처리 backflow=reject 또는 feed를 명시하세요")
                end
            end
            push!(laws,nothing)
        end
        push!(names,name)
    end
    if any(iszero,owner) || any(iszero,ports)
        invalid("열 경계 누락. 입출구 및 단열도 명시하세요")
    end
    # 맞닿은 서로 다른 고정 온도는 선 모서리에서 열류 적분이 발산할 수 있다.
    fixed = Dict{Int,Float64}()
    for (id,patch) in enumerate(patches)
        item = tables[owner[id]]
        if item["kind"]=="temperature" || get(item,"inflow","")=="temperature"
            for t in patch.triangles, v in shell.mesh.triangles[t]
                if get!(fixed,v,item["temperature"])!=item["temperature"]
                    invalid("서로 다른 고정 온도가 모서리에서 맞닿습니다")
                end
            end
        end
    end
    return (;names,laws,tables,owner,ports)
end

function check_transport_field(field,flow,heat_capacity,k)
    mesh = field.mesh
    expected = duct_topology(flow,4)
    if mesh.grid.dims!=expected.grid.dims || mesh.grid.origin!=expected.grid.origin ||
        mesh.grid.h!=expected.grid.h || mesh.cells!=expected.cells ||
        mesh.faces!=expected.faces || mesh.ports!=expected.ports
        invalid("STL 형상·격자·활성 셀·입출구 방향이 저장 MAC과 다릅니다. 네 배 분할 공유면이 필요합니다")
    end
    speed = field.velocity_m_s
    dx = mesh.grid.h
    peak = maximum(abs,speed)
    pe = heat_capacity*peak*dx/k
    if !isfinite(pe) || pe>2
        invalid("최종 셀 페클레 수 $pe 초과. 한도 2, 더 미세한 유동장 또는 물성을 확인하세요")
    end
    maxima = [maximum(i->abs(duct_face(field,slot,i)),eachindex(field.pressure_Pa)) for slot in 1:6]
    re = norm(max.(maxima[1:2:end],maxima[2:2:end]))*flow.span/flow.nu
    re<=(flow.inertia ? 1. : 0.1) || invalid("저장장 저Re 범위 초과")
    q = -port_flux(mesh,speed,1)
    if sign(q)!=sign(flow.target)
        invalid("저장 유동과 구동 방향 불일치")
    end
    if flow.drive=="flow_m3_s" && abs(q/flow.target-1)>1e-7
        invalid("지정 유량과 저장장 불일치")
    end
    # 기존 안장점 행렬에 저장한 속도와 압력을 대입한다. 유동을 다시 풀지 않는다.
    blocks = duct_blocks(mesh)
    x = vcat(speed,field.pressure_Pa.*(dx/flow.mu))
    residual = blocks.saddle*x
    if flow.inertia
        residual[1:mesh.count] .+= dx/flow.nu .* duct_transport(mesh,speed)
    end
    inlet = zeros(mesh.count)
    for (id,side,role) in mesh.ports
        if role==1
            inlet[id] = -side
        end
    end
    scale = flow.drive=="flow_m3_s" ? dot(inlet,view(residual,1:mesh.count))/dot(inlet,inlet) : flow.target*dx/flow.mu
    residual[1:mesh.count] .-= inlet.*scale
    error = norm(residual)/(abs(scale)*norm(inlet))
    if !(scale*q>0 && isfinite(error) && error<=1e-7)
        invalid("저장 MAC 운동량·압력차·셀 질량 검사 실패 $error")
    end
    loss = flow.mu*dx*dot(speed,blocks.viscous*speed)
    kinetic = flow.density*dx^2*sum(side*speed[id]^3 for (id,side,_) in mesh.ports)/2
    power = q*scale*flow.mu/dx
    abs(power-loss-(flow.inertia ? kinetic : 0.))<=1e-7*power || invalid("저장 유동 동력 수지 불일치")
    return (;pe,q,error,re,pressure_drop_Pa=scale*flow.mu/dx)
end

function prepare_transport(model,params,options)
    allowed(options,("units","duct_energy","goal_delta_K","max_cells","max_iterations","max_memory_MiB"))
    allowed(params,("fluid","transport","boundary","probe"))
    options_flow = get(params,"transport",Dict())
    allowed(options_flow,("flow_case","field"))
    path = get(options_flow,"flow_case","")
    if !(path isa String) || !isfile(path)
        invalid("transport.flow_case에 원래 STL 유동 입력이 필요합니다")
    end
    flow_model = load_field_case(path)
    if flow_model.solver!="flow3d" || get(get(flow_model.params,"auto3d",Dict()),"stl_duct",false)!==true
        invalid("stl_duct=true인 flow3d만 지원합니다")
    end
    prepared = prepare_auto3d(flow_model)
    flow = prepared.stl_duct
    cap = mixed_int(options,"max_cells",32768,32768)
    if last(flow.ratios)!=4 || last(flow.base.counts)>cap
        invalid("격자·메모리 예산 부족. 네 배 유동 격자와 열 3단계에 $(last(flow.base.counts))개 배경 셀이 필요합니다")
    end
    # 희소 유동 조립·잔차와 열 조립 벡터, 면 기록, 파일 변환용 작업공간의 보수적 계획값.
    # Julia 실행기, 컴파일러와 패키지 캐시 메모리는 포함하지 않는다.
    memory = mixed_int(options,"max_memory_MiB",512,4096)
    estimate = 64+cld(8192*last(flow.base.counts),1024^2)
    estimate<=memory || invalid("작업 배열 메모리 예산 초과. 예상 $estimate MiB, 허용 $memory MiB")
    iterations = mixed_int(options,"max_iterations",1000,3000)
    goal = positive(options,"goal_delta_K")
    fluid = get(params,"fluid",Dict())
    allowed(fluid,("density","viscosity","specific_heat","conductivity"))
    if positive(fluid,"density")!=flow.density || positive(fluid,"viscosity")!=flow.nu
        invalid("열과 유동의 밀도·동점도 불일치")
    end
    cp = positive(fluid,"specific_heat")
    k = positive(fluid,"conductivity")
    capacity = flow.density*cp
    if !(0<capacity<Inf && 0<capacity/k<Inf && 0<k/capacity<Inf && 0<k*flow.base.h/4<Inf)
        invalid("열 물성 수치 범위 오류")
    end
    shell = automatic_shape(flow_model.params;check_orientation=true)
    patches = mixed_patches(shell)
    bc = transport_boundaries(get(params,"boundary",nothing),shell,patches,flow)
    probe = get(params,"probe",Dict())
    allowed(probe,("point",))
    point = Tuple(vector3(get(probe,"point",nothing),"열 관측점"))
    if Geo.signed_distance(shell,point)>-0.9flow.base.h
        invalid("열 관측점은 첫 셀 폭의 0.9배 이상 유체 안쪽에 두세요")
    end
    stored = haskey(options_flow,"field")
    field = nothing
    details = nothing
    if stored
        file = options_flow["field"]
        field = read_duct_field(file)
        header = TOML.parsefile(file)
        if get(header,"case",nothing)!=flow_model.name || get(header,"model",nothing)!=prepared.plan["model"] ||
            get(header,"density_kg_m3",nothing)!=flow.density || get(header,"viscosity_m2_s",nothing)!=flow.nu
            invalid("저장장 이름·유동 모델·물성 불일치")
        end
        details = check_transport_field(field,flow,capacity,k)
    end
    if stored && bc.tables[bc.ports[2]]["backflow"]=="reject" &&
        any(side*field.velocity_m_s[id]<0 for (id,side,role) in field.mesh.ports if role==2)
        invalid("저장장 출구 역류 발생. 공급 온도와 backflow=feed가 필요합니다")
    end
    if flow.target<0 && bc.tables[bc.ports[2]]["backflow"]=="reject"
        invalid("음수 구동에는 출구의 역류 공급 온도가 필요합니다")
    end
    reference = positive(bc.tables[bc.ports[1]],"temperature")
    plan = Dict{String,Any}("case"=>model.name,"solver"=>model.solver,"units"=>"SI",
        "method"=>"정상 유한체적 대류·전도, 공유면 질량 유량과 IC(0) 전처리 BiCGSTAB",
        "reason"=>"유체 격자 면을 중복 보간하지 않습니다. 셀 Pe가 2 이하이면 중앙차분, 초과 면에는 지수 맞춤을 씁니다. 최대 Pe가 0.01 미만이면 전역 열수지로 상수 모드를 분리합니다.",
        "flow_source"=>stored ? "stored" : "direct","flow_case"=>flow_model.name,
        "flow_model"=>prepared.plan["model"],"drive"=>flow.drive,"target"=>flow.target,
        "unit_detail"=>"m, kg/s, K, W, W/m². 벽 열량은 유체 쪽이 양수입니다.",
        "density_kg_m3"=>flow.density,"viscosity_m2_s"=>flow.nu,"specific_heat_J_kgK"=>cp,"conductivity_W_mK"=>k,
        "diffusivity_m2_s"=>k/capacity,"reference_K"=>reference,"probe_m"=>collect(point),
        "estimated_workspace_MiB"=>estimate,"max_memory_MiB"=>memory,
        "grid_reason"=>"STL 면이 정렬되는 기저 격자에서 1·2·4배로 분할합니다. 4배 MAC의 질량 유량을 합산하며 최종 Pe 또는 예산 초과 시 거부합니다.",
        "max_cells"=>cap,"max_iterations"=>iterations,"divisions"=>flow.base.divisions.*[1,2,4],
        "grid_m"=>flow.base.h./[1,2,4],"background_cells"=>flow.base.counts,
        "peak_cell_Pe_limit"=>2.0,"thermal_boundaries"=>bc.tables,"patches"=>prepared.plan["patches"],
        "goal_delta_K"=>goal,"criterion"=>"혼합 출구와 내부 관측 온도 변화, 벽별 열량 변화 2% 또는 1 µW, 감소 추세와 셀·전체 수지를 확인합니다.")
    if stored
        plan["checked_flow_residual"] = details.error
        plan["peak_cell_Pe"] = details.pe
    end
    transport = (;flow,prepared,field,details,bc,point,k,cp,capacity,reference,iterations,goal,patches)
    return (;plan,transport)
end
