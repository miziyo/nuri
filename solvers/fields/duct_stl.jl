# 물밀폐 표면 안쪽 전체가 유체다. STL 면 선택과 격자 검사는 혼합 열경계와 공유한다.
function duct_roles(tables,shell,patches,base)
    if !(tables isa AbstractVector) || length(tables)<3 || length(tables)>length(patches)
        invalid("입구, 출구, 남은 정지벽을 [[boundary]]에 모두 지정하세요")
    end
    owner = zeros(Int,length(patches))
    for (index,table) in enumerate(tables)
        allowed(table,("kind","at","surface","surfaces"))
        role = findfirst(==(get(table,"kind","")),("inlet","outlet","no_slip"))
        if isnothing(role)
            invalid("경계 종류는 inlet, outlet, no_slip입니다")
        end
        if get(table,"surface","")=="remaining" && (index!=length(tables) || role!=3)
            invalid("remaining은 마지막 no_slip 표에만 지정하세요")
        end
        chosen = patch_choice(table,patches,shell,base,owner)
        if isempty(chosen) || (role!=3 && (length(chosen)!=1 || role in owner))
            invalid("빈 선택 또는 복수 입출구입니다. 입구와 출구를 각각 한 면으로 지정하세요")
        end
        for id in chosen
            if owner[id]!=0
                invalid("패치 $id 중복 선택")
            end
            owner[id] = role
        end
    end
    if any(iszero,owner) || any(r->!(r in owner),1:3)
        invalid("입구·출구 또는 벽 누락. 모든 면을 지정하세요")
    end
    openings = [findfirst(==(role),owner) for role in 1:2]
    # 전체 외곽 평면의 직사각형 포트와 수력 직경 4A/P.
    diameters = Float64[]
    for id in openings
        p = patches[id]
        if !any(key->key in AUTO_FACES,p.aliases)
            invalid("입출구는 외곽의 직사각형 면만 지원합니다")
        end
        points = [shell.mesh.vertices[v] for t in p.triangles for v in shell.mesh.triangles[t]]
        lengths = [maximum(x->x[i],points)-minimum(x->x[i],points) for i in 1:3 if i!=abs(p.direction)]
        if !isapprox(prod(lengths),p.area_m2;rtol=1e-9)
            invalid("입출구가 단일 직사각형이 아닙니다")
        end
        if minimum(lengths)/base.h<4-1e-8
            invalid("입출구 폭 해상도 부족. 첫 격자에 최소 네 칸이 필요합니다")
        end
        push!(diameters,2p.area_m2/sum(lengths))
    end
    vertices = [Set(v for t in patches[id].triangles for v in shell.mesh.triangles[t]) for id in openings]
    if !isdisjoint(vertices...)
        invalid("입구와 출구가 서로 닿습니다. 벽으로 분리된 두 면이 필요합니다")
    end
    return owner,openings,diameters
end

function prepare_stl_duct(model,params,options)
    haskey(params,"frame") && return prepare_frame_duct(model,params,options)
    allowed(options,("units","stl_duct","max_cells","max_iterations","max_picard"))
    allowed(params,("geometry","fluid","flow","boundary","probe"))
    geometry = get(params,"geometry",Dict())
    allowed(geometry,("stl","stl_scale"))
    if !(get(geometry,"stl",nothing) isa String)
        invalid("유체 체적의 폐합 STL 파일을 지정하세요")
    end
    positive(geometry,"stl_scale")
    fluid = get(params,"fluid",Dict())
    allowed(fluid,("density","viscosity"))
    density = positive(fluid,"density")
    nu = positive(fluid,"viscosity")
    Flow.check_flow_scales(params,nu,density)
    mu = density*nu
    flow = get(params,"flow",Dict())
    allowed(flow,("model","pressure_drop_Pa","flow_m3_s"))
    law = get(flow,"model","")
    if !(law in ("stokes","steady_laminar"))
        invalid("model에 stokes 또는 steady_laminar를 명시하세요")
    end
    inertia = law=="steady_laminar"
    if count(k->haskey(flow,k),("pressure_drop_Pa","flow_m3_s"))!=1
        invalid("압력차 또는 체적유량 중 하나만 지정하세요")
    end
    drive = haskey(flow,"flow_m3_s") ? "flow_m3_s" : "pressure_drop_Pa"
    target = number(flow,drive)
    if target==0 || !isfinite(mu) || mu<=0
        invalid("0 구동에서는 저항을 판정할 수 없습니다. 점도와 구동 크기를 확인하세요")
    end
    cap = mixed_int(options,"max_cells",32768,32768)
    limit = mixed_int(options,"max_iterations",1000,2000)
    outer = mixed_int(options,"max_picard",12,30)
    shell = automatic_shape(params;check_orientation=true)
    patches = mixed_patches(shell)
    base = mixed_grid(shell,patches,32768)
    counts = [prod(size(base.mask))*r^3 for r in 1:4]
    if counts[3]>cap
        invalid("최소 세 격자에 필요한 배경 셀 $(counts[3])개가 예산 $cap 초과")
    end
    ratios = counts[4]<=cap ? [1,2,3,4] : [1,2,3]
    roles,openings,diameters = duct_roles(get(params,"boundary",nothing),shell,patches,base)
    areas = [patches[id].area_m2 for id in openings]
    span = base.h*base.divisions
    if drive=="flow_m3_s" && abs(target)/minimum(areas)*span/nu>(inertia ? 1. : 0.1)
        invalid("지정 유량이 저Re 범위를 초과합니다")
    end
    if haskey(params,"probe")
        allowed(params["probe"],("point",))
        point = Tuple(vector3(get(params["probe"],"point",nothing),"probe.point"))
    else
        box = Geo.bounding_box(shell)
        middle = (box.lo.+box.hi)./2
        candidates = [base.origin.+(Tuple(c).-0.5).*base.h for c in findall(base.mask)]
        point = argmin(x->(round(Geo.signed_distance(shell,x)/base.h;digits=8),Geo.norm3(x.-middle),x),candidates)
    end
    if Geo.signed_distance(shell,point)>-0.9base.h
        invalid("관측점은 첫 격자 간격의 0.9배 이상 벽에서 떨어진 유체 내부에 두세요")
    end
    catalog = [Dict("id"=>id,"kind"=>("inlet","outlet","no_slip")[roles[id]],
        "normal"=>[abs(p.direction)==a ? sign(p.direction) : 0 for a in 1:3],
        "area_m2"=>p.area_m2,"center_m"=>collect(p.center_m),"aliases"=>p.aliases) for (id,p) in enumerate(patches)]
    config = (;base,roles,openings,diameters,areas,span,point,density,nu,mu,inertia,drive,target,limit,outer,ratios)
    plan = Dict{String,Any}("case"=>model.name,"solver"=>model.solver,"units"=>"SI","model"=>law,
        "method"=>"3D MAC 면 속도·셀 압력, 대칭 안장점 MINRES, IC(0) 속도 전처리",
        "reason"=>"STL 평면을 정확히 정렬하고 내부면 유량을 공유해 각 유체 셀에서 비압축성을 강제합니다.",
        "physics"=>inertia ? "정상 층류, 반대칭 대류항과 Picard 반복" : "정상 Stokes, 관성항 생략",
        "unit_detail"=>"m, s, Pa, m³/s, W. viscosity는 동점도(m²/s), 압력은 출구 기준입니다.",
        "inertia"=>inertia,"density_kg_m3"=>density,"viscosity_m2_s"=>nu,"dynamic_viscosity_Pa_s"=>mu,
        "drive"=>drive,drive=>target,"probe_m"=>collect(point),"port_area_m2"=>areas,"hydraulic_diameter_m"=>diameters,
        "patches"=>catalog,"volume_m3"=>shell.volume_m3,"surface_m2"=>shell.area_m2,
        "stl_scale"=>geometry["stl_scale"],"origin_m"=>collect(base.origin),
        "divisions"=>ratios.*base.divisions,"spacing_m"=>base.h./ratios,"background_cells"=>counts[ratios],
        "active_cells"=>count(base.mask).*ratios.^3,"max_cells"=>cap,"max_iterations"=>limit,"max_picard"=>outer,
        "boundary_note"=>"벽은 정지 무미끄럼, 입출구는 접선 영속도와 법선 압력 하중입니다. 음수 구동은 역방향입니다.",
        "re_limit"=>inertia ? 1. : 0.1,"criterion"=>"세 격자 이상에서 구동 응답 2%, 관측 속도 3%, 관측 압력차 비율 1%p 이내와 변화 감소")
    return (;plan,stl_duct=config)
end

struct DuctField
    mesh::DuctTopology
    velocity_m_s::Vector{Float64}
    pressure_Pa::Vector{Float64}
end

# 가장 낮은 쪽 면과 높은 쪽 면을 같은 축의 양의 방향으로 표시한다.
function duct_face(field,slot,id)
    index = field.mesh.faces[slot,id]
    return index==0 ? 0.0 : field.velocity_m_s[index]
end

"""
    duct_sample(field, point_m)

내부 관측점에서 각 엇갈린 위치에 대해 Σ wᵢ fᵢ로 보간한 속도(m/s)와 압력(Pa)을 반환한다.
"""
function duct_sample(field::DuctField,point_m)
    point = Tuple(vector3(collect(point_m),"관측점"))
    mesh = field.mesh
    position = (point.-mesh.grid.origin)./mesh.grid.h .+ 0.5
    values = zeros(4)
    for component in 1:4
        coordinate = ntuple(i->position[i]+(i==component ? 0.5 : 0.),3)
        start = floor.(Int,coordinate)
        fraction = coordinate.-start
        for shift in CartesianIndices((0:1,0:1,0:1))
            weight = prod(shift[i]==0 ? 1-fraction[i] : fraction[i] for i in 1:3)
            if weight<=1e-13
                continue
            end
            cell = CartesianIndex(start)+shift
            id = get(mesh.cells,cell,0)
            if id>0
                value = component==4 ? field.pressure_Pa[id] : duct_face(field,2component-1,id)
            elseif component<=3 && get(mesh.cells,cell-Flow.unit_offset(component),0)>0
                value = duct_face(field,2component,mesh.cells[cell-Flow.unit_offset(component)])
            else
                invalid("관측점 보간이 유체 영역을 벗어납니다")
            end
            values[component] += weight*value
        end
    end
    return (;velocity_m_s=values[1:3],pressure_Pa=values[4])
end

function duct_level(config,ratio)
    mesh = duct_topology(config,ratio)
    dx = mesh.grid.h
    blocks = duct_blocks(mesh)
    run = duct_linear_response(mesh,config,blocks)
    count = mesh.count
    speed = run.x[1:count]
    pressure = run.x[count+1:end].*(config.mu/dx)
    dp = run.scale*config.mu/dx
    field = DuctField(mesh,speed,pressure)
    sample = duct_sample(field,config.point)
    inlet = -port_flux(mesh,speed,1)
    outlet = port_flux(mesh,speed,2)
    work = dp*inlet
    if !all(isfinite,run.x) || !isfinite(work) || work<=0 || inlet*outlet<=0
        invalid("압력차·유량 부호 또는 수치 범위 오류. 양의 동력이 필요합니다")
    end
    # 보수적으로 성분별 면 최댓값의 노름과 최장 길이를 쓴다.
    maxima = zeros(3)
    near_wall = 0.
    for cell in eachindex(pressure)
        adjacent = any(slot->mesh.faces[slot,cell]==0,1:6)
        for axis in 1:3
            lo = duct_face(field,2axis-1,cell)
            hi = duct_face(field,2axis,cell)
            maxima[axis] = max(maxima[axis],abs(lo),abs(hi))
            if adjacent
                near_wall = max(near_wall,abs(lo+hi)/2)
            end
        end
    end
    indicator = norm(maxima)*config.span/config.nu
    if !isfinite(indicator) || indicator>(config.inertia ? 1. : 0.1)
        invalid("저Re 범위 초과. 최장 길이와 최대 속도 상한 기준 $indicator. 점도·구동·모델을 확인하세요")
    end
    loss = config.mu*dx*dot(speed,blocks.viscous*speed)
    kinetic = config.density*dx^2*sum(side*speed[face]^3 for (face,side,_) in mesh.ports)/2
    balance = work-loss-(config.inertia ? kinetic : 0.)
    energy_relative = abs(balance)/work
    residual = blocks.saddle*run.x
    residual[1:count] .-= run.scale.*run.inlet
    if config.inertia
        residual[1:count] .+= (dx/config.nu).*duct_transport(mesh,speed)
    end
    momentum = norm(view(residual,1:count))/(abs(run.scale)*norm(run.inlet))
    max_cell = maximum(abs,view(residual,count+1:length(residual)))
    divergence = max_cell/dx
    local_relative = max_cell/norm(maxima)
    mass_relative = abs(inlet-outlet)/abs(inlet)
    control = config.drive=="flow_m3_s" ? inlet : dp
    target_error = abs(control/config.target-1)
    if !(loss>0 && maximum((momentum,local_relative,mass_relative,energy_relative,target_error))<=1e-7)
        invalid("운동량·셀 발산·질량·동력·구동 검사 실패 $momentum $local_relative $mass_relative $energy_relative $target_error")
    end
    port_re = abs(inlet).*config.diameters./(config.areas.*config.nu)
    row = Dict{String,Any}("n"=>config.base.divisions*ratio,"h_m"=>dx,"cells"=>length(pressure),
        "unknowns"=>length(run.x),"minres_iterations"=>run.steps,"picard_iterations"=>run.outer,
        "picard_change"=>run.change,"inlet_m3_s"=>inlet,"outlet_m3_s"=>outlet,"pressure_drop_Pa"=>dp,
        "resistance_Pa_s_m3"=>dp/inlet,"mass_balance_kg_s"=>config.density*(inlet-outlet),
        "relative_mass_error"=>mass_relative,"max_divergence_s_1"=>divergence,"cell_relative"=>local_relative,
        "relative_residual"=>momentum,"pressure_power_W"=>work,"gradient_dissipation_W"=>loss,
        "kinetic_net_out_W"=>kinetic,"energy_relative"=>energy_relative,"drive_relative"=>target_error,
        "port_Re"=>port_re,"Re_bound"=>indicator,"probe_velocity_m_s"=>sample.velocity_m_s,
        "probe_pressure_Pa"=>sample.pressure_Pa,"component_max_m_s"=>maxima,
        "wall_adjacent_max_component_m_s"=>near_wall,"pressure_range_Pa"=>[minimum(pressure),maximum(pressure)])
    return (;field,row)
end

function duct_convergence(rows,config)
    failures = String[]
    for key in ("response_change","probe_velocity_change","probe_pressure_change")
        limit = key=="response_change" ? 0.02 : key=="probe_velocity_change" ? 0.03 : 0.01
        value = rows[end][key]
        if value>limit || value>max(rows[end-1][key],1e-8)
            push!(failures,"$key = $value, 한도 $limit 또는 변화 감소 조건 미달")
        end
    end
    return failures
end

function solve_stl_duct(prepared; require_finest=false)
    cfg = prepared.stl_duct
    rows = Dict{String,Any}[]
    final = nothing
    failures = String[]
    for ratio in cfg.ratios
        final = duct_level(cfg,ratio)
        row = final.row
        if !isempty(rows)
            prev = last(rows)
            key = cfg.drive=="flow_m3_s" ? "pressure_drop_Pa" : "inlet_m3_s"
            row["response_change"] = abs(prev[key]/row[key]-1)
            u = row["probe_velocity_m_s"]
            row["probe_velocity_change"] = norm(u-prev["probe_velocity_m_s"])/max(norm(u),abs(row["inlet_m3_s"])/maximum(cfg.areas))
            row["probe_pressure_change"] = abs(prev["probe_pressure_Pa"]/prev["pressure_drop_Pa"]-row["probe_pressure_Pa"]/row["pressure_drop_Pa"])
        end
        push!(rows,row)
        if length(rows)>=3
            failures = duct_convergence(rows,cfg)
            if isempty(failures) && (!require_finest || ratio==last(cfg.ratios))
                break
            end
        end
    end
    checks = copy(last(rows))
    checks["duct_levels"] = rows
    checks["state"] = isempty(failures) ? "observables_stable" : "refinement_required"
    checks["unmet"] = failures
    checks["model"] = prepared.plan["model"]
    checks["probe_m"] = collect(cfg.point)
    if hasproperty(prepared,:frame)
        checks["world"] = world_flow(prepared.frame,checks)
        checks["frame"] = prepared.plan["frame"]
    end
    checks["scope"] = "관측량의 격자 변화만 판정합니다. 벽 전단, 모서리 극값 및 열 수송은 별도 검증이 필요합니다."
    return (;result=final.field,checks,plan=prepared.plan)
end

"""
    write_duct_field(path, solved)

후속 유한체적 수송 계산을 위해 셀 압력(Pa)과 면 속도(m/s)를 저장한다.
각 셀의 외향 유량은 Q = ±u Δ²이다. 내부면은 두 셀이 같은 번호를 공유한다.
"""
function write_duct_field(path,solved)
    if ispath(path) || islink(path) || !endswith(path,".toml")
        invalid("속도장은 새 .toml 파일에만 저장합니다")
    end
    field = solved.result
    mesh = field.mesh
    data = Dict("schema"=>"nuri-duct-MAC-v1","state"=>solved.checks["state"],"case"=>solved.checks["case"],
        "units"=>"SI","model"=>solved.checks["model"],"spacing_m"=>mesh.grid.h,
        "origin_m"=>collect(mesh.grid.origin),"dims"=>collect(mesh.grid.dims),"active"=>findall(>(0),vec(mesh.cells)),
        "cell_faces"=>vec(mesh.faces),"port_faces"=>[collect(p) for p in mesh.ports],
        "velocity_m_s"=>field.velocity_m_s,"pressure_Pa"=>field.pressure_Pa,
        "density_kg_m3"=>solved.plan["density_kg_m3"],"viscosity_m2_s"=>solved.plan["viscosity_m2_s"])
    open(io->TOML.print(io,data;sorted=true),path,"w")
end

"""
    read_duct_field(path)

셀의 공유면 번호, 입출구 및 ΣQ=0을 검사한 뒤 속도장과 압력을 복원한다.
"""
function read_duct_field(path)
    if !isfile(path) || filesize(path)>16*1024^2
        invalid("속도장 파일 경로 또는 크기 오류")
    end
    data = TOML.parsefile(path)
    if get(data,"schema","")!="nuri-duct-MAC-v1" || get(data,"state","")!="observables_stable" || get(data,"units","")!="SI"
        invalid("속도장 형식·단위 오류 또는 격자 미수렴")
    end
    dims = get(data,"dims",nothing)
    if !(dims isa Vector{Int}) || length(dims)!=3 || !all(i->2<=i<=32768,dims) || prod(dims)>32768
        invalid("속도장 크기 또는 예산 오류")
    end
    grid = Flow.StaggeredGrid(Tuple(vector3(get(data,"origin_m",nothing),"원점")),positive(data,"spacing_m"),Tuple(dims))
    cells = zeros(Int,grid.dims)
    ids = get(data,"active",nothing)
    numbers = get(data,"cell_faces",nothing)
    speed = get(data,"velocity_m_s",nothing)
    pressure = get(data,"pressure_Pa",nothing)
    if !(ids isa Vector{Int}) || isempty(ids) || !issorted(ids) || !allunique(ids) || first(ids)<1 || last(ids)>length(cells) ||
       !(speed isa Vector{Float64}) || isempty(speed) || !all(isfinite,speed) || maximum(abs,speed)==0 ||
       !(pressure isa Vector{Float64}) || !all(isfinite,pressure) || length(pressure)!=length(ids) ||
       !(numbers isa Vector{Int}) || length(numbers)!=6length(ids) || !all(i->0<=i<=length(speed),numbers)
        invalid("속도장 셀 또는 수치 오류")
    end
    cells[ids] = eachindex(ids)
    faces = reshape(numbers,6,:)
    ports = NTuple{3,Int}[]
    marks = zeros(Int,length(speed))
    for record in get(data,"port_faces",[])
        if !(record isa Vector{Int}) || length(record)!=3 || !(1<=record[1]<=length(speed)) ||
           abs(record[2])!=1 || !(record[3] in (1,2)) || marks[record[1]]!=0
            invalid("입출구 면 자료 오류")
        end
        marks[record[1]] = record[2]*record[3]
        push!(ports,Tuple(record))
    end
    seen = falses(length(speed))
    speed_scale = norm(speed,Inf)
    for cell in CartesianIndices(cells)
        i = cells[cell]
        if i==0
            continue
        end
        net = 0.
        for slot in 1:6
            side = isodd(slot) ? -1 : 1
            face = faces[slot,i]
            next = get(cells,cell+side*Flow.unit_offset(cld(slot,2)),0)
            if next>0
                if face==0 || marks[face]!=0 || face!=faces[slot-side,next]
                    invalid("공유면 불일치")
                end
            elseif face==0
                continue
            elseif sign(marks[face])!=side
                invalid("경계 법선 불일치")
            end
            if next==0 || side==1
                if seen[face]
                    invalid("중복 면")
                end
                seen[face] = true
            end
            net += side*speed[face]
        end
        if abs(net)>1e-7speed_scale
            invalid("속도장 셀 질량 불일치")
        end
    end
    if !all(seen) || !all(k->any(p->p[3]==k,ports),1:2)
        invalid("미사용 면 또는 입출구 누락")
    end
    mesh = DuctTopology(grid,cells,faces,ports,length(speed))
    qin = -port_flux(mesh,speed,1)
    if qin==0 || abs(port_flux(mesh,speed,2)/qin-1)>1e-7
        invalid("속도장 입출구 질량 불일치")
    end
    return DuctField(mesh,speed,pressure)
end
