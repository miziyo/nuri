# 직교 격자의 정상 열전도. 셀 중심 온도와 경계 사이의 반 셀 전도 저항을 포함한다.
struct MixedTemperatureField
    origin_m::NTuple{3,Float64}
    spacing_m::Float64
    cell_id::Array{Int,3}
    temperature_K::Vector{Float64}
end

function mixed_cell_ids(mask,ratio)
    ids = zeros(Int,size(mask).*ratio)
    count = 0
    for cell in CartesianIndices(ids)
        parent = CartesianIndex(cld.(Tuple(cell),ratio))
        if mask[parent]
            count += 1
            ids[cell] = count
        end
    end
    return ids
end

"""
    mixed_temperature(field, point_m)

활성 셀 중심의 온도(K)를 Σ wᵢ Tᵢ로 삼선형 보간한다. 재료 밖으로 외삽하지 않는다.
"""
function mixed_temperature(field::MixedTemperatureField,point_m)
    point = Tuple(vector3(collect(point_m),"관측점(m)"))
    position = (point.-field.origin_m)./field.spacing_m .+ 0.5
    base = floor.(Int,position)
    fraction = position.-base
    value = 0.0
    for offset in CartesianIndices((0:1,0:1,0:1))
        weight = prod(offset[i]==1 ? fraction[i] : 1-fraction[i] for i in 1:3)
        if weight<=1e-14
            continue
        end
        cell = CartesianIndex(base)+offset
        if !checkbounds(Bool,field.cell_id,cell) || field.cell_id[cell]==0
            invalid("관측점이 재료 밖이거나 표면에 가까워 셀 중심 보간이 불가능합니다")
        end
        value += weight*field.temperature_K[field.cell_id[cell]]
    end
    return value
end

function mixed_probes(tables,grid,shell)
    if !(tables isa AbstractVector) || isempty(tables) || length(tables)>32
        invalid("내부 [[probe]]를 1~32개 지정하세요")
    end
    names = String[]
    points = NTuple{3,Float64}[]
    ids = mixed_cell_ids(grid.mask,1)
    field = MixedTemperatureField(grid.origin,grid.h,ids,zeros(maximum(ids)))
    for probe in tables
        allowed(probe,("name","point"))
        name = get(probe,"name","")
        if !(name isa String) || isempty(strip(name)) || name in names
            invalid("관측점 이름 누락 또는 중복")
        end
        point = Tuple(vector3(get(probe,"point",nothing),"probe.point"))
        if Geo.signed_distance(shell,point)>=0
            invalid("관측점이 재료 내부가 아닙니다")
        end
        mixed_temperature(field,point)
        push!(names,name)
        push!(points,point)
    end
    return (;names,points)
end

function mixed_int(options,key,default,limit)
    value = get(options,key,default)
    if !(value isa Integer) || value isa Bool || !(1<=value<=limit)
        invalid("$key 범위는 1~$limit 정수입니다")
    end
    return value
end

function prepare_mixed(model,params,options)
    allowed(options,("units","mixed_stl","goal_delta_K","max_cells","max_pcg_iterations"))
    allowed(params,("geometry","material","source","boundary","probe"))
    geometry = get(params,"geometry",Dict())
    allowed(geometry,("stl","stl_scale"))
    if !(get(geometry,"stl",nothing) isa String)
        invalid("혼합 경계에는 STL 파일이 필요합니다")
    end
    positive(geometry,"stl_scale")
    material = get(params,"material",Dict())
    allowed(material,("conductivity",))
    conductivity = positive(material,"conductivity")
    source = get(params,"source",Dict())
    allowed(source,("volumetric",))
    generation = number(source,"volumetric")
    budget = mixed_int(options,"max_cells",80000,80000)
    iterations = mixed_int(options,"max_pcg_iterations",1200,4000)
    goal = positive(options,"goal_delta_K")
    shell = automatic_shape(params;check_orientation=true)
    patches = mixed_patches(shell)
    grid = mixed_grid(shell,patches,budget)
    bc = mixed_conditions(get(params,"boundary",nothing),patches,shell,grid,generation)
    probes = mixed_probes(get(params,"probe",nothing),grid,shell)
    ratios = [1,2,4]
    if first(grid.counts)*6^3<=budget
        push!(ratios,6)
    end
    catalog = Dict{String,Any}[]
    for (id,patch) in enumerate(patches)
        normal = [i==abs(patch.direction) ? sign(patch.direction) : 0 for i in 1:3]
        push!(catalog,Dict("id"=>id,"aliases"=>patch.aliases,"normal"=>normal,
            "area_m2"=>patch.area_m2,"center_m"=>collect(patch.center_m),"boundary"=>bc.names[bc.owner[id]]))
    end
    plan = Dict{String,Any}("case"=>model.name,"solver"=>model.solver,"units"=>"SI",
        "method"=>"셀 중심 유한체적법, 불완전 촐레스키 IC(0) 전처리 PCG",
        "reason"=>"직교 평면과 일치하는 최소 8분할에서 간격을 두 번 반감합니다. 이웃 셀이 같은 열량을 반대 부호로 공유합니다. 미달 시 예산 안에서 초기 분할 수의 6배까지 한 단계 더 시도합니다.",
        "unit_detail"=>"m, K, W, k [W/(m K)], h [W/(m² K)], flux [W/m²] 물체 유입 양수, 법선은 바깥 방향",
        "stl_scale"=>geometry["stl_scale"],"origin_m"=>collect(grid.origin),"volume_m3"=>shell.volume_m3,
        "surface_m2"=>shell.area_m2,"source_W_m3"=>generation,"conductivity_W_mK"=>conductivity,
        "max_cells"=>budget,"max_pcg_iterations"=>iterations,"background_cells"=>first(grid.counts).*ratios.^3,
        "divisions"=>grid.divisions.*ratios,"grid_m"=>grid.h./ratios,"goal_delta_K"=>goal,
        "patches"=>catalog,"boundaries"=>bc.tables,"probes"=>params["probe"],
        "goal_note"=>"관측점 온도 변화 목표와 각 패치 열량 변화 2% 또는 1 µW, 변화 감소 및 열수지를 함께 확인합니다.")
    mixed = (;grid,conductivity,generation,bc,probes,patches,goal,iterations,ratios)
    return (;plan,mixed)
end

# 면 한 개에서 밖으로 나가는 열량은 G(Tcell−Tref)−B [W]이다.
function mixed_coefficients(law::Heat.TemperatureBC,k,dx,reference)
    conductance = 2k*dx
    return (conductance,conductance*(law.temperature_K-reference))
end

function mixed_coefficients(law::Heat.HeatFluxBC,k,dx,reference)
    return (0.0,law.flux_in_W_m2*dx^2)
end

function mixed_coefficients(law::Heat.ConvectionBC,k,dx,reference)
    conductance = dx^2/(1/law.coefficient_W_m2K+dx/(2k))
    return (conductance,conductance*(law.ambient_K-reference))
end

function assemble_mixed(config,ratio)
    grid = config.grid
    ids = mixed_cell_ids(grid.mask,ratio)
    count = maximum(ids)
    dx = grid.h/ratio
    k = config.conductivity
    # 온도 차로 풀어 기준 온도가 큰 경우에도 열수지의 유효 숫자를 지킨다.
    anchor = first(law for law in config.bc.laws if !(law isa Heat.HeatFluxBC))
    reference = anchor isa Heat.TemperatureBC ? anchor.temperature_K : anchor.ambient_K
    coefficients = [mixed_coefficients(law,k,dx,reference) for law in config.bc.laws]
    rows = Int[]
    cols = Int[]
    entries = Float64[]
    rhs = fill(config.generation*dx^3,count)
    faces = Tuple{Int,Int}[]
    for cell in CartesianIndices(ids)
        row = ids[cell]
        if row==0
            continue
        end
        diagonal = 0.0
        for axis in 1:3, side in (-1,1)
            neighbor = cell+CartesianIndex(ntuple(i->i==axis ? side : 0,3))
            col = checkbounds(Bool,ids,neighbor) ? ids[neighbor] : 0
            if col>0
                diagonal += k*dx
                push!(rows,row)
                push!(cols,col)
                push!(entries,-k*dx)
            else
                parent = CartesianIndex(cld.(Tuple(cell),ratio))
                id = grid.labels[(parent,axis*side)]
                conductance,power = coefficients[config.bc.owner[id]]
                diagonal += conductance
                rhs[row] += power
                push!(faces,(row,id))
            end
        end
        push!(rows,row)
        push!(cols,row)
        push!(entries,diagonal)
    end
    matrix = sparse(rows,cols,entries,count,count)
    return (;ids,dx,reference,coefficients,matrix,rhs,faces)
end

function mixed_balance(config,system,delta)
    powers = zeros(length(config.patches))
    areas = similar(powers)
    fill!(areas,0.0)
    surface = zeros(length(powers))
    dx = system.dx
    for (row,id) in system.faces
        conductance,power = system.coefficients[config.bc.owner[id]]
        inward = power-conductance*delta[row]
        wall = system.reference+delta[row]+inward/(2config.conductivity*dx)
        if !isfinite(wall) || wall<=0
            invalid("계산된 표면 절대온도가 물리 범위를 벗어납니다. 열유속 방향과 단위를 확인하세요")
        end
        powers[id] += inward
        areas[id] += dx^2
        surface[id] += wall*dx^2
    end
    patch_rows = Dict{String,Any}[]
    for (id,patch) in enumerate(config.patches)
        if !isapprox(areas[id],patch.area_m2;rtol=1e-8)
            invalid("세분화 후 면적 불일치")
        end
        push!(patch_rows,Dict("id"=>id,"name"=>config.bc.names[config.bc.owner[id]],
            "area_m2"=>areas[id],"in_W"=>powers[id],"mean_in_W_m2"=>powers[id]/areas[id],
            "wall_K"=>surface[id]/areas[id]))
    end
    boundaries = Dict{String,Any}[]
    for (index,name) in enumerate(config.bc.names)
        ids = findall(==(index),config.bc.owner)
        area = sum(areas[ids])
        power = sum(powers[ids])
        push!(boundaries,Dict("name"=>name,"kind"=>config.bc.tables[index]["kind"],
            "area_m2"=>area,"in_W"=>power,"mean_in_W_m2"=>power/area,"wall_K"=>sum(surface[ids])/area))
    end
    return patch_rows,boundaries,powers
end

function mixed_level(config,ratio)
    system = assemble_mixed(config,ratio)
    matrix = system.matrix
    rhs = system.rhs
    delta,stats = try
        Heat.solve_spd(matrix,rhs;tolerance=1e-11,max_iterations=config.iterations)
    catch failure
        if failure isa ErrorException || failure isa ArgumentError
            invalid("열전도 PCG 실패. 격자, 열전달계수, 반복 상한을 확인하세요. "*sprint(showerror,failure))
        end
        rethrow()
    end
    residual = norm(matrix*delta-rhs)/max(norm(rhs),eps())
    temperatures = delta.+system.reference
    if !all(isfinite,temperatures) || minimum(temperatures)<=0 || !isfinite(residual) || residual>1e-8
        invalid("절대온도 범위 또는 재계산 상대 잔차 불량 $residual")
    end
    field = MixedTemperatureField(config.grid.origin,system.dx,system.ids,temperatures)
    probe = [mixed_temperature(field,x) for x in config.probes.points]
    patch_rows,boundaries,powers = mixed_balance(config,system,delta)
    generation = config.generation*length(delta)*system.dx^3
    balance = generation+sum(powers)
    if !isfinite(balance) || abs(balance)>1e-10+1e-8*(abs(generation)+sum(abs,powers))
        invalid("경계와 체적 열수지 실패 $balance W")
    end
    row = Dict{String,Any}("n"=>config.grid.divisions*ratio,"h_m"=>system.dx,
        "cells"=>length(delta),"probe_K"=>probe,"generation_W"=>generation,"balance_W"=>balance,
        "minimum_cell_K"=>minimum(temperatures),"maximum_cell_K"=>maximum(temperatures),
        "iterations"=>stats.iterations,"relative_residual"=>residual,"patch_flux"=>patch_rows,
        "boundary_flux"=>boundaries)
    return (;field,row,powers,probe)
end

function mixed_failures(runs,config)
    failures = String[]
    for key in (:probe,:powers)
        current = getproperty(runs[end],key)
        before = getproperty(runs[end-1],key)
        changes = abs.(current.-before)
        previous = abs.(before.-getproperty(runs[end-2],key))
        for index in eachindex(changes)
            is_probe = key==:probe
            limit = is_probe ? config.goal : max(1e-6,0.02abs(current[index]))
            decreasing = changes[index]<=max(previous[index],is_probe ? 1e-9 : 1e-8)
            if changes[index]>limit || !decreasing
                label = is_probe ? "관측점 $(config.probes.names[index]) K" : "패치 $index W"
                push!(failures,"$label 변화 $(changes[index]), 상한 $limit, 직전 $(previous[index])")
            end
        end
    end
    return failures
end

function solve_mixed(prepared)
    config = prepared.mixed
    runs = [mixed_level(config,ratio) for ratio in config.ratios[1:3]]
    failures = mixed_failures(runs,config)
    if !isempty(failures) && length(config.ratios)>3
        push!(runs,mixed_level(config,last(config.ratios)))
        failures = mixed_failures(runs,config)
    end
    stable = isempty(failures)
    final = last(runs)
    checks = copy(final.row)
    checks["state"] = stable ? "observables_stable" : "refinement_required"
    checks["unmet"] = failures
    checks["probe_names"] = config.probes.names
    checks["probe_change_K"] = abs.(final.probe.-runs[end-1].probe)
    checks["patch_change_W"] = abs.(final.powers.-runs[end-1].powers)
    checks["levels"] = [run.row for run in runs]
    checks["goal_note"] = prepared.plan["goal_note"]*" 면 평균 판정이며 모서리 점별 열유속은 보증하지 않습니다."
    if !stable
        checks["goal_note"] *= " 허용 격자 소진. "*join(failures," / ")
    end
    checks["patches"] = prepared.plan["patches"]
    return (;result=final.field,checks,plan=prepared.plan)
end

"""
    write_mixed_field(path, solved)

열변형률 α(T−T₀) 계산에 쓸 셀의 위치와 절대온도를 TOML로 보존한다.
"""
function write_mixed_field(path,solved)
    if ispath(path) || islink(path) || !endswith(path,".toml")
        invalid("온도장 저장에는 새 .toml 경로가 필요합니다")
    end
    field = solved.result
    data = Dict("schema"=>"nuri-cell-K-v1","state"=>solved.checks["state"],
        "case"=>solved.checks["case"],"origin_m"=>collect(field.origin_m),"spacing_m"=>field.spacing_m,
        "dims"=>collect(size(field.cell_id)),"indexing"=>"one-based x-fastest, active cells only",
        "active_indices"=>findall(>(0),vec(field.cell_id)),"temperature_K"=>field.temperature_K)
    open(path,"w") do io
        TOML.print(io,data;sorted=true)
    end
end

"""
    read_mixed_field(path)

절대온도 셀 중심 xᵢ = x₀ + (i−1/2)Δx 형태의 온도장을 복원한다.
격자 판정이 보류된 자료는 후속 해석용으로 읽지 않는다.
"""
function read_mixed_field(path)
    data = TOML.parsefile(path)
    if get(data,"schema","")!="nuri-cell-K-v1" || get(data,"state","")!="observables_stable" ||
        get(data,"indexing","")!="one-based x-fastest, active cells only"
        invalid("온도장 저장 형식 오류 또는 격자 판정 미완료")
    end
    origin = Tuple(vector3(get(data,"origin_m",nothing),"origin_m"))
    dx = positive(data,"spacing_m")
    dims = get(data,"dims",nothing)
    if !(dims isa Vector{Int}) || length(dims)!=3 || !all(i->1<=i<=80000,dims) || prod(dims)>80000
        invalid("온도장 격자 예산 초과 또는 크기 오류")
    end
    active = get(data,"active_indices",nothing)
    values = get(data,"temperature_K",nothing)
    if !(active isa Vector{Int}) || isempty(active) || !issorted(active) || !allunique(active) ||
        first(active)<1 || last(active)>prod(dims) || !(values isa Vector{Float64}) ||
        length(active)!=length(values) || !all(t->isfinite(t) && t>0,values)
        invalid("온도장 활성 셀 또는 절대온도 배열 오류")
    end
    ids = zeros(Int,Tuple(dims))
    ids[active] = eachindex(active)
    return MixedTemperatureField(origin,dx,ids,values)
end
