# 면과 격자 정렬을 확인한 STL 전용 선형 탄성 경로.
function plane_selector(name)
    index = findfirst(==(name),AUTO_FACES)
    if isnothing(index)
        invalid("외곽면은 x_min, x_max, y_min, y_max, z_min, z_max 중 하나입니다")
    end
    return (iseven(index) ? 1 : -1)*cld(index,2)
end

function stl_face_info(shell,selector)
    box = Geo.bounding_box(shell)
    axis = abs(selector)
    level = selector<0 ? box.lo[axis] : box.hi[axis]
    span = maximum(Geo.box_extent(box))
    area = 0.0
    first_moment = zeros(3)
    for (i,face) in enumerate(shell.mesh.triangles)
        points = map(index->shell.mesh.vertices[index],face)
        if all(point->abs(point[axis]-level)<=1e-10span,points)
            if shell.normals[i][axis]*sign(selector)<1-1e-10
                invalid("STL 외곽면 방향 불일치")
            end
            weight = Geo.norm3(Geo.cross3(points[2] .- points[1],points[3] .- points[1]))/2
            area += weight
            first_moment .+= weight/3 .* (points[1] .+ points[2] .+ points[3])
        end
    end
    if area<=0
        invalid("선택한 STL 면적이 0입니다")
    end
    return (;area,center=first_moment/area)
end

function stl_schedule(shell,budget;requested_levels=nothing)
    box = Geo.bounding_box(shell)
    extent = Geo.box_extent(box)
    span = maximum(extent)
    planes = Float64[]
    for (face,normal) in zip(shell.mesh.triangles,shell.normals)
        axis = argmax(abs.(normal))
        if any(i->i!=axis && abs(normal[i])>1e-10,1:3)
            invalid("기울어진 STL 면에서는 잘린 구조 요소의 강성을 보증할 수 없습니다. 축 정렬 평면이 필요합니다")
        end
        for index in face
            push!(planes,shell.mesh.vertices[index][axis]-box.lo[axis])
        end
    end
    # 삼각형 이음에 있는 꼭짓점까지 격자선에 억지로 맞추지 않는다.
    first_count = findfirst(1:8) do n
        h = span/n
        n>=3 && minimum(extent)>=2h-1e-10span && all(x->abs(x/h-round(x/h))<1e-9,planes)
    end
    if isnothing(first_count)
        invalid("STL 면을 3단계 격자에 정렬할 수 없습니다. 얇은 벽이나 어긋난 구멍을 삭제하지 않았습니다")
    end
    levels = [first_count,2first_count,3first_count]
    # 일반 Skyline 경로의 한도는 바꾸지 않는다. 이 경로는 전체 강성이나 분해를 저장하지 않는다.
    # 81행 입출력·자유도 번호, 반복 벡터와 메시에 여유를 합한 배열 예산이다.
    for multiple in 4:5
        n = multiple*first_count
        shape = round.(Int,extent ./ (span/n))
        bound = 3prod(2 .* shape .+ 1)
        if prod(shape)>budget || bound>120000 || n>20
            break
        end
        push!(levels,n)
    end
    if !isnothing(requested_levels)
        if !(requested_levels isa Vector{Int}) || length(requested_levels)!=3 ||
           !issorted(requested_levels) || !allunique(requested_levels) ||
           first(requested_levels)<first_count || last(requested_levels)>24
            invalid("구조 격자는 $first_count 이상 24 이하의 증가하는 정수 3개여야 합니다")
        end
        for n in requested_levels
            if any(x->abs(x*n/span-round(x*n/span))>=1e-9,planes)
                invalid("구조 격자 $n 분할에서 STL 면이 격자선과 맞지 않습니다")
            end
        end
        levels = copy(requested_levels)
    end
    dims = [round.(Int,extent ./ (span/n)) for n in levels]
    cells = prod.(dims)
    dofs = [3prod(2 .* size .+ 1) for size in dims]
    storage = 8192 .* cells .+ 512 .* dofs
    if last(cells)>budget || last(dofs)>120000 || last(storage)>96*1024^2
        invalid("격자·메모리 예산 초과. 마지막 배경 칸 $(last(cells))/$budget, 자유도 상한 $(last(dofs))/120000")
    end
    return (;span,levels,cells,dofs,dims,storage)
end

function stress_window(mesh,shell,params)
    h = mesh.element_size_m
    if haskey(params,"probe")
        probe = params["probe"]
        allowed(probe,("point",))
        center = Tuple(vector3(get(probe,"point",nothing),"probe.point"))
    else
        # 같은 여유 거리라면 상자 중심에 가까운 칸부터 고른다.
        box = Geo.bounding_box(shell)
        middle = (box.lo .+ box.hi) ./ 2
        candidates = [Solid.reference_to_physical(mesh,e,(0.,0.,0.)) for e in mesh.active_elements]
        center = argmin(candidates) do point
            (round(Geo.signed_distance(shell,point)/h;digits=8),
             round(Geo.norm3(point .- middle)/h;digits=8),point)
        end
    end
    half = h/4
    distance = -Geo.signed_distance(shell,center)
    if distance < 0.49h
        invalid("응력 관측점이 재료 밖이거나 표면과 너무 가깝습니다. 최소 거리 $(0.49h) m")
    end
    return (;center,half,distance)
end

function prepare_stl_structure(model,params,options; allow_unloaded=false,requested_levels=nothing)
    allowed(options,("units","stl_elasticity","max_cells","max_pcg_iterations"))
    allowed(params,("geometry","material","fixed","load","probe"))
    geometry = get(params,"geometry",Dict())
    allowed(geometry,("stl","stl_scale"))
    positive(geometry,"stl_scale")
    if !haskey(geometry,"stl")
        invalid("STL 파일 경로가 필요합니다")
    end
    shell = automatic_shape(params;check_orientation=true)
    material = get(params,"material",Dict())
    allowed(material,("youngs_modulus","poisson_ratio"))
    young = positive(material,"youngs_modulus")
    poisson = number(material,"poisson_ratio")
    if poisson<=-0.9 || poisson>0.45
        invalid("포아송비는 −0.9 초과 0.45 이하입니다. 거의 비압축성인 재료는 미지원입니다")
    end
    law = Solid.LinearElastic(young,poisson)
    budget = get(options,"max_cells",4096)
    iterations = get(options,"max_pcg_iterations",2000)
    if !(budget isa Integer) || budget isa Bool || !(1<=budget<=4096)
        invalid("max_cells는 1~4096 사이 정수여야 합니다")
    end
    if !(iterations isa Integer) || iterations isa Bool || !(1<=iterations<=4000)
        invalid("max_pcg_iterations는 1~4000 사이 정수여야 합니다")
    end
    supports = get(params,"fixed",[])
    loads = get(params,"load",[])
    if !(supports isa AbstractVector) || length(supports)!=1
        invalid("강체 운동과 과구속을 피하려면 한 외곽면 전체를 고정하세요")
    end
    if !(loads isa AbstractVector) || length(loads)!=1
        invalid("한 외곽면에 작용하는 합력 한 개가 필요합니다")
    end
    support = only(supports)
    load = only(loads)
    allowed(support,("face","components"))
    if haskey(support,"components") && support["components"]!=["x","y","z"]
        invalid("강체 운동 방지를 위해 x,y,z 전체 구속이 필요합니다")
    end
    allowed(load,("face","force"))
    fixed = plane_selector(get(support,"face",""))
    loaded = plane_selector(get(load,"face",""))
    if loaded != -fixed
        invalid("고정면과 반대쪽 외곽면에만 하중을 줄 수 있습니다")
    end
    force = vector3(get(load,"force",nothing),"force")
    if !isfinite(norm(force)) || (!allow_unloaded && norm(force)==0)
        invalid("유한한 0 아닌 합력(N)을 지정하세요")
    end
    schedule = stl_schedule(shell,budget;requested_levels)
    fixed_face = stl_face_info(shell,fixed)
    load_face = stl_face_info(shell,loaded)
    traction = force/load_face.area
    if !all(isfinite,traction) || norm(traction)/young>0.01
        invalid("공칭 변형률이 1%를 초과하거나 하중 단위가 잘못되었습니다")
    end
    origin = collect(Geo.bounding_box(shell).lo)
    moment = cross(load_face.center-origin,force)
    first_mesh = Solid.fitted_mesh(shell,schedule.span/first(schedule.levels))
    window = stress_window(first_mesh,shell,params)
    if Solid.rigid_rank(first_mesh,Solid.fixed_dofs(first_mesh,fixed))!=6
        invalid("고정면이 강체 운동을 제거하지 못합니다")
    end
    plan = Dict{String,Any}("case"=>model.name,"solver"=>model.solver,"units"=>"SI",
        "method"=>"STL 면 정렬 Q2 육면체, 강제 영변위, 요소별 강성 곱과 대각 전처리 PCG",
        "method_reason"=>"굽힘을 2차로 표현하고 절단 요소와 가상 강성 없이 표면에 하중을 적분합니다.",
        "unit_detail"=>"m, N, N·m, Pa, J","stl_scale"=>geometry["stl_scale"],
        "youngs_modulus_Pa"=>young,"poisson_ratio"=>poisson,"triangles"=>length(shell.mesh.triangles),
        "volume_m3"=>shell.volume_m3,"surface_m2"=>shell.area_m2,
        "fixed_face"=>support["face"],"loaded_face"=>load["face"],"fixed_area_m2"=>fixed_face.area,
        "loaded_area_m2"=>load_face.area,"free_area_m2"=>shell.area_m2-fixed_face.area-load_face.area,
        "face_scope"=>"해당 극값 평면의 모든 삼각형. 나머지 면과 관통공 내벽은 무하중입니다.",
        "load_center_m"=>load_face.center,"force_N"=>force,"traction_Pa"=>traction,
        "moment_origin_m"=>origin,"moment_Nm"=>moment,"rigid_rank"=>6,
        "array_budget_estimate_bytes"=>schedule.storage,"array_cap_bytes"=>96*1024^2,
        "refinement_rule"=>"세 격자 후 변화 기준 미달 시 예산 내에서 최대 두 격자를 추가합니다.",
        "candidate_cells"=>schedule.levels,"background_cells"=>schedule.cells,"dof_bounds"=>schedule.dofs,
        "grid_m"=>schedule.span ./ schedule.levels,"max_cells"=>budget,"max_pcg_iterations"=>iterations,
        "stress_center_m"=>collect(window.center),"stress_box_side_m"=>2window.half,
        "center_clearance_m"=>window.distance,"automatic_probe"=>!haskey(params,"probe"),
        "warning"=>"고정단과 재진입 모서리의 최대응력은 강도 판정에 사용하지 않습니다.")
    edges = sharp_edges(shell)
    plan["reentrant_edge_segments"]=count(edge->edge.reflex,edges)
    if !isnothing(requested_levels)
        plan["refinement_rule"] = "입력한 세 구조 격자의 관측량 변화를 확인합니다"
    end
    config = (;shell,law,fixed,loaded,force,traction,schedule,iterations,window,origin,moment,edges)
    return (;model,plan,stl_structure=config)
end

# 이웃 삼각형의 맞은편 점이 첫 면의 바깥쪽에 있으면 재진입 모서리다.
function sharp_edges(shell)
    owner = Dict{Tuple{Int,Int},Int}()
    segments = NamedTuple{(:start,:vector,:reflex),Tuple{Geo.Point3,Geo.Point3,Bool}}[]
    for (i,face) in enumerate(shell.mesh.triangles), j in 1:3
        edge = (face[j],face[mod1(j+1,3)])
        owner[edge] = i
        other = get(owner,reverse(edge),0)
        if other==0 || dot(shell.normals[i],shell.normals[other])>1-1e-9
            continue
        end
        start = shell.mesh.vertices[edge[1]]
        vector = shell.mesh.vertices[edge[2]] .- start
        opposite = shell.mesh.vertices[face[mod1(j+2,3)]]
        reflex = dot(shell.normals[other],opposite .- start)>0
        push!(segments,(;start,vector,reflex))
    end
    return segments
end

function edge_distance(edges,point;reflex_only=false)
    nearest = Inf
    for segment in edges
        if reflex_only && !segment.reflex
            continue
        end
        offset = point .- segment.start
        fraction = clamp(Geo.dot3(offset,segment.vector)/Geo.dot3(segment.vector,segment.vector),0.,1.)
        nearest = min(nearest,Geo.norm3(offset .- fraction .* segment.vector))
    end
    return nearest
end

# 구속·하중이 없는 면의 점별 σn은 약형에서 정확히 0일 필요는 없다.
# 표면의 적분 제곱 평균을 별도로 기록해 모서리 근처 오차를 숨기지 않는다.
function free_traction_rms(solution,config)
    mesh = solution.mesh
    h = mesh.element_size_m
    points,weights = Solid.gauss_legendre(3)
    total = 0.0
    area = 0.0
    away_total = 0.0
    away_area = 0.0
    for face in Solid.fitted_faces(mesh)
        if Solid.fitted_side(mesh,face) in (config.fixed,config.loaded)
            continue
        end
        element,axis,side = face
        dofs = Solid.element_dof_list(mesh,element)
        local_u = Solid.element_displacement_matrix(solution.displacement,dofs)
        for i in 1:3, j in 1:3
            point = ntuple(d->d==axis ? Float64(side) : d==mod1(axis+1,3) ? points[i] : points[j],3)
            _,gradients = Solid.q2_shape(point...,h)
            strain = Solid.strain_measure(local_u'*gradients,false)
            stress = Solid.second_piola_stress(config.law,strain)
            weight = weights[i]*weights[j]*h^2/4
            squared = sum(abs2,stress[:,axis])
            position = Solid.reference_to_physical(mesh,element,point)
            if edge_distance(config.edges,position)>config.window.half
                away_total += weight*squared
                away_area += weight
            end
            total += weight*squared
            area += weight
        end
    end
    if area<=0 || !isfinite(total)
        invalid("자유 표면 적분 실패")
    end
    return sqrt(total/area),area,away_area,sqrt(away_total/max(away_area,eps()))
end

# 매 격자에서 똑같은 물리 영역을 잘라 평균 응력 텐서를 적분한다.
function window_integral!(integral,window,material,local_u,corner,h)
    lo = max.(corner,window.center .- window.half)
    hi = min.(corner .+ h,window.center .+ window.half)
    if any(hi .<= lo)
        return 0.0
    end
    volume = prod(hi .- lo)
    midpoint = (hi .+ lo) ./ 2
    points,_ = Solid.gauss_legendre(2)
    for x in points,y in points,z in points
        position = midpoint .+ (hi .- lo) .* (x,y,z) ./ 2
        reference = (position .- corner) .* (2/h) .- 1
        _,gradients = Solid.q2_shape(reference...,h)
        strain = Solid.strain_measure(local_u'*gradients,false)
        integral .+= (volume/8) .* Solid.second_piola_stress(material,strain)
    end
    return volume
end

function fitted_fields(solution,window)
    mesh = solution.mesh
    h = mesh.element_size_m
    material = solution.material
    rule = Solid.element_quadrature(mesh,first(mesh.active_elements))
    integral = zeros(3,3)
    volume = 0.0
    energy = 0.0
    peak = -Inf
    peak_point = zeros(3)
    gradient_max = 0.0
    strain_max = 0.0
    element_maxima = Float64[]
    for element in mesh.active_elements
        dofs = Solid.element_dof_list(mesh,element)
        local_u = Solid.element_displacement_matrix(solution.displacement,dofs)
        element_max = 0.0
        for i in eachindex(rule.weights_m3)
            gradient = local_u'*rule.shape_gradients[i]
            strain = Solid.strain_measure(gradient,false)
            stress = Solid.second_piola_stress(material,strain)
            vm = Solid.von_mises_stress(stress)
            if vm>peak
                peak = vm
                peak_point .= Solid.reference_to_physical(mesh,element,rule.reference_points[i])
            end
            element_max = max(element_max,vm)
            strain_max = max(strain_max,norm(strain))
            gradient_max = max(gradient_max,norm(gradient))
            energy += dot(stress,strain)*rule.weights_m3[i]/2
        end
        push!(element_maxima,element_max)
        corner = Solid.element_lower_corner(mesh,element)
        volume += window_integral!(integral,window,material,local_u,corner,h)
    end
    if abs(volume/(2window.half)^3-1)>1e-8
        invalid("내부 응력 관측 영역이 재료를 벗어납니다")
    end
    if !isfinite(gradient_max) || gradient_max>0.05 || strain_max>0.01
        invalid("소변형 범위 초과. 최대 변위 기울기 $gradient_max, 변형률 $strain_max")
    end
    return (;stress=integral/volume,peak,peak_point,element_maxima,energy,gradient_max,strain_max)
end

function force_and_moment(vector,coordinates,origin)
    force = zeros(3)
    moment = zeros(3)
    for node in axes(coordinates,1)
        part = vector[3node-2:3node]
        force .+= part
        moment .+= cross(coordinates[node,:]-origin,part)
    end
    return force,moment
end

function fitted_level(config,n)
    h = config.schedule.span/n
    mesh = Solid.fitted_mesh(config.shell,h)
    mask = Solid.fixed_dofs(mesh,config.fixed)
    weights = Solid.face_weights(mesh,config.loaded)
    applied = vec(config.traction*weights')
    coordinates = Solid.node_coordinates(mesh)
    force,moment = force_and_moment(applied,coordinates,config.origin)
    load_scale = norm(config.force)
    moment_scale = load_scale*config.schedule.span
    if norm(force-config.force)>1e-9load_scale || norm(moment-config.moment)>1e-9moment_scale
        invalid("원래 STL 하중과 격자의 합력 또는 모멘트 불일치")
    end
    solution = Solid.solve_fitted(mesh,config.law,applied,mask;max_iterations=config.iterations)
    reaction,torque = force_and_moment(solution.reaction,coordinates,config.origin)
    relative_force = norm(force+reaction)/load_scale
    relative_moment = norm(moment+torque)/moment_scale
    fields = fitted_fields(solution,config.window)
    free_rms,free_area,away_area,away_rms = free_traction_rms(solution,config)
    half_work = dot(applied,solution.displacement)/2
    energy_error = abs(fields.energy-half_work)/half_work
    if half_work<=0 || !(maximum((relative_force,relative_moment,energy_error))<=1e-7)
        invalid("힘·모멘트·에너지 검사 실패 $relative_force, $relative_moment, $energy_error")
    end
    displacement = reshape(solution.displacement,3,:)
    average = displacement*weights/sum(weights)
    row = Dict{String,Any}("n"=>n,"h_m"=>h,"active_elements"=>length(mesh.active_elements),
        "dofs"=>length(mask),"fixed_dofs"=>count(mask),"pcg_iterations"=>solution.iterations,
        "relative_residual"=>solution.residual,"applied_N"=>force,"moment_Nm"=>moment,
        "reaction_N"=>reaction,"reaction_moment_Nm"=>torque,"net_force_N"=>force+reaction,
        "net_moment_Nm"=>moment+torque,"force_relative"=>relative_force,"moment_relative"=>relative_moment,
        "max_displacement_m"=>maximum(norm,eachcol(displacement)),"loaded_mean_m"=>average,
        "strain_energy_J"=>fields.energy,"half_external_work_J"=>half_work,"energy_relative"=>energy_error,
        "interior_stress_Pa"=>[collect(r) for r in eachrow(fields.stress)],
        "interior_vm_Pa"=>Solid.von_mises_stress(fields.stress),"sampled_max_vm_Pa"=>fields.peak,
        "peak_location_m"=>fields.peak_point,"max_strain_norm"=>fields.strain_max,
        "max_gradient_norm"=>fields.gradient_max,"free_area_m2"=>free_area,
        "free_traction_rms_Pa"=>free_rms,"free_traction_relative"=>free_rms/norm(config.traction))
    row["edge_exclusion_m"]=config.window.half
    row["away_free_area_m2"]=away_area
    if away_area>0
        row["away_free_traction_rms_Pa"]=away_rms
    end
    distance = edge_distance(config.edges,Tuple(fields.peak_point);reflex_only=true)
    if isfinite(distance)
        row["peak_to_reentrant_m"]=distance
    end
    return (;row,solution,fields)
end

function fitted_change(previous,current,scale)
    return norm(current-previous)/max(norm(current),1e-12scale)
end

function solve_stl_structure(prepared)
    config = prepared.stl_structure
    levels = Dict{String,Any}[]
    result = nothing
    decreasing(key,tolerance) = levels[end][key]<=tolerance && levels[end][key]<=max(levels[end-1][key],1e-7)
    stable_now() = decreasing("displacement_change",0.01) && decreasing("energy_change",0.01) && decreasing("stress_change",0.05)
    for n in config.schedule.levels
        current = fitted_level(config,n)
        row = current.row
        if !isnothing(result)
            earlier = result.row
            row["displacement_change"] = fitted_change(earlier["loaded_mean_m"],row["loaded_mean_m"],config.schedule.span)
            row["stress_change"] = fitted_change(result.fields.stress,current.fields.stress,norm(config.traction))
            row["energy_change"] = abs(earlier["strain_energy_J"]/row["strain_energy_J"]-1)
            row["peak_change"] = abs(earlier["sampled_max_vm_Pa"]/row["sampled_max_vm_Pa"]-1)
        end
        push!(levels,row)
        result = current
        if length(levels)>=3 && stable_now()
            break
        end
    end
    checks = copy(last(levels))
    checks["mesh_results"] = levels
    checks["moment_origin_m"] = config.origin
    checks["stress_center_m"] = collect(config.window.center)
    checks["stress_box_side_m"] = 2config.window.half
    checks["scope"] = prepared.plan["warning"]
    checks["reaction_balance_ok"] = true
    checks["global_peak_certified"] = false
    # 관측량의 상대 변화와 감소 추세를 동시에 요구한다. 수치 잡음만 예외다.
    checks["free_surface_certified"] = false
    checks["free_surface_note"] = "자유면 무하중은 약형 조건입니다. 점별 표면력 잔차를 확인하세요. 표면 응력 판정은 보류합니다."
    checks["mean_displacement_stable"] = decreasing("displacement_change",0.01)
    checks["energy_stable"] = decreasing("energy_change",0.01)
    checks["interior_stress_stable"] = decreasing("stress_change",0.05)
    stable = checks["mean_displacement_stable"] && checks["energy_stable"] && checks["interior_stress_stable"]
    checks["state"] = stable ? "observables_stable" : "refinement_required"
    checks["note"] = "평균 변위와 에너지는 1%, 내부 평균 응력 텐서는 5% 이내 및 변화 감소 조건입니다. 절대오차와 안전율을 보증하지 않습니다."
    return (;result=result.solution,checks,plan=prepared.plan,cell_vm=result.fields.element_maxima)
end

# 각 Q2 요소를 보기용 작은 육면체 8개로 나눠 모든 절점과 그 절점의 힘을 보존한다.
function write_structure_vtk(path,solved)
    if ispath(path) || islink(path) || !endswith(lowercase(path),".vtk")
        invalid("결과를 덮어쓰지 않습니다. 새 .vtk 경로를 지정하세요")
    end
    solution = solved.result
    mesh = solution.mesh
    cells = 8length(mesh.active_elements)
    points = Solid.node_coordinates(mesh)
    mktemp(dirname(abspath(path))) do file,io
        println(io,"# vtk DataFile Version 3.0\nNuri STL elastic SI\nASCII\nDATASET UNSTRUCTURED_GRID")
        println(io,"POINTS ",mesh.node_count," double")
        for row in eachrow(points)
            println(io,join(row," "))
        end
        println(io,"CELLS ",cells," ",9cells)
        for element in mesh.active_elements
            nodes = Solid.element_nodes(mesh,element)
            for z in 0:1, y in 0:1, x in 0:1
                start = 1+x+3y+9z
                corners = [nodes[start+i]-1 for i in (0,1,4,3,9,10,13,12)]
                println(io,"8 ",join(corners," "))
            end
        end
        println(io,"CELL_TYPES ",cells)
        for i in 1:cells
            println(io,12)
        end
        println(io,"CELL_DATA ",cells,"\nSCALARS parent_sampled_max_vm_Pa double 1\nLOOKUP_TABLE default")
        for peak in solved.cell_vm, i in 1:8
            println(io,peak)
        end
        println(io,"POINT_DATA ",mesh.node_count)
        for (name,values) in (("displacement_m",solution.displacement),("reaction_N",solution.reaction),("applied_N",solution.applied))
            println(io,"VECTORS ",name," double")
            for node in 1:mesh.node_count
                println(io,join(values[3node-2:3node]," "))
            end
        end
        close(io)
        mv(file,path)
    end
end
