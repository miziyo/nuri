# 셀 중심 절대온도를 구조 요소마다 평균과 세 방향 1차 모멘트로 옮긴다.
function transfer_grid_check(field,mesh)
    dx = field.spacing_m
    h = mesh.element_size_m
    tolerance = 1e-9h
    if maximum(abs.(field.origin_m.-mesh.origin))>tolerance ||
       maximum(abs.(size(field.cell_id).*dx.-mesh.dims.*h))>tolerance
        invalid("온도장 좌표 원점 또는 영역 길이 불일치")
    end
    if !isapprox(length(field.temperature_K)*dx^3,length(mesh.active_elements)*h^3;rtol=1e-9)
        invalid("온도장 재료 체적 불일치")
    end
end

function temperature_slope(field,cell,axis)
    step = CartesianIndex(ntuple(i->i==axis ? 1 : 0,3))
    ids = field.cell_id
    left = get(ids,cell-step,0)
    right = get(ids,cell+step,0)
    span = (right>0)+(left>0)
    if span==0
        return 0.0
    end
    values = field.temperature_K
    lower = values[left==0 ? ids[cell] : left]
    upper = values[right==0 ? ids[cell] : right]
    return (upper-lower)/(span*field.spacing_m)
end

# 온도 셀 안에서 중앙 또는 한쪽 차분으로 선형 복원한다. 재료 밖의 값은 쓰지 않는다.
# 겹친 상자에서 ∫T와 ∫ξT를 해석 적분한다. ∫ξ²/V=1/3이다.
function transfer_temperature(field,mesh)
    transfer_grid_check(field,mesh)
    dx = field.spacing_m
    h = mesh.element_size_m
    terms = zeros(4,length(mesh.active_elements))
    for (index,element) in enumerate(mesh.active_elements)
        low = Solid.element_indices(mesh,element).*h
        high = low .+ h
        ranges = ntuple(i->(floor(Int,low[i]/dx+1e-10)+1):ceil(Int,high[i]/dx-1e-10),3)
        total = 0.0
        for cell in CartesianIndices(ranges)
            id = get(field.cell_id,cell,0)
            if id==0
                invalid("온도장 활성 셀과 STL 재료 또는 구멍 위치 불일치")
            end
            upper = Tuple(cell).*dx
            a = max.(low,upper.-dx)
            b = min.(high,upper)
            lengths = b.-a
            center = (a.+b)./2
            volume = prod(lengths)
            slope = ntuple(i->temperature_slope(field,cell,i),3)
            mean = field.temperature_K[id]+Geo.dot3(slope,center.-(upper.-dx/2))
            terms[1,index] += volume*mean
            for axis in 1:3
                offset = center[axis]-low[axis]-h/2
                moment = offset*mean+slope[axis]*lengths[axis]^2/12
                terms[axis+1,index] += 6volume*moment/h
            end
            total += volume
        end
        if abs(total/h^3-1)>1e-9
            invalid("온도장과 구조 요소의 겹침 체적 오류")
        end
        terms[:,index] ./= total
        if terms[1,index]<=sum(abs,terms[2:4,index])
            invalid("복원 온도가 0 K 이하입니다")
        end
    end
    error = abs(sum(terms[1,:])/size(terms,2)-sum(field.temperature_K)/length(field.temperature_K))
    if !isfinite(error) || error>1e-8
        invalid("체적 평균 온도 보존 실패 $error K")
    end
    return terms,error
end

function thermo_support(mesh,support,selector)
    if support=="all_surfaces"
        mask = falses(3mesh.node_count)
        for (element,axis,side) in Solid.fitted_faces(mesh)
            for (i,node) in enumerate(Solid.element_nodes(mesh,element))
                if ((i-1)÷3^(axis-1))%3==1+side
                    mask[3node-2:3node] .= true
                end
            end
        end
    elseif support=="free_expansion"
        # 가깝게 모인 점 구속의 나쁜 조건수를 피한다. 같은 축 위의 가장 먼 점을 쓴다.
        anchor = first(Solid.element_nodes(mesh,first(mesh.active_elements)))
        coords = Solid.node_coordinates(mesh)
        function distant(axis)
            candidates = [node for node in axes(coords,1) if all(i->i==axis || coords[node,i]==coords[anchor,i],1:3)]
            return argmax(node->abs(coords[node,axis]-coords[anchor,axis]),candidates)
        end
        along_x = distant(1)
        along_y = distant(2)
        mask = falses(3mesh.node_count)
        mask[3anchor-2:3anchor] .= true
        mask[3along_x-1:3along_x] .= true
        mask[3along_y] = true
    else
        mask = Solid.fixed_dofs(mesh,selector)
    end
    if Solid.rigid_rank(mesh,mask)!=6
        invalid("강체 운동 제거 실패")
    end
    return mask
end

function thermal_input_path(table,key)
    file = get(table,key,"")
    if !(file isa String) || !isfile(file) || !(0<filesize(file)<=8*1024^2)
        invalid("thermal.$key 파일 누락 또는 8 MiB 초과")
    end
    return file
end

function prepare_thermo(model,params,options)
    allowed(options,("units","thermoelastic","max_cells","max_pcg_iterations"))
    pop!(options,"thermoelastic")
    thermal = pop!(params,"thermal",Dict())
    allowed(thermal,("reference_K","uniform_K","field","plan","case_file","mapping"))
    reference = positive(thermal,"reference_K")
    if count(key->haskey(thermal,key),("uniform_K","field","case_file"))!=1
        invalid("uniform_K, field, case_file 중 하나만 지정하세요")
    end
    material = get(params,"material",Dict())
    allowed(material,("youngs_modulus","poisson_ratio","conductivity","expansion_per_K"))
    conductivity = positive(material,"conductivity")
    alpha = number(material,"expansion_per_K")
    delete!(material,"conductivity")
    delete!(material,"expansion_per_K")
    fixed = get(params,"fixed",nothing)
    load = get(params,"load",nothing)
    if !(fixed isa AbstractVector) || length(fixed)!=1 || !(only(fixed) isa AbstractDict)
        invalid("구속 하나가 필요합니다. 강체 운동을 확인하세요")
    end
    if !(load isa AbstractVector) || length(load)!=1 || !(only(load) isa AbstractDict)
        invalid("하중면과 합력을 지정하세요. 무하중은 영벡터입니다")
    end
    support = get(only(fixed),"face","")
    special = support in ("free_expansion","all_surfaces")
    if special
        if !haskey(thermal,"uniform_K") || !iszero(norm(vector3(get(only(load),"force",nothing),"force")))
            invalid("자유 팽창과 전면 구속 검사는 균일 온도, 영 외력 전용입니다")
        end
        side = plane_selector(get(only(load),"face",""))
        # 기존 기하 검사를 위해 반대편 기준면을 지정하고 실제 구속은 아래에서 구성한다.
        only(fixed)["face"] = AUTO_FACES[2abs(side)-(side>0)]
    end
    prepared = prepare_stl_structure(model,params,options;allow_unloaded=true)
    config = prepared.stl_structure
    plan = prepared.plan
    mesh = Solid.fitted_mesh(config.shell,first(plan["grid_m"]))
    thermo_support(mesh,support,config.fixed)
    if special
        plan["fixed_face"] = support
        plan["fixed_area_m2"] = support=="all_surfaces" ? plan["surface_m2"] : 0.
        plan["free_area_m2"] = plan["surface_m2"]-plan["fixed_area_m2"]
        plan["face_scope"] = support=="all_surfaces" ? "구멍을 포함한 전 경계 영변위" : "강체 운동 여섯 자유도만 제거"
    end
    mapping = get(thermal,"mapping","")
    field = nothing
    heat = nothing
    uniform = nothing
    if haskey(thermal,"uniform_K")
        allowed(thermal,("uniform_K","reference_K"))
        uniform = positive(thermal,"uniform_K")
        mapping = "uniform"
        plan["uniform_K"] = uniform
    elseif haskey(thermal,"field")
        allowed(thermal,("field","plan","reference_K","mapping"))
        if mapping!="conservative"
            invalid("저장 온도장에는 conservative 매핑이 필요합니다")
        end
        file = thermal_input_path(thermal,"field")
        field = read_mixed_field(file)
        info = TOML.parsefile(thermal_input_path(thermal,"plan"))
        header = TOML.parsefile(file)
        if get(header,"case",nothing)!=get(info,"case","") || get(info,"units","")!="SI" ||
           get(info,"solver","")!="heat3d_steady" || !any(dx->isapprox(dx,field.spacing_m;rtol=1e-10),get(info,"grid_m",[]))
            invalid("온도장과 열 계획의 해석명, 단위 또는 격자 불일치")
        end
        transfer_temperature(field,mesh)
        plan["heat_case"] = info["case"]
        plan["source_grid_m"] = field.spacing_m
    else
        allowed(thermal,("case_file","reference_K","mapping"))
        if !(mapping in ("matched","conservative"))
            invalid("매핑은 matched 또는 conservative를 지정하세요")
        end
        heat_model = load_field_case(thermal_input_path(thermal,"case_file"))
        if heat_model.solver!="heat3d_steady" || get(get(heat_model.params,"auto3d",Dict()),"mixed_stl",false)!==true
            invalid("혼합 열전도 케이스가 필요합니다")
        end
        heat = prepare_auto3d(heat_model)
        info = heat.plan
        plan["heat_case"] = heat_model.name
        plan["heat_candidates"] = info["divisions"]
        base = heat.mixed.grid
        ids = mixed_cell_ids(base.mask,1)
        transfer_temperature(MixedTemperatureField(base.origin,base.h,ids,ones(maximum(ids))),mesh)
        if mapping=="matched"
            # 같은 패치 번호로 경계를 옮기려면 두 STL의 삼각형 순서까지 같아야 한다.
            other = automatic_shape(heat_model.params;check_orientation=true)
            if other.mesh.vertices!=config.shell.mesh.vertices || other.mesh.triangles!=config.shell.mesh.triangles
                invalid("동일 격자 매핑은 같은 STL이 필요합니다")
            end
            plan["heat_candidates"] = config.schedule.levels
        end
    end
    if isnothing(uniform)
        if get(info,"conductivity_W_mK",nothing)!=conductivity || get(info,"stl_scale",nothing)!=plan["stl_scale"] ||
           get(info,"origin_m",nothing)!=config.origin || !isapprox(get(info,"volume_m3",0.),plan["volume_m3"];rtol=1e-9)
            invalid("열 물성, STL 단위, 원점 또는 재료 체적 불일치")
        end
    end
    plan["mapping"] = mapping
    plan["thermal_reference_K"] = reference
    plan["expansion_per_K"] = alpha
    plan["conductivity_W_mK"] = conductivity
    plan["unit_detail"] = "m, N, N·m, Pa, J, K, 1/K, W/(m K)"
    plan["method"] = "단방향 열→구조, 등방 열변형률과 면 정렬 Q2 탄성, PCG"
    plan["transfer"] = "셀 내부 선형 복원 및 겹침 체적의 평균과 1차 모멘트 보존. 역방향 피드백 없음"
    if mapping=="matched"
        plan["transfer"] = "동일 활성 격자에서 셀 평균 유지. 내부면 평균과 경계 열량으로 면 온도차 복원"
    elseif mapping=="uniform"
        plan["transfer"] = "모든 요소에 같은 절대온도 지정"
    end
    return (;plan,thermo=(;config,reference,alpha,support,uniform,field,heat,mapping))
end

function matching_heat(setup,n,mesh)
    heat = setup.heat
    config = heat.mixed
    grid = mixed_grid(setup.config.shell,config.patches,heat.plan["max_cells"];matched_n=n)
    if grid.h!=mesh.element_size_m || size(grid.mask)!=mesh.dims || findall(vec(grid.mask))!=mesh.active_elements
        invalid("동일 격자 열·구조 활성 요소 불일치")
    end
    result = mixed_level(merge(config,(;grid)),1)
    return result,matched_terms(config,grid,result.field,mesh)
end

# 가우스 정리 ∫∇T dV = ∮ T n dA. 기준 좌표의 계수는 양쪽 면 온도차의 절반이다.
function matched_terms(config,grid,field,mesh)
    transfer_grid_check(field,mesh)
    ids = field.cell_id
    dx = field.spacing_m
    k = config.conductivity
    terms = zeros(4,length(mesh.active_elements))
    for (index,element) in enumerate(mesh.active_elements)
        cell = CartesianIndices(ids)[element]
        center = field.temperature_K[ids[cell]]
        terms[1,index] = center
        for axis in 1:3, side in (-1,1)
            other = cell+CartesianIndex(ntuple(i->i==axis ? side : 0,3))
            id = get(ids,other,0)
            if id==0
                patch = grid.labels[(cell,axis*side)]
                law = config.bc.laws[config.bc.owner[patch]]
                _,inward = mixed_coefficients(law,k,dx,center)
                face = center+inward/(2k*dx)
            else
                face = (center+field.temperature_K[id])/2
            end
            terms[axis+1,index] += side*face/2
        end
        if center<=sum(abs,terms[2:4,index])
            invalid("동일 격자 복원 온도 0 K 이하")
        end
    end
    error = abs(sum(terms[1,:])/size(terms,2)-sum(field.temperature_K)/length(field.temperature_K))
    if !isfinite(error) || error>1e-8
        invalid("동일 격자 평균 온도 불일치")
    end
    return terms,error
end
