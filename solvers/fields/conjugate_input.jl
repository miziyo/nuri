# 두 폐합 STL을 한 좌표계의 정수 격자로 맞춘다. 셀을 이동하거나 빈틈을 채우지 않는다.
function solid_contact(shell,patches,t,group,cap)
    fluid = t.flow.base
    box = Geo.bounding_box(shell)
    h = fluid.h
    extent = Geo.box_extent(box)./h
    offset = (box.lo.-fluid.origin)./h
    for point in (extent,offset)
        if any(x->!isfinite(x) || abs(x)>32768 || abs(x-round(x))>1e-9,point)
            invalid("고체와 유체 STL의 격자 불일치 또는 틈. 좌표와 단위를 확인하세요")
        end
    end
    for patch in patches
        axis = abs(patch.direction)
        index = (patch.center_m[axis]-box.lo[axis])/h
        if abs(index-round(index))>1e-9
            invalid("고체의 내부 면이 유체 격자에 정렬되지 않습니다")
        end
    end
    dims = round.(Int,extent)
    counts = fluid.counts.+prod(dims).*[1,8,64]
    if minimum(dims)<1 || last(counts)>cap
        invalid("복합 격자 예산 초과 또는 두께 부족. 배경 셀 $(last(counts))개, 한도 $cap")
    end
    grid = mixed_grid(shell,patches,cap;matched_n=maximum(dims))
    shift = CartesianIndex(round.(Int,offset))
    for cell in findall(grid.mask)
        if get(fluid.mask,cell+shift,false)
            invalid("유체·고체 체적 중복")
        end
    end
    covered = zeros(Int,length(patches))
    for ((cell,normal),patch) in fluid.labels
        other = cell+sign(normal)*Flow.unit_offset(abs(normal))-shift
        paired = get(grid.mask,other,false)
        expected = t.bc.owner[patch]==group
        if paired!=expected
            invalid("계면 틈, 미지정 접촉 또는 입출구 가림. 유체 패치 $patch 확인")
        end
        if paired
            id = get(grid.labels,(other,-normal),0)
            if id==0
                invalid("반대 법선의 고체 표면 누락")
            end
            covered[id] += 1
        end
    end
    for (id,n) in enumerate(covered)
        if n>0 && !isapprox(n*h^2,patches[id].area_m2;rtol=1e-8)
            invalid("단일 고체 패치의 부분 접촉은 지원하지 않습니다")
        end
    end
    if sum(covered)==0
        invalid("유체와 고체의 공유면이 없습니다")
    end
    return (;grid,shift,covered,counts,area=sum(covered)*h^2)
end

function external_conditions(tables,shell,patches,contact)
    if !(tables isa AbstractVector) || isempty(tables) || length(tables)>length(patches)
        invalid("[[external]]에 고체 외벽 조건을 명시하세요")
    end
    owner = [n>0 ? -1 : 0 for n in contact.covered]
    laws = Heat.ThermalBoundaryCondition[]
    names = String[]
    fixed = Dict{Int,Float64}()
    for (id,table) in enumerate(tables)
        if !(table isa AbstractDict)
            invalid("고체 외벽 조건 표가 필요합니다")
        end
        name = get(table,"name","")
        if !(name isa String) || isempty(strip(name)) || name in names
            invalid("외벽 이름 중복 또는 누락")
        end
        if get(table,"surface","")=="remaining" && id!=length(tables)
            invalid("남은 외벽은 마지막에만 선택하세요")
        end
        ids = patch_choice(table,patches,shell,contact.grid,owner)
        isempty(ids) && invalid("빈 외벽 선택")
        law = mixed_law(table)
        for patch in ids
            if owner[patch]!=0
                invalid("고체 계면과 외벽 중복 또는 외벽 중복")
            end
            owner[patch] = id
            if law isa Heat.TemperatureBC
                for tri in patches[patch].triangles, vertex in shell.mesh.triangles[tri]
                    if get!(fixed,vertex,law.temperature_K)!=law.temperature_K
                        invalid("고정 외벽 온도가 모서리에서 충돌합니다")
                    end
                end
            end
        end
        push!(laws,law)
        push!(names,name)
    end
    any(iszero,owner) && invalid("고체 외벽 조건 누락")
    return (;owner,laws,names)
end

function prepare_conjugate(model,params,options)
    allowed(options,("units","conjugate","max_cells","max_memory_MiB","max_iterations","goal_delta_K"))
    delete!(options,"conjugate")
    options["duct_energy"] = true
    material = pop!(params,"solid",nothing)
    allowed(material,("conductivity","generation","probe"))
    k = positive(material,"conductivity")
    generation = number(material,"generation")
    point = Tuple(vector3(get(material,"probe",nothing),"고체 관측점"))
    geometry = pop!(params,"geometry",nothing)
    allowed(geometry,("stl","stl_scale"))
    if !(get(geometry,"stl",nothing) isa String)
        invalid("고체 STL 경로가 필요합니다")
    end
    shell = automatic_shape(Dict("geometry"=>geometry);check_orientation=true)
    patches = mixed_patches(shell)
    outer = pop!(params,"external",nothing)
    tables = get(params,"boundary",nothing)
    if !(tables isa AbstractVector) || !all(b->b isa AbstractDict,tables)
        invalid("유체 경계와 interface를 지정하세요")
    end
    groups = findall(b->get(b,"kind","")=="interface",tables)
    length(groups)==1 || invalid("유체 interface 경계 그룹 하나가 필요합니다")
    group = only(groups)
    allowed(tables[group],("kind","name","surface","at","surfaces"))
    # 유체 단독 조립 때는 이 면의 외부 항을 비우고 두 영역의 내부면으로 교체한다.
    declared = deepcopy(tables)
    tables[group]["kind"] = "insulated"
    fluid = prepare_transport(model,params,options)
    t = fluid.transport
    plan = fluid.plan
    contact = solid_contact(shell,patches,t,group,plan["max_cells"])
    estimate = 64+cld(8192*last(contact.counts),1024^2)
    if estimate>plan["max_memory_MiB"]
        invalid("복합 풀이 작업 배열 메모리 예산 부족. 예상 $estimate MiB")
    end
    if Geo.signed_distance(shell,point)>-0.9contact.grid.h
        invalid("고체 관측점은 기저 셀 폭의 0.9배 이상 고체 안쪽에 두세요")
    end
    bc = external_conditions(outer,shell,patches,contact)
    if !(0<k*contact.grid.h/4<Inf && isfinite(generation*contact.grid.h^3))
        invalid("고체 물성·열원 범위 오류")
    end
    plan["method"] = "정상 복합 열전달, 유체·고체 일체형 유한체적 IC(0) BiCGSTAB"
    plan["thermal_boundaries"] = declared
    plan["solid_external"] = outer
    plan["solid_k_W_mK"] = k
    plan["solid_generation_W_m3"] = generation
    plan["solid_probe_m"] = collect(point)
    plan["solid_origin_m"] = collect(contact.grid.origin)
    plan["solid_base_dims"] = collect(size(contact.grid.mask))
    plan["interface_area_m2"] = contact.area
    plan["interface_faces"] = sum(contact.covered).*[1,4,16]
    plan["solid_contact_patches"] = findall(>(0),contact.covered)
    plan["background_cells"] = contact.counts
    plan["estimated_workspace_MiB"] = estimate
    plan["criterion"] *= " 고체 관측점과 계면 평균 온도, 계면 및 외벽 그룹별 열량도 같은 기준으로 판단합니다."
    plan["reason"] *= " 동일 간격의 두 반 셀 저항을 직렬로 결합합니다. 완전 접촉만 허용합니다."
    coupled = (;t,k,generation,point,contact,bc,group)
    return (;plan,coupled)
end
