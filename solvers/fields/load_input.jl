# 저장한 복합장에 원래 두 STL과 MAC을 다시 대조한다. 상태 문자열만으로 열수지를 인정하지 않는다.
function load_temperatures(data,origin,h,ids)
    if !(data isa AbstractDict) || get(data,"origin_m",nothing)!=collect(origin) ||
       get(data,"dims",nothing)!=collect(size(ids)) || get(data,"spacing_m",nothing)!=h ||
       get(data,"indexing","")!="one-based x-fastest, active cells only" ||
       get(data,"active_indices",nothing)!=findall(>(0),vec(ids))
        invalid("유체·고체 좌표, 격자 또는 활성 셀 불일치")
    end
    values = get(data,"temperature_K",nothing)
    if !(values isa Vector{Float64}) || length(values)!=maximum(ids) || !all(v->isfinite(v) && v>0,values)
        invalid("저장 온도 개수 또는 단위 오류")
    end
    return MixedTemperatureField(origin,h,ids,values)
end

function validate_load_array(data,key,expected,atol)
    values = get(data,key,nothing)
    if !(values isa Vector{Float64}) || length(values)!=length(expected) ||
       !all(isfinite,values) || norm(values-expected,Inf)>atol
        invalid("계면 또는 잔차 배열 $key 불일치")
    end
end

function read_load_source(heat,path)
    cfg = heat.coupled
    t = cfg.t
    if isnothing(t.field)
        invalid("저장 복합장의 압력을 검증하려면 복합 입력에 원래 MAC field가 필요합니다")
    end
    data = TOML.parsefile(path)
    if get(data,"schema","")!="nuri-cell-K-v1" || get(data,"coupling_schema","")!="nuri-conjugate-v1" ||
       get(data,"state","")!="observables_stable" || get(data,"units","")!="SI" ||
       get(data,"case",nothing)!=heat.plan["case"] || get(data,"flow_case",nothing)!=heat.plan["flow_case"]
        invalid("복합장 형식, 단위, 해석명 또는 격자 수렴 상태 오류")
    end
    mesh,mass = transport_grid(t,t.field,4)
    system = conjugate_faces(cfg,mesh,mass,4)
    h = mesh.grid.h
    solid = load_temperatures(data,cfg.contact.grid.origin,h,system.ids)
    fluid = load_temperatures(get(data,"fluid",nothing),mesh.grid.origin,h,mesh.cells)
    x = vcat(fluid.temperature_K,solid.temperature_K).-t.reference
    audit = conjugate_audit(cfg,mesh,system,x)
    link = audit.link
    faces = get(data,"interface",nothing)
    if !(faces isa AbstractDict) || get(faces,"area_per_face_m2",nothing)!=h^2 ||
       get(faces,"normal_convention","")!="유체 외향 ±1, ±2, ±3 = x, y, z"
        invalid("계면 면적 또는 법선 규약 오류")
    end
    for key in (:fluid_cell,:solid_cell,:normal)
        values = get(faces,string(key),nothing)
        if !(values isa Vector{Int}) || values!=getproperty(link,key)
            invalid("계면 대응 또는 법선 오류 $key")
        end
    end
    for key in (:temperature_K,:into_fluid_W,:into_solid_W,:residual_W,:jump_K)
        validate_load_array(faces,string(key),getproperty(link,key),1e-9)
    end
    validate_load_array(data,"solid_cell_residual_W",audit.residual,1e-9)
    validate_load_array(data["fluid"],"cell_residual_W",audit.audit.residual,1e-9)
    validate_load_array(faces,"adjacent_fluid_pressure_Pa",t.field.pressure_Pa[link.fluid_cell],0.)
    return (;solid,link,pressure=faces["adjacent_fluid_pressure_Pa"])
end

function load_pressure(table)
    common = ["source","exterior_Pa","exposed","ends"]
    allowed(table,vcat(common,["reference_Pa","uniform_Pa"]))
    if get(table,"exposed","")!="interface" || get(table,"ends","")!="open"
        invalid("interface와 open을 명시하세요. 뚜껑·끝단 하중은 지원하지 않습니다")
    end
    exterior = number(table,"exterior_Pa")
    mode = get(table,"source","")
    if mode=="adjacent_cell"
        allowed(table,vcat(common,["reference_Pa"]))
        datum = number(table,"reference_Pa")
    elseif mode=="uniform_absolute"
        allowed(table,vcat(common,["uniform_Pa"]))
        datum = number(table,"uniform_Pa")
    else
        invalid("압력 원천은 adjacent_cell 또는 uniform_absolute입니다")
    end
    if min(datum,exterior)<0
        invalid("외부압 및 절대압 기준은 음수일 수 없습니다")
    end
    return (;mode,datum,exterior)
end

function prepare_wall_load(model,params,options)
    allowed(options,("units","wall_load","max_pcg_iterations","max_cells","max_memory_MiB","structure_levels"))
    allowed(params,("material","pressure","thermal","fixed","probe"))
    pop!(options,"wall_load")
    levels = pop!(options,"structure_levels",nothing)
    memory = mixed_int(options,"max_memory_MiB",512,4096)
    delete!(options,"max_memory_MiB")
    thermal = pop!(params,"thermal",nothing)
    allowed(thermal,("case_file","field","reference_K"))
    reference = positive(thermal,"reference_K")
    pressure = load_pressure(pop!(params,"pressure",nothing))
    input = load_field_case(thermal_input_path(thermal,"case_file"))
    if input.solver!="heat3d_steady" || get(get(input.params,"auto3d",Dict()),"conjugate",false)!==true
        invalid("thermal.case_file에는 conjugate=true인 복합 입력이 필요합니다")
    end
    heat = prepare_auto3d(input)
    cfg = heat.coupled
    material = get(params,"material",nothing)
    allowed(material,("youngs_modulus","poisson_ratio","conductivity","expansion_per_K"))
    alpha = number(material,"expansion_per_K")
    if positive(material,"conductivity")!=cfg.k
        invalid("고체 열전도율이 복합 해석과 다릅니다")
    end
    delete!(material,"conductivity")
    delete!(material,"expansion_per_K")
    params["geometry"] = deepcopy(input.params["geometry"])
    # 접촉한 고체 면은 외곽 평면 전체여야 한다. 반대편에 실제 고정 지지를 둔다.
    outer = findall(>(0),cfg.contact.covered)
    patches = mixed_patches(automatic_shape(params;check_orientation=true))
    if length(outer)!=1 || isempty(intersect(patches[only(outer)].aliases,AUTO_FACES))
        invalid("현재 하중 경로는 고체의 단일 외곽 접촉 평면을 지원합니다")
    end
    exposed = only(intersect(patches[only(outer)].aliases,AUTO_FACES))
    params["load"] = [Dict("face"=>exposed,"force"=>zeros(3))]
    base = prepare_stl_structure(model,params,options;allow_unloaded=true,requested_levels=levels)
    config = base.stl_structure
    plan = base.plan
    if !isapprox(plan["loaded_area_m2"],cfg.contact.area;rtol=1e-9)
        invalid("고체 노출 면적과 계면 면적 불일치")
    end
    estimate = heat.plan["estimated_workspace_MiB"]+cld(last(config.schedule.storage),1024^2)
    if estimate>memory
        invalid("유체·고체·구조 배열 예산 부족. 예상 $estimate MiB")
    end
    stored = haskey(thermal,"field") ? read_load_source(heat,thermal_input_path(thermal,"field")) : nothing
    for key in ("force_N","moment_Nm","traction_Pa")
        delete!(plan,key)
    end
    plan["method"] = "단방향 복합장 → 고체 Q2 열탄성, 행렬 없는 대각 전처리 PCG"
    plan["face_scope"] = "유체 외향 법선 방향이 양의 압력 하중입니다. 외기를 무응력 기준으로 두고 접촉면에만 차압을 적분합니다. 개방 끝단·비접촉면 추가 하중은 없습니다."
    plan["pressure"] = Dict("source"=>pressure.mode,"absolute_base_Pa"=>pressure.datum,
        "exterior_Pa"=>pressure.exterior,"ends"=>"open","exposed"=>"interface")
    plan["thermal_reference_K"] = reference
    plan["expansion_per_K"] = alpha
    plan["conductivity_W_mK"] = cfg.k
    plan["heat_case"] = input.name
    plan["heat_source"] = isnothing(stored) ? "direct" : "stored"
    plan["flow_source"] = heat.plan["flow_source"]
    plan["estimated_workspace_MiB"] = estimate
    plan["max_memory_MiB"] = memory
    plan["interface_faces"] = last(heat.plan["interface_faces"])
    plan["mapping"] = "온도는 체적 평균과 1차 모멘트, 압력은 겹침 면적의 Q2 형상함수 적분"
    setup = (;config,alpha,reference,pressure,heat,stored,support=plan["fixed_face"])
    return (;plan,wall_load=setup)
end
