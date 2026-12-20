# 한 면마다 열전도 계수를 하나만 만든다. 열량은 두 행에 반대 부호로 들어간다.
function conjugate_faces(cfg,mesh,mass,ratio)
    t = cfg.t
    dx = mesh.grid.h
    grid = cfg.contact.grid
    ids = mixed_cell_ids(grid.mask,ratio)
    offset = maximum(mesh.cells)
    fluid,deficit = energy_faces(t,mesh,mass,ratio,false)
    faces = EnergyFace[]
    pair = Tuple{Int,Int}[]
    cells = findall(>(0),mesh.cells)
    conductance = 2dx/(1/t.k+1/cfg.k)
    for (index,f) in enumerate(fluid)
        if f.group==cfg.group
            normal = sign(f.normal)*Flow.unit_offset(abs(f.normal))
            cell = cells[f.i]+normal-ratio*cfg.contact.shift
            j = get(ids,cell,0)
            if j==0 || !iszero(f.F)
                invalid("계면에 고체 셀이 없거나 질량 유출이 있습니다")
            end
            push!(pair,(index,j))
            push!(faces,EnergyFace(f.i,offset+j,f.normal,f.patch,f.group,0.,conductance,0.,false))
        else
            push!(faces,f)
        end
    end
    solid = EnergyFace[]
    ncontact = 0
    for cell in CartesianIndices(ids)
        i = ids[cell]
        i==0 && continue
        parent = CartesianIndex(cld.(Tuple(cell),ratio))
        for axis in 1:3, side in (-1,1)
            j = get(ids,cell+side*Flow.unit_offset(axis),0)
            if j>0
                if side>0
                    push!(solid,EnergyFace(offset+i,offset+j,axis,0,0,0.,cfg.k*dx,0.,false))
                end
                continue
            end
            patch = grid.labels[(parent,side*axis)]
            group = cfg.bc.owner[patch]
            if group<0
                ncontact += 1
                continue
            end
            G,B = mixed_coefficients(cfg.bc.laws[group],cfg.k,dx,t.reference)
            push!(solid,EnergyFace(offset+i,0,side*axis,patch,group,0.,G,B,false))
        end
    end
    if ncontact!=length(pair) || ncontact!=sum(cfg.contact.covered)*ratio^2
        invalid("양쪽 계면 수 불일치")
    end
    append!(faces,solid)
    power = vcat(zeros(offset),fill(cfg.generation*dx^3,maximum(ids)))
    return (;faces,fluid,pair,solid,power,offset,ids,deficit)
end

# 계면에서 두 반 셀의 열량을 따로 평가하고 영역별 잔차를 재구성한다.
function conjugate_audit(cfg,mesh,system,x)
    t = cfg.t
    dx = mesh.grid.h
    ref = t.reference
    nf = system.offset
    link = (fluid_cell=Int[],solid_cell=Int[],normal=Int[],temperature_K=Float64[],
        into_fluid_W=Float64[],into_solid_W=Float64[],residual_W=Float64[],jump_K=Float64[])
    power = system.power[nf+1:end]
    residual = copy(power)
    fluid = copy(system.fluid)
    gf = 2t.k*dx
    gs = 2cfg.k*dx
    for (index,j) in system.pair
        f = fluid[index]
        left = x[f.i]
        right = x[nf+j]
        face = (gf*left+gs*right)/(gf+gs)
        qf = gf*(face-left)
        qs = gs*(face-right)
        flux = system.faces[index].G*(right-left)
        jump = (left+flux/gf)-(right-flux/gs)
        residual[j] += qs
        fluid[index] = EnergyFace(f.i,0,f.normal,f.patch,f.group,0.,0.,qf,false)
        push!(link.fluid_cell,f.i)
        push!(link.solid_cell,j)
        push!(link.normal,f.normal)
        push!(link.temperature_K,ref+face)
        push!(link.into_fluid_W,qf)
        push!(link.into_solid_W,qs)
        push!(link.residual_W,qf+qs)
        push!(link.jump_K,jump)
    end
    external = zeros(length(cfg.bc.names))
    absolute = 0.
    for f in system.solid
        if f.j>0
            q = f.G*(x[f.j]-x[f.i])
            residual[f.j-nf] -= q
        else
            q = f.B-f.G*x[f.i]
            surface = ref+x[f.i]+q/gs
            if !isfinite(surface) || surface<=0
                invalid("비물리적 고체 외벽 온도")
            end
            external[f.group] += q
            absolute += abs(q)
        end
        residual[f.i-nf] += q
    end
    audit = energy_audit(t,mesh,fluid,x[1:nf],system.power[1:nf])
    row = audit.row
    net_f = sum(link.into_fluid_W)
    net_s = sum(link.into_solid_W)
    balance = net_s+sum(power)+sum(external)
    total = row["balance_W"]-net_f+sum(power)+sum(external)
    scale = max(absolute+sum(abs,power)+sum(abs,link.into_solid_W),eps())
    local_scale = max(cfg.k*dx*norm(view(x,nf+1:length(x)),Inf),scale/length(power))
    pair_scale = max(norm(link.into_fluid_W,Inf),scale/length(link.fluid_cell))
    errors = [abs(balance)/scale,norm(residual,Inf)/local_scale,
        abs(net_s+net_f)/scale,norm(link.residual_W,Inf)/pair_scale,
        abs(total)/(scale+abs(row["net_advection_in_W"]))]
    if !all(isfinite,errors) || maximum(errors)>1e-7 || norm(link.jump_K,Inf)>1e-9
        invalid("고체·계면·전체 에너지 수지 실패 $errors")
    end
    row["fluid_balance_W"] = row["balance_W"]
    row["solid_balance_W"] = balance
    row["total_balance_W"] = total
    row["solid_generation_W"] = sum(power)
    row["external_in_W"] = external
    row["solid_cell_residual_W"] = norm(residual,Inf)
    row["solid_relative"] = errors[1]
    row["solid_cell_relative"] = errors[2]
    row["total_relative"] = errors[5]
    row["interface_faces"] = length(link.normal)
    row["interface_mean_K"] = sum(link.temperature_K)/length(link.normal)
    row["interface_to_fluid_W"] = net_f
    row["interface_to_solid_W"] = net_s
    row["interface_balance_W"] = net_f+net_s
    row["interface_max_residual_W"] = norm(link.residual_W,Inf)
    row["interface_max_jump_K"] = norm(link.jump_K,Inf)
    row["interface_peak_abs_W_m2"] = norm(link.into_fluid_W,Inf)/dx^2
    row["interface_peak_K"] = maximum(link.temperature_K)
    return (;row,link,audit,residual)
end

function conjugate_level(cfg,field,ratio)
    t = cfg.t
    mesh,mass = transport_grid(t,field,ratio)
    system = conjugate_faces(cfg,mesh,mass,ratio)
    peak = norm(mass,Inf)*t.cp/(t.k*mesh.grid.h)
    x,steps,method,linear_error = solve_energy_faces(system.faces,system.power,peak,t.iterations)
    absolute = x.+t.reference
    if !all(isfinite,absolute) || minimum(absolute)<=0
        invalid("복합 해의 절대온도 범위 오류")
    end
    fluid = MixedTemperatureField(mesh.grid.origin,mesh.grid.h,mesh.cells,absolute[1:system.offset])
    solid = MixedTemperatureField(cfg.contact.grid.origin,mesh.grid.h,system.ids,absolute[system.offset+1:end])
    audit = conjugate_audit(cfg,mesh,system,x)
    row = audit.row
    row["probe_K"] = mixed_temperature(fluid,t.point)
    row["solid_probe_K"] = mixed_temperature(solid,cfg.point)
    row["solid_peak_K"] = maximum(solid.temperature_K)
    row["n"] = ratio*t.flow.base.divisions
    row["fluid_cells"] = system.offset
    row["solid_cells"] = length(solid.temperature_K)
    row["spacing_m"] = mesh.grid.h
    row["iterations"] = steps
    row["linear_method"] = method
    row["peak_cell_Pe"] = peak
    row["max_cell_mass_error_kg_s"] = system.deficit
    row["linear_residual_W"] = linear_error
    return (;fluid,solid,audit,row)
end

function conjugate_checks(rows,cfg)
    metrics = Dict{String,Any}[]
    failures = String[]
    function evaluate(label,values,temperature)
        delta = abs.(diff(values))
        limit = temperature ? cfg.t.goal : max(1e-6,0.02abs(last(values)))
        decreasing = last(delta)<=max(first(delta),temperature ? 1e-9 : 1e-8)
        stable = last(delta)<=limit && decreasing
        push!(metrics,Dict("quantity"=>label,"change"=>last(delta),"previous"=>first(delta),
            "limit"=>limit,"decreasing"=>decreasing,"stable"=>stable))
        if !stable
            push!(failures,"$label 변화 $(last(delta)), 상한 $limit, 직전 $(first(delta))")
        end
    end
    for key in ("bulk_out_K","probe_K","solid_probe_K","interface_mean_K")
        evaluate(key,[r[key] for r in rows],true)
    end
    evaluate("interface_to_fluid_W",[r["interface_to_fluid_W"] for r in rows],false)
    for (id,name) in enumerate(cfg.bc.names)
        evaluate("외벽 $name W",[r["external_in_W"][id] for r in rows],false)
    end
    for (id,name) in enumerate(cfg.t.bc.names)
        if id!=cfg.group && !(id in cfg.t.bc.ports)
            evaluate("유체 벽 $name W",[r["groups"][id]["conductive_in_W"] for r in rows],false)
        end
    end
    return metrics,failures
end

function solve_conjugate(prepared)
    cfg = prepared.coupled
    field,details = transport_flow(cfg.t)
    rows = Dict{String,Any}[]
    final = nothing
    for ratio in (1,2,4)
        final = conjugate_level(cfg,field,ratio)
        push!(rows,final.row)
    end
    metrics,failures = conjugate_checks(rows,cfg)
    checks = copy(final.row)
    checks["conjugate_levels"] = rows
    checks["metrics"] = metrics
    checks["external_names"] = cfg.bc.names
    checks["unmet"] = failures
    checks["state"] = isempty(failures) ? "observables_stable" : "refinement_required"
    checks["flow_source"] = prepared.plan["flow_source"]
    checks["flow_residual"] = details.error
    checks["flow_m3_s"] = details.q
    checks["Re_bound"] = details.re
    checks["interface_area_m2"] = cfg.contact.area
    checks["scope"] = "고정 MAC 장에서 혼합 온도, 관측점, 계면 평균과 열량의 격자 변화를 확인합니다. 모서리 피크와 실제 구조 하중은 미인증입니다."
    pressure = field.pressure_Pa[final.audit.link.fluid_cell]
    return (;result=final.solid,fluid=final.fluid,audit=final.audit,pressure,checks,plan=prepared.plan)
end

"""
    write_conjugate_field(path, solved)

고체 셀 온도(K)와 유체 온도, 면마다 T계면 및 Q유체+Q고체=0의 양쪽 열량(W)을 쓴다.
압력(Pa)은 유체 쪽 인접 셀의 값이며 표면 응력이 아니다.
"""
function write_conjugate_field(path,solved)
    if ispath(path) || islink(path) || !endswith(path,".toml")
        invalid("복합 열전달장은 비어 있는 새 .toml 경로에만 쓸 수 있습니다")
    end
    function field_table(field)
        return Dict{String,Any}("origin_m"=>collect(field.origin_m),"spacing_m"=>field.spacing_m,
            "dims"=>collect(size(field.cell_id)),"active_indices"=>findall(>(0),vec(field.cell_id)),
            "indexing"=>"one-based x-fastest, active cells only","temperature_K"=>field.temperature_K)
    end
    data = field_table(solved.result)
    data["schema"] = "nuri-cell-K-v1"
    data["coupling_schema"] = "nuri-conjugate-v1"
    data["state"] = solved.checks["state"]
    data["case"] = solved.plan["case"]
    data["flow_case"] = solved.plan["flow_case"]
    data["units"] = "SI"
    data["fluid"] = field_table(solved.fluid)
    data["fluid"]["cell_residual_W"] = solved.audit.audit.residual
    data["solid_cell_residual_W"] = solved.audit.residual
    link = Dict{String,Any}(string(k)=>v for (k,v) in pairs(solved.audit.link))
    link["area_per_face_m2"] = solved.result.spacing_m^2
    link["adjacent_fluid_pressure_Pa"] = solved.pressure
    link["normal_convention"] = "유체 외향 ±1, ±2, ±3 = x, y, z"
    data["interface"] = link
    data["summary"] = Dict(k=>solved.checks[k] for k in ("bulk_out_K","interface_to_fluid_W","interface_to_solid_W",
        "interface_balance_W","interface_mean_K","total_balance_W","solid_balance_W","fluid_balance_W","peak_certified"))
    open(io->TOML.print(io,data;sorted=true),path,"w")
end
