function wall_source(setup)
    if !isnothing(setup.stored)
        return setup.stored
    end
    solved = solve_conjugate(setup.heat)
    if solved.checks["state"]!="observables_stable"
        invalid("복합 열전달 미수렴 $(solved.checks["unmet"])")
    end
    return (;solid=solved.result,link=solved.audit.link,pressure=solved.pressure)
end

# 고체는 유체 반대쪽을 향한 법선을 가진다. 압력 traction은 −p n고체 = p n유체.
function wall_facets(setup,source)
    pressure = setup.pressure
    differential = fill(pressure.datum-pressure.exterior,length(source.pressure))
    if pressure.mode=="adjacent_cell"
        if minimum(source.pressure)+pressure.datum<0
            invalid("기준 환산 후 절대압이 음수입니다")
        end
        differential .+= source.pressure
    end
    config = setup.config
    if !all(isfinite,differential) || norm(differential,Inf)>0.01config.law.youngs_modulus_pa
        invalid("압력 단위 또는 소변형 한도 초과")
    end
    field = source.solid
    h = field.spacing_m
    cells = findall(>(0),field.cell_id)
    axis = abs(config.loaded)
    if any(!=(-config.loaded),source.link.normal)
        invalid("고체의 하중 평면과 유체 법선 불일치")
    end
    tangent = filter(!=(axis),collect(1:3))
    force,moment = zeros(3),zeros(3)
    positions = CartesianIndex{3}[]
    for (i,id) in enumerate(source.link.solid_cell)
        c = cells[id]
        push!(positions,c)
        center = collect(field.origin_m.+(Tuple(c).-0.5).*h)
        center[axis] += sign(config.loaded)*h/2
        part = zeros(3)
        part[axis] = -sign(config.loaded)*differential[i]*h^2
        force .+= part
        moment .+= cross(center-config.origin,part)
    end
    return (;positions,differential,force,moment,axis,tangent,h)
end

# ξ=-1,0,1에서의 Q2 기저를 겹침 길이에 걸쳐 정확히 적분한다.
function segment_weights(low,high,start,h)
    a = 2(low-start)/h-1
    b = 2(high-start)/h-1
    first = (b*b-a*a)/2
    second = (b^3-a^3)/3
    return ((second-first)*h/4,(b-a-second)*h/2,(second+first)*h/4)
end

function wall_force(mesh,config,facets)
    h = mesh.element_size_m
    dx = facets.h
    axis = facets.axis
    a,b = facets.tangent
    side = sign(config.loaded)
    # 한 노출면만 지원하므로 두 접선 좌표로 구조 요소를 식별할 수 있다.
    lookup = Dict{Tuple{Int,Int},Vector{Int}}()
    for face in Solid.fitted_faces(mesh)
        if Solid.fitted_side(mesh,face)==config.loaded
            position = Solid.element_indices(mesh,face[1])
            lookup[(position[a],position[b])] = collect(Solid.element_nodes(mesh,face[1]))
        end
    end
    force = zeros(3,mesh.node_count)
    for (index,cell) in enumerate(facets.positions)
        low = (Tuple(cell).-1).*dx
        high = Tuple(cell).*dx
        covered = 0.
        for i in floor(Int,low[a]/h+1e-10):ceil(Int,high[a]/h-1e-10)-1,
            j in floor(Int,low[b]/h+1e-10):ceil(Int,high[b]/h-1e-10)-1
            if !haskey(lookup,(i,j))
                invalid("압력면이 고체의 노출 범위를 벗어났습니다")
            end
            nodes = lookup[(i,j)]
            wa = segment_weights(max(low[a],i*h),min(high[a],(i+1)*h),i*h,h)
            wb = segment_weights(max(low[b],j*h),min(high[b],(j+1)*h),j*h,h)
            covered += sum(wa)*sum(wb)
            for r in 0:2,s in 0:2
                local_id = 1+(1+side)*3^(axis-1)+r*3^(a-1)+s*3^(b-1)
                force[axis,nodes[local_id]] -= side*facets.differential[index]*wa[r+1]*wb[s+1]
            end
        end
        if abs(covered/dx^2-1)>1e-9
            invalid("압력 전달 면적 불일치")
        end
    end
    return vec(force)
end

# 응력과 같은 고정 내부 상자에 대해 변위와 총 미소변형률을 적분한다.
function wall_interior(solution,window)
    mesh = solution.mesh
    h = mesh.element_size_m
    u = zeros(3)
    strain = zeros(3,3)
    points,_ = Solid.gauss_legendre(2)
    for element in mesh.active_elements
        corner = Solid.element_lower_corner(mesh,element)
        lo = max.(corner,window.center.-window.half)
        hi = min.(corner.+h,window.center.+window.half)
        any(hi.<=lo) && continue
        weight = prod(hi.-lo)/(8*(2window.half)^3)
        local_u = Solid.element_displacement_matrix(solution.displacement,Solid.element_dof_list(mesh,element))
        for x in points,y in points,z in points
            at = (hi.+lo)./2 .+ (hi.-lo).*(x,y,z)./2
            ref = (at.-corner).*(2/h).-1
            shape,gradients = Solid.q2_shape(ref...,h)
            u .+= weight.*(local_u'*shape)
            strain .+= weight.*Solid.strain_measure(local_u'*gradients,false)
        end
    end
    return u,strain
end

function wall_vector(tensor,shear)
    return [tensor[1,1],tensor[2,2],tensor[3,3],shear*tensor[1,2],shear*tensor[2,3],shear*tensor[3,1]]
end

function wall_response(setup,mesh,mask,coords,terms,mechanical,equivalent,initial)
    config = setup.config
    total = mechanical+equivalent
    strict = norm(equivalent)>0 && norm(total[.!mask])>1e-13norm(total)
    if strict
        solution = Solid.solve_fitted(mesh,config.law,total,mask;max_iterations=config.iterations,resolve_small_load=true)
    else
        solution = thermal_solution(mesh,config.law,total,mask,config.iterations)
    end
    fields = thermal_fields(solution,config.window,terms,setup)
    u,strain = wall_interior(solution,config.window)
    force,moment = force_and_moment(mechanical,coords,config.origin)
    reaction,torque = force_and_moment(solution.reaction,coords,config.origin)
    energy = initial+dot(mechanical-equivalent,solution.displacement)/2
    scale = max(norm(mechanical),norm(force),norm(equivalent),floatmin())
    ferror = norm(force+reaction)/scale
    merror = norm(moment+torque)/(scale*config.schedule.span)
    uerror = abs(fields.energy-energy)/max(fields.energy,floatmin())
    if !(maximum((ferror,merror,uerror))<=1e-7)
        invalid("힘·모멘트·탄성에너지 수지 불일치 $ferror $merror $uerror")
    end
    row = Dict{String,Any}("interior_displacement_m"=>u,"interior_strain"=>wall_vector(strain,2.),
        "interior_stress_Pa"=>wall_vector(fields.stress,1.),"interior_vm_Pa"=>Solid.von_mises_stress(fields.stress),
        "strain_energy_J"=>fields.energy,"energy_identity_J"=>energy,"energy_relative"=>uerror,
        "mechanical_N"=>force,"mechanical_moment_Nm"=>moment,"reaction_N"=>reaction,"reaction_moment_Nm"=>torque,
        "net_force_N"=>force+reaction,"net_moment_Nm"=>moment+torque,"force_relative"=>ferror,"moment_relative"=>merror,
        "pcg_target"=>(strict ? 1e-13 : 1e-10),"iterations"=>solution.iterations,"relative_residual"=>solution.residual,
        "sampled_peak_vm_Pa"=>fields.peak,"peak_position_m"=>fields.peak_point,
        "max_strain_norm"=>fields.strain_max,"max_gradient_norm"=>fields.gradient_max)
    return (;solution,row)
end

function wall_level(setup,source,facets,n)
    config = setup.config
    mesh = Solid.fitted_mesh(config.shell,config.schedule.span/n)
    terms,error = transfer_temperature(source.solid,mesh)
    mask = Solid.fixed_dofs(mesh,config.fixed)
    coords = Solid.node_coordinates(mesh)
    mechanical = wall_force(mesh,config,facets)
    equivalent,initial,largest = thermal_force(mesh,setup,terms)
    force,moment = force_and_moment(mechanical,coords,config.origin)
    internal,couple = force_and_moment(equivalent,coords,config.origin)
    scale = max(sum(abs,facets.differential)*facets.h^2,floatmin())
    thermal_scale = max(norm(equivalent),floatmin())
    span = config.schedule.span
    if norm(force-facets.force)>1e-9scale || norm(moment-facets.moment)>1e-9scale*span ||
       norm(internal)>1e-9thermal_scale || norm(couple)>1e-9thermal_scale*span
        invalid("면 압력의 합력·모멘트 전달 또는 열등가력 수지 오류")
    end
    cold = zero(terms)
    cold[1,:] .= setup.reference
    pressure = wall_response(setup,mesh,mask,coords,cold,mechanical,zero(equivalent),0.)
    thermal = wall_response(setup,mesh,mask,coords,terms,zero(mechanical),equivalent,initial)
    combined = wall_response(setup,mesh,mask,coords,terms,mechanical,equivalent,initial)
    up,ut,uc = pressure.solution.displacement,thermal.solution.displacement,combined.solution.displacement
    relative = norm(uc-up-ut)/max(norm(ut)+norm(up),floatmin())
    if relative>1e-7
        invalid("선형 중첩 오차 $relative")
    end
    row = Dict{String,Any}("n"=>n,"h_m"=>mesh.element_size_m,"cells"=>length(mesh.active_elements),
        "dofs"=>length(mask),"pressure"=>pressure.row,"thermal"=>thermal.row,"combined"=>combined.row,
        "temperature_mean_error_K"=>error,"max_thermal_strain"=>largest,"thermal_resultant_N"=>internal,
        "thermal_moment_Nm"=>couple,"force_transfer_error_N"=>norm(force-facets.force),
        "moment_transfer_error_Nm"=>norm(moment-facets.moment),"superposition_relative"=>relative,
        "pressure_to_thermal_norm"=>norm(up)/max(norm(ut),floatmin()),
        "pressure_difference_error_m"=>norm(uc-ut-up,Inf))
    return (;row,solution=combined.solution,mechanical,equivalent,terms)
end

function wall_metrics(rows)
    metrics = Dict{String,Any}[]
    failures = String[]
    for load in ("pressure","thermal","combined")
        for (key,limit) in (("interior_displacement_m",0.01),("interior_strain",0.05),
                           ("interior_stress_Pa",0.05),("strain_energy_J",0.01))
            values = [row[load][key] for row in rows]
            changes = [norm(values[i]-values[i-1])/max(norm(values[i]),floatmin()) for i in 2:length(values)]
            before,change = changes[end-1:end]
            stable = change<=limit && change<=max(before,1e-7)
            push!(metrics,Dict("load"=>load,"metric"=>key,"previous"=>before,"relative_change"=>change,
                "limit"=>limit,"stable"=>stable))
            if !stable
                push!(failures,"$load $key 변화 $change, 상한 $limit, 직전 $before")
            end
        end
    end
    return metrics,failures
end

function solve_wall_load(prepared)
    setup = prepared.wall_load
    source = wall_source(setup)
    facets = wall_facets(setup,source)
    rows = Dict{String,Any}[]
    last_level = nothing
    failures = String[]
    metrics = Dict{String,Any}[]
    for n in setup.config.schedule.levels
        last_level = wall_level(setup,source,facets,n)
        push!(rows,last_level.row)
        if length(rows)>=3
            metrics,failures = wall_metrics(rows)
            isempty(failures) && break
        end
    end
    checks = copy(last(rows))
    checks["state"] = isempty(failures) ? "observables_stable" : "refinement_required"
    checks["unmet"] = failures
    checks["load_levels"] = rows
    checks["metrics"] = metrics
    checks["pressure_range_Pa"] = collect(extrema(facets.differential))
    checks["source_force_N"] = facets.force
    checks["source_moment_Nm"] = facets.moment
    checks["mean_temperature_K"] = sum(source.solid.temperature_K)/length(source.solid.temperature_K)
    checks["global_peak_certified"] = false
    checks["components"] = "xx, yy, zz, xy, yz, zx. 변형률의 전단 성분은 공학 전단변형률입니다."
    for key in ("thermal_reference_K","expansion_per_K","moment_origin_m","stress_center_m",
        "stress_box_side_m","fixed_face","loaded_face","heat_source","flow_source")
        checks[key] = prepared.plan[key]
    end
    if !iszero(norm(facets.force))
        checks["net_force_over_pressure"] = norm(checks["combined"]["net_force_N"])/norm(facets.force)
        checks["net_moment_over_pressure_span"] = norm(checks["combined"]["net_moment_Nm"])/(norm(facets.force)*setup.config.schedule.span)
    end
    checks["pressure_input"] = prepared.plan["pressure"]
    checks["scope"] = "같은 복합장에 대한 구조 격자 변화입니다. 인접 셀 압력은 계면 응력의 근사이며 전단·끝판·변형 되먹임은 제외합니다. 고정단과 재진입 모서리 피크는 미인증입니다."
    return (;result=last_level.solution,checks,plan=prepared.plan,mechanical_N=last_level.mechanical,
        equivalent_N=last_level.equivalent,temperature_terms_K=last_level.terms,field=source.solid)
end
