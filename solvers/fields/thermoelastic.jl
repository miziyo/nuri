# 등방 열변형률 εᵀ=α(T−Tref)I. ∫BᵀCεᵀ dV는 외부 기계 하중과 분리해 둔다.
function temperature_increment(terms,index,point,reference)
    return terms[1,index]-reference+sum(terms[axis+1,index]*point[axis] for axis in 1:3)
end

function thermal_force(mesh,setup,terms)
    rule = Solid.element_quadrature(mesh,first(mesh.active_elements))
    material = setup.config.law
    modulus = 3material.lame_lambda_pa+2material.shear_modulus_pa
    force = zeros(3,mesh.node_count)
    initial = 0.0
    largest = 0.0
    for (index,element) in enumerate(mesh.active_elements)
        nodes = Solid.element_nodes(mesh,element)
        for i in eachindex(rule.weights_m3)
            expansion = setup.alpha*temperature_increment(terms,index,rule.reference_points[i],setup.reference)
            factor = modulus*expansion*rule.weights_m3[i]
            initial += 1.5factor*expansion
            largest = max(largest,abs(expansion))
            for a in 1:27,d in 1:3
                force[d,nodes[a]] += factor*rule.shape_gradients[i][a,d]
            end
        end
    end
    if !all(isfinite,force) || largest>0.01
        invalid("열변형률 1% 초과 또는 물성 단위 오류")
    end
    return vec(force),initial,largest
end

function thermal_solution(mesh,material,total,mask,iterations)
    scale = norm(total)
    if iszero(scale) || norm(total[.!mask])<=1e-13scale
        reaction = -total
        reaction[.!mask] .= 0
        residual = iszero(scale) ? 0.0 : norm(total[.!mask])/scale
        return Solid.FittedSolution(mesh,material,zeros(length(total)),reaction,total,mask,0,residual)
    end
    return Solid.solve_fitted(mesh,material,total,mask;max_iterations=iterations)
end

function thermal_window!(integral,window,material,local_u,corner,h,terms,index,setup)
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
        expansion = setup.alpha*temperature_increment(terms,index,reference,setup.reference)
        strain = strain-expansion*I
        integral .+= (volume/8) .* Solid.second_piola_stress(material,strain)
    end
    return volume
end

function thermal_fields(solution,window,terms,setup)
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
    for (index,element) in enumerate(mesh.active_elements)
        dofs = Solid.element_dof_list(mesh,element)
        local_u = Solid.element_displacement_matrix(solution.displacement,dofs)
        element_max = 0.0
        for i in eachindex(rule.weights_m3)
            gradient = local_u'*rule.shape_gradients[i]
            strain = Solid.strain_measure(gradient,false)
            expansion = setup.alpha*temperature_increment(terms,index,rule.reference_points[i],setup.reference)
            elastic = strain-expansion*I
            stress = Solid.second_piola_stress(material,elastic)
            vm = Solid.von_mises_stress(stress)
            if vm>peak
                peak = vm
                peak_point .= Solid.reference_to_physical(mesh,element,rule.reference_points[i])
            end
            element_max = max(element_max,vm)
            strain_max = max(strain_max,norm(strain),norm(elastic))
            gradient_max = max(gradient_max,norm(gradient))
            energy += dot(stress,elastic)*rule.weights_m3[i]/2
        end
        push!(element_maxima,element_max)
        corner = Solid.element_lower_corner(mesh,element)
        volume += thermal_window!(integral,window,material,local_u,corner,h,terms,index,setup)
    end
    if abs(volume/(2window.half)^3-1)>1e-8
        invalid("내부 응력 관측 영역이 재료를 벗어납니다")
    end
    if !isfinite(gradient_max) || gradient_max>0.05 || strain_max>0.01
        invalid("소변형 범위 초과. 최대 변위 기울기 $gradient_max, 변형률 $strain_max")
    end
    return (;stress=integral/volume,peak,peak_point,element_maxima,energy,gradient_max,strain_max)
end


function thermal_level_result(setup,n,field,matched)
    config = setup.config
    mesh = Solid.fitted_mesh(config.shell,config.schedule.span/n)
    if setup.mapping=="matched"
        heat,(terms,error) = matching_heat(setup,n,mesh)
        push!(matched,heat)
        field = heat.field
    elseif isnothing(field)
        terms = zeros(4,length(mesh.active_elements))
        terms[1,:] .= setup.uniform
        error = 0.0
    else
        terms,error = transfer_temperature(field,mesh)
    end
    mask = thermo_support(mesh,setup.support,config.fixed)
    coords = Solid.node_coordinates(mesh)
    weights = Solid.face_weights(mesh,config.loaded)
    mechanical = vec(config.traction*weights')
    equivalent,initial,largest = thermal_force(mesh,setup,terms)
    total = mechanical+equivalent
    solution = thermal_solution(mesh,config.law,total,mask,config.iterations)
    force,moment = force_and_moment(mechanical,coords,config.origin)
    internal,couple = force_and_moment(equivalent,coords,config.origin)
    reaction,torque = force_and_moment(solution.reaction,coords,config.origin)
    scale = iszero(norm(force)) ? max(1.,norm(equivalent)) : norm(config.force)
    length_scale = config.schedule.span
    force_error = norm(force+reaction)/scale
    moment_error = norm(moment+torque)/(scale*length_scale)
    if norm(force-config.force)>1e-9scale || norm(moment-config.moment)>1e-9scale*length_scale ||
       norm(internal)>1e-9scale || norm(couple)>1e-9scale*length_scale
        invalid("STL 하중 또는 열등가력의 합력·모멘트 불일치")
    end
    window = config.window
    fields = thermal_fields(solution,window,terms,setup)
    u = solution.displacement
    # U = ½uᵀ(f기계−f열) + ½∫εᵀ:C:εᵀ dV. 자유 팽창에서는 두 항이 상쇄된다.
    energy = initial+dot(mechanical-equivalent,u)/2
    energy_scale = setup.support=="free_expansion" ? initial : fields.energy
    energy_error = abs(fields.energy-energy)/max(energy_scale,eps())
    if !(max(force_error,moment_error,energy_error)<=1e-7)
        invalid("열탄성 힘·모멘트·에너지 불일치 $force_error $moment_error $energy_error")
    end
    average = reshape(u,3,:)*weights/sum(weights)
    row = Dict{String,Any}("n"=>n,"cells"=>length(mesh.active_elements),"h_m"=>mesh.element_size_m,
        "dofs"=>length(mask),"fixed_dofs"=>count(mask),"pcg_iterations"=>solution.iterations,
        "relative_residual"=>solution.residual,"max_displacement_m"=>maximum(norm,eachcol(reshape(u,3,:))),
        "mean_temperature_K"=>sum(terms[1,:])/size(terms,2),"mean_transfer_error_K"=>error,
        "maximum_thermal_strain"=>largest,"loaded_mean_m"=>average,
        "mechanical_N"=>force,"mechanical_moment_Nm"=>moment,
        "thermal_resultant_N"=>internal,"thermal_moment_Nm"=>couple,
        "reaction_N"=>reaction,"reaction_moment_Nm"=>torque,"force_relative"=>force_error,
        "net_force_N"=>force+reaction,"net_moment_Nm"=>moment+torque,"moment_relative"=>moment_error,
        "strain_energy_J"=>fields.energy,"energy_identity_J"=>energy,"energy_relative"=>energy_error,
        "interior_stress_Pa"=>[collect(r) for r in eachrow(fields.stress)],
        "interior_vm_Pa"=>Solid.von_mises_stress(fields.stress),"sampled_max_vm_Pa"=>fields.peak,
        "peak_location_m"=>fields.peak_point,"max_strain_norm"=>fields.strain_max,
        "max_gradient_norm"=>fields.gradient_max)
    if !isnothing(field)
        row["heat_spacing_m"] = field.spacing_m
    end
    nearest = edge_distance(config.edges,Tuple(fields.peak_point))
    if isfinite(nearest)
        row["peak_to_sharp_edge_m"] = nearest
    end
    if !(setup.support in ("free_expansion","all_surfaces"))
        axis = abs(config.fixed)
        plane = mesh.origin[axis]+(config.fixed>0 ? mesh.dims[axis]*mesh.element_size_m : 0.)
        row["peak_to_fixed_plane_m"] = abs(fields.peak_point[axis]-plane)
    end
    distance = edge_distance(config.edges,Tuple(fields.peak_point);reflex_only=true)
    if isfinite(distance)
        row["peak_to_reentrant_m"] = distance
    end
    if setup.support=="free_expansion"
        anchor = first(Solid.element_nodes(mesh,first(mesh.active_elements)))
        expected = setup.alpha*(setup.uniform-setup.reference).*(coords.-coords[anchor,:]')
        row["analytic_displacement_error_m"] = maximum(abs,reshape(u,3,:)' - expected)
    end
    return (;row,solution,fields,terms,mechanical,equivalent)
end

function solve_thermo(prepared)
    setup = prepared.thermo
    config = setup.config
    field = setup.field
    heat_rows = Dict{String,Any}[]
    if setup.mapping=="conservative" && !isnothing(setup.heat)
        heat = solve_mixed(setup.heat)
        if heat.checks["state"]!="observables_stable"
            invalid("혼합 열전도 격자 미수렴. "*heat.checks["goal_note"])
        end
        field = heat.result
        heat_rows = heat.checks["levels"]
    end
    matched = NamedTuple[]
    rows = Dict{String,Any}[]
    previous = nothing
    stable = false
    decreasing(key,tol) = rows[end][key]<=tol && rows[end][key]<=max(rows[end-1][key],1e-7)
    unmet = String[]
    for n in config.schedule.levels
        level = thermal_level_result(setup,n,field,matched)
        row = level.row
        if !isnothing(previous)
            old = previous.row
            row["displacement_change"] = fitted_change(old["loaded_mean_m"],row["loaded_mean_m"],config.schedule.span)
            row["stress_change"] = fitted_change(previous.fields.stress,level.fields.stress,max(norm(config.traction),1.))
            row["energy_change"] = abs(old["strain_energy_J"]-row["strain_energy_J"])/max(row["strain_energy_J"],eps())
        end
        push!(rows,row)
        previous = level
        if length(rows)<3
            continue
        end
        empty!(unmet)
        if setup.support=="free_expansion"
            if row["analytic_displacement_error_m"]>1e-11 || norm(level.fields.stress)>1.0 || level.fields.peak>1.0
                push!(unmet,"자유 팽창 해석해 오차 초과")
            end
        else
            for (key,limit) in (("displacement_change",0.01),("energy_change",0.01),("stress_change",0.05))
                if !decreasing(key,limit)
                    push!(unmet,"$key 변화 $(row[key]), 상한 $limit 또는 변화 감소 조건 미달")
                end
            end
        end
        if !isempty(matched)
            append!(unmet,mixed_failures(matched,setup.heat.mixed))
        end
        if isempty(unmet)
            stable = true
            break
        end
    end
    if !isempty(matched)
        heat_rows = [run.row for run in matched]
        field = last(matched).field
    end
    checks = copy(last(rows))
    checks["state"] = stable ? "observables_stable" : "refinement_required"
    checks["thermo_levels"] = rows
    checks["heat_levels"] = heat_rows
    checks["unmet"] = unmet
    for key in ("thermal_reference_K","expansion_per_K","mapping","moment_origin_m","stress_center_m","stress_box_side_m")
        checks[key] = prepared.plan[key]
    end
    checks["global_peak_certified"] = false
    checks["free_surface_certified"] = false
    checks["scope"] = prepared.plan["warning"]*" 온도장과 관측량의 수렴은 국부 열응력이나 안전율을 보증하지 않습니다."
    return (;result=previous.solution,checks,plan=prepared.plan,mechanical_N=previous.mechanical,
        equivalent_N=previous.equivalent,temperature_terms_K=previous.terms,field)
end
