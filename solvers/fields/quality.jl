# 잔차와 물리 수지는 서로 다르다. 반복의 종료를 물리적 정확도의 인증으로 표시하지 않는다.
function check_temperature(space,temperature,transient,operator,scale)
    if !all(isfinite,temperature)
        throw(ErrorException("유한하지 않은 온도가 있습니다."))
    end
    values = Dict{String,Any}("temperature_min_K"=>minimum(temperature),
        "temperature_max_K"=>maximum(temperature),"dofs"=>Heat.free_count(space),
        "elements"=>Heat.element_count(space))
    free = temperature[space.free_nodes]
    if transient === nothing
        load = Heat.assemble_load(operator,0.0)
        residual = operator.stiffness*free-load
        values["relative_residual"] = norm(residual)/max(norm(load),eps(Float64))
        values["max_residual_W"] = scale*maximum(abs,residual)
    else
        initial = transient.temperatures_K[1][space.free_nodes]
        # 자유 절점의 상수장 1을 시험 함수로 쓴 열에너지 변화량이다.
        values["energy_change_J"] = scale*sum(operator.mass*(free-initial))
        values["time_s"] = last(transient.times_s)
        values["saved_steps"] = length(transient.times_s)-1
    end
    return values
end

# 구멍 안의 배경 절점도 보간에 필요하다. 물리 영역의 절점 통계와 전체 계수 범위를 구별한다.
# 거리 판정에는 좌표의 반올림 크기만 허용하며 온도는 경계값으로 잘라 내지 않는다.
function plane_temperature_range(result::PlaneHeatResult)
    operator = result.solution.operator
    space = operator.space
    field = result.values_K
    if !all(isfinite,field)
        throw(ErrorException("배경 격자에 유한하지 않은 온도가 있습니다."))
    end
    domain = result.domain
    scale = max(maximum(abs,domain.lower),maximum(abs,domain.upper),domain.span_m)
    cutoff = 64*eps(scale)
    inside = Int[]
    for (index,point) in enumerate(space.node_positions)
        distance = Geo.signed_distance(space.shape,point)
        if !isfinite(distance)
            throw(ErrorException("재료까지의 부호 거리가 유한하지 않습니다."))
        end
        if distance <= cutoff
            push!(inside,index)
        end
    end
    if isempty(inside)
        throw(ErrorException("재료 안의 온도 절점이 없습니다. 격자 크기를 확인하세요."))
    end
    # 약한 온도 경계의 오차는 잘린 면의 적분점에서 별도로 측정한다.
    trace_error = nothing
    for (element,assignments) in enumerate(operator.surface_conditions)
        rule = space.quadratures[element]
        for (point,index) in enumerate(assignments)
            if index == 0
                continue
            end
            boundary = operator.problem.boundary_conditions[index]
            if boundary isa Heat.TemperatureBC
                local_values = Heat.element_values(space,field,element)
                basis = Heat.q1_shape_values(rule.surface_points[point])
                error_K = abs(dot(local_values,basis)-boundary.temperature_K)
                if !isfinite(error_K)
                    throw(ErrorException("온도 경계의 오차가 유한하지 않습니다."))
                end
                trace_error = trace_error === nothing ? error_K : max(trace_error,error_K)
            end
        end
    end
    return (material=extrema(view(field,inside)),background=extrema(field),
            excluded=length(field)-length(inside),trace_error=trace_error)
end

"""
    solver_checks(result) -> Dict

해석 결과를 재활용해 이산 수지를 계산한다. 정상 열의 KT−F, 비정상 열의 1ᵀMΔT,
구조의 지지 반력과 외력의 합, 유동의 경계 순유량 ∫u⋅n dA와 발산 등을 SI 단위로 반환한다.
격자 독립성이나 물리 모형의 적합성 판정은 별도의 대조가 필요하다.
"""
function solver_checks(result::PlaneHeatResult)
    solution = result.solution
    operator = solution.operator
    transient = solution isa Heat.TransientHeatResult ? solution : nothing
    scale = result.domain.thickness_m/result.domain.span_m
    values = check_temperature(operator.space,result.values_K,transient,operator,scale)
    ranges = plane_temperature_range(result)
    values["temperature_min_K"],values["temperature_max_K"] = ranges.material
    values["temperature_range_basis"] = "material_nodes_including_boundary"
    values["background_node_min_K"],values["background_node_max_K"] = ranges.background
    values["excluded_background_nodes"] = ranges.excluded
    if ranges.trace_error !== nothing
        values["dirichlet_trace_max_abs_error_K"] = ranges.trace_error
    end
    values["layer_temperature_range_K"] = result.z_variation_K
    return values
end

function solver_checks(result::Heat.Heat3DCaseResult)
    transient = result.transient
    operator = transient === nothing ? Heat.assemble_operator(result.problem,result.space) : transient.operator
    return check_temperature(result.space,result.temperature_K,transient,operator,1.0)
end

function solver_checks(result::PlaneSolidResult)
    return Dict{String,Any}("max_displacement_m"=>result.max_displacement_m,
        "external_N"=>collect(result.external_N),"reaction_N"=>collect(result.reaction_N),
        "net_force_N"=>collect(result.external_N .+ result.reaction_N),
        "relative_residual"=>result.relative_residual,
        "model"=>String(result.model))
end

function solver_checks(result::Solid.StaticResult)
    solution = result.solution
    if !all(isfinite,solution.u)
        throw(ErrorException("유한하지 않은 변위가 있습니다."))
    end
    problem = solution.problem
    support_force = problem.penalty_force-problem.penalty_stiffness*solution.u
    external = [sum(@view problem.external_force[i:3:end]) for i in 1:3]
    reactions = [sum(@view support_force[i:3:end]) for i in 1:3]
    return Dict{String,Any}("max_displacement_m"=>first(Solid.max_displacement(solution)),
        "external_N"=>external,"reaction_N"=>reactions,"net_force_N"=>reactions+external,
        "nonlinear"=>solution.nonlinear,"elements"=>length(problem.mesh.active_elements))
end

function flow_measures(sim::Flow.FlowSimulation)
    volume_flux = Flow.boundary_net_outflow(sim.u,sim.grid)
    return Dict{String,Any}("cells"=>prod(sim.grid.dims),"grid_size_m"=>sim.grid.h,
        "max_divergence_s_1"=>Flow.max_divergence(sim),"net_volume_flux_m3_s"=>volume_flux)
end

function flow_measures(sim::Flow.OctreeFlowSimulation)
    mesh = sim.mesh
    net = 0.0
    residual = zeros(length(mesh.volumes))
    closed = 0.0
    for face in eachindex(mesh.face_area)
        lower = mesh.face_lower[face]
        upper = mesh.face_upper[face]
        flux = sim.face_velocity[face]*mesh.face_area[face]
        if lower == 0
            net -= flux
        else
            residual[lower] += flux
        end
        if upper == 0
            net += flux
        else
            residual[upper] -= flux
        end
        if iszero(sim.face_fraction[face])
            closed = max(closed,abs(sim.face_velocity[face]))
        end
    end
    residual ./= mesh.volumes
    active = sim.poisson.active
    return Dict{String,Any}("cells"=>length(mesh.volumes),"grid_size_m"=>minimum(mesh.sizes),
        "max_divergence_s_1"=>maximum(abs,residual),"net_volume_flux_m3_s"=>net,
        "max_active_divergence_s_1"=>maximum(abs,residual[active];init=0.0),
        "max_inactive_divergence_s_1"=>maximum(abs,residual[.!active];init=0.0),
        "max_closed_face_speed_m_s"=>closed)
end

function collect_flow_measures(result,scale)
    sim = result.simulation
    if !all(isfinite,sim.u) || !all(isfinite,sim.pressure)
        throw(ErrorException("유한하지 않은 속도 또는 압력이 있습니다."))
    end
    if sim isa Flow.OctreeFlowSimulation && !all(isfinite,sim.face_velocity)
        throw(ErrorException("유한하지 않은 면 속도가 있습니다."))
    end
    values = flow_measures(sim)
    values["net_volume_flux_m3_s"] *= scale
    values["net_mass_flux_kg_s"] = sim.density * values["net_volume_flux_m3_s"]
    values["time_s"] = sim.time
    values["steps"] = sim.steps
    if !isnan(result.run_status.residual)
        values["steady"] = result.run_status.steady
        if isfinite(result.run_status.residual)
            values["steady_residual"] = result.run_status.residual
        end
    end
    # 통계용 구간과 구별하기 위해 전 구간 검사체적의 힘과 그 중간 시각을 명시한다.
    history = result.history
    if history !== nothing && !isempty(history.times)
        for (axis,direction) in enumerate(("x","y"))
            forces = [force[axis]*scale for force in history.forces]
            if !all(isfinite,forces)
                throw(ErrorException("유한하지 않은 힘 이력이 있습니다."))
            end
            maximum_force,peak = findmax(forces)
            minimum_force,low = findmin(forces)
            values["full_cv_$(direction)_max_N"] = maximum_force
            values["full_cv_$(direction)_max_time_s"] = history.times[peak]
            values["full_cv_$(direction)_min_N"] = minimum_force
            values["full_cv_$(direction)_min_time_s"] = history.times[low]
        end
    end
    return values
end

function solver_checks(result::PlaneFlowResult)
    values = collect_flow_measures(result.native,result.domain.thickness_m/result.domain.span_m)
    values["layer_difference_m_s"] = result.layer_difference_m_s
    values["span_velocity_m_s"] = result.span_velocity_m_s
    return values
end

function solver_checks(result::Flow.FlowCaseResult)
    return collect_flow_measures(result,1.0)
end
