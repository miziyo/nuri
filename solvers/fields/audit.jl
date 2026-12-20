# 해석 모델과 관측값을 기계가 읽을 수 있는 SI 단위의 사전으로 정리한다.
const FIELD_SOLVERS = ("heat2d_steady","heat2d_transient","heat3d_steady","heat3d_transient",
                       "solid2d_static","solid3d_static","flow2d","flow3d")

function check_scalar(value,key)
    if value isa Number && !isfinite(value)
        throw(ErrorException("해석 결과 $(key)에 유한하지 않은 값이 있습니다."))
    elseif value isa AbstractArray || value isa Tuple
        for component in value
            check_scalar(component,key)
        end
    end
    return value
end

function decision_value(value)
    if value isa Bool || value isa Integer || value isa AbstractString
        return value
    elseif value isa Real && isfinite(value)
        return Float64(value)
    end
    # 격자 크기 튜플이나 선택 기법 등은 보고된 원래 설명을 보존한다.
    return string(value)
end

function settings_trace(decisions)
    rows = Dict{String,Any}[]
    for choice in decisions
        check_scalar(choice.value,choice.name)
        check_scalar(choice.estimate,choice.name)
        row = Dict{String,Any}("name"=>choice.name,"mode"=>String(choice.mode),
            "value"=>decision_value(choice.value),"reason"=>choice.reason)
        if choice.estimate !== nothing
            row["estimate"] = choice.estimate
        end
        push!(rows,row)
    end
    return rows
end

function case_observations(solution::Union{Heat.Heat3DCaseResult,PlaneHeatResult})
    entries = Dict{String,Any}[]
    if solution isa PlaneHeatResult
        points = solution.probes
    else
        points = zip(solution.probe_names,solution.probe_values_K)
    end
    for (name,value) in points
        push!(entries,Dict{String,Any}("name"=>name,"temperature_K"=>check_scalar(value,name)))
    end
    return entries
end

function case_observations(solution::PlaneSolidResult)
    entries = Dict{String,Any}[]
    for (name,probe) in solution.probes
        displacement = check_scalar(collect(probe.displacement_m),name)
        stress = check_scalar(probe.von_mises_Pa,name)
        push!(entries,Dict{String,Any}("name"=>name,"displacement_m"=>displacement,
              "von_mises_Pa"=>stress))
    end
    return entries
end

function case_observations(solution::Solid.StaticResult)
    entries = Dict{String,Any}[]
    buckling = solution.buckling
    if buckling !== nothing
        warning,reason = Solid.buckling_reason(buckling)
        item = Dict{String,Any}("name"=>"buckling","warning"=>warning,"reason"=>reason)
        if isempty(buckling.load_factors)
            item["status"] = "not_applicable"
        else
            item["status"] = "computed"
            item["multiplier"] = minimum(buckling.load_factors)
        end
        push!(entries,item)
    end
    return entries
end

function case_observations(solution::Union{Flow.FlowCaseResult,PlaneFlowResult})
    entries = Dict{String,Any}[]
    for (name,value) in solution.report
        item = Dict{String,Any}("name"=>name)
        if isnan(value) && name in ("frequency_y_hz","strouhal_y")
            item["unavailable"] = "진동 주기가 충분하지 않습니다."
        else
            item["value"] = check_scalar(value,name)
        end
        push!(entries,item)
    end
    return entries
end

function calculation_state(result)
    if result isa PlaneFlowResult
        return calculation_state(result.native)
    elseif result isa Flow.FlowCaseResult
        if isnan(result.run_status.residual)
            return "transient"
        elseif result.run_status.steady
            return "steady_reached"
        else
            return "steady_not_reached"
        end
    elseif result isa PlaneHeatResult
        return result.solution isa Heat.TransientHeatResult ? "transient" : "steady"
    elseif result isa Heat.Heat3DCaseResult
        return result.transient === nothing ? "steady" : "transient"
    end
    return "static"
end

"""
    case_checks(model::NuriCore.Case, result) -> Dict

풀이를 반복하지 않고 SI 수지, 관측량, 입력값과 자동 결정의 근거를 모은다.
온도에서는 KT−F 또는 1ᵀMΔT, 구조에서는 반력과 외력의 합, 유동에서는 ∫u⋅n dA를 포함한다.
`steady_not_reached`는 지정한 시간 안에 정상 상태에 도달하지 못했다는 뜻이다.
"""
function case_checks(model::NuriCore.Case,result)
    data = solver_checks(result)
    for (key,value) in data
        check_scalar(value,key)
    end
    data["case"] = model.name
    data["solver"] = model.solver
    data["state"] = calculation_state(result)
    data["units"] = "SI"
    if hasproperty(result,:domain)
        domain = result.domain
        data["actual_lower_m"] = collect(domain.lower)
        data["actual_upper_m"] = collect(domain.upper)
        data["thickness_m"] = domain.thickness_m
        data["computational_span_m"] = domain.span_m
        data["grid_size_m"] = domain.h_m
    end
    if result isa Union{PlaneFlowResult,Flow.FlowCaseResult}
        add_force_window!(data,model,result)
    end
    observations = case_observations(result)
    if !isempty(observations)
        data["observations"] = observations
    end
    settings = settings_trace(result.decisions)
    if !isempty(settings)
        data["settings"] = settings
    end
    return data
end

"""
    check_file(path) -> Dict

파일의 2D·3D 열, 구조 또는 유동 해석을 한 번 실행하고 `case_checks`의 이산 수지를 반환한다.
예를 들어 닫힌 비압축성 유동의 질량 수지는 ∫ρ u⋅n dA = 0이다.
"""
function check_file(path)
    model = load_field_case(path)
    if haskey(model.params,"auto3d")
        return solve_auto3d(model).checks
    end
    if model.solver ∉ FIELD_SOLVERS
        throw(ArgumentError("check 명령의 지원 솔버는 $(join(FIELD_SOLVERS,", "))입니다."))
    end
    if model.solver in ("flow2d","flow3d")
        requested_start(model)
    end
    result = NuriCore.run_case(model)
    return case_checks(model,result)
end
