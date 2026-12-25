# 케이스 파일로 흔들리는 하중의 응답을 구한다 (솔버 이름 "solid3d_harmonic").

"""
    ResponsePoint

응답을 적는 점. `displacements_m`은 `HarmonicResult.frequencies_hz` 순서의 복소 변위 (m)다.
"""
struct ResponsePoint
    name::String
    position::Point3
    displacements_m::Vector{NTuple{3, ComplexF64}}
end

"""
    HarmonicCaseResult

- `response`: 마지막 격자의 응답 (`HarmonicResult`). 최대 응력 근처의 요소를 나눴으면 나눈 격자다.
- `points`: `[[point]]`마다의 응답.
- `base_acceleration_m_s2`: 바닥 가속도의 크기.
- `peak_displacement_m`, `peak_point`, `peak_frequency_hz`: 가장 큰 변위, 자리, 진동수.
- `peak_stress_pa`, `stress_point`, `stress_frequency_hz`: 가장 큰 von Mises 응력, 자리, 진동수.
- `response_change`: (최대 응력 근처를 나누기 전에) 요소를 $(SIZE_CHECK_RATIO)배 크게 했을 때 진동수와 가장 큰 변위가 바뀐 비율 가운데 큰 값.
- `stress_check`: 최대 응력을 얼마나 믿을 수 있는지 (`VibrationStressCheck`). 부품이 여럿이면 `nothing`.
- `parts`: 부품이 여럿일 때 부품마다의 응답과 최대 응력 (`PartVibration`). 부품이 하나면 비어 있다.
- `has_steady_load`: 일정한 하중이 있는지. 그 응력을 강성에 넣지 않아도 (`load_stress = "off"`) 참이다. `peak_stress_pa`에는 일정한 하중의 응력이 없다.
- `decisions`: 설정 판단 기록.
"""
struct HarmonicCaseResult
    response::HarmonicResult
    points::Vector{ResponsePoint}
    base_acceleration_m_s2::Point3
    peak_displacement_m::Float64
    peak_point::Point3
    peak_frequency_hz::Float64
    peak_stress_pa::Float64
    stress_point::Point3
    stress_frequency_hz::Float64
    response_change::Float64
    stress_check::Union{Nothing, VibrationStressCheck}
    parts::Vector{PartVibration}
    has_steady_load::Bool
    decisions::NuriCore.DecisionLog
end

const DEFAULT_DAMPING_RATIO = 0.02

automatic_damping_ratio() =
    (DEFAULT_DAMPING_RATIO, "주의: 가정한 값. 용접하거나 볼트로 조인 강철 구조는 보통 0.01~0.05임. 공진의 크기는 감쇠비에 반비례하므로 잰 값이 있으면 적어야 함")

"""
    run_solid3d_harmonic_case(case) -> HarmonicCaseResult

형상, 재료 (`density` 필수), 격자, `[[fixed]]`, `[[load]]`, `[body]`는 정적 해석과 같다 (`solid_problem_from_params`).
하중의 값은 흔들리는 크기다. 모든 하중은 같은 박자로 흔들린다.

`[[load]]`나 `[body]`에 `steady = true`를 적으면 흔들리지 않는 일정한 하중이다. `[[fixed]]`의 `displacement`도 일정하다.
일정한 하중을 먼저 정적으로 풀고, 그 상태에서 흔든다. 답의 변위와 응력은 흔들리는 몫만이다. 두 하중의 응력을 합친 값은 `stress_check.combined`에 있다 (조립품은 `parts`의 `check.combined`).

`[[part]]`, `[[contact]]`, `[[bolt]]` 가운데 하나라도 있거나 STEP에 입체가 여럿이면 조립품으로 보고 부품을 이어서 푼다 (`run_solid3d_contact_case`의 부품, 접촉, 볼트 설정).
떨어질 수 있는 접촉은 볼트를 조이고 일정한 하중을 준 상태에서 밀고 있는 자리만 잇는다. 흔들림이 이음을 떼거나 미끄러뜨릴 만큼 크면 경고한다.

`[analysis]`:
- `frequency_range`: 진동수 범위 `[f₁, f₂]` (Hz, 필수).
- `damping_ratio`: 감쇠비 (기본 `"auto"`: $(DEFAULT_DAMPING_RATIO)).
- `response_tolerance`: 응답 변화의 한도 (기본 0.02).
- `load_stress`: 일정한 하중이 만든 응력을 강성에 넣을지 (`"auto"`, `"on"`, `"off"`, 기본 `"auto"`: 일정한 하중이 있으면 넣는다. 조립품은 `wants_joint_stress!`).
- `geometric_nonlinearity`, `nonlinearity_tolerance`: 일정한 하중을 받은 상태를 구하는 정적 해석의 설정 (`solve_static`).
- `load_factors`: 조립품에서 일정한 하중에 차례로 곱할 값 (기본 `[1.0]`).
`[base]`의 `acceleration`: 고정한 자리를 흔드는 가속도의 크기 (m/s², 세 성분).
`[[point]]`: `name`, `position` (m). 이 점의 변위와 가속도를 표로 쓴다.
`[mesh]`의 `max_dofs`: 자유도 한도 (기본 300000).
`[mesh]`의 `stress_refinement`, `stress_tolerance`, `max_refinements`, `singular_distance`: 최대 응력 근처의 요소 나누기 (`case_problem!`과 같다). 조립품은 부품마다 나눈다 (`wants_part_refinement!`).
`[output]`: `csv` (진동수마다 가장 큰 변위와 점마다의 변위, 가속도), `vtk` (변위가 가장 큰 진동수의 모양).
"""
function run_solid3d_harmonic_case(case::NuriCore.Case)
    params = case.params
    log = NuriCore.DecisionLog()
    mesh_table = get(params, "mesh", Dict{String, Any}())
    analysis = get(params, "analysis", Dict{String, Any}())
    is_assembly = is_assembly_case(params)
    if haskey(params, "defeaturing")
        throw(ArgumentError("solid3d_harmonic does not support [defeaturing]"))
    elseif !haskey(params, "geometry") && !is_assembly
        throw(ArgumentError("solid3d_harmonic needs a [geometry] table"))
    elseif !haskey(analysis, "frequency_range") || length(analysis["frequency_range"]) != 2
        throw(ArgumentError("solid3d_harmonic needs [analysis] frequency_range = [f1, f2] in Hz"))
    end
    reject_rotation(params, "a harmonic response")
    if has_temperature(params)
        throw(ArgumentError("solid3d_harmonic does not support [temperature] yet"))
    end
    tolerance = Float64(get(analysis, "response_tolerance", 0.02))
    max_dofs = get(mesh_table, "max_dofs", 300_000)
    base_acceleration = point3(get(get(params, "base", Dict{String, Any}()), "acceleration", [0.0, 0.0, 0.0]))
    damping_ratio = NuriCore.decide_setting!(automatic_damping_ratio, log, analysis, "damping_ratio"; name="analysis.damping_ratio")
    response_of(system; loaded_state=nothing, coarse=nothing) = solve_harmonic(system, analysis["frequency_range"]; damping_ratio=damping_ratio, coarse=coarse,
                                                                               base_acceleration_m_s2=base_acceleration, loaded_state=loaded_state)
    uses_load_stress = wants_steady_stress!(log, params, analysis, is_assembly)
    refines = is_assembly ? wants_part_refinement!(log, params) : wants_stress_refinement!(log, mesh_table)
    if is_assembly
        assembly = assembly_case!(log, params, max_dofs)
        sizes_m, adjustable = assembly.sizes_m, assembly.adjustable
    else
        shape = refines ? shape_from_table(params["geometry"]; log=log, step_tolerance_ratio=REFINED_STEP_TOLERANCE_RATIO) :
                shape_from_table(params["geometry"]; log=log)
        singular_distance_m = NuriCore.decide_setting!(() -> automatic_singular_distance(shape), log, mesh_table, "singular_distance"; name="mesh.singular_distance")
        element_size_m = Float64(NuriCore.decide_setting!(() -> automatic_element_size(shape), log, mesh_table, "element_size";
                                                          name="mesh.element_size"))
        adjustable = [NuriCore.is_auto_value(get(mesh_table, "element_size", "auto"))]
        sizes_m = sizes_within_dofs([shape], [element_size_m], adjustable, max_dofs)
    end

    function response_with(sizes_m)
        if is_assembly
            return assembly_response(assembly, even_meshes(assembly, sizes_m), analysis, response_of; uses_load_stress=uses_load_stress)
        end
        return response_on(solid_mesh(shape, only(sizes_m); origin=bounding_box(shape).lo))
    end

    # `coarse`: 요소를 나누기 전 격자의 응답 (없으면 처음부터 푼다).
    function response_on(mesh, coarse=nothing)
        step_log = NuriCore.DecisionLog()
        problem = solid_problem_from_params(params; log=step_log, case_shape=shape, mesh=mesh, uses_load=!is_steady_load,
                                            uses_displacement=uses_load_stress)
        if !uses_load_stress
            return response_of(problem; coarse=coarse), step_log
        end
        steady_log = NuriCore.DecisionLog()
        steady_problem = solid_problem_from_params(params; log=steady_log, case_shape=shape, mesh=mesh, uses_load=is_steady_load, previous=problem)
        state = solve_static(steady_problem; geometric_nonlinearity=get(analysis, "geometric_nonlinearity", "auto"),
                             tolerance=get(analysis, "nonlinearity_tolerance", 0.01), buckling_check="off", log=steady_log).solution
        add_new_decisions!(step_log, steady_log)
        return response_of(problem; loaded_state=state, coarse=coarse), step_log
    end

    response, step_log, change, coarse = solve_with_size_check(response_with, response_change, result -> dof_count(result.modal.problem),
                                                       sizes_m, adjustable, tolerance, max_dofs)
    stress_check, part_vibrations = nothing, PartVibration[]
    stress_tolerance = get(mesh_table, "stress_tolerance", 0.03)
    even = response
    if is_assembly
        part_vibrations = check_part_vibrations(coarse, even)
        if refines
            solve_finer(meshes) = assembly_response(assembly, meshes, analysis, system -> response_of(system; coarse=even); uses_load_stress=uses_load_stress)
            # 접촉의 경고는 나눈 격자의 풀이가 준 것을 쓴다.
            response, step_log, part_vibrations = refine_part_vibrations(solve_finer, even, step_log, part_vibrations; max_dofs=max_dofs,
                                                                         tolerance=stress_tolerance, max_refinements=get(mesh_table, "max_refinements", 4))
        end
    end
    append!(log.decisions, filter(decision -> decision.name ∉ ("mesh.element_size", "analysis.buckling_check"), step_log.decisions))
    record_harmonic_decisions!(log, even, change, tolerance, any(adjustable))
    if is_assembly
        record_part_stresses!(log, part_vibrations, refines, stress_tolerance)
        record_load_stiffening!(log, response)
    else
        stress_check = check_vibration_stress(coarse, response, singular_distance_m)
        if refines
            response, stress_check = refine_vibration_stress(mesh -> response_on(mesh, even)[1], even, stress_check; max_dofs=max_dofs,
                                                             tolerance=stress_tolerance, max_refinements=get(mesh_table, "max_refinements", 4))
            push!(log, NuriCore.SettingDecision("mesh.stress_refinements", length(stress_check.refinement.steps) - 1, :auto, stress_check.refinement.reason;
                                                estimate=stress_check.change))
        end
        for spot in stress_check.exclusion.spots
            push!(log, NuriCore.SettingDecision("result.excluded_stress", spot.stress_pa, :auto, excluded_stress_reason(stress_check.exclusion, spot)))
        end
    end
    points = map(enumerate(get(params, "point", Any[]))) do (index, entry)
        if !haskey(entry, "position")
            throw(ArgumentError("point $(index) needs `position`"))
        end
        position = point3(entry["position"])
        return ResponsePoint(get(entry, "name", "point $(index)"), position, vibrations_at_point(response, response.frequencies_hz, position))
    end
    peak_hz = response.frequencies_hz[argmax(response.displacement_amplitudes_m)]
    peak_m, peak_point = largest_physical_displacement(response.modal.problem, vibration_at(response, peak_hz))
    stress_pa, stress_point, stress_hz = largest_vibration_stress(response)
    result = HarmonicCaseResult(response, points, base_acceleration, peak_m, peak_point, peak_hz, stress_pa, stress_point, stress_hz, change, stress_check,
                                part_vibrations, has_steady_load(params) || response.loaded_state !== nothing, log)
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "csv")
        write_response_csv(output["csv"], result)
    end
    if haskey(output, "vtk")
        write_solid_vtk(output["vtk"], response, peak_hz)
    end
    return result
end

# 부품마다 요소를 나눈 수와 뺀 자리를 기록한다.
function record_part_stresses!(log::NuriCore.DecisionLog, parts::Vector{<:PartVibration}, refines::Bool, tolerance::Real)
    for part in parts
        if refines
            refinement = part.check.refinement
            count, reason = refinement === nothing ? (0, unrefined_part_reason(part.check.change, tolerance)) : (length(refinement.steps) - 1, refinement.reason)
            push!(log, NuriCore.SettingDecision("mesh.stress_refinements", "$(part.name): $(count)", :auto, reason; estimate=part.check.change))
        end
        for spot in part.check.exclusion.spots
            push!(log, NuriCore.SettingDecision("result.excluded_stress", "$(part.name): $(spot.description)", :auto, excluded_stress_reason(part.check.exclusion, spot)))
        end
    end
    return log
end

# 조립품에서 요소를 나누지 않은 부품에 적는 이유.
function unrefined_part_reason(change, tolerance)
    text = "요소를 $(SIZE_CHECK_RATIO)배 크게 하면 최대 응력이 $(solid_percent_text(change)) 바뀜"
    return change <= tolerance ? "$(text). 한도 ($(solid_percent_text(tolerance))) 안이고, 더 나누면 자유도가 많이 늘어서 나누지 않음" :
           "$(text). 최대에 가까운 응력이 부품에 넓게 퍼져 있어서, 나눠도 요소만 많아지고 답은 거의 그대로라 나누지 않음"
end

is_steady_load(entry) = get(entry, "steady", false)::Bool

# 부품을 당기거나 누르고 있는 일정한 하중 (면의 하중, 무게, 밀어 둔 고정)이 케이스에 있는지.
function has_steady_load(params)
    has_value(entry, name) = any(!=(0), get(entry, name, [0.0, 0.0, 0.0]))
    body = get(params, "body", Dict{String, Any}())
    return any(is_steady_load, get(params, "load", Any[])) || (is_steady_load(body) && has_value(body, "gravity")) ||
           any(entry -> has_value(entry, "displacement"), get(params, "fixed", Any[]))
end

# 하중을 두 번 (흔드는 것과 일정한 것) 읽을 때 겹치는 기록은 한 번만 남긴다.
function add_new_decisions!(log, other)
    known = Set(decision.name for decision in log.decisions)
    return append!(log.decisions, filter(decision -> decision.name ∉ known, other.decisions))
end

# 일정한 하중이 만든 응력을 강성에 넣을지 정하고 기록한다.
function wants_steady_stress!(log::NuriCore.DecisionLog, params::AbstractDict, analysis::AbstractDict, is_assembly::Bool)
    if get(analysis, "load_stress", "auto") ∉ LOAD_STRESS_VALUES
        throw(ArgumentError("load_stress must be one of $(LOAD_STRESS_VALUES), got $(repr(analysis["load_stress"]))"))
    end
    body = get(params, "body", Dict{String, Any}())
    has_gravity = any(!=(0), get(body, "gravity", [0.0, 0.0, 0.0]))
    if has_gravity && !is_steady_load(body)
        push!(log, NuriCore.SettingDecision("body.gravity", "shaking", :auto,
            "주의: 중력의 값을 흔들리는 크기로 봄. 구조의 무게처럼 일정한 힘이면 [body]에 steady = true를 적어야 함"))
    end
    if is_assembly
        return wants_joint_stress!(log, params, analysis, has_steady_load(params))
    end
    choice = NuriCore.decide_setting!(log, analysis, "load_stress"; name="analysis.load_stress") do
        has_steady_load(params) ? ("on", "일정한 하중이 만든 응력이 진동수와 응답을 바꾸므로 (당기면 단단해지고 누르면 물러짐) 하중을 받은 상태에서 흔듦") :
        ("off", "일정한 하중이 없음")
    end
    return choice == "on"
end

# 흔들림이 이음의 가정을 넘는 넓이의 비율이 이보다 크면 경고한다. 접촉의 가장자리는 압력이 0에 가까워 언제나 조금 넘는다.
const OVERLOADED_CONTACT_SHARE = 0.1

# 부품마다의 격자로 푼 조립품의 응답. 일정한 하중으로 이음의 상태를 정하고, 흔드는 하중으로 푼다.
# `uses_load_stress`이면 일정한 하중이 만든 응력을 강성에 넣는다. `is_steady`는 하중이 일정한지 보는 함수다.
# `finish`는 일정한 하중을 받은 상태까지 담은 응답 (`HarmonicResult`)을 받아 돌려줄 응답을 만든다.
function assembly_response(assembly::AssemblyCase, meshes, analysis, response_of; uses_load_stress::Bool, is_steady=is_steady_load, finish=identity)
    parts, pairs, log = build_assembly(assembly, meshes; uses_load=is_steady)
    contact_state = assembly_state!(log, assembly, parts, pairs, analysis)
    shaking_log = NuriCore.DecisionLog()
    shaking_parts = [solid_part!(shaking_log, part_case, part.problem.mesh; uses_load=!is_steady,
                                  uses_displacement=contact_state !== nothing || uses_load_stress, previous=part.problem)
                     for (part_case, part) in zip(assembly.parts, parts)]
    add_new_decisions!(log, shaking_log)
    # 붙임뿐이면 일정한 하중은 이음의 상태를 바꾸지 않는다.
    joined = contact_state === nothing ? SolidAssembly(shaking_parts, pairs) :
             with_loads(SolidAssembly(parts, pairs; contact_state=contact_state), shaking_parts)
    steady_state = contact_state === nothing ? steady_joint_state(assembly, parts, pairs, analysis) : contact_state
    if uses_load_stress && steady_state !== nothing
        joined = with_load_stress(joined, steady_state)
    end
    response = finish(with_steady_state(response_of(joined), steady_state))
    if contact_state !== nothing
        share, moment = largest_contact_overload(response, contact_state)
        if share > OVERLOADED_CONTACT_SHARE
            push!(log, NuriCore.SettingDecision("result.overloaded_contact", round(share; sigdigits=2), :auto,
                "경고: 가장 크게 흔들릴 때 ($(moment)) 접촉 넓이의 $(solid_percent_text(share))가 떨어지거나 미끄러질 만큼 힘을 받음. " *
                "이음이 버틴다고 보고 푼 결과라 실제와 다를 수 있음. 조이는 힘을 키우거나 흔드는 하중을 줄여야 함"; estimate=share))
        end
    end
    return response, log
end

# 이음의 가정을 넘는 넓이의 비율과, 그 비율을 잰 때를 적은 글.
function largest_contact_overload(response::HarmonicResult{SolidAssembly}, contact_state::ContactSolution)
    peak_hz = response.frequencies_hz[argmax(response.displacement_amplitudes_m)]
    return overloaded_contact_share(response, contact_state, peak_hz), "$(round(peak_hz; sigdigits=5)) Hz"
end
largest_contact_overload(response::RandomResponse{SolidAssembly}, contact_state::ContactSolution) =
    overloaded_contact_share(response, contact_state), "$(round(Int, PEAK_SIGMA_COUNT))σ"

# 범위 안 공진의 진동수와 가장 큰 변위의 상대 변화 가운데 큰 값.
function response_change(coarse::HarmonicResult, fine::HarmonicResult)
    last_hz = fine.frequencies_hz[end]
    shared = 1:min(length(coarse.modal.frequencies_hz), length(fine.modal.frequencies_hz))
    in_range = filter(mode -> fine.modal.frequencies_hz[mode] <= last_hz, shared)
    frequency_part = maximum(mode -> abs(coarse.modal.frequencies_hz[mode] / fine.modal.frequencies_hz[mode] - 1), in_range; init=0.0)
    return max(frequency_part, abs(maximum(coarse.displacement_amplitudes_m) / maximum(fine.displacement_amplitudes_m) - 1))
end

function record_harmonic_decisions!(log, response::HarmonicResult, change, tolerance, is_auto_size; quantity="공진 진동수와 가장 큰 변위가")
    modal = response.modal
    top_hz = MODE_RANGE_FACTOR * response.frequencies_hz[end]
    text = "범위 위 끝의 $(MODE_RANGE_FACTOR)배까지 모드를 넣음. 그 위의 모드는 정적 해로 채움"
    if modal.frequencies_hz[end] < top_hz
        text = "경고: 모드가 $(round(top_hz; sigdigits=4)) Hz까지 필요하지만 $(round(modal.frequencies_hz[end]; sigdigits=4)) Hz까지만 넣음. " *
               "높은 진동수의 응답이 부정확할 수 있음"
    end
    push!(log, NuriCore.SettingDecision("analysis.mode_count", length(modal.frequencies_hz), :auto, text))
    return record_size_check!(log, system_size(modal.problem), quantity, change, tolerance, is_auto_size)
end

# 점의 가속도 크기 (m/s²): 바닥 가속도 a에 상대 가속도 −ω² u를 더한다.
function acceleration_amplitude(result::HarmonicCaseResult, frequency_hz, displacement)
    omega_squared = (2 * pi * frequency_hz)^2
    return vector_amplitude((complex.(result.base_acceleration_m_s2) .- omega_squared .* displacement)...)
end

function write_response_csv(path::AbstractString, result::HarmonicCaseResult)
    response = result.response
    open(path, "w") do io
        names = [replace(point.name, "," => " ") for point in result.points]
        println(io, join(vcat("frequency_hz", "max_displacement_m",
                              [["$(name)_displacement_m", "$(name)_acceleration_m_s2"] for name in names]...), ","))
        for (index, frequency_hz) in enumerate(response.frequencies_hz)
            row = [frequency_hz, response.displacement_amplitudes_m[index]]
            for point in result.points
                push!(row, vector_amplitude(point.displacements_m[index]...),
                      acceleration_amplitude(result, frequency_hz, point.displacements_m[index]))
            end
            println(io, join(row, ","))
        end
    end
    return path
end

"""
    solid3d_harmonic_summary(result) -> String

범위 안의 공진, 가장 큰 변위와 응력, 점마다의 가장 큰 응답, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function solid3d_harmonic_summary(result::HarmonicCaseResult)
    response = result.response
    modal = response.modal
    number(value) = string(round(value; sigdigits=5))
    first_hz, last_hz = response.frequencies_hz[1], response.frequencies_hz[end]
    resonances = filter(frequency -> first_hz <= frequency <= last_hz, modal.frequencies_hz)
    lines = String[
        mesh_text(modal.problem) * ", damping ratio: $(response.damping_ratio)",
        "Range: $(number(first_hz)) to $(number(last_hz)) Hz, resonances: " * (isempty(resonances) ? "none" : join(number.(resonances), ", ") * " Hz"),
        "Max displacement: $(number(result.peak_displacement_m)) m at $(point_text_m(result.peak_point)) m, $(number(result.peak_frequency_hz)) Hz" *
            (all(iszero, result.base_acceleration_m_s2) ? "" : " (바닥에 대한 상대 변위)"),
        "Max von Mises stress: $(number(result.peak_stress_pa)) Pa at $(point_text_m(result.stress_point)) m, $(number(result.stress_frequency_hz)) Hz",
    ]
    if response.loaded_state !== nothing
        steady_m, steady_point = argmax(first, max_displacement.(part_states(response)))
        steady_pa, steady_stress_point = argmax(first, largest_von_mises.(part_states(response)))
        push!(lines, "Steady state (위의 변위와 응력에 넣지 않은 일정한 몫): max displacement $(number(steady_m)) m at $(point_text_m(steady_point)) m, " *
                     "max von Mises stress $(number(steady_pa)) Pa at $(point_text_m(steady_stress_point)) m")
    end
    for (name, check) in [("", result.stress_check); [(" in part $(part.name)", part.check) for part in result.parts]]
        if check !== nothing && check.combined !== nothing
            highest = check.combined.highest
            push!(lines, "Max von Mises stress of steady and shaking loads together$(name): $(number(highest.stress.total_pa)) Pa at $(point_text_m(highest.point)) m, " *
                         "$(number(highest.frequency_hz)) Hz")
        end
    end
    for point in result.points
        displacements = [vector_amplitude(value...) for value in point.displacements_m]
        accelerations = [acceleration_amplitude(result, frequency_hz, value) for (frequency_hz, value) in zip(response.frequencies_hz, point.displacements_m)]
        largest, fastest = argmax(displacements), argmax(accelerations)
        push!(lines, "Point $(point.name): displacement $(number(displacements[largest])) m at $(number(response.frequencies_hz[largest])) Hz, " *
                     "acceleration $(number(accelerations[fastest])) m/s² at $(number(response.frequencies_hz[fastest])) Hz")
    end
    push!(lines, "Decisions:", NuriCore.decision_report(result.decisions))
    return join(lines, "\n")
end
