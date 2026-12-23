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

- `response`: 마지막 격자의 응답 (`HarmonicResult`).
- `points`: `[[point]]`마다의 응답.
- `base_acceleration_m_s2`: 바닥 가속도의 크기.
- `peak_displacement_m`, `peak_point`, `peak_frequency_hz`: 가장 큰 변위, 자리, 진동수.
- `peak_stress_pa`, `stress_point`, `stress_frequency_hz`: 가장 큰 von Mises 응력, 자리, 진동수.
- `response_change`: 요소를 $(SIZE_CHECK_RATIO)배 크게 했을 때 진동수와 가장 큰 변위가 바뀐 비율 가운데 큰 값.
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
    decisions::NuriCore.DecisionLog
end

const DEFAULT_DAMPING_RATIO = 0.02

"""
    run_solid3d_harmonic_case(case) -> HarmonicCaseResult

형상, 재료 (`density` 필수), 격자, `[[fixed]]`, `[[load]]`, `[body]`는 정적 해석과 같다 (`solid_problem_from_params`).
`[[part]]`나 `[[contact]]`가 있으면 조립품으로 보고 부품을 붙여서 푼다 (`run_solid3d_contact_case`의 부품과 접촉 설정. 붙임만 된다).
하중의 값은 흔들리는 크기다. 모든 하중은 같은 박자로 흔들린다.

`[analysis]`:
- `frequency_range`: 진동수 범위 `[f₁, f₂]` (Hz, 필수).
- `damping_ratio`: 감쇠비 (기본 `"auto"`: $(DEFAULT_DAMPING_RATIO)).
- `response_tolerance`: 응답 변화의 한도 (기본 0.02).
`[base]`의 `acceleration`: 고정한 자리를 흔드는 가속도의 크기 (m/s², 세 성분).
`[[point]]`: `name`, `position` (m). 이 점의 변위와 가속도를 표로 쓴다.
`[mesh]`의 `max_dofs`: 자유도 한도 (기본 300000).
`[output]`: `csv` (진동수마다 가장 큰 변위와 점마다의 변위, 가속도), `vtk` (변위가 가장 큰 진동수의 모양).
"""
function run_solid3d_harmonic_case(case::NuriCore.Case)
    params = case.params
    log = NuriCore.DecisionLog()
    mesh_table = get(params, "mesh", Dict{String, Any}())
    analysis = get(params, "analysis", Dict{String, Any}())
    if haskey(params, "defeaturing") || get(mesh_table, "stress_refinement", "auto") ∉ (false, "auto")
        throw(ArgumentError("solid3d_harmonic does not support [defeaturing] or stress_refinement"))
    elseif !haskey(params, "geometry") && !is_assembly_case(params)
        throw(ArgumentError("solid3d_harmonic needs a [geometry] table"))
    elseif !haskey(analysis, "frequency_range") || length(analysis["frequency_range"]) != 2
        throw(ArgumentError("solid3d_harmonic needs [analysis] frequency_range = [f1, f2] in Hz"))
    end
    tolerance = Float64(get(analysis, "response_tolerance", 0.02))
    max_dofs = get(mesh_table, "max_dofs", 300_000)
    base_acceleration = point3(get(get(params, "base", Dict{String, Any}()), "acceleration", [0.0, 0.0, 0.0]))
    damping_ratio = NuriCore.decide_setting!(log, analysis, "damping_ratio"; name="analysis.damping_ratio") do
        DEFAULT_DAMPING_RATIO, "주의: 가정한 값. 용접하거나 볼트로 조인 강철 구조는 보통 0.01~0.05임. 공진의 크기는 감쇠비에 반비례하므로 잰 값이 있으면 적어야 함"
    end
    response_of(system) = solve_harmonic(system, analysis["frequency_range"]; damping_ratio=damping_ratio, base_acceleration_m_s2=base_acceleration)
    if is_assembly_case(params)
        assembly = assembly_case!(log, params, max_dofs)
        if any(request -> request.kind != :bonded, assembly.requests)
            throw(ArgumentError("solid3d_harmonic supports only bonded contacts in an assembly"))
        elseif !isempty(assembly.bolts)
            throw(ArgumentError("solid3d_harmonic does not support [[bolt]]; bonded parts do not depend on the bolt force"))
        end
        sizes_m, adjustable = assembly.sizes_m, assembly.adjustable
    else
        shape = shape_from_table(params["geometry"]; log=log)
        element_size_m = Float64(NuriCore.decide_setting!(() -> automatic_element_size(shape), log, mesh_table, "element_size";
                                                          name="mesh.element_size"))
        adjustable = [NuriCore.is_auto_value(get(mesh_table, "element_size", "auto"))]
        sizes_m = sizes_within_dofs([shape], [element_size_m], adjustable, max_dofs)
    end

    function response_with(sizes_m)
        if is_assembly_case(params)
            parts, pairs, step_log = build_assembly(assembly, sizes_m)
            record_found_pairs!(step_log, parts, pairs, assembly.requests)
            return response_of(SolidAssembly(parts, pairs)), step_log
        end
        step_log = NuriCore.DecisionLog()
        mesh = solid_mesh(shape, only(sizes_m); origin=bounding_box(shape).lo)
        return response_of(solid_problem_from_params(params; log=step_log, case_shape=shape, mesh=mesh)), step_log
    end

    response, step_log, change = solve_with_size_check(response_with, response_change, result -> dof_count(result.modal.problem),
                                                       sizes_m, adjustable, tolerance, max_dofs)
    append!(log.decisions, filter(decision -> decision.name != "mesh.element_size", step_log.decisions))
    record_harmonic_decisions!(log, response, change, tolerance, any(adjustable))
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
    result = HarmonicCaseResult(response, points, base_acceleration, peak_m, peak_point, peak_hz, stress_pa, stress_point, stress_hz, change, log)
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "csv")
        write_response_csv(output["csv"], result)
    end
    if haskey(output, "vtk")
        write_solid_vtk(output["vtk"], response, peak_hz)
    end
    return result
end

# 범위 안 공진의 진동수와 가장 큰 변위의 상대 변화 가운데 큰 값.
function response_change(coarse::HarmonicResult, fine::HarmonicResult)
    last_hz = fine.frequencies_hz[end]
    shared = 1:min(length(coarse.modal.frequencies_hz), length(fine.modal.frequencies_hz))
    in_range = filter(mode -> fine.modal.frequencies_hz[mode] <= last_hz, shared)
    frequency_part = maximum(mode -> abs(coarse.modal.frequencies_hz[mode] / fine.modal.frequencies_hz[mode] - 1), in_range; init=0.0)
    return max(frequency_part, abs(maximum(coarse.displacement_amplitudes_m) / maximum(fine.displacement_amplitudes_m) - 1))
end

function record_harmonic_decisions!(log, response::HarmonicResult, change, tolerance, is_auto_size)
    modal = response.modal
    top_hz = MODE_RANGE_FACTOR * response.frequencies_hz[end]
    text = "범위 위 끝의 $(MODE_RANGE_FACTOR)배까지 모드를 넣음. 그 위의 모드는 정적 해로 채움"
    if modal.frequencies_hz[end] < top_hz
        text = "경고: 모드가 $(round(top_hz; sigdigits=4)) Hz까지 필요하지만 $(round(modal.frequencies_hz[end]; sigdigits=4)) Hz까지만 넣음. " *
               "높은 진동수의 응답이 부정확할 수 있음"
    end
    push!(log, NuriCore.SettingDecision("analysis.mode_count", length(modal.frequencies_hz), :auto, text))
    return record_size_check!(log, system_size(modal.problem), "공진 진동수와 가장 큰 변위가", change, tolerance, is_auto_size)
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
