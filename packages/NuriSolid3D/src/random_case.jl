# 케이스 파일로 불규칙한 바닥 진동의 응답을 구한다 (솔버 이름 "solid3d_random").

"""
    RandomPoint

응답을 재는 점. 변위는 바닥에 대한 1σ (m), 가속도는 바닥의 흔들림까지 더한 1σ (m/s²), 세 성분이다.
`acceleration_densities`는 `unit_response.frequencies_hz` 순서의 가속도의 세기 ((m/s²)²/Hz, 세 성분의 합)다.
"""
struct RandomPoint
    name::String
    position::Point3
    displacement_rms_m::Point3
    acceleration_rms_m_s2::Point3
    acceleration_densities::Vector{Float64}
end

"""
    RandomCaseResult

- `response`: 마지막 격자의 응답 (`RandomResponse`).
- `displacement_rms_m`, `displacement_point`: 1σ 변위가 가장 큰 값과 자리 (바닥에 대한 상대 변위).
- `stress_check`: 응력이 나쁜 자리들과 믿을 수 있는 정도 (`RandomStressCheck`). 부품이 여럿이면 `nothing`.
- `parts`: 부품이 여럿일 때 부품마다의 응답과 응력 (`PartVibration`). 부품이 하나면 비어 있다.
- `stress_densities`: 1σ 응력이 가장 큰 자리의 응력의 세기 (Pa²/Hz), `response.unit_response.frequencies_hz` 순서.
- `points`: `[[point]]`마다의 응답 (`RandomPoint`).
- `response_change`: 요소를 $(SIZE_CHECK_RATIO)배 크게 했을 때 공진 진동수와 1σ 변위가 바뀐 비율 가운데 큰 값.
- `has_steady_load`: 일정한 하중 (조인 볼트 포함)이 있는지.
- `decisions`: 설정 판단 기록.
"""
struct RandomCaseResult
    response::RandomResponse
    displacement_rms_m::Float64
    displacement_point::Point3
    stress_check::Union{Nothing, RandomStressCheck}
    parts::Vector{PartVibration}
    stress_densities::Vector{Float64}
    points::Vector{RandomPoint}
    response_change::Float64
    has_steady_load::Bool
    decisions::NuriCore.DecisionLog
end

function acceleration_spectrum(base::AbstractDict)
    rows = get(base, "acceleration_spectrum", nothing)
    if rows === nothing || !haskey(base, "direction")
        throw(ArgumentError("solid3d_random needs [base] direction and acceleration_spectrum = [[Hz, (m/s²)²/Hz], ...]"))
    elseif any(row -> length(row) != 2, rows)
        throw(ArgumentError("each row of acceleration_spectrum must be [frequency, density]"))
    end
    return AccelerationSpectrum(Float64[row[1] for row in rows], Float64[row[2] for row in rows])
end

"""
    run_solid3d_random_case(case) -> RandomCaseResult

고정한 자리를 불규칙하게 흔든다. 형상, 재료 (`density` 필수), 격자, `[[fixed]]`은 `run_solid3d_harmonic_case`와 같다.
`[[load]]`, `[body]`, `[[fixed]]`의 `displacement`는 모두 흔들리지 않는 일정한 하중이다. 그 하중을 받은 상태에서 흔든다.
부품이 여럿이면 `run_solid3d_harmonic_case`의 조립품처럼 부품을 이어서 푼다 (`[[part]]`, `[[contact]]`, `[[bolt]]`).

`[base]`: `direction` (흔드는 방향, 세 성분), `acceleration_spectrum` (`[[진동수 Hz, 세기 (m/s²)²/Hz], ...]`. 점 사이는 두 축이 모두 로그인 직선).
`[analysis]`: `damping_ratio`, `response_tolerance`, `load_stress`, `geometric_nonlinearity`, `nonlinearity_tolerance`는 `run_solid3d_harmonic_case`와 같다.
`[[point]]`: `name`, `position` (m). 이 점의 1σ 변위와 가속도를 구한다.
`[output]`: `csv` (진동수마다의 바닥 가속도, 응력, 점마다의 가속도의 세기).
"""
function run_solid3d_random_case(case::NuriCore.Case)
    params = case.params
    log = NuriCore.DecisionLog()
    mesh_table = get(params, "mesh", Dict{String, Any}())
    analysis = get(params, "analysis", Dict{String, Any}())
    is_assembly = is_assembly_case(params)
    if haskey(params, "defeaturing") || has_temperature(params)
        throw(ArgumentError("solid3d_random does not support [defeaturing] or [temperature]"))
    elseif !haskey(params, "geometry") && !is_assembly
        throw(ArgumentError("solid3d_random needs a [geometry] table"))
    end
    reject_rotation(params, "a random vibration")
    base = get(params, "base", Dict{String, Any}())
    spectrum, direction = acceleration_spectrum(base), point3(base["direction"])
    if all(iszero, direction)
        throw(ArgumentError("the shaking direction must not be zero"))
    end
    damping_ratio = NuriCore.decide_setting!(automatic_damping_ratio, log, analysis, "damping_ratio"; name="analysis.damping_ratio")
    solved = is_assembly ? solve_random_assembly!(log, params, direction, spectrum, damping_ratio) : solve_random_part!(log, params, direction, spectrum, damping_ratio)
    response = solved.response
    points = map(enumerate(get(params, "point", Any[]))) do (index, entry)
        if !haskey(entry, "position")
            throw(ArgumentError("point $(index) needs `position`"))
        end
        return random_point(response, get(entry, "name", "point $(index)"), point3(entry["position"]))
    end
    displacement_m, displacement_point = largest_physical_displacement(solved_problem(response), rms_displacements(response))
    # 부품이 여럿이면 응력이 가장 큰 부품에서 읽는다.
    shaken, check = is_assembly ? largest_part_stress(solved.parts, check -> rms_stress(check.highest.stress)) : (response, solved.check)
    sample = sample_random_stress(shaken, random_sampler(shaken), check.highest.point, (0.0, 0.0, 0.0))
    densities = sample === nothing ? Float64[] : [stress_density_at(shaken, sample[3], frequency_hz) for frequency_hz in shaken.unit_response.frequencies_hz]
    has_steady = has_random_steady_load(params) || response.unit_response.loaded_state !== nothing
    result = RandomCaseResult(response, displacement_m, displacement_point, solved.check, solved.parts, densities, points, solved.change, has_steady, log)
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "csv")
        write_random_csv(output["csv"], result)
    end
    return result
end

# `measure(check)`가 가장 큰 부품의 (응답, 응력).
function largest_part_stress(parts::Vector{<:PartVibration}, measure)
    part = argmax(part -> measure(part.check), parts)
    return part.response, part.check
end

# 풀이가 준 판단을 앞의 기록에 붙인다. 고른 격자를 정한 까닭도 적는다.
function record_random_decisions!(log, step_log, even::RandomResponse, change, tolerance, is_auto_size)
    append!(log.decisions, filter(decision -> decision.name ∉ ("mesh.element_size", "analysis.buckling_check"), step_log.decisions))
    return record_harmonic_decisions!(log, even.unit_response, change, tolerance, is_auto_size; quantity="공진 진동수와 1σ 변위가")
end

# 부품 하나를 푼다: 마지막 격자의 응답, 응력 (`RandomStressCheck`), 고른 격자 두 개에서 응답이 바뀐 비율.
function solve_random_part!(log::NuriCore.DecisionLog, params::AbstractDict, direction::Point3, spectrum::AccelerationSpectrum, damping_ratio::Real)
    mesh_table, analysis = get(params, "mesh", Dict{String, Any}()), get(params, "analysis", Dict{String, Any}())
    max_dofs, tolerance = get(mesh_table, "max_dofs", 300_000), Float64(get(analysis, "response_tolerance", 0.02))
    uses_load_stress = random_load_stress!(log, analysis, has_random_steady_load(params))
    refines = wants_stress_refinement!(log, mesh_table)
    shape = refines ? shape_from_table(params["geometry"]; log=log, step_tolerance_ratio=REFINED_STEP_TOLERANCE_RATIO) : shape_from_table(params["geometry"]; log=log)
    singular_distance_m = NuriCore.decide_setting!(() -> automatic_singular_distance(shape), log, mesh_table, "singular_distance"; name="mesh.singular_distance")
    element_size_m = Float64(NuriCore.decide_setting!(() -> automatic_element_size(shape), log, mesh_table, "element_size"; name="mesh.element_size"))
    adjustable = [NuriCore.is_auto_value(get(mesh_table, "element_size", "auto"))]
    sizes_m = sizes_within_dofs([shape], [element_size_m], adjustable, max_dofs)

    # `coarse`: 요소를 나누기 전 격자의 응답 (없으면 처음부터 푼다).
    function response_on(mesh, coarse=nothing)
        step_log = NuriCore.DecisionLog()
        problem = solid_problem_from_params(params; log=step_log, case_shape=shape, mesh=mesh, uses_load=Returns(false), uses_displacement=uses_load_stress)
        state = nothing
        if uses_load_stress
            steady_log = NuriCore.DecisionLog()
            steady_problem = solid_problem_from_params(params; log=steady_log, case_shape=shape, mesh=mesh, previous=problem)
            state = solve_static(steady_problem; geometric_nonlinearity=get(analysis, "geometric_nonlinearity", "auto"),
                                 tolerance=get(analysis, "nonlinearity_tolerance", 0.01), buckling_check="off", log=steady_log).solution
            add_new_decisions!(step_log, steady_log)
        end
        return solve_random(problem, direction, spectrum; damping_ratio=damping_ratio, loaded_state=state, coarse=coarse), step_log
    end

    response_with(sizes_m) = response_on(solid_mesh(shape, only(sizes_m); origin=bounding_box(shape).lo))
    even, step_log, response_change, coarse = solve_with_size_check(response_with, random_change, result -> dof_count(solved_problem(result)), sizes_m, adjustable, tolerance, max_dofs)
    record_random_decisions!(log, step_log, even, response_change, tolerance, any(adjustable))
    change, exclusion = check_random_stress(coarse, even, singular_distance_m)
    if refines
        response, check = refine_random_stress(mesh -> response_on(mesh, even)[1], even, change, exclusion; max_dofs=max_dofs,
                                               tolerance=get(mesh_table, "stress_tolerance", 0.03), max_refinements=get(mesh_table, "max_refinements", 4))
        push!(log, NuriCore.SettingDecision("mesh.stress_refinements", length(check.refinement.steps) - 1, :auto, check.refinement.reason; estimate=check.change))
    else
        response, check = even, random_check(even, change, exclusion, nothing)
    end
    for spot in check.exclusion.spots
        push!(log, NuriCore.SettingDecision("result.excluded_stress", spot.stress_pa, :auto, excluded_stress_reason(check.exclusion, spot)))
    end
    return (response=response, check=check, parts=PartVibration[], change=response_change)
end

# 조립품을 푼다: 마지막 격자의 응답, 부품마다의 응력 (`PartVibration`), 고른 격자 두 개에서 응답이 바뀐 비율.
# 순서는 한 진동수로 흔들 때 (`run_solid3d_harmonic_case`)와 같다. 하중과 볼트는 모두 일정한 하중이다.
function solve_random_assembly!(log::NuriCore.DecisionLog, params::AbstractDict, direction::Point3, spectrum::AccelerationSpectrum, damping_ratio::Real)
    mesh_table, analysis = get(params, "mesh", Dict{String, Any}()), get(params, "analysis", Dict{String, Any}())
    max_dofs, tolerance = get(mesh_table, "max_dofs", 300_000), Float64(get(analysis, "response_tolerance", 0.02))
    uses_load_stress = wants_joint_stress!(log, params, analysis, has_random_steady_load(params))
    refines, stress_tolerance = wants_part_refinement!(log, params), get(mesh_table, "stress_tolerance", 0.03)
    assembly = assembly_case!(log, params, max_dofs)
    unit = point3(collect(direction) ./ norm(collect(direction)))
    frequency_range_hz = (spectrum.frequencies_hz[1], spectrum.frequencies_hz[end])
    function response_on(meshes, coarse=nothing)
        unit_response_of(system) = solve_harmonic(system, frequency_range_hz; damping_ratio=damping_ratio, base_acceleration_m_s2=unit,
                                                  coarse=coarse === nothing ? nothing : coarse.unit_response)
        return assembly_response(assembly, meshes, analysis, unit_response_of; uses_load_stress=uses_load_stress, is_steady=Returns(true),
                                 finish=response -> random_response(response, unit, spectrum))
    end
    even, step_log, response_change, coarse = solve_with_size_check(sizes_m -> response_on(even_meshes(assembly, sizes_m)), random_change,
                                                                    result -> dof_count(solved_problem(result)), assembly.sizes_m, assembly.adjustable, tolerance, max_dofs)
    response, parts = even, check_part_vibrations(coarse, even)
    if refines
        response, step_log, parts = refine_part_vibrations(meshes -> response_on(meshes, even), even, step_log, parts; max_dofs=max_dofs,
                                                           tolerance=stress_tolerance, max_refinements=get(mesh_table, "max_refinements", 4))
    end
    record_random_decisions!(log, step_log, even, response_change, tolerance, any(assembly.adjustable))
    record_part_stresses!(log, parts, refines, stress_tolerance)
    record_load_stiffening!(log, response.unit_response)
    return (response=response, check=nothing, parts=parts, change=response_change)
end

# 이 해석의 하중은 모두 일정하다. `steady`를 적지 않아도 된다.
function has_random_steady_load(params)
    has_value(entry, name) = any(!=(0), get(entry, name, [0.0, 0.0, 0.0]))
    return !isempty(get(params, "load", Any[])) || has_value(get(params, "body", Dict{String, Any}()), "gravity") ||
           any(entry -> has_value(entry, "displacement"), get(params, "fixed", Any[]))
end

# 일정한 하중을 넣고 풀지 정한다. 끄면 그 응력이 판정에서 빠진다.
function random_load_stress!(log::NuriCore.DecisionLog, analysis::AbstractDict, has_steady::Bool)
    if get(analysis, "load_stress", "auto") ∉ LOAD_STRESS_VALUES
        throw(ArgumentError("load_stress must be one of $(LOAD_STRESS_VALUES), got $(repr(analysis["load_stress"]))"))
    end
    choice = NuriCore.decide_setting!(log, analysis, "load_stress"; name="analysis.load_stress") do
        has_steady ? ("on", "일정한 하중이 만든 응력이 진동수와 응답을 바꾸고 피로를 앞당기므로 하중을 받은 상태에서 흔듦") : ("off", "일정한 하중이 없음")
    end
    return choice == "on" && has_steady
end

function random_change(coarse::RandomResponse, fine::RandomResponse)
    largest(response) = largest_physical_displacement(solved_problem(response), rms_displacements(response))[1]
    last_hz, coarse_hz, fine_hz = fine.spectrum.frequencies_hz[end], coarse.unit_response.modal.frequencies_hz, fine.unit_response.modal.frequencies_hz
    shifts = [abs(first / second - 1) for (first, second) in zip(coarse_hz, fine_hz) if second <= last_hz]
    return max(maximum(shifts; init=0.0), abs(largest(coarse) / largest(fine) - 1))
end

function random_point(response::RandomResponse, name, position::Point3)
    unit, spectrum = response.unit_response, response.spectrum
    frequencies_hz, weights = spectrum_quadrature(spectrum, unit.modal.frequencies_hz, unit.damping_ratio)
    accelerations(frequencies, displacements) = [complex.(response.direction) .- (2 * pi * frequency_hz)^2 .* moved for (frequency_hz, moved) in zip(frequencies, displacements)]
    moved = vibrations_at_point(unit, frequencies_hz, position)
    rms_of_values(values) = ntuple(axis -> sqrt(sum(weight * abs2(value[axis]) for (weight, value) in zip(weights, values))), 3)
    shown = accelerations(unit.frequencies_hz, vibrations_at_point(unit, unit.frequencies_hz, position))
    densities = [sum(abs2, value) * density_at(spectrum, frequency_hz) for (value, frequency_hz) in zip(shown, unit.frequencies_hz)]
    return RandomPoint(name, position, rms_of_values(moved), rms_of_values(accelerations(frequencies_hz, moved)), densities)
end

function write_random_csv(path::AbstractString, result::RandomCaseResult)
    frequencies_hz = result.response.unit_response.frequencies_hz
    open(path, "w") do io
        println(io, join(["frequency_hz"; "base_acceleration_density"; "stress_density_pa2_hz"; ["$(replace(point.name, "," => " "))_acceleration_density" for point in result.points]], ","))
        for (index, frequency_hz) in enumerate(frequencies_hz)
            stress = isempty(result.stress_densities) ? "" : result.stress_densities[index]
            println(io, join([frequency_hz; density_at(result.response.spectrum, frequency_hz); stress; [point.acceleration_densities[index] for point in result.points]], ","))
        end
    end
    return path
end

"""
    solid3d_random_summary(result) -> String

바닥의 흔들림, 1σ 변위와 응력, 점마다의 1σ 변위와 가속도, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function solid3d_random_summary(result::RandomCaseResult)
    response, check = result.response, result.stress_check
    number(value) = string(round(value; sigdigits=5))
    natural_hz = filter(<=(response.spectrum.frequencies_hz[end]), response.unit_response.modal.frequencies_hz)
    checks = check === nothing ? [(" in part $(part.name)", part.check) for part in result.parts] : [("", check)]
    lines = String[
        mesh_text(solved_problem(response)) * ", damping ratio: $(response.unit_response.damping_ratio)",
        "Base acceleration: $(number(rms_acceleration(response.spectrum))) m/s² RMS from $(number(response.spectrum.frequencies_hz[1])) to $(number(response.spectrum.frequencies_hz[end])) Hz, " *
            "resonances: " * (isempty(natural_hz) ? "none" : join(number.(natural_hz), ", ") * " Hz"),
        "Max RMS displacement: $(number(result.displacement_rms_m)) m at $(point_text_m(result.displacement_point)) m (바닥에 대한 상대 변위)",
    ]
    for (name, found) in checks
        push!(lines, "Max RMS von Mises stress$(name): $(number(rms_stress(found.highest.stress))) Pa at $(point_text_m(found.highest.point)) m, " *
                     "$(number(peak_rate(found.highest.stress.moments))) peaks/s",
              "Max steady + $(round(Int, PEAK_SIGMA_COUNT)) x RMS stress$(name): $(number(peak_stress(found.peak.stress))) Pa at $(point_text_m(found.peak.point)) m")
    end
    for point in result.points
        push!(lines, "Point $(point.name): RMS displacement $(number(norm(point.displacement_rms_m))) m, RMS acceleration $(number(norm(point.acceleration_rms_m_s2))) m/s²")
    end
    push!(lines, "Decisions:", NuriCore.decision_report(result.decisions))
    return join(lines, "\n")
end
