# 솔버의 결과를 이름, 값, 단위, 위치가 있는 표로 바꾼다. 값은 요약 글과 같은 함수로 잰다.

quantity(name, value, unit; location=nothing, note="", parts=nothing) = begin
    entry = record("name" => name, "value" => value, "unit" => unit)
    if location !== nothing
        push!(entry, "location_m" => location)
    end
    if !isempty(note)
        push!(entry, "note" => note)
    end
    if parts !== nothing
        push!(entry, "parts" => parts)
    end
    return entry
end

"""
    result_record(case, result) -> JsonRecord

솔버의 결과를 `quantities` (이름, 값, 단위, 위치), `series` (여러 값의 목록), `features` (찾은 작은 특징과 지웠는지), `decisions` (자동 설정과 이유),
`warnings`, `summary` (사람이 읽는 글)로 바꾼다. 모르는 결과 타입이면 `summary`만 채운다.
"""
function result_record(case::NuriCore.Case, result)
    log = hasproperty(result, :decisions) ? result.decisions : nothing
    decisions = log isa NuriCore.DecisionLog ? log.decisions : NuriCore.SettingDecision[]
    quantities = result_quantities(result)
    set_pressure_units!(quantities, case.params)
    return record("quantities" => quantities, "series" => result_series(result), "checks" => [result_checks(result); removed_feature_checks(result)],
                  "features" => small_feature_records(result, decisions),
                  "warnings" => [result_warnings(result); [warning_text(decision) for decision in decisions if is_warning(decision)]],
                  "decisions" => [decision_record(decision) for decision in decisions],
                  "summary" => NuriCore.result_summary(case, result))
end

is_warning(decision::NuriCore.SettingDecision) = occursin(r"(경고|주의):", decision.reason)
warning_text(decision::NuriCore.SettingDecision) = "$(decision.name): $(decision.reason)"

function decision_record(decision::NuriCore.SettingDecision)
    entry = record("name" => decision.name, "value" => decision.value, "mode" => decision.mode, "reason" => decision.reason)
    if decision.estimate !== nothing
        push!(entry, "estimate" => decision.estimate)
    end
    return entry
end

result_quantities(result) = JsonRecord[]
result_series(result) = JsonRecord[]
result_warnings(result) = String[]

# 작은 특징을 찾아 지우는 판단 (NuriSolid3D와 NuriHeat3D의 defeaturing_plan.jl). 판단하지 않은 결과면 `nothing`이다.
defeaturing_plan(result) = nothing
defeaturing_plan(result::Union{NuriSolid3D.StaticResult, NuriHeat3D.Heat3DCaseResult}) = result.defeaturing

"""
    small_feature_records(result, decisions) -> Vector{JsonRecord}

찾은 작은 특징마다 하나.

- `number`, `kind` (`"protrusion"` 돌기, `"cavity"` 구멍이나 홈), `center_m`, `lower_m`, `size_m` (특징을 담는 상자), `depth_m`.
- `state`: `"removed"` (지우고 풀었음), `"candidate"` (지워도 되지만 남겨 두었음), `"kept"` (남김).
- `change`: 지웠을 때 관심 값이 바뀌는 비율의 상한. 앞에 지운 특징의 몫을 더한 값이다. 추정하지 못했으면 `nothing`이다.
- `reason`: 판단한 이유.

지우지 않게 하려면 `lower_m`과 `size_m`의 상자를 케이스의 `[[protect]]`에 적는다.
"""
function small_feature_records(result, decisions)
    plan = defeaturing_plan(result)
    if plan === nothing
        return JsonRecord[]
    end
    return [small_feature_record(feature, plan, decisions) for feature in plan.features]
end

function small_feature_record(feature, plan, decisions)
    position = findlast(decision -> decision.name == "feature.$(feature.id)", decisions)
    decision = position === nothing ? nothing : decisions[position]
    state = feature.id ∉ plan.removed ? "kept" : plan.applied ? "removed" : "candidate"
    is_estimated = haskey(plan.impacts, feature.id) && plan.impacts[feature.id].reliable
    # 표본 점은 특징 안에만 있다. 특징의 겉면까지 담도록 간격의 절반씩 넓힌다.
    box = NuriGeometry.expand_box(feature.box, plan.sample_spacing_m / 2)
    return record("number" => feature.id, "kind" => string(feature.kind), "state" => state,
                  "change" => decision !== nothing && is_estimated ? decision.estimate : nothing,
                  "reason" => decision === nothing ? "" : String(last(split(decision.reason, "; "))),
                  "center_m" => feature.centroid, "lower_m" => box.lo, "size_m" => box.hi .- box.lo, "depth_m" => feature.depth_m)
end

# 지운 특징의 영향은 케이스의 관심 값 ([goal])으로만 쟀다. 지운 자리의 최대 응력이나 최고 온도는 모른다.
function removed_feature_checks(result)
    plan = defeaturing_plan(result)
    if plan === nothing || !plan.applied
        return JsonRecord[]
    end
    text = "작은 특징 $(length(plan.removed))개를 지우고 풀었습니다. 지운 자리의 $(result isa NuriSolid3D.StaticResult ? "응력은" : "온도는") 이 결과에 없습니다. 기준으로 판정하려면 지운 특징을 되살려 다시 푸십시오."
    return [record("name" => "removed_features", "status" => "unknown", "text" => text)]
end

one_series(name, unit, values; along="", along_unit="", along_values=Float64[]) =
    record("name" => name, "unit" => unit, "values" => values, "along" => along, "along_unit" => along_unit, "along_values" => along_values)

# ---- 구조 ----

function displacement_quantity(name, solution)
    value_m, point = NuriSolid3D.max_displacement(solution)
    return quantity(name, value_m, "m"; location=point)
end

function stress_quantity(name, solution)
    value_pa, point = NuriSolid3D.largest_von_mises(solution)
    return quantity(name, value_pa, "Pa"; location=point)
end

function result_quantities(result::NuriSolid3D.StaticResult)
    solution = result.solution
    found = JsonRecord[displacement_quantity("max_displacement", solution)]
    append!(found, static_stress_quantities(solution, result.stress_refinement))
    append!(found, plastic_quantities(solution, result.stress_refinement))
    if result.buckling !== nothing
        append!(found, buckling_quantities(result.buckling))
    end
    append!(found, point_quantities(result.points, solution.history !== nothing))
    append!(found, section_quantities(result.sections))
    mesh = solution.problem.mesh
    push!(found, quantity("element_count", length(mesh.active_elements), ""), quantity("node_count", mesh.node_count, ""))
    return found
end

# 좌굴 하중 계수를 찾지 못했으면 (좌굴하지 않거나 찾은 범위보다 크면) 아래쪽 한계를 적는다. JSON에는 무한대를 적을 수 없다.
function buckling_quantities(buckling)
    if !isempty(buckling.load_factors)
        return [quantity("buckling_load_factor", buckling.load_factors[1], ""; note="하중을 이 배수로 키우면 좌굴한다")]
    elseif isfinite(buckling.max_load_factor)
        return [quantity("buckling_load_factor_above", buckling.max_load_factor, ""; note="하중을 이 배수로 키워도 좌굴하지 않는다")]
    end
    return JsonRecord[]
end

const PLASTIC_STRAIN_NOTE = "하중을 없애도 남는 변형률 (쌓인 값)"

# 소성 해석이면 가장 큰 영구 변형률. 최대 응력에서 뺀 자리 (이론 응력이 무한대)는 여기서도 뺀다.
function plastic_quantities(solution, refinement)
    if solution.history === nothing
        return JsonRecord[]
    end
    exclusion = refinement === nothing || isempty(refinement.exclusion.spots) ? nothing : refinement.exclusion
    strain, point = NuriSolid3D.largest_plastic_strain(solution, exclusion)
    return [quantity("max_plastic_strain", strain, ""; location=point, note=PLASTIC_STRAIN_NOTE)]
end

function static_stress_quantities(solution, refinement)
    if refinement === nothing || (NuriSolid3D.needs_iterations(solution) && isempty(refinement.exclusion.spots))
        return [stress_quantity("max_von_mises", solution)]
    end
    last_step = refinement.steps[end]
    if isempty(refinement.exclusion.spots)
        return [quantity("max_von_mises", last_step.stress_pa, "Pa"; location=last_step.point)]
    end
    exclusion = refinement.exclusion
    stress_pa, point = NuriSolid3D.needs_iterations(solution) ? NuriSolid3D.largest_von_mises(solution, exclusion) : (last_step.stress_pa, last_step.point)
    note = "요소를 줄이면 끝없이 커지는 자리에서 $(exclusion.distance_m) m 안을 뺀 값"
    if NuriSolid3D.depends_on_distance(exclusion, point)
        note *= ". 경고: 뺀 구역의 경계라서 뺀 거리에 따라 값이 달라진다"
    end
    found = [quantity("max_von_mises", stress_pa, "Pa"; location=point, note=note)]
    return append!(found, excluded_quantities(exclusion.spots))
end

excluded_quantities(spots) = [quantity("excluded_von_mises_$(position)", spot.stress_pa, "Pa"; location=spot.point, note="$(spot.description). 요소를 줄이면 더 커지므로 믿을 수 없는 값")
                              for (position, spot) in enumerate(spots)]

function result_warnings(result::NuriSolid3D.StaticResult)
    refinement = result.stress_refinement
    if refinement === nothing || isempty(refinement.exclusion.spots) || !NuriSolid3D.depends_on_distance(refinement.exclusion, refinement.steps[end].point)
        return String[]
    end
    return ["max_von_mises: 뺀 구역의 경계라서 뺀 거리에 따라 값이 달라진다"]
end

function result_quantities(result::NuriSolid3D.ModalCaseResult)
    modal = result.modal
    found = [quantity("frequency_$(mode)", value, "Hz") for (mode, value) in enumerate(modal.frequencies_hz)]
    push!(found, quantity("mass", modal.mass_kg, "kg"), quantity("rigid_mode_count", modal.rigid_mode_count, ""),
          quantity("frequency_change", result.frequency_change, ""; note="요소를 줄였을 때 진동수가 바뀐 비율"))
    if modal.rotating !== nothing
        append!(found, [quantity("standing_frequency_$(mode)", value, "Hz"; note="도는 부품을 서 있는 사람이 볼 때의 진동수. frequency_$(mode)은 함께 돌며 볼 때의 값")
                        for (mode, value) in enumerate(modal.rotating.standing_frequencies_hz)])
        push!(found, quantity("turns", abs(modal.rotating.speed_rad_s) / (2 * pi), "Hz"; note="1초에 도는 횟수"))
    end
    return found
end

function result_series(result::NuriSolid3D.ModalCaseResult)
    modal = result.modal
    modes = collect(1:length(modal.frequencies_hz))
    found = [one_series("effective_mass_fraction_$(axis)", "", modal.effective_mass_fraction[:, number]; along="mode", along_values=modes)
             for (number, axis) in enumerate(("x", "y", "z"))]
    if modal.rotating !== nothing
        directions = [NuriSolid3D.whirl_direction(modal.rotating, value, mode) for (mode, value) in enumerate(modal.frequencies_hz)]
        append!(found, [one_series("circumferential_waves", "", Float64.(abs.(modal.rotating.wave_numbers)); along="mode", along_values=modes),
                        one_series("whirl_direction", "", Float64.(directions); along="mode", along_values=modes),
                        one_series("growth_rate", "1/s", modal.rotating.growth_rates_1_s; along="mode", along_values=modes)])
    end
    return found
end

function result_quantities(result::NuriSolid3D.HarmonicCaseResult)
    stress_pa, stress_point, stress_hz = judged_vibration_stress(result)
    spots = result.stress_check === nothing ? NuriSolid3D.ExcludedStress[] : result.stress_check.exclusion.spots
    note = isempty(spots) ? "" : "요소를 줄이면 끝없이 커지는 자리에서 $(result.stress_check.exclusion.distance_m) m 안을 뺀 값"
    found = [quantity("max_displacement", result.peak_displacement_m, "m"; location=result.peak_point),
             quantity("max_displacement_frequency", result.peak_frequency_hz, "Hz"),
             quantity("max_von_mises", stress_pa, "Pa"; location=stress_point, note=note),
             quantity("max_von_mises_frequency", stress_hz, "Hz"),
             quantity("response_change", result.response_change, ""; note="요소를 줄였을 때 응답이 바뀐 비율")]
    if !isempty(result.parts)
        append!(found, shaken_part_quantities(result))
    elseif result.response.loaded_state !== nothing
        push!(found, displacement_quantity("steady_max_displacement", result.response.loaded_state),
              stress_quantity("steady_max_von_mises", result.response.loaded_state))
        highest = result.stress_check.combined.highest
        push!(found, quantity("combined_max_von_mises", highest.stress.total_pa, "Pa"; location=highest.point, note="일정한 하중과 흔들림을 합친 응력"))
    end
    append!(found, excluded_quantities(spots))
    first_hz, last_hz = extrema(result.response.frequencies_hz)
    resonances = filter(frequency -> first_hz <= frequency <= last_hz, result.response.modal.frequencies_hz)
    append!(found, [quantity("resonance_$(position)", value, "Hz") for (position, value) in enumerate(resonances)])
    return found
end

# 흔들리는 조립품: 부품마다의 최대 응력과 뺀 자리, 조인 뒤 맞닿은 면의 평균 압력.
function shaken_part_quantities(result::NuriSolid3D.HarmonicCaseResult)
    found = JsonRecord[]
    combined = [(part.name, part.check.combined.highest) for part in result.parts if part.check.combined !== nothing]
    if !isempty(combined)
        states = NuriSolid3D.part_states(result.response)
        highest = argmax(pair -> pair.stress.total_pa, last.(combined))
        steady_m, steady_point = argmax(first, NuriSolid3D.max_displacement.(states))
        push!(found, quantity("steady_max_displacement", steady_m, "m"; location=steady_point),
              quantity("combined_max_von_mises", highest.stress.total_pa, "Pa"; location=highest.point, note="일정한 하중과 흔들림을 합친 응력"))
    end
    append!(found, [quantity("$(part.name)_max_von_mises", part.check.stress_pa, "Pa"; location=part.check.point) for part in result.parts])
    append!(found, [quantity("$(name)_combined_max_von_mises", pair.stress.total_pa, "Pa"; location=pair.point) for (name, pair) in combined])
    append!(found, excluded_quantities(part_spots(result.parts)))
    return append!(found, joint_pressure_quantities(result.response.loaded_state))
end

# 일정한 하중을 받은 조립품에서 맞닿은 면의 평균 압력. 받는 힘이 없으면 비어 있다.
joint_pressure_quantities(::Nothing) = JsonRecord[]
function joint_pressure_quantities(state)
    return map(filter(contact -> contact.pair.kind != :bonded, state.contacts)) do contact
        sides = [state.parts[contact.pair.part_a].name, state.parts[contact.pair.part_b].name]
        return quantity("$(join(sides, "-"))_mean_pressure", NuriSolid3D.mean_pressure_pa(contact), "Pa"; note="일정한 하중만 받을 때 밀고 있는 넓이의 평균", parts=sides)
    end
end

part_spots(parts) = [NuriSolid3D.ExcludedStress("$(part.name): $(spot.description)", spot.stress_pa, spot.point) for part in parts for spot in part.check.exclusion.spots]

# 판정하는 최대 응력, 자리, 진동수. 이론 응력이 무한대인 자리를 뺀 값이다. 부품이 여럿이면 가장 큰 부품의 값이다.
function judged_vibration_stress(result::NuriSolid3D.HarmonicCaseResult)
    check = result.stress_check === nothing ? argmax(check -> check.stress_pa, [part.check for part in result.parts]) : result.stress_check
    return check.stress_pa, check.point, check.frequency_hz
end

# 최대 응력이 나는 자리에서 진동수마다의 응력 (Pa).
function stresses_at_peak(result::NuriSolid3D.HarmonicCaseResult)
    # 부품이 여럿이면 응력이 가장 큰 부품에서 읽는다.
    part = isempty(result.parts) ? nothing : argmax(part -> part.check.stress_pa, result.parts)
    response, point = part === nothing ? (result.response, result.stress_check.point) : (part.response, part.check.point)
    sampler = NuriSolid3D.vibration_sampler(response)
    return map(response.frequencies_hz) do frequency_hz
        u = NuriSolid3D.vibration_at(response, frequency_hz)
        return NuriSolid3D.sample_vibration(response, sampler, u, point, (0.0, 0.0, 0.0))[2]
    end
end

function result_series(result::NuriSolid3D.HarmonicCaseResult)
    frequencies_hz = result.response.frequencies_hz
    along = (along="frequency", along_unit="Hz", along_values=frequencies_hz)
    found = [one_series("max_displacement", "m", result.response.displacement_amplitudes_m; along...),
             one_series("peak_point_von_mises", "Pa", stresses_at_peak(result); along...)]
    for point in result.points
        displacements_m = [NuriSolid3D.vector_amplitude(value...) for value in point.displacements_m]
        accelerations = [NuriSolid3D.acceleration_amplitude(result, frequency_hz, value)
                         for (frequency_hz, value) in zip(frequencies_hz, point.displacements_m)]
        push!(found, one_series("$(point.name)_displacement", "m", displacements_m; along...), one_series("$(point.name)_acceleration", "m/s²", accelerations; along...))
    end
    return found
end

function result_quantities(result::NuriSolid3D.ContactCaseResult)
    solution = result.solution
    found = overall_contact_quantities(result)
    for (part, part_solution, stress) in zip(solution.parts, solution.solutions, result.stresses)
        push!(found, displacement_quantity("$(part.name)_max_displacement", part_solution), contact_stress_quantity("$(part.name)_max_von_mises", stress))
        if part_solution.history !== nothing
            push!(found, quantity("$(part.name)_max_plastic_strain", stress.plastic_strain, ""; location=stress.plastic_point, note=PLASTIC_STRAIN_NOTE))
        end
    end
    append!(found, excluded_quantities([NuriSolid3D.ExcludedStress("$(part.name): $(spot.description)", spot.stress_pa, spot.point)
                                        for (part, stress) in zip(solution.parts, result.stresses) for spot in stress.exclusion.spots]))
    for contact in solution.contacts
        sides = [solution.parts[contact.pair.part_a].name, solution.parts[contact.pair.part_b].name]
        name = join(sides, "-")
        push!(found, quantity("$(name)_contact_force", contact.force_n, "N"; note="앞 부품이 뒤 부품을 미는 힘"),
              quantity("$(name)_contact_area", contact.area_m2, "m²"),
              quantity("$(name)_mean_pressure", NuriSolid3D.mean_pressure_pa(contact), "Pa"; note="밀고 있는 넓이의 평균", parts=sides),
              quantity("$(name)_max_pressure", contact.max_pressure_pa, "Pa"; note="접촉 끝 모서리의 압력은 요소를 줄이면 커질 수 있다"))
        if contact.pair.kind == :bonded
            push!(found, quantity("$(name)_max_tension", contact.max_tension_pa, "Pa"))
        else
            push!(found, quantity("$(name)_max_penetration", contact.max_penetration_m, "m"))
        end
        if contact.pair.kind == :friction
            push!(found, quantity("$(name)_slipping_area", contact.slipping_area_m2, "m²"), quantity("$(name)_max_slip", contact.max_slip_m, "m"))
        end
    end
    for (bolt, section) in enumerate(result.history.bolts)
        name = solution.parts[section.part].name
        push!(found, quantity("$(name)_bolt_force", result.history.bolt_forces_n[end][bolt], "N"),
              quantity("$(name)_bolt_shortening", result.history.shortenings_m[bolt], "m"))
    end
    append!(found, point_quantities(result.points, any(part_solution -> part_solution.history !== nothing, solution.solutions)))
    append!(found, section_quantities(result.sections))
    return found
end

# 정한 점 (`[[point]]`)마다의 변위와 응력. 이름에 `_point_`를 넣어서 부품이나 전체의 값과 겹치지 않게 한다.
function point_quantities(points, is_plastic)
    found = JsonRecord[]
    for point in points
        name, stress_pa = "$(point.name)_point", point.stress_pa
        push!(found, quantity("$(name)_displacement", point.displacement_m, "m"; location=point.position_m),
              quantity("$(name)_von_mises", point.von_mises_pa, "Pa"; location=point.position_m),
              quantity("$(name)_stress", [stress_pa[row, column] for (row, column) in ((1, 1), (2, 2), (3, 3), (2, 3), (1, 3), (1, 2))], "Pa";
                       location=point.position_m, note="응력의 성분 xx, yy, zz, yz, xz, xy"))
        if is_plastic
            push!(found, quantity("$(name)_plastic_strain", point.plastic_strain, ""; location=point.position_m, note=PLASTIC_STRAIN_NOTE))
        end
    end
    return found
end

# 단면마다의 힘과 모멘트. 단면을 당기면 `_normal_force`가 양수다.
function section_quantities(sections)
    found = JsonRecord[]
    for section in sections
        name, center = section.name, section.center_m
        note = section.is_whole ? "" : "평면이 부품을 $(section.piece_count)조각으로 자름. 적은 점에 가장 가까운 조각의 값"
        push!(found, quantity("$(name)_normal_force", section.normal_force_n, "N"; location=center, note=note),
              quantity("$(name)_shear_force", section.shear_force_n, "N"; location=center),
              quantity("$(name)_bending_moment", section.bending_n_m, "N m"; location=center, note="단면의 넓이 중심 둘레"),
              quantity("$(name)_torsion", section.torsion_n_m, "N m"; location=center),
              quantity("$(name)_force", section.force_n, "N"; note="법선 쪽의 재료가 반대쪽을 당기는 힘 (x, y, z)"),
              quantity("$(name)_moment", section.moment_n_m, "N m"; note="단면의 넓이 중심 둘레 (x, y, z)"),
              quantity("$(name)_area", section.area_m2, "m²"))
    end
    return found
end

function contact_stress_quantity(name, stress::NuriSolid3D.PartStress)
    note = isempty(stress.exclusion.spots) ? "" : "이론 응력이 무한대인 자리에서 $(round(stress.exclusion.distance_m; sigdigits=3)) m 안을 뺀 값"
    return quantity(name, stress.stress_pa, "Pa"; location=stress.point, note=note)
end

# 모든 부품에서 가장 큰 변위, 응력, 소성 변형률, 접촉 압력.
function overall_contact_quantities(result::NuriSolid3D.ContactCaseResult)
    solution = result.solution
    displacement_m, displacement_point = argmax(first, NuriSolid3D.max_displacement.(solution.solutions))
    found = [quantity("max_displacement", displacement_m, "m"; location=displacement_point),
             contact_stress_quantity("max_von_mises", argmax(stress -> stress.stress_pa, result.stresses))]
    if any(part_solution -> part_solution.history !== nothing, solution.solutions)
        highest = argmax(stress -> stress.plastic_strain, result.stresses)
        push!(found, quantity("max_plastic_strain", highest.plastic_strain, ""; location=highest.plastic_point, note=PLASTIC_STRAIN_NOTE))
    end
    pressed = filter(contact -> contact.max_pressure_pa > 0, solution.contacts)
    if !isempty(pressed)
        contact = argmax(contact -> contact.max_pressure_pa, pressed)
        push!(found, quantity("max_contact_pressure", contact.max_pressure_pa, "Pa"; location=NuriSolid3D.highest_pressure_point(contact)))
    end
    return found
end

function result_series(result::NuriSolid3D.ContactCaseResult)
    history = result.history
    return [one_series("$(result.solution.parts[section.part].name)_bolt_force", "N", [forces[bolt] for forces in history.bolt_forces_n];
                       along="load_factor", along_values=history.load_factors[1:length(history.bolt_forces_n)])
            for (bolt, section) in enumerate(history.bolts)]
end

# ---- 열 ----

function result_quantities(result::NuriHeat3D.Heat3DCaseResult)
    found = temperature_quantities(result.transient, result)
    append!(found, [quantity(name, value, "K") for (name, value) in zip(result.probe_names, result.probe_values_K)])
    if result.steady !== nothing
        heat_W, source_W = NuriHeat3D.boundary_heat(result.steady)
        append!(found, [quantity("heat_in_$(number)", value, "W"; note="$(number)번째 경계 조건에서 부품으로 들어오는 열. 음수는 나가는 열이다")
                        for (number, value) in enumerate(heat_W)])
        if source_W != 0
            push!(found, quantity("heat_source", source_W, "W"; note="부품 안에서 나는 열"))
        end
    end
    if result.goal !== nothing
        push!(found, quantity("goal", result.goal.value_K, "K"))
    end
    if result.transient !== nothing
        push!(found, quantity("time", result.transient.times_s[end], "s"; note="끝 시각"))
    end
    push!(found, quantity("element_count", NuriHeat3D.element_count(result.space), ""), quantity("unknown_count", NuriHeat3D.free_count(result.space), ""))
    return found
end

function temperature_quantities(::Nothing, result)
    extremes = NuriHeat3D.temperature_extremes(result.space, result.temperature_K)
    return [quantity("max_temperature", extremes.highest[1], "K"; location=extremes.highest[2]),
            quantity("min_temperature", extremes.lowest[1], "K"; location=extremes.lowest[2])]
end

# 비정상: 남긴 모든 시각에서 가장 높은 온도와 낮은 온도, 그리고 끝 시각의 온도.
function temperature_quantities(transient, result)
    found = [NuriHeat3D.temperature_extremes(result.space, temperature_K) for temperature_K in transient.temperatures_K]
    hottest = argmax(number -> found[number].highest[1], eachindex(found))
    coldest = argmin(number -> found[number].lowest[1], eachindex(found))
    return [quantity("max_temperature", found[hottest].highest[1], "K"; location=found[hottest].highest[2], note="전체 시간에서 가장 높은 온도"),
            quantity("max_temperature_time", transient.times_s[hottest], "s"; note="가장 높은 온도가 나온 시각"),
            quantity("min_temperature", found[coldest].lowest[1], "K"; location=found[coldest].lowest[2], note="전체 시간에서 가장 낮은 온도"),
            quantity("end_max_temperature", found[end].highest[1], "K"; location=found[end].highest[2], note="끝 시각에 가장 높은 온도"),
            quantity("end_min_temperature", found[end].lowest[1], "K"; location=found[end].lowest[2], note="끝 시각에 가장 낮은 온도")]
end

# 시간에 따른 온도: 부품에서 가장 높은 온도와 낮은 온도, 측정점의 온도.
function result_series(result::NuriHeat3D.Heat3DCaseResult)
    transient = result.transient
    if transient === nothing
        return JsonRecord[]
    end
    along = (along="time", along_unit="s", along_values=transient.times_s)
    found = [NuriHeat3D.temperature_extremes(result.space, temperature_K) for temperature_K in transient.temperatures_K]
    return [one_series("max_temperature", "K", [entry.highest[1] for entry in found]; along...);
            one_series("min_temperature", "K", [entry.lowest[1] for entry in found]; along...);
            [one_series(name, "K", collect(NuriHeat3D.surface_temperatures(result.space, transient.temperatures_K, point)); along...)
             for (name, point) in zip(result.probe_names, result.probe_points_m)]]
end

# ---- 유동 ----

# 보고 이름의 끝에 붙은 단위. 긴 것부터 견준다.
const NAME_UNITS = ["cell_size" => "m", "_1_per_s" => "1/s", "_m3_per_s" => "m³/s", "_m3_s" => "m³/s", "_kg_per_s" => "kg/s", "_m_per_s" => "m/s", "_N_m" => "N m", "_pressure" => "Pa",
                    "_pressure_Pa" => "Pa", "_Pa" => "Pa", "_hz" => "Hz", "_m3" => "m³", "_m2" => "m²", "_kg" => "kg", "_deg" => "deg", "_rad" => "rad",
                    "_ux" => "m/s", "_uy" => "m/s", "_uz" => "m/s", "_W" => "W", "_K" => "K", "_N" => "N", "_m" => "m", "_s" => "s"]

function unit_of_name(name::AbstractString)
    # 비정상 통계는 이름 뒤에 _max, _mean, _min, _peak가 붙는다.
    plain = replace(name, r"_(max|mean|min|peak)$" => "")
    position = findfirst(entry -> endswith(plain, entry.first), NAME_UNITS)
    return position === nothing ? "" : NAME_UNITS[position].second
end

function result_quantities(result::NuriFlow3D.FlowCaseResult)
    found = [internal_flow_extremes(result); [quantity(name, value, unit_of_name(name)) for (name, value) in result.report]]
    push!(found, quantity("time", result.run_status.time, "s"), quantity("step_count", result.run_status.steps, ""))
    return found
end

# 상자 안의 물체 주위 흐름도 같은 풀이를 쓰지만, 여기서는 관로와 부품 안의 흐름만 가린다.
is_internal_flow(simulation) = simulation isa NuriFlow3D.AbstractInternalFlow && !NuriFlow3D.flows_around_body(simulation)
is_internal_flow(result::NuriFlow3D.FlowCaseResult) = is_internal_flow(result.simulation)
changes_in_time(result::NuriFlow3D.FlowCaseResult) = is_internal_flow(result) && result.history !== nothing

# 시간에 따라 변하는 흐름의 값은 모든 시각에서 가장 큰 값이다. 되풀이하는 흐름은 마지막 한 주기만 본다 (`judged_from`).
function internal_flow_extremes(result::NuriFlow3D.FlowCaseResult)
    if !is_internal_flow(result)
        return JsonRecord[]
    end
    simulation = result.simulation
    speed_m_s, point, speed_time_s = NuriFlow3D.fastest_moment(result)
    found = [quantity("max_speed", speed_m_s, "m/s"; location=point)]
    if changes_in_time(result)
        push!(found, quantity("max_speed_time", speed_time_s, "s"))
    end
    if length(simulation.openings) < 2
        return found
    end
    note = "포트의 평균 압력 가운데 가장 큰 값과 가장 작은 값의 차이"
    if changes_in_time(result)
        times_s, drops_pa = judged_drops(result)
        drop_pa, place = findmax(drops_pa)
        return [[quantity("max_pressure_drop", drop_pa, "Pa"; note=note), quantity("max_pressure_drop_time", times_s[place], "s")]; found]
    end
    pressures_pa = [NuriFlow3D.port_pressure(simulation, number) for number in eachindex(simulation.openings)]
    return [quantity("max_pressure_drop", maximum(pressures_pa) - minimum(pressures_pa), "Pa"; note=note); found]
end

# 판정에 쓰는 시각 (s)과 그때의 가장 큰 압력 강하 (Pa).
function judged_drops(result::NuriFlow3D.FlowCaseResult)
    drops_pa = NuriFlow3D.pressure_drops(NuriFlow3D.port_histories(result.history, length(result.simulation.openings)).pressures)
    times_s = result.history.times
    start_s = NuriFlow3D.judged_from(result.run_status.schedule)
    is_judged = times_s .>= start_s * (1 - 1e-9)
    return times_s[is_judged], drops_pa[is_judged]
end

# 그래프에 쓰는 시각의 수. 단계가 더 많으면 고르게 골라낸다. 그림을 남긴 시각과 압력 강하가 가장 큰 시각은 꼭 넣는다.
const LARGEST_SERIES_LENGTH = 500

# 시간에 따라 변하는 흐름: 가장 큰 압력 강하와 포트마다의 유량, 압력.
function result_series(result::NuriFlow3D.FlowCaseResult)
    if !changes_in_time(result) || isempty(result.simulation.openings)
        return JsonRecord[]
    end
    history, openings = result.history, result.simulation.openings
    times_s, (flow_rates, pressures) = history.times, NuriFlow3D.port_histories(history, length(openings))
    drops_pa = NuriFlow3D.pressure_drops(pressures)
    kept_times = Set(frame.time_s for frame in history.frames)
    push!(kept_times, times_s[findfirst(==(maximum(judged_drops(result)[2])), drops_pa)])
    stride = cld(length(times_s), LARGEST_SERIES_LENGTH)
    rows = [row for (row, time_s) in enumerate(times_s) if row % stride == 1 % stride || row == length(times_s) || time_s in kept_times]
    along = (along="time", along_unit="s", along_values=times_s[rows])
    found = [one_series("pressure_drop", "Pa", drops_pa[rows]; along...)]
    for (number, opening) in enumerate(openings)
        push!(found, one_series("$(opening.port.name)_flow_rate_m3_s", "m³/s", flow_rates[rows, number]; along...),
              one_series("$(opening.port.name)_pressure_Pa", "Pa", pressures[rows, number]; along...))
    end
    return found
end

function result_warnings(result::NuriFlow3D.FlowCaseResult)
    status = result.run_status
    if isnan(status.residual) || status.steady
        return String[]
    end
    return ["정상 상태에 닿지 못했습니다 (남은 변화 $(status.residual)). time.end_time을 늘리십시오."]
end

# 압력 차의 이름은 사용자가 지으므로 이름에 단위가 없다. 케이스를 보고 Pa를 적는다.
function set_pressure_units!(quantities, params)
    report = get(params, "report", Dict{String, Any}())
    names = report isa AbstractDict ? [entry["name"] for entry in get(report, "pressure_differences", Any[])] : String[]
    for entry in quantities
        position = findfirst(pair -> pair.first == "unit", entry.entries)
        if isempty(entry["unit"]) && replace(entry["name"], r"_(max|mean|min|peak)$" => "") in names
            entry.entries[position] = "unit" => "Pa"
        end
    end
end
