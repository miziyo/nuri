# 막대로 된 뼈대 (`thin3d_static`)의 결과표와 판정.

function result_quantities(result::NuriThin3D.ThinCaseResult)
    displacement_m, displacement_point = NuriThin3D.thin_max_displacement(result.solution)
    highest = argmax(beam -> beam.stress_pa, result.beams)
    found = [quantity("max_displacement", displacement_m, "m"; location=displacement_point),
             quantity("max_von_mises", highest.stress_pa, "Pa"; location=highest.stress_at_m, note="보 이론의 응력. 이음매의 응력 집중은 들어 있지 않다")]
    for beam in result.beams
        push!(found, quantity("$(beam.name)_max_von_mises", beam.stress_pa, "Pa"; location=beam.stress_at_m),
              quantity("$(beam.name)_max_tension", beam.tension_n, "N"), quantity("$(beam.name)_max_compression", beam.compression_n, "N"),
              quantity("$(beam.name)_max_bending", beam.bending_n_m, "N m"), quantity("$(beam.name)_max_torsion", beam.torsion_n_m, "N m"))
    end
    if !isempty(result.columns)
        worst = argmin(column -> column.critical_n / column.compression_n, result.columns)
        push!(found, quantity("column_load_factor", worst.critical_n / worst.compression_n, "";
                              note="막대 $(worst.part)의 점 $(worst.points[1])과 $(worst.points[2]) 사이. 두 끝이 핀인 기둥의 좌굴 하중 / 미는 힘"))
    end
    for point in result.points
        push!(found, quantity("$(point.name)_displacement", point.displacement_m, "m"; location=point.position_m),
              quantity("$(point.name)_rotation", point.rotation_rad, "rad"; location=point.position_m))
    end
    for reaction in result.reactions
        place = result.solution.mesh.coordinates_m[reaction.point]
        push!(found, quantity("support_$(reaction.point)_force", reaction.force_n, "N"; location=place, note="받침이 구조에 주는 힘"),
              quantity("support_$(reaction.point)_torque", reaction.torque_n_m, "N m"; location=place))
    end
    return found
end

function result_checks(result::NuriThin3D.ThinCaseResult)
    # 받침과 막대의 힘이 평형인지: 받침의 힘의 합 = −하중의 합
    loads = zeros(3)
    model = result.solution.model
    for load in model.point_loads
        loads .+= load.force_n
    end
    for (part, beam) in enumerate(model.beams), (first_point, last_point) in beam.lines
        loads .+= NuriThin3D.line_load(model, part) .* norm(model.points[last_point] .- model.points[first_point])
    end
    held = reduce((total, reaction) -> total .+ reaction.force_n, result.reactions; init=zeros(3))
    scale = max(norm(loads), maximum(reaction -> norm(collect(reaction.force_n)), result.reactions; init=0.0))
    gap = scale > 0 ? norm(loads .+ held) / scale : 0.0
    status = gap <= 1e-6 ? "ok" : "warning"
    return [record("name" => "force_balance", "status" => status, "change" => gap,
                   "text" => status == "ok" ? "받침의 힘의 합이 하중의 합과 같습니다." : "받침의 힘의 합이 하중의 합과 $(round(100 * gap; sigdigits=2))% 다릅니다. 막대가 거의 버티지 못하는 방향이 있는지 보십시오.")]
end

"""
    judge_frame(params, stored) -> JsonRecord

막대마다 항복 강도 / 최대 응력을 재고, 눌린 막대의 좌굴 하중 / 미는 힘과 함께 `criteria.safety_factor` (기본 $(DEFAULT_SAFETY_FACTOR))와 견준다.

- `verdict`: `"ok"`, `"fail"`, `"unknown"` (항복 강도가 없는 막대가 있음). 좌굴로 무너지면 항복 강도가 없어도 `"fail"`이다.
- `safety_factor`: 두 여유 가운데 작은 것. 항복 강도가 없으면 `nothing`이다.
"""
function judge_frame(params, stored)
    amount(name) = (position = findfirst(entry -> entry["name"] == name, stored["quantities"]); position === nothing ? nothing : stored["quantities"][position]["value"])
    required = get(get(params, "criteria", Dict()), "safety_factor", DEFAULT_SAFETY_FACTOR)
    shared = get(params, "material", Dict{String, Any}())
    reasons = String[]
    margins = Float64[]
    is_unknown = false
    for (index, beam) in enumerate(params["beam"])
        name = get(beam, "name", "beam $(index)")
        strength_pa = get(merge(shared, get(beam, "material", Dict{String, Any}())), "yield_strength", nothing)
        stress_pa = amount("$(name)_max_von_mises")
        if strength_pa === nothing
            is_unknown = true
            push!(reasons, "막대 $(name)의 항복 강도가 없어 응력을 판정하지 못합니다. material.yield_strength를 적으십시오.")
        elseif stress_pa > 0
            push!(margins, strength_pa / stress_pa)
            push!(reasons, "막대 $(name): 항복 강도 $(megapascal(strength_pa)) MPa는 최대 응력 $(megapascal(stress_pa)) MPa의 $(round(margins[end]; sigdigits=3))배입니다.")
        end
    end
    column = something(amount("column_load_factor"), Inf)
    if isfinite(column)
        push!(reasons, "눌린 막대의 좌굴 하중은 미는 힘의 $(round(column; sigdigits=3))배입니다 (두 끝이 핀인 기둥으로 봄).")
    end
    margin = min(column, minimum(margins; init=Inf))
    is_balanced = all(check -> check["status"] == "ok", get(stored, "checks", Any[]))
    if !is_balanced
        push!(reasons, "힘의 평형을 확인하지 못해 판정하지 않습니다.")
    end
    verdict = !is_balanced ? "unknown" : margin < required ? "fail" : is_unknown ? "unknown" : "ok"
    return record("verdict" => verdict, "safety_factor" => is_unknown || !isfinite(margin) ? nothing : margin, "required" => required, "reasons" => reasons)
end
