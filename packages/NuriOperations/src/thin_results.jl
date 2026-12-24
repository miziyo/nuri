# 막대와 껍질 (`thin3d_static`)의 결과표와 판정.

function result_quantities(result::NuriThin3D.ThinCaseResult)
    displacement_m, displacement_point = NuriThin3D.thin_max_displacement(result.solution)
    parts = [result.beams; result.shells]
    highest = parts[argmax([part.stress_pa for part in parts])]
    found = [quantity("max_displacement", displacement_m, "m"; location=displacement_point),
             quantity("max_von_mises", highest.stress_pa, "Pa"; location=highest.stress_at_m, note="보와 껍질 이론의 응력. 이음매의 응력 집중은 들어 있지 않다")]
    for beam in result.beams
        push!(found, quantity("$(beam.name)_max_von_mises", beam.stress_pa, "Pa"; location=beam.stress_at_m),
              quantity("$(beam.name)_max_tension", beam.tension_n, "N"), quantity("$(beam.name)_max_compression", beam.compression_n, "N"),
              quantity("$(beam.name)_max_bending", beam.bending_n_m, "N m"), quantity("$(beam.name)_max_torsion", beam.torsion_n_m, "N m"))
    end
    for shell in result.shells
        push!(found, quantity("$(shell.name)_max_von_mises", shell.stress_pa, "Pa"; location=shell.stress_at_m,
                              note="층 $(shell.layer), $(shell.side == "top" ? "법선 쪽 면" : "법선의 반대쪽 면")"),
              quantity("$(shell.name)_max_deflection", shell.deflection_m, "m"; note="면에 수직인 변위"))
        if length(shell.layer_stresses_pa) > 1
            append!(found, [quantity("$(shell.name)_layer$(layer)_max_von_mises", stress_pa, "Pa") for (layer, stress_pa) in enumerate(shell.layer_stresses_pa)])
        end
    end
    for contact in result.contacts
        push!(found, quantity("contact_$(contact.first)_$(contact.second)_force", contact.force_n, "N"; location=contact.center_m, note="$(contact.first)이(가) $(contact.second)을(를) 미는 힘"),
              quantity("contact_$(contact.first)_$(contact.second)_area", contact.area_m2, "m²"))
    end
    for bars in result.reinforcements
        push!(found, quantity("$(bars.shell)_reinforcement_along", bars.along, ""; location=bars.along_at_m, note="첫 방향에 필요한 철근의 넓이 비율"),
              quantity("$(bars.shell)_reinforcement_across", bars.across, ""; location=bars.across_at_m, note="둘째 방향에 필요한 철근의 넓이 비율"),
              quantity("$(bars.shell)_concrete_stress", bars.concrete_pa, "Pa"; location=bars.concrete_at_m, note="철근을 넣었을 때 콘크리트의 가장 큰 압축 응력"),
              quantity("$(bars.shell)_mohr_coulomb_excess", bars.excess_pa, "Pa"; note="철근이 없을 때 Mohr–Coulomb 식을 넘친 값. 0이면 넘지 않는다"))
    end
    if !isempty(result.columns)
        worst = argmin(column -> column.critical_n / column.compression_n, result.columns)
        push!(found, quantity("column_load_factor", worst.critical_n / worst.compression_n, "";
                              note="막대 $(worst.part)의 점 $(worst.points[1])과 $(worst.points[2]) 사이. 두 끝이 핀인 기둥의 좌굴 하중 / 미는 힘"))
    end
    for point in result.points
        push!(found, quantity("$(point.name)_displacement", point.displacement_m, "m"; location=point.position_m),
              quantity("$(point.name)_rotation", point.rotation_rad, "rad"; location=point.position_m))
        for (layer, (upper, lower)) in enumerate(point.layers)
            label = length(point.layers) > 1 ? "$(point.name)_layer$(layer)" : point.name
            push!(found, quantity("$(label)_top_von_mises", NuriThin3D.tensor_von_mises(upper), "Pa"; location=point.position_m, note="법선 쪽 면"),
                  quantity("$(label)_bottom_von_mises", NuriThin3D.tensor_von_mises(lower), "Pa"; location=point.position_m, note="법선의 반대쪽 면"))
        end
    end
    for reaction in result.reactions
        # 점을 받치면 "support_점 번호", 변이나 면을 받치면 "support_fixed_차례"다.
        name = replace(reaction.name, "point " => "", " " => "_")
        push!(found, quantity("support_$(name)_force", reaction.force_n, "N"; location=reaction.position_m, note="받침이 구조에 주는 힘"),
              quantity("support_$(name)_torque", reaction.torque_n_m, "N m"; location=reaction.position_m))
    end
    return found
end

function result_checks(result::NuriThin3D.ThinCaseResult)
    # 받침의 힘의 합 = −하중의 합인지 본다.
    (; model, mesh) = result.solution
    nodal_n = NuriThin3D.thin_loads(model, mesh)
    loads = [sum(nodal_n[k:NuriThin3D.NODE_DOFS:end]) for k in 1:3]
    held = reduce((total, reaction) -> total .+ reaction.force_n, result.reactions; init=zeros(3))
    scale = max(norm(loads), maximum(reaction -> norm(collect(reaction.force_n)), result.reactions; init=0.0))
    gap = scale > 0 ? norm(loads .+ held) / scale : 0.0
    status = gap <= 1e-6 ? "ok" : "warning"
    return [record("name" => "force_balance", "status" => status, "change" => gap,
                   "text" => status == "ok" ? "받침의 힘의 합이 하중의 합과 같습니다." : "받침의 힘의 합이 하중의 합과 $(round(100 * gap; sigdigits=2))% 다릅니다. 거의 버티지 못하는 방향이 있는지 보십시오.")]
end

"""
    judge_frame(params, stored) -> JsonRecord

막대와 껍질의 층마다 항복 강도 / 최대 응력을 재고, 눌린 막대의 좌굴 하중 / 미는 힘과 함께 `criteria.safety_factor` (기본 $(DEFAULT_SAFETY_FACTOR))와 견준다.

- `verdict`: `"ok"`, `"fail"`, `"unknown"` (항복 강도가 없는 부품이 있음). 좌굴로 무너지면 항복 강도가 없어도 `"fail"`이다.
- `safety_factor`: 두 여유 가운데 작은 것. 항복 강도가 없으면 `nothing`이다.
- `reinforcement`를 적은 껍질은 콘크리트의 압축 강도 / 콘크리트의 압축 응력으로 본다. 철근의 비율은 필요한 값을 알릴 뿐이다.
"""
function judge_frame(params, stored)
    amount(name) = (position = findfirst(entry -> entry["name"] == name, stored["quantities"]); position === nothing ? nothing : stored["quantities"][position]["value"])
    required = get(get(params, "criteria", Dict()), "safety_factor", DEFAULT_SAFETY_FACTOR)
    shared = get(params, "material", Dict{String, Any}())
    reasons = String[]
    margins = Float64[]
    is_unknown = false
    for (label, name, strength_pa) in judged_parts(params)
        stress_pa = amount("$(name)_max_von_mises")
        if strength_pa === nothing
            is_unknown = true
            push!(reasons, "$(label)의 항복 강도가 없어 응력을 판정하지 못합니다. material.yield_strength를 적으십시오.")
        elseif stress_pa > 0
            push!(margins, strength_pa / stress_pa)
            push!(reasons, "$(label): 항복 강도 $(megapascal(strength_pa)) MPa는 최대 응력 $(megapascal(stress_pa)) MPa의 $(round(margins[end]; sigdigits=3))배입니다.")
        end
    end
    for bars in get(params, "reinforcement", Any[])
        name = bars["shell"]
        concrete_pa = -amount("$(name)_concrete_stress")
        ratios = join([string(round(100 * amount("$(name)_reinforcement_$(way)"); sigdigits=3), "%") for way in ("along", "across")], ", ")
        if concrete_pa > 0
            push!(margins, bars["compressive_strength"] / concrete_pa)
        end
        push!(reasons, "껍질 $(name): 필요한 철근의 넓이 비율은 두 방향으로 $(ratios)입니다. 콘크리트의 압축 강도 $(megapascal(bars["compressive_strength"])) MPa, 압축 응력 $(megapascal(concrete_pa)) MPa입니다.")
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

# 응력을 판정할 부품: (부를 이름, 결과표의 이름, 항복 강도나 `nothing`). 철근을 셈한 껍질은 따로 판정하므로 뺀다.
function judged_parts(params)
    strength(tables...) = get(merge(tables...), "yield_strength", nothing)
    material_of(entry) = get(entry, "material", Dict{String, Any}())
    shared = material_of(params)
    found = Tuple{String, String, Any}[]
    for (index, beam) in enumerate(get(params, "beam", Any[]))
        name = get(beam, "name", "beam $(index)")
        push!(found, ("막대 $(name)", name, strength(shared, material_of(beam))))
    end
    concrete = [bars["shell"] for bars in get(params, "reinforcement", Any[])]
    for (index, shell) in enumerate(get(params, "shell", Any[]))
        name = get(shell, "name", "shell $(index)")
        if name in concrete
            continue
        end
        layers = get(shell, "layer", Any[Dict{String, Any}()])
        for (number, layer) in enumerate(layers)
            is_single = length(layers) == 1
            push!(found, (is_single ? "껍질 $(name)" : "껍질 $(name)의 층 $(number)", is_single ? name : "$(name)_layer$(number)",
                          strength(shared, material_of(shell), material_of(layer))))
        end
    end
    return found
end
