# 케이스 파일로 충돌 해석을 실행한다 (솔버 이름 "crash3d").
# 요소 크기와 끝낼 시각에 "auto"를 쓸 수 있고, 툴이 고른 값과 이유를 기록한다.

# 접힘 하나에 넣는 요소 수. 각관 (60 mm, 두께 1.5 mm)의 격자 확인에서 정했다 (보고서 130).
# 요소가 모자라면 접힌 자리가 뻣뻣해져 힘이 크게 나온다: 접힘에 7개면 약 +19 %, 12개면 약 +3 % (접힘에 17개와 비교).
const ELEMENTS_PER_FOLD = 12

"""
    automatic_crash_element_size(width_m, height_m, thickness_m) -> (h, reason)

접힘 하나의 길이 λ = 1.966 t^(1/3) b^(2/3)에 요소 $(ELEMENTS_PER_FOLD)개를 넣는다: h = λ / $(ELEMENTS_PER_FOLD).
작은 폭에는 적어도 8개를 넣고, 판 두께보다 작게 하지 않는다.
"""
function automatic_crash_element_size(width_m::Real, height_m::Real, thickness_m::Real)
    fold_length_m = box_tube_fold_length((width_m + height_m) / 2, thickness_m)
    narrow_width_m = min(width_m, height_m)
    h = max(min(fold_length_m / ELEMENTS_PER_FOLD, narrow_width_m / 8), thickness_m)
    # 좁은 폭이 정수 개로 나뉘게 맞춘다.
    h = narrow_width_m / ceil(Int, narrow_width_m / h - 1e-9)
    reason = "접힘 하나의 이론 길이 $(round(1e3 * fold_length_m; sigdigits=3)) mm에 요소 약 $(ELEMENTS_PER_FOLD)개, " *
             "좁은 폭에 8개 이상, 판 두께 이상. 시험한 각관에서 이 크기는 평균 힘을 약 3% 크게 냈다"
    return h, reason
end

"""
    automatic_end_time(crush_m, speed_m_s) -> (t_end, reason)

일정한 힘으로 멈추면 걸리는 시간은 2δ/v다. 실제 힘은 흔들리므로 그 1.6배까지 푼다: t_end = 1.6 · 2δ/v.
δ는 이론식의 평균 힘이 처음 운동 에너지를 모두 흡수하는 거리다.
"""
function automatic_end_time(crush_m::Real, speed_m_s::Real)
    end_time_s = 1.6 * 2 * crush_m / speed_m_s
    reason = "이론식의 평균 힘으로 멈추는 거리 $(round(1e3 * crush_m; sigdigits=3)) mm, 멈추는 시간의 1.6배"
    return end_time_s, reason
end

"""
    automatic_imperfection(thickness_m) -> (a, reason)

셸의 앞 끝에 넣는 처음 휨이다: a = 0.2 t. 실제 부품은 완전히 곧지 않다.
휨이 없으면 각관의 네 벽이 함께 밖으로 접혀 힘이 크게 나온다 (요소 5 mm에서 32.4 → 50.2 kN, 보고서 131).
"""
automatic_imperfection(thickness_m::Real) =
    (0.2 * thickness_m, "두께의 0.2배. 완전히 곧은 판은 실제와 다른 모양으로 접혀 힘이 크게 나오므로 앞 끝을 조금 휜다")

function required_table(params::AbstractDict, name::AbstractString)
    table = get(params, name, nothing)
    if !isa(table, AbstractDict)
        throw(ArgumentError("crash3d needs a [$(name)] table"))
    end
    return table
end

function required_value(table::AbstractDict, table_name::AbstractString, key::AbstractString)
    if !haskey(table, key)
        throw(ArgumentError("missing required key $(table_name).$(key)"))
    end
    return table[key]
end

# 표에 모르는 키가 있으면 오타로 보고 멈춘다.
function check_keys(table::AbstractDict, table_name::AbstractString, allowed)
    for key in keys(table)
        if key ∉ allowed
            throw(ArgumentError("unknown key $(table_name).$(key); allowed keys: $(join(allowed, ", "))"))
        end
    end
end

function plastic_material_from_table(table::AbstractDict)
    check_keys(table, "material", ("density", "youngs_modulus", "poisson_ratio", "yield_stress", "hardening_coefficient",
                                   "hardening_exponent", "rate_coefficient", "reference_strain_rate", "failure_strain"))
    return PowerLawPlastic(density_kg_m3=required_value(table, "material", "density"),
                           youngs_modulus_Pa=required_value(table, "material", "youngs_modulus"),
                           poisson_ratio=required_value(table, "material", "poisson_ratio"),
                           yield_stress_Pa=required_value(table, "material", "yield_stress"),
                           hardening_coefficient_Pa=get(table, "hardening_coefficient", 0.0),
                           hardening_exponent=get(table, "hardening_exponent", 1.0),
                           rate_coefficient=get(table, "rate_coefficient", 0.0),
                           reference_strain_rate_per_s=get(table, "reference_strain_rate", 1.0),
                           failure_strain=get(table, "failure_strain", 0.0))
end

const IMPACT_KEYS = ("speed", "mass", "friction", "end_time", "direction", "mass_faces", "wall")

"""
    wall_impact_from_params(params; base_directory=".", log=DecisionLog()) -> WallImpact

케이스 표 (모두 SI 단위):
- `[geometry]`: `shape = "box_tube"`와 치수 (`tube_from_tables`), 또는 `step = "파일"` (`step_parts_from_params`).
- `[material]`: `density`, `youngs_modulus`, `poisson_ratio`, `yield_stress`, `hardening_coefficient`, `hardening_exponent`,
  `rate_coefficient`, `reference_strain_rate`, `failure_strain`. 식은 `PowerLawPlastic`에 있다.
- `[impact]`: `speed` (m/s), `mass` (kg), `friction` (기본 0.2), `end_time` (s 또는 `"auto"`).
  STEP 부품은 `direction` (기본 `[0, 0, -1]`), `mass_faces`, `wall` (기본 참)도 쓴다. E₀ = M v² / 2 + Σ ρ V v² / 2.
- `[mesh]`: `element_size` (m 또는 `"auto"`) 등. 형상마다 쓰는 키가 다르다.
"""
function wall_impact_from_params(params::AbstractDict; base_directory::AbstractString=".",
                                 log::NuriCore.DecisionLog=NuriCore.DecisionLog())
    check_keys(params, "case file", ("geometry", "material", "impact", "mesh", "solver", "output", "part", "contact"))
    geometry = required_table(params, "geometry")
    impact = required_table(params, "impact")
    check_keys(impact, "impact", IMPACT_KEYS)
    mesh_table = get(params, "mesh", Dict{String, Any}())
    frame_count = get(get(params, "output", Dict{String, Any}()), "frames", 30)
    if haskey(geometry, "step")
        return step_parts_from_params(params; frame_count=frame_count, base_directory=base_directory, log=log)
    end
    if haskey(params, "part") || haskey(params, "contact")
        throw(ArgumentError("[[part]] and [[contact]] work with geometry.step only"))
    end
    material = plastic_material_from_table(required_table(params, "material"))
    return tube_from_tables(geometry, material, impact, mesh_table; frame_count=frame_count, log=log)
end

"""
    tube_from_tables(geometry, material, impact, mesh_table; frame_count, log) -> WallImpact

각관: `width`, `height` (기본 `width`), `length`, `thickness` (m). 폭은 판 가운데 면 기준이다. A = 2 (b + h) L.
`[mesh]`에는 `element_size`와 `imperfection` (m, 기본 두께의 0.2배)을 쓴다.
"""
function tube_from_tables(geometry, material, impact, mesh_table; frame_count, log)
    check_keys(geometry, "geometry", ("shape", "width", "height", "length", "thickness"))
    shape = required_value(geometry, "geometry", "shape")
    if shape != "box_tube"
        throw(ArgumentError("crash3d needs geometry.step or geometry.shape = \"box_tube\", got $(repr(shape))"))
    end
    for key in ("direction", "mass_faces", "wall")
        if haskey(impact, key)
            throw(ArgumentError("impact.$(key) works with geometry.step only"))
        end
    end
    check_keys(mesh_table, "mesh", ("element_size", "imperfection"))
    width_m = required_value(geometry, "geometry", "width")
    height_m = get(geometry, "height", width_m)
    length_m = required_value(geometry, "geometry", "length")
    thickness_m = required_value(geometry, "geometry", "thickness")
    element_size_m = NuriCore.decide_setting!(log, mesh_table, "element_size"; name="mesh.element_size") do
        automatic_crash_element_size(width_m, height_m, thickness_m)
    end
    imperfection_m = NuriCore.decide_setting!(log, mesh_table, "imperfection"; name="mesh.imperfection") do
        automatic_imperfection(thickness_m)
    end
    build(end_time_s) = box_tube_impact(width_m=width_m, height_m=height_m, length_m=length_m, thickness_m=thickness_m,
                                        material=material, mass_kg=required_value(impact, "impact", "mass"),
                                        speed_m_s=required_value(impact, "impact", "speed"),
                                        friction=get(impact, "friction", 0.2), element_size_m=element_size_m,
                                        end_time_s=end_time_s, frame_count=frame_count,
                                        imperfection_m=imperfection_m,
                                        continue_until_stopped=is_automatic(impact, "end_time"))
    end_time_s = NuriCore.decide_setting!(log, impact, "end_time"; name="impact.end_time") do
        # 관의 질량을 알려면 격자가 필요하므로 임시 시각 1 s로 문제를 먼저 만든다.
        draft = build(1.0)
        automatic_end_time(min(initial_kinetic_energy(draft) / draft.theory_force_N, length_m), impact_speed(draft))
    end
    return build(end_time_s)
end

# 사용자가 값을 적지 않았거나 "auto"로 적었는지
is_automatic(table::AbstractDict, key::AbstractString) = NuriCore.is_auto_value(get(table, key, "auto"))

# `[solver]` 표에서 바깥 솔버를 만든다. 이름을 더 늘릴 때는 여기에 더한다.
function crash_solver_from_table(table::AbstractDict)
    check_keys(table, "solver", ("program", "path", "threads", "precision"))
    program = get(table, "program", "opencourant")
    if program != "opencourant"
        throw(ArgumentError("solver.program must be \"opencourant\", got $(repr(program))"))
    end
    return OpenCourant(path=get(table, "path", nothing), threads=get(table, "threads", min(Sys.CPU_THREADS, 8)),
                       precision=get(table, "precision", "double"))
end

"""
    run_crash3d_case(case) -> CrashResult

케이스 표 `[geometry]`, `[material]`, `[impact]`, `[mesh]` (`wall_impact_from_params`)와 아래 표를 읽어 푼다.
푸는 식은 M ü = f_ext − f_int(u)다.
- `[solver]`: `program` (`"opencourant"`), `path` (없으면 환경 변수 `NURI_OPENCOURANT_PATH`), `threads`, `precision`.
- `[output]`: `directory` (입력, 시간 기록, VTK 장면을 남길 폴더. 없으면 남기지 않음), `frames` (장면 수, 기본 30).
"""
function run_crash3d_case(case::NuriCore.Case)
    log = NuriCore.DecisionLog()
    problem = wall_impact_from_params(case.params; log=log)
    output = get(case.params, "output", Dict{String, Any}())
    check_keys(output, "output", ("directory", "frames"))
    solver = crash_solver_from_table(get(case.params, "solver", Dict{String, Any}()))
    return solve_crash(solver, problem; directory=get(output, "directory", nothing), decisions=log)
end

# 용접점 묶음마다 한 줄: 수, 떨어진 수, 가장 큰 힘.
function weld_summary(problem::WallImpact, history::CrashHistory)
    lines = String[]
    last_weld = 0
    for welds in problem.welds
        columns = last_weld+1:last_weld+weld_count(welds)
        last_weld += weld_count(welds)
        text = "Spot welds, $(problem.parts[welds.first].name) and $(problem.parts[welds.second].name): $(weld_count(welds))"
        if can_fail(welds)
            text *= ", $(count(!, history.weld_is_intact[end, columns])) failed"
        else
            text *= ", cannot fail (no strength given)"
        end
        push!(lines, text * ", largest tension $(rounded(1e-3 * maximum(history.weld_tension_N[:, columns]))) kN, " *
                     "largest shear $(rounded(1e-3 * maximum(history.weld_shear_N[:, columns]))) kN")
    end
    return lines
end

"""
    crash3d_summary(result) -> String

결과를 사람이 읽는 글로 바꾼다. 평균 힘 P_m = ΔE_k / δ를 적고, 각관이면 이론식과 나란히 적는다.
"""
function crash3d_summary(result::CrashResult)
    problem = result.problem
    history = result.history
    lines = ["Solver: $(result.solver_text), $(rounded(result.run_time_s)) s"]
    for (number, part) in enumerate(problem.parts)
        element_name = is_shell(part.mesh) ? "shells" : "solid tetrahedra"
        text = "Part $(part.name): $(element_count(part.mesh)) $(element_name), element size $(rounded(1e3 * part.element_size_m)) mm"
        if length(problem.parts) > 1
            text *= ", absorbed $(rounded(history.part_energy_J[end, number])) J, " *
                    "largest shortening $(rounded(1e3 * maximum(history.part_shortening_m[:, number]))) mm"
        end
        push!(lines, text)
    end
    for tie in problem.ties
        push!(lines, "Bonded: $(problem.parts[tie.main].name) and $(problem.parts[tie.secondary].name), $(length(tie.nodes)) nodes")
    end
    append!(lines, weld_summary(problem, history))
    push!(lines, "Impact energy: $(rounded(initial_kinetic_energy(problem))) J")
    crush_name = problem.has_wall ? "Largest crush" : "Largest part shortening"
    push!(lines, "$(crush_name): $(rounded(1e3 * result.crush_m)) mm at $(rounded(1e3 * result.crush_time_s)) ms")
    if result.mean_force_N !== nothing
        force_text = "Mean crush force: $(rounded(1e-3 * result.mean_force_N)) kN"
        if problem.theory_force_N !== nothing
            difference = result.mean_force_N / problem.theory_force_N - 1
            force_text *= " (folding theory, rough: $(rounded(1e-3 * problem.theory_force_N)) kN, difference $(percent_text(difference)))"
        end
        push!(lines, force_text)
    end
    push!(lines, "Energy drift: $(percent_text(energy_drift(history)))")
    if !isempty(result.frame_files)
        push!(lines, "Files: $(dirname(first(result.frame_files))) ($(length(result.frame_files)) VTK frames)")
    end
    if length(result.decisions) > 0
        push!(lines, NuriCore.decision_report(result.decisions))
    end
    for warning in result.warnings
        push!(lines, "경고: $(warning)")
    end
    return join(lines, "\n")
end

function __init__()
    NuriCore.register_solver!("crash3d", run_crash3d_case; summary=crash3d_summary)
end
