# 풀이를 돌리기 전에 케이스를 검사한다: 모르는 키, 빠진 키, 값의 종류, 고를 수 있는 값, 없는 파일과 면.

"""
    CaseIssue(code, message, path, hint)

케이스에서 찾은 문제 하나. `path`는 케이스 안의 자리다.
"""
struct CaseIssue
    code::String
    message::String
    path::CasePath
    hint::String
end

CaseIssue(code, message, path; hint="") = CaseIssue(code, message, CasePath(path), hint)

function issue_record(issue::CaseIssue, statements)
    line = toml_line_of(statements, issue.path)
    return record("code" => issue.code, "message" => issue.message, "where" => path_text(issue.path), "line" => line, "hint" => issue.hint)
end

"""
    check_case_text(project, text) -> JsonRecord

케이스 글을 검사한다. 결과: `ok`, `solver`, `variant`, `keys_checked` (키 표가 있는 솔버인지), `errors`, `warnings`,
`old_shapes` (케이스보다 먼저 다시 만들 CAD 모델), `shape_sources` (형상을 만든 모델과 그 모델이 가져온 파일).
문제마다 `code`, `message`, `where`, `line`, `hint`가 있다. 풀이는 돌리지 않는다.
"""
function check_case_text(project::Project, text::AbstractString)
    params = TOML.tryparse(text)
    if isa(params, TOML.ParserError)
        line = params.line
        message = "TOML 문법이 틀렸습니다: $(first(split(sprint(showerror, params), '\n')))"
        problem = record("code" => "invalid_toml", "message" => message, "where" => "", "line" => line, "hint" => "이 줄이나 바로 앞줄을 보십시오.")
        return check_record(nothing, nothing, [problem], [])
    end
    statements = toml_statements(split(replace(text, "\r\n" => "\n"), '\n'))
    errors = CaseIssue[]
    warnings = CaseIssue[]
    solver = check_case_table!(errors, params)
    schema = solver === nothing ? nothing : case_schema(solver, params)
    if schema !== nothing
        check_table!(errors, schema.root, params, CasePath())
        check_files!(errors, project, schema.root, params, CasePath())
        # 표의 모양이 틀렸으면 형상을 읽지 않는다 (같은 문제를 두 번 말하게 된다).
        if isempty(errors)
            check_heat_bodies!(errors, solver, params)
            check_faces!(errors, project, params)
        end
    elseif solver !== nothing
        push!(warnings, CaseIssue("keys_not_checked", "$(solver) 솔버의 키는 아직 검사하지 못합니다. 틀린 키가 조용히 무시될 수 있습니다",
                                  ["case", "solver"]; hint="예제 파일의 키와 견주어 보십시오."))
    end
    builds, sources = old_shapes(project, params)
    if !isempty(builds)
        push!(warnings, old_shape_issue(params, builds))
    end
    checked = check_record(solver, schema, [issue_record(issue, statements) for issue in errors], [issue_record(issue, statements) for issue in warnings])
    return push!(checked, "old_shapes" => builds, "shape_sources" => sources)
end

check_record(solver, schema, errors, warnings) =
    record("ok" => isempty(errors), "solver" => solver, "variant" => schema === nothing ? "" : schema.variant,
           "keys_checked" => schema !== nothing, "errors" => errors, "warnings" => warnings)

function check_case_table!(errors, params)
    case_table = get(params, "case", nothing)
    if !isa(case_table, AbstractDict)
        push!(errors, CaseIssue("missing_key", "[case] 표가 없습니다", ["case"]; hint="[case]에 name과 solver를 적으십시오."))
        return nothing
    end
    solver = get(case_table, "solver", nothing)
    if !isa(solver, AbstractString)
        push!(errors, CaseIssue("missing_key", "case.solver가 없습니다", ["case", "solver"]; hint="솔버: $(join(NuriCore.available_solvers(), ", "))"))
        return nothing
    elseif solver ∉ NuriCore.available_solvers()
        push!(errors, CaseIssue("unknown_solver", "$(repr(solver)) 솔버가 없습니다", ["case", "solver"];
                                hint=name_hint(solver, NuriCore.available_solvers())))
        return nothing
    end
    return String(solver)
end

# ---- 표와 키 ----

function check_table!(errors, spec::KeySpec, table::AbstractDict, path::CasePath)
    names = [inner.name for inner in spec.keys]
    for name in sort!(collect(keys(table)))
        position = findfirst(==(name), names)
        if position === nothing
            push!(errors, CaseIssue("unknown_key", "모르는 키 $(repr(name))입니다", [path; name]; hint=name_hint(name, names)))
        else
            check_value!(errors, spec.keys[position], table[name], CasePath([path; name]))
        end
    end
    for inner in spec.keys
        if inner.required && !haskey(table, inner.name)
            push!(errors, CaseIssue("missing_key", "$(inner.name)이(가) 없습니다: $(inner.text)", [path; inner.name]; hint=value_hint(inner)))
        end
    end
    check_groups!(errors, spec.exactly_one, table, path)
    check_groups!(errors, spec.at_most_one, table, path; needs_one=false)
    for (first, others) in spec.needs
        for other in others
            if haskey(table, first) && !haskey(table, other)
                push!(errors, CaseIssue("missing_key", "$(first)을(를) 적으면 $(other)도 적어야 합니다", [path; other]))
            end
        end
    end
    check_variant!(errors, spec, table, path)
end

function check_groups!(errors, groups, table, path; needs_one::Bool=true)
    for group in groups
        given = [name for name in group if haskey(table, name)]
        if isempty(given) && needs_one
            push!(errors, CaseIssue("missing_key", "$(join(group, ", ")) 가운데 하나를 적어야 합니다", path))
        elseif length(given) > 1
            push!(errors, CaseIssue("conflicting_keys", "$(join(given, ", "))을(를) 함께 적을 수 없습니다. 하나만 남기십시오", [path; given[2]]))
        end
    end
end

function check_variant!(errors, spec::KeySpec, table, path)
    if isempty(spec.variants)
        return
    end
    selector = only(filter(inner -> inner.name == spec.selector, spec.keys))
    chosen = get(table, spec.selector, selector.default)
    position = findfirst(entry -> entry.first == chosen, spec.variants)
    if position === nothing
        return # 빠졌거나 틀린 값은 위에서 이미 알렸다
    end
    picked = spec.variants[position].second
    place = "$(spec.selector) = $(repr(chosen))"
    for name in picked.required
        if !haskey(table, name)
            inner = only(filter(inner -> inner.name == name, spec.keys))
            push!(errors, CaseIssue("missing_key", "$(place)에는 $(name)이(가) 필요합니다: $(inner.text)", [path; name]; hint=value_hint(inner)))
        end
    end
    check_groups!(errors, picked.exactly_one, table, path)
    others = union((variant_keys(entry.second) for entry in spec.variants)...)
    for name in sort!(setdiff(others, variant_keys(picked)))
        if haskey(table, name)
            push!(errors, CaseIssue("unused_key", "$(place)에서는 $(name)을(를) 쓰지 않습니다", [path; name]))
        end
    end
end

# ---- 값 ----

is_number(value) = value isa Real && !isa(value, Bool)

function check_value!(errors, spec::KeySpec, value, path::CasePath)
    if spec.auto && value == "auto"
        return
    end
    kind = spec.kind
    if kind == :table || (kind == :text_or_table && value isa AbstractDict)
        if value isa AbstractDict
            check_table!(errors, spec, value, path)
            return
        end
    elseif kind == :tables
        if value isa AbstractVector && all(item -> item isa AbstractDict, value)
            for (position, item) in enumerate(value)
                check_table!(errors, spec, item, CasePath([path; position]))
            end
            return
        end
    elseif kind == :text_or_table
        if value isa AbstractString
            check_table!(errors, spec, Dict{String, Any}(spec.selector => value), path)
            return
        end
    elseif has_kind(kind, value)
        check_limits!(errors, spec, value, path)
        return
    end
    push!(errors, CaseIssue("wrong_type", "$(spec.name)에는 $(KIND_TEXTS[kind])이(가) 와야 하는데 $(shown_value(value))이(가) 왔습니다", path; hint=value_hint(spec)))
end

function has_kind(kind::Symbol, value)
    if kind == :number
        return is_number(value)
    elseif kind == :integer
        return value isa Integer && !isa(value, Bool)
    elseif kind == :string
        return value isa AbstractString
    elseif kind == :bool
        return value isa Bool
    elseif kind == :vector
        return value isa AbstractVector && all(is_number, value)
    elseif kind == :points
        return value isa AbstractVector && all(point -> has_kind(:vector, point) && length(point) == 3, value)
    elseif kind == :pairs
        return value isa AbstractVector && all(pair -> has_kind(:vector, pair) && length(pair) == 2, value)
    elseif kind == :quads
        return value isa AbstractVector && all(quad -> has_kind(:vector, quad) && length(quad) == 4, value)
    elseif kind == :strings
        return value isa AbstractVector && all(item -> item isa AbstractString, value)
    elseif kind == :faces
        return value isa AbstractVector && all(item -> item isa AbstractString || has_kind(:integer, item), value)
    end
    return value isa AbstractString || is_number(value) # :name_or_number
end

function check_limits!(errors, spec::KeySpec, value, path)
    if spec.count > 0 && length(value) != spec.count
        push!(errors, CaseIssue("wrong_length", "$(spec.name)에는 값이 $(spec.count)개 와야 하는데 $(length(value))개입니다", path; hint=value_hint(spec)))
    elseif spec.kind == :faces && isempty(value)
        push!(errors, CaseIssue("wrong_length", "$(spec.name)에 면을 하나 이상 적습니다", path))
    end
    numbers = is_number(value) ? [value] : spec.kind == :vector ? value : spec.kind in (:pairs, :quads) ? reduce(vcat, value; init=[]) : []
    if any(item -> !isfinite(item), numbers) || (spec.positive && any(<=(0), numbers))
        push!(errors, CaseIssue("out_of_range", "$(spec.name)은(는) $(spec.positive ? "0보다 커야" : "유한한 수여야") 하는데 $(shown_value(value))입니다", path))
    end
    if !isempty(spec.choices)
        for item in (value isa AbstractVector ? value : [value])
            if item ∉ spec.choices
                push!(errors, CaseIssue("invalid_choice", "$(spec.name)에 $(repr(item))을(를) 쓸 수 없습니다", path; hint=name_hint(item, spec.choices)))
            end
        end
    end
end

shown_value(value) = value isa AbstractDict ? "표" : first(toml_inline(value), 60)

function value_hint(spec::KeySpec)
    parts = [KIND_TEXTS[spec.kind]]
    if spec.count > 0
        push!(parts, "$(spec.count)개")
    end
    if !isempty(spec.unit)
        push!(parts, "단위 $(spec.unit)")
    end
    if spec.auto
        push!(parts, "또는 \"auto\"")
    end
    if !isempty(spec.choices)
        push!(parts, "고를 수 있는 값: $(join(spec.choices, ", "))")
    end
    return join(parts, ", ")
end

# ---- 비슷한 이름 ----

# 글자를 몇 번 고치면 같아지는지 (Levenshtein 거리).
function edit_distance(first::AbstractString, second::AbstractString)
    a, b = collect(first), collect(second)
    row = collect(0:length(b))
    for i in eachindex(a)
        diagonal, row[1] = row[1], i
        for j in eachindex(b)
            cost = a[i] == b[j] ? 0 : 1
            diagonal, row[j + 1] = row[j + 1], min(row[j + 1] + 1, row[j] + 1, diagonal + cost)
        end
    end
    return row[end]
end

function name_hint(name::AbstractString, candidates)
    if isempty(candidates)
        return ""
    end
    listed = "쓸 수 있는 이름: $(join(candidates, ", "))"
    distances = [edit_distance(lowercase(name), candidate) for candidate in candidates]
    nearest = minimum(distances)
    if nearest > max(2, length(name) ÷ 3)
        return listed
    end
    # 똑같이 가까운 이름이 여럿이면 모두 적는다 (face와 faces).
    return "$(join(repr.(collect(candidates)[distances .== nearest]), "이나 "))을(를) 뜻합니까? $(listed)"
end
