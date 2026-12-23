# 1D 블록과 회로망 부품의 목록과 입력 칸.

# 부품의 모델 하나: 모델 이름, 생성자, 케이스 키 ⇒ 생성자 칸.
struct PartModel
    model::String
    constructor::Any
    mapping::Any
end

part_model(model::String, @nospecialize(entry)) = PartModel(model, getfield(entry, 1), getfield(entry, 2))

# 회로망 부품: 이름 → 모델 목록. 모델을 고르는 부품은 모델마다 하나씩이다.
# 부품마다 타입이 다르다. 평범하게 읽으면 Julia가 수백 타입을 따로 번역해 첫 부름이 47초 걸린다 (고친 뒤 1초 안).
# 그래서 번역이 필요 없는 getfield로 읽고, 설명을 찾는 함수는 @nospecialize로 둔다.
function network_parts()
    parts = Dict{String, Vector{PartModel}}()
    for (kind, entry) in named_entries(NuriNetwork.NETWORK_COMPONENT_TYPES)
        parts[kind] = PartModel[part_model("", entry)]
    end
    for (kind, models) in (("diode", NuriNetwork.DIODE_MODELS), ("dog_clutch", NuriNetwork.DOG_CLUTCH_COMPONENTS))
        parts[kind] = PartModel[part_model(model, entry) for (model, entry) in named_entries(models)]
    end
    for (kind, entry) in NuriNetwork.LANE_COMPONENT_TYPES
        parts[kind] = PartModel[part_model("", entry)]
    end
    return parts
end

function named_entries(@nospecialize(table::NamedTuple))
    entries = Tuple{String, Any}[]
    for position in 1:nfields(table)
        push!(entries, (String(fieldname(typeof(table), position)), getfield(table, position)))
    end
    return entries
end

"""
    documentation_of(value) -> String

함수나 타입의 설명글. 없으면 빈 글이다.
"""
function documentation_of(@nospecialize(value))
    if value isa Type
        type_name = Base.typename(value)
        owner, name = type_name.module, type_name.name
    else
        owner, name = parentmodule(value), nameof(value)
    end
    documents = get(Base.Docs.meta(owner), Base.Docs.Binding(owner, name), nothing)
    if documents === nothing
        return ""
    end
    return rstrip(join([join(document.text) for document in values(documents.docs)], "\n\n"))
end

# 설명글에서 서명 (4칸 들여 쓴 줄)을 뺀 첫 문장.
function first_sentence(text::AbstractString)
    for line in split(text, '\n')
        if !isempty(strip(line)) && !startswith(line, "    ")
            return String(strip(line))
        end
    end
    return ""
end

function block_list(project::Project, input)
    search = lowercase(get(input, "search", ""))
    limit = get(input, "limit", 100)
    found = JsonRecord[]
    for name in sort!(collect(keys(NuriSystem.BLOCK_TYPES)))
        push!(found, record("name" => name, "kind" => "block", "description" => ""))
    end
    for (name, models) in sort!(collect(network_parts()); by=first)
        push!(found, record("name" => name, "kind" => "network_component", "description" => first_sentence(documentation_of(models[1].constructor))))
    end
    if !isempty(search)
        filter!(entry -> occursin(search, lowercase(entry["name"] * " " * entry["description"])), found)
    end
    result = record("count" => length(found), "blocks" => first(found, limit))
    if length(found) > limit
        push!(result, "hint" => "$(length(found))개 가운데 $(limit)개만 보입니다. search로 좁히거나 limit를 늘리십시오.")
    end
    return result
end

function block_describe(project::Project, input)
    name = input["name"]
    parts = network_parts()
    is_block = haskey(NuriSystem.BLOCK_TYPES, name)
    if haskey(parts, name)
        models = [record("model" => part.model, "keys" => component_keys(part.mapping), "documentation" => documentation_of(part.constructor))
                  for part in parts[name]]
        result = record("name" => name, "kind" => "network_component", "models" => models,
                        "usage" => "[[block]] type = \"physical_network\" 안의 [[block.component]]에 name, type, nodes와 아래 키를 적는다.")
        # 신호 블록과 회로망 부품의 이름이 같을 때 (switch)는 둘 다 보인다.
        return is_block ? push!(result, "block_with_same_name" => signal_block_record(name)) : result
    elseif is_block
        return signal_block_record(name)
    end
    throw(OperationError("not_found", "$(repr(name)) 블록이 없습니다"; where="name",
                         hint=short_name_hint(name, [collect(keys(NuriSystem.BLOCK_TYPES)); collect(keys(parts))])))
end

function signal_block_record(name)
    reading = block_reading(NuriSystem.BLOCK_TYPES[name])
    return record("name" => name, "kind" => "block", "keys" => block_key_records(reading), "documentation" => join(reading.documentation, "\n\n"),
                  "keys_note" => "required: always는 늘 필요하고, sometimes는 다른 키에 따라 필요하다. 목록에 없는 키는 reading_code에서 본다.",
                  "reading_code" => join(reading.sources, "\n\n"),
                  "usage" => "[[block]]에 name, type과 블록의 키를 적고 [[connection]]으로 잇는다.",
                  "examples" => examples_with_block(name))
end

component_keys(mapping) = [record("name" => String(name), "field" => String(field)) for (name, field) in pairs(mapping)]

# 이름이 수백 개이므로 가까운 것만 보인다.
function short_name_hint(name, candidates)
    nearest = first(sort(candidates; by=candidate -> edit_distance(lowercase(name), candidate)), 5)
    return "비슷한 이름: $(join(nearest, ", "))"
end

# 이 블록을 쓰는 예제 (처음 세 개).
function examples_with_block(name)
    folder = joinpath(code_root(), "examples", "system")
    files = isdir(folder) ? sort!(readdir(folder)) : String[]
    used = filter(file -> endswith(file, ".toml") && occursin("type = \"$(name)\"", read(joinpath(folder, file), String)), files)
    return ["examples/system/$(file)" for file in first(used, 3)]
end
