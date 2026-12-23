# 모델 파일 (TOML)을 읽고 검사한다.

"""
    CadModel

모델 파일의 내용.

- `name`: 부품 이름.
- `parameters`: 계산한 치수 (`Quantity`).
- `features`: `[[feature]]` 표의 목록. 적은 순서가 만드는 순서다.
"""
struct CadModel
    name::String
    parameters::Dict{String, Quantity}
    features::Vector{Dict{String, Any}}
end

# 면 이름과 STEP 파일에 들어가므로 쓸 수 있는 글자를 제한한다.
const ID_PATTERN = r"^[A-Za-z][A-Za-z0-9_-]*$"

function check_id(value, where::AbstractString)
    if !(value isa AbstractString) || !occursin(ID_PATTERN, value)
        throw(ModelError("bad_name", "$(repr(value)) cannot be used as a name"; where=where,
                         hint="Start with a letter and use only letters, digits, _ and -."))
    end
    return String(value)
end

function check_keys(table::AbstractDict, allowed, where::AbstractString)
    for key in sort(collect(keys(table)))
        if key ∉ allowed
            throw(ModelError("unknown_key", "unknown key $(repr(key))"; where="$(where).$(key)",
                             hint="Available: $(join(allowed, ", "))"))
        end
    end
end

"""
    read_model(path) -> CadModel

모델 파일을 읽는다. 모르는 키, 빠진 키, 겹친 `id`는 `ModelError`다.
"""
function read_model(path::AbstractString)
    if !isfile(path)
        throw(ModelError("no_file", "no model file at $(repr(path))"))
    end
    return model_from_text(read(path, String))
end

"""
    model_from_text(text) -> CadModel

모델 파일의 글을 읽는다. 오류는 `read_model`과 같다.
"""
function model_from_text(text::AbstractString)
    table = TOML.tryparse(text)
    if table isa TOML.ParserError
        throw(ModelError("bad_toml", sprint(showerror, table)))
    end
    check_keys(table, ("model", "parameters", "feature"), "file")
    header = get(table, "model", Dict{String, Any}())
    if !(header isa AbstractDict)
        throw(ModelError("bad_value", "[model] must be a table"; where="model"))
    end
    check_keys(header, ("name", "description"), "model")
    name = check_id(get(header, "name", nothing), "model.name")
    parameter_table = get(table, "parameters", Dict{String, Any}())
    if !(parameter_table isa AbstractDict)
        throw(ModelError("bad_value", "[parameters] must be a table"; where="parameters"))
    end
    parameters = evaluate_parameters(parameter_table)
    entries = get(table, "feature", Any[])
    if !(entries isa AbstractVector) || isempty(entries)
        throw(ModelError("no_feature", "a model needs at least one [[feature]]"; where="feature"))
    end
    features = Dict{String, Any}[]
    for (number, entry) in enumerate(entries)
        push!(features, checked_feature(entry, number, features))
    end
    return CadModel(name, parameters, features)
end

function checked_feature(entry, number::Integer, earlier::Vector{Dict{String, Any}})
    if !(entry isa AbstractDict)
        throw(ModelError("bad_value", "each feature must be a table"; where="feature.$(number)"))
    end
    id = check_id(get(entry, "id", nothing), "feature.$(number).id")
    if any(feature -> feature["id"] == id, earlier)
        throw(ModelError("duplicate_id", "two features are named $(repr(id))"; where="feature.$(number).id"))
    end
    where = "feature.$(id)"
    feature_type = find_feature_type(get(entry, "type", nothing), "$(where).type")
    check_keys(entry, ["id"; "type"; [key.name for key in feature_type.keys]], where)
    for key in feature_type.keys
        if key.required && !haskey(entry, key.name)
            throw(ModelError("missing_key", "$(feature_type.name) needs $(repr(key.name)): $(key.description)";
                             where="$(where).$(key.name)"))
        end
    end
    return Dict{String, Any}(entry)
end
