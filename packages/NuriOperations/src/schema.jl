# 케이스 파일의 키 표: 어떤 키가 있고, 어떤 값과 단위를 받는지. 검사와 설명이 같은 표를 쓴다.

"""
    Variant(required, optional, exactly_one)

고르는 키 (예: `type`)의 값 하나에서 꼭 적을 키, 적을 수 있는 키, 하나만 적는 묶음.
"""
struct Variant
    required::Vector{String}
    optional::Vector{String}
    exactly_one::Vector{Vector{String}}
end

variant_keys(choice::Variant) = union(choice.required, choice.optional, choice.exactly_one...)

"""
    KeySpec

케이스 키 하나.

- `kind`: `:number`, `:integer`, `:string`, `:bool`, `:vector` (수 목록), `:points` (점 목록), `:pairs` (수 둘씩의 목록), `:strings`, `:faces` (면 번호나 이름의 목록),
  `:name_or_number`, `:table`, `:tables` (`[[…]]`), `:text_or_table` (글 하나 또는 표).
- `unit`: SI 단위. `count`: 목록의 길이 (0이면 아무 길이나).
- `auto`: `"auto"`를 쓸 수 있다. `default`: 적지 않았을 때의 값.
- `keys`: 표 안의 키. `selector`와 `variants`: 표 안의 한 키가 고른 값에 따라 쓸 키가 달라질 때.
- `exactly_one`: 그 묶음에서 꼭 하나를 적는다. `at_most_one`: 둘을 함께 적지 않는다. `needs`: 앞의 키를 적으면 뒤의 키도 적는다.
"""
struct KeySpec
    name::String
    kind::Symbol
    unit::String
    count::Int
    required::Bool
    auto::Bool
    default::Any
    choices::Vector{String}
    positive::Bool
    keys::Vector{KeySpec}
    selector::String
    variants::Vector{Pair{String, Variant}}
    exactly_one::Vector{Vector{String}}
    at_most_one::Vector{Vector{String}}
    needs::Vector{Pair{String, Vector{String}}}
    text::String
end

function key(name::AbstractString, kind::Symbol, text::AbstractString; unit="", count=0, required=false, auto=false, default=nothing,
             choices=String[], positive=false, keys=KeySpec[], selector="", variants=Pair{String, Variant}[], exactly_one=Vector{String}[],
             at_most_one=Vector{String}[], needs=Pair{String, Vector{String}}[])
    return KeySpec(name, kind, unit, count, required, auto, default, choices, positive, keys, selector, variants, exactly_one, at_most_one, needs, text)
end

number(name, unit, text; options...) = key(name, :number, text; unit=unit, options...)
vector3(name, unit, text; options...) = key(name, :vector, text; unit=unit, count=3, options...)
choice(name, choices, text; options...) = key(name, :string, text; choices=collect(String, choices), options...)
table(name, keys, text; options...) = key(name, :table, text; keys=keys, options...)
tables(name, keys, text; options...) = key(name, :tables, text; keys=keys, options...)

variant(required...; optional=String[], exactly_one=Vector{String}[]) = Variant(collect(String, required), collect(String, optional), exactly_one)

"""
    CaseSchema(solver, variant, text, root, example)

솔버 하나 (또는 그 솔버의 갈래 하나)의 케이스 키 표. `root`는 파일 전체를 나타내는 표이고,
`example`은 저장소 안의 예제 파일이다.
"""
struct CaseSchema
    solver::String
    variant::String
    text::String
    root::KeySpec
    example::String
end

function CaseSchema(solver, variant, text, keys::Vector{KeySpec}, example; exactly_one=Vector{String}[], needs=Pair{String, Vector{String}}[])
    case_table = table("case", [key("name", :string, "케이스 이름"; required=true), key("solver", :string, "솔버 이름"; required=true)],
                       "케이스의 이름과 솔버"; required=true)
    root = table("", [case_table; keys], ""; exactly_one=exactly_one, needs=needs)
    return CaseSchema(solver, variant, text, root, example)
end

# 솔버 이름 → (키 표 목록, 케이스를 보고 갈래를 고르는 함수)
const CASE_SCHEMAS = Dict{String, Tuple{Vector{CaseSchema}, Any}}()

"""
    register_case_schemas!(solver, schemas; choose=(params -> 1))

솔버의 케이스 키 표를 등록한다. 갈래가 여럿이면 `choose`가 케이스의 내용을 보고 몇 번째 표인지 돌려준다.
키 표가 없는 솔버는 `case_check`가 키를 검사하지 못한다고 알린다.
"""
function register_case_schemas!(solver::AbstractString, schemas::Vector{CaseSchema}; choose=(params -> 1))
    CASE_SCHEMAS[String(solver)] = (schemas, choose)
    return nothing
end

"""
    case_schemas(solver) -> Vector{CaseSchema}

솔버의 키 표. 없으면 빈 목록이다.
"""
case_schemas(solver::AbstractString) = haskey(CASE_SCHEMAS, solver) ? CASE_SCHEMAS[solver][1] : CaseSchema[]

"""
    case_schema(solver, params) -> CaseSchema 또는 nothing

케이스의 내용에 맞는 키 표를 고른다.
"""
function case_schema(solver::AbstractString, params::AbstractDict)
    if !haskey(CASE_SCHEMAS, solver)
        return nothing
    end
    schemas, choose = CASE_SCHEMAS[solver]
    return schemas[choose(params)]
end

const KIND_TEXTS = Dict(:number => "number", :integer => "integer", :string => "string", :bool => "boolean", :vector => "list of numbers",
                        :points => "list of [x, y, z]", :pairs => "list of [number, number]", :quads => "list of [number, number, number, number]", :strings => "list of strings", :faces => "list of face numbers or names",
                        :name_or_number => "string or number", :table => "table", :tables => "array of tables",
                        :text_or_table => "string or table")

"""
    schema_record(schema) -> JsonRecord
    schema_record(spec::KeySpec) -> JsonRecord

키 표를 에이전트에게 보일 JSON으로 바꾼다. 기본값인 칸은 뺀다.
"""
function schema_record(schema::CaseSchema)
    return record("solver" => schema.solver, "variant" => schema.variant, "description" => schema.text,
                  "keys" => [schema_record(spec) for spec in schema.root.keys if spec.name != "case"],
                  "rules" => rule_texts(schema.root))
end

function schema_record(spec::KeySpec)
    object = record("name" => spec.name, "type" => KIND_TEXTS[spec.kind])
    if spec.count > 0
        push!(object, "length" => spec.count)
    end
    if !isempty(spec.unit)
        push!(object, "unit" => spec.unit)
    end
    if spec.required
        push!(object, "required" => true)
    end
    if spec.auto
        push!(object, "auto" => "\"auto\"를 쓰면 툴이 정하고 이유를 적는다")
    end
    if spec.default !== nothing
        push!(object, "default" => spec.default)
    end
    if !isempty(spec.choices)
        push!(object, "choices" => spec.choices)
    end
    push!(object, "description" => spec.text)
    if !isempty(spec.keys)
        push!(object, "keys" => [schema_record(inner) for inner in spec.keys])
    end
    rules = rule_texts(spec)
    if !isempty(rules)
        push!(object, "rules" => rules)
    end
    return object
end

function rule_texts(spec::KeySpec)
    rules = String[]
    for (value, variant) in spec.variants
        needed = isempty(variant.required) ? "꼭 적을 키 없음" : "꼭 적을 키: $(join(variant.required, ", "))"
        allowed = isempty(variant.optional) ? "" : ". 적을 수 있는 키: $(join(variant.optional, ", "))"
        single = join([". $(join(group, ", ")) 가운데 하나만 적는다" for group in variant.exactly_one])
        push!(rules, "$(spec.selector) = \"$(value)\": $(needed)$(allowed)$(single)")
    end
    for group in spec.exactly_one
        push!(rules, "$(join(group, ", ")) 가운데 하나만 적는다")
    end
    for group in spec.at_most_one
        push!(rules, "$(join(group, ", "))을(를) 함께 적지 않는다")
    end
    for (first, others) in spec.needs
        push!(rules, "$(first)을(를) 적으면 $(join(others, ", "))도 적는다")
    end
    return rules
end
