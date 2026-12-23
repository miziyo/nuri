# 놓을 수 있는 모든 블록의 목록 (docs/tasks/170-diagram-screen.md의 block_catalog).
# 부품 640개를 만들어 보고 생성자의 코드를 읽어야 하므로 느리다. 패키지를 미리 컴파일할 때 한 번 만들어 저장한다.

# 회로망을 담는 블록은 놓는 블록이 아니다. 부품을 놓으면 그림이 회로망을 만든다.
const NETWORK_CONTAINERS = ("physical_network", "electrical_network")

"""
    compute_block_catalog(skipped=String[]) -> Vector{JsonRecord}

등록된 부품과 신호 블록을 읽어 묶음의 목록을 만든다. [`block_catalog`](@ref)는 저장한 것을 돌려준다.
처음 값으로 만들 수 없는 부품은 목록에서 빼고 이유를 `skipped`에 적는다. 부품 하나 때문에 화면 전체가 켜지지 않는 일을 막는다.
"""
function compute_block_catalog(skipped::Vector{String}=String[])
    grouped = Dict(name => Tuple{Any, JsonRecord}[] for (name, _) in BLOCK_GROUPS)
    cache = SourceCache()
    documentation = documentation_table(NuriNetwork)
    for (type, models) in NuriOperations.network_parts()
        for (position, part) in enumerate(models)
            try
                add_component_entry!(grouped, cache, documentation, type, position, part)
            catch exception
                if !isa(exception, ArgumentError)
                    rethrow()
                end
                push!(skipped, exception.msg)
            end
        end
    end
    for type in keys(NuriSystem.BLOCK_TYPES)
        if type ∉ NETWORK_CONTAINERS
            values = signal_values(type)
            shape = block_shape(initial_table(type, "", values); kind="block")
            entry = entry_record(type, "", "block", get(SIGNAL_TEXTS, type, ""), shape, values)
            push!(grouped[block_group(type, "block", shape)], ((block_rank(type), 1), entry))
        end
    end
    groups = JsonRecord[]
    for (name, title) in BLOCK_GROUPS
        entries = last.(sort!(grouped[name]; by=first))
        if !isempty(entries)
            push!(groups, record("name" => name, "title" => title, "blocks" => entries))
        end
    end
    return groups
end

function add_component_entry!(grouped, cache::SourceCache, documentation, type::String, position::Int, part::NuriOperations.PartModel)
    values = component_values(cache, type, part)
    shape = block_shape(initial_table(type, part.model, values); kind="component")
    text = get(COMPONENT_TEXTS, type, "")
    if isempty(text)
        text = plain_sentence(first_sentence(component_documentation(documentation, part.constructor)))
    end
    entry = entry_record(type, part.model, "component", text, shape, values)
    push!(grouped[block_group(type, "component", shape)], ((block_rank(type), position), entry))
    return nothing
end

# 설명글이 없는 부품의 설명.
const COMPONENT_TEXTS = Dict{String, String}(
    "heat_exchanger_tl_ma" => "열액체와 습공기 사이의 열교환기다.",
    "battery_edge_cooling" => "가장자리로 냉각수가 지나는 배터리 냉각판이다.",
    "battery_flat_channels" => "넓은 유로 하나로 냉각수가 지나는 배터리 냉각판이다.",
    "battery_parallel_channels" => "나란한 유로로 냉각수가 지나는 배터리 냉각판이다.",
)

# 화면에 보일 글이므로 문서의 표시 (`코드`, [이름](@ref))를 뺀다.
plain_sentence(text::String) = replace(text, r"\[`?([^\]`]+)`?\]\(@ref[^)]*\)" => s"\1", "`" => "")

"꼭 적어야 하는 값만 적은 케이스의 표."
function initial_table(type::String, model::String, values::Vector{JsonRecord})
    table = Dict{String, Any}("type" => type, "name" => type)
    if !isempty(model)
        table["model"] = model
    end
    for value in values
        if value["required"]
            table[value["key"]] = value["initial"]
        end
    end
    return table
end

function entry_record(type::String, model::String, kind::String, text::String, shape::BlockShape, values::Vector{JsonRecord})
    return record("type" => type, "model" => model, "kind" => kind, "label" => block_label(type, model, kind), "text" => text,
        "ports" => [record("name" => port.name, "domain" => port.domain) for port in shape.ports],
        "inputs" => [record("name" => input.name, "unit" => input.unit) for input in shape.inputs],
        "outputs" => [record("name" => output.name, "unit" => output.unit) for output in shape.outputs],
        "values" => values)
end

# `Base.Experimental.@compiler_options`의 `compile` 값 (이 매크로는 자기 모듈에만 쓸 수 있다).
const COMPILE_DEFAULT = -1
const COMPILE_MINIMUM = 3

set_module_compile(target::Module, level::Int) = ccall(:jl_set_module_compile, Cvoid, (Any, Cint), target, level)

"""
    with_interpreted_components(work)

`NuriNetwork`의 함수를 기계어로 번역하지 않고 해석해서 `work()`를 부른다. 부품마다 한 번만 만드는 일에서는
생성자를 번역하는 시간이 거의 전부이므로, 미리 컴파일하는 시간이 절반 아래로 준다. 끝나면 되돌린다.
"""
function with_interpreted_components(work)
    set_module_compile(NuriNetwork, COMPILE_MINIMUM)
    try
        return work()
    finally
        set_module_compile(NuriNetwork, COMPILE_DEFAULT)
    end
end

# 목록에서 뺀 부품과 이유. 시험이 비어 있는지 본다.
const SKIPPED_COMPONENTS = String[]
const BLOCK_CATALOG = with_interpreted_components(() -> compute_block_catalog(SKIPPED_COMPONENTS))

# (종류, 모델, kind) ⇒ 목록의 항목.
const CATALOG_ENTRIES = Dict{Tuple{String, String, String}, JsonRecord}(
    (entry["type"], entry["model"], entry["kind"]) => entry for group in BLOCK_CATALOG for entry in group["blocks"])

"""
    block_catalog() -> Vector{JsonRecord}

놓을 수 있는 모든 블록. 묶음마다 `name`, `title`, `blocks`가 있다. 돌려준 목록은 고치지 않는다.
"""
block_catalog() = BLOCK_CATALOG

# `model`을 적지 않으면 케이스를 읽는 함수가 고르는 모델.
const DEFAULT_MODELS = Dict("diode" => "piecewise_linear", "dog_clutch" => "twomode")

"""
    catalog_entry(type, model=""; kind=nothing) -> JsonRecord 또는 nothing

종류와 모델에 맞는 목록의 항목. `kind`를 적지 않으면 부품을 먼저 찾는다 (`switch`는 신호 블록도 있다).
모델이 있는 종류에 `model`을 비우면 기본 모델의 항목이다.
"""
function catalog_entry(type::AbstractString, model::AbstractString=""; kind::Union{Nothing, AbstractString}=nothing)
    chosen_model = isempty(model) ? get(DEFAULT_MODELS, type, "") : model
    for candidate in (kind === nothing ? ("component", "block") : (kind,))
        entry = get(CATALOG_ENTRIES, (type, chosen_model, candidate), nothing)
        if entry !== nothing
            return entry
        end
    end
    return nothing
end

"""
    block_catalog_operation(project, input) -> JsonRecord

조작 `block_catalog`. `search`에 적은 낱말이 모두 종류, 이름, 설명 가운데 있는 블록만 남기고 빈 묶음은 뺀다.
"""
function block_catalog_operation(project, input)
    words = split(lowercase(something(get(input, "search", nothing), "")))
    groups = JsonRecord[]
    for group in BLOCK_CATALOG
        blocks = isempty(words) ? group["blocks"] : filter(entry -> entry_matches(entry, words), group["blocks"])
        if !isempty(blocks)
            push!(groups, record("name" => group["name"], "title" => group["title"], "blocks" => blocks))
        end
    end
    return record("count" => sum(group -> length(group["blocks"]), groups; init=0), "groups" => groups)
end

function entry_matches(entry::JsonRecord, words)
    text = lowercase(string(entry["type"], " ", entry["model"], " ", entry["label"], " ", entry["text"]))
    return all(word -> occursin(word, text), words)
end
