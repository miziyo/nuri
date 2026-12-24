# 블록의 이름을 검사하고 짓고, 이름이 틀렸을 때 비슷한 이름을 알려 준다. 풀이의 영어 오류도 여기서 우리말로 옮긴다.

const DOMAIN_TITLES = Dict(
    "electrical" => "전기", "translational" => "병진", "translational_position" => "병진 (위치)", "rotational" => "회전",
    "rotational_angle" => "회전 (각도)", "thermal" => "열", "magnetic" => "자기", "isothermal_liquid" => "등온 액체",
    "hydraulic" => "유압", "thermal_liquid" => "열액체", "gas" => "기체", "moist_air" => "습공기",
    "moist_air_source" => "습공기 원천", "two_phase" => "2상 유체", "signal" => "신호")

domain_title(domain::AbstractString) = get(DOMAIN_TITLES, domain, String(domain))

const NODE_SUFFIXES = ("#T", "#W", "#U", "#G", "#D")
const LONGEST_NAME_LIST = 30

# 후보가 많으면 (블록 종류) 가까운 이름만 보인다.
function nearest_names(name::AbstractString, candidates)
    if length(candidates) <= LONGEST_NAME_LIST
        return NuriOperations.name_hint(name, candidates)
    end
    wanted = lowercase(name)
    distance(candidate) = occursin(wanted, candidate) && !isempty(wanted) ? 0 : NuriOperations.edit_distance(wanted, lowercase(candidate))
    nearest = first(sort(collect(candidates); by=candidate -> (distance(candidate), candidate)), 6)
    return "비슷한 이름: $(join(nearest, ", "))"
end

"""
    check_block_name(model, name, network; except="")

새 이름을 검사한다. `network`가 비어 있으면 신호 블록의 이름이다. `except`는 이름을 바꾸는 블록의 id다.
"""
function check_block_name(model::DiagramModel, name, network::String; except::String="")
    if !isa(name, AbstractString) || isempty(strip(name)) || strip(name) != name || any(iscntrl, name)
        throw(OperationError("invalid_name", "블록의 이름은 앞뒤에 빈칸이 없는 글입니다"; hint="예: \"R1\""))
    end
    found = findfirst(character -> character in ('/', ':'), name)
    if found !== nothing
        throw(OperationError("invalid_name", "블록의 이름에 '$(name[found])'을(를) 쓸 수 없습니다: $(name)"; hint="망과 부품, 블록과 번호를 가르는 글자입니다."))
    elseif name == GROUND_NODE
        throw(OperationError("invalid_name", "ground는 기준 절점의 이름이라 블록의 이름으로 쓸 수 없습니다"))
    elseif any(suffix -> endswith(name, suffix), NODE_SUFFIXES)
        throw(OperationError("invalid_name", "블록의 이름은 $(join(NODE_SUFFIXES, ", "))로 끝날 수 없습니다: $(name)"; hint="풀이가 짝 절점에 쓰는 꼬리입니다."))
    end
    id = isempty(network) ? String(name) : "$(network)/$(name)"
    if id != except && id in taken_ids(model, network)
        throw(OperationError("duplicate_name", "이미 있는 이름입니다: $(name)"; hint="다른 이름을 쓰십시오."))
    end
    return String(name)
end

# 신호 블록은 망과도 이름이 겹치면 안 된다.
function taken_ids(model::DiagramModel, network::String)
    ids = Set{String}(block.id for block in model.blocks if block.network == network)
    if isempty(network)
        union!(ids, (network.name for network in model.networks))
    end
    return ids
end

# 이름이 없으면 종류에 번호를 붙인다: resistor1, resistor2, …
function new_block_name(model::DiagramModel, type::AbstractString, network::String)
    taken = taken_ids(model, network)
    prefix = isempty(network) ? "" : "$(network)/"
    number = 1
    while "$(prefix)$(type)$(number)" in taken
        number += 1
    end
    return "$(type)$(number)"
end

"망에서 쓰지 않은 절점 이름 `count`개: n1, n2, …"
function fresh_nodes(network::DiagramNetwork, count::Int)
    used = Set{String}()
    for block in network.blocks
        union!(used, written_nodes(block))
    end
    names = String[]
    number = 1
    while length(names) < count
        name = "n$(number)"
        if name ∉ used
            push!(names, name)
        end
        number += 1
    end
    return names
end

is_automatic_node(node::AbstractString) = occursin(r"^n[0-9]+$", node)

# ---- 풀이의 오류 ----

const REASON_PATTERNS = [
    r"^block \S+ missing key (\S+)$" => (key,) -> "값 $(key)이(가) 필요합니다",
    r"^unknown parameter (\S+); available: (.*)$"s => (key, names) -> "모르는 값 $(key)입니다. 쓸 수 있는 값: $(names)",
    r"^unknown type (\S+); available: "s => (type, ) -> "모르는 블록 종류 $(type)입니다",
    r"^domain parameter sources (\S+) and (\S+) share a connected group$" => (first, second) -> "$(first)과(와) $(second)이(가) 같은 유체 회로의 물성을 두 번 정합니다. 하나만 남기십시오",
    r"^inconsistent initial displacement link on component (\S+)$" => (name, ) -> "$(name)의 시작 위치가 다른 부품이 정한 시작 위치와 맞지 않습니다",
    r"^unconnected input (\S+)$" => (name, ) -> "신호 입력 $(name)이(가) 이어지지 않았습니다",
]

"풀이가 던진 오류 글을 우리말로 옮긴다. 모르는 글은 풀이의 말임을 밝히고 그대로 보인다."
function korean_reason(message::AbstractString)
    # block_shape가 앞에 붙인 말은 떼고 까닭만 옮긴다.
    wrapped = match(r"^\S+ 블록을 만들 수 없습니다: (.*)$"s, message)
    if wrapped !== nothing
        return korean_reason(wrapped.captures[1])
    end
    for (pattern, write_reason) in REASON_PATTERNS
        found = match(pattern, message)
        if found !== nothing
            return write_reason(found.captures...)
        end
    end
    if occursin(r"\p{Hangul}", message)
        return String(message)
    end
    return "이 값으로는 만들 수 없습니다: $(message)"
end
