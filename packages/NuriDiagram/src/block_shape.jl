# 블록의 겉모양: 포트, 신호 입력, 신호 출력. 그림, 선 검사, 그래프 이름이 모두 이것을 쓴다.

"""
    DiagramTerminal(name, domain, unit)

블록에서 선을 잇는 자리 하나. 물리 포트는 `domain`이 분야 이름 (예: `"electrical"`)이고 `unit`은 비어 있다.
신호 입력과 출력은 `domain`이 `"signal"`이고 `unit`은 SI 단위 글이다 (모르면 빈 글).
"""
struct DiagramTerminal
    name::String
    domain::String
    unit::String
end

"""
    BlockShape(ports, inputs, outputs)

블록 하나의 물리 포트, 신호 입력, 신호 출력. 차례는 케이스의 `nodes`와 풀이의 입출력 번호와 같다.
"""
struct BlockShape
    ports::Vector{DiagramTerminal}
    inputs::Vector{DiagramTerminal}
    outputs::Vector{DiagramTerminal}
end

# 물리 분야 타입의 이름 (docs/tasks/170-diagram-screen.md의 "이름").
const DOMAIN_NAMES = IdDict{Any, String}(
    NuriNetwork.Electrical => "electrical",
    NuriNetwork.MechanicalTranslational => "translational",
    NuriNetwork.MechanicalTranslationalPB => "translational_position",
    NuriNetwork.MechanicalRotational => "rotational",
    NuriNetwork.MechanicalRotationalAB => "rotational_angle",
    NuriNetwork.Thermal => "thermal",
    NuriNetwork.Magnetic => "magnetic",
    NuriNetwork.IsothermalLiquid => "isothermal_liquid",
    NuriNetwork.Hydraulic => "hydraulic",
    NuriNetwork.ThermalLiquid => "thermal_liquid",
    NuriNetwork.Gas => "gas",
    NuriNetwork.MoistAir => "moist_air",
    NuriNetwork.MoistAirSourceEnergy => "moist_air_source",
    # 혼합 습공기는 화면에서 습공기와 같은 연결이다 (회로망 하나의 습공기 부품은 모두 같은 분야로 만들어진다).
    NuriNetwork.MixtureAir => "moist_air",
    NuriNetwork.MixtureSourceEnergy => "moist_air_source",
    NuriNetwork.TwoPhase => "two_phase",
    NuriNetwork.PhysicalSignal => "physical_signal",
)

# 식 부품의 사용자 분야는 이름마다 타입이 다르다.
domain_name(domain) = get(DOMAIN_NAMES, domain) do
    return domain <: NuriNetwork.CustomDomain ? "custom $(only(domain.parameters))" : throw(KeyError(domain))
end

# 이름을 붙이기 전의 겉모양: 포트의 분야, 입력의 수, 출력의 수.
struct TerminalCounts
    domains::Vector{String}
    inputs::Int
    outputs::Int
end

"""
    block_shape(params::AbstractDict; kind="") -> BlockShape

케이스의 표 하나 (`type`과 값, `name`과 `nodes`는 있어도 된다)로 블록을 만들어 포트와 신호를 센다.
포트의 수는 풀이가 읽는 `nodes`의 수와 같다: 꼬리가 있는 짝 절점은 앞의 포트에 합친다.

`kind`는 `"component"` (회로망 부품)나 `"block"` (신호 블록)이다. 적지 않으면 같은 이름의 부품이 있을 때
부품으로 본다 (`switch`는 둘 다 있다). 블록을 만들 수 없으면 `ArgumentError`를 던진다.
"""
function block_shape(params::AbstractDict; kind::AbstractString="")
    type = get(params, "type", nothing)
    if !isa(type, AbstractString)
        throw(ArgumentError("블록에 type이 없습니다"))
    end
    chosen_kind = isempty(kind) ? default_block_kind(type) : String(kind)
    block = build_block(params, String(type), chosen_kind)
    counts = Base.invokelatest(terminal_counts, block)::TerminalCounts
    return named_shape(String(type), chosen_kind, block, counts)
end

is_network_component(type::AbstractString) =
    hasproperty(NuriNetwork.NETWORK_COMPONENT_TYPES, Symbol(type)) || haskey(NuriNetwork.LANE_COMPONENT_TYPES, type)

default_block_kind(type::AbstractString) = is_network_component(type) ? "component" : "block"

# 케이스의 표로 부품이나 신호 블록을 만든다.
function build_block(params::AbstractDict, type::String, kind::String)
    if kind == "component" ? !is_network_component(type) : !haskey(NuriSystem.BLOCK_TYPES, type)
        throw(ArgumentError("$(repr(type))$(kind == "component" ? " 부품" : " 블록")이 없습니다"))
    end
    try
        if kind == "component"
            return Base.invokelatest(NuriNetwork.filtered_component_from_params, NuriNetwork.without_signal_nodes(params))
        end
        named = haskey(params, "name") ? params : merge(Dict{String, Any}(params), Dict{String, Any}("name" => type))
        return Base.invokelatest(NuriSystem.BLOCK_TYPES[type], named)
    catch exception
        if exception isa InterruptException
            rethrow()
        end
        throw(ArgumentError("$type 블록을 만들 수 없습니다: $(construction_message(exception))"))
    end
end

# 생성자가 던진 오류를 한 줄로 줄인다. 형이 맞지 않는 값은 MethodError로 온다.
construction_message(exception::ArgumentError) = exception.msg
construction_message(exception::UndefKeywordError) = "$(exception.var) 값이 필요합니다"
construction_message(exception::Union{MethodError, TypeError, InexactError}) = "값의 종류가 맞지 않습니다"
construction_message(exception) = String(first(split(sprint(showerror, exception), '\n')))

# 부품마다 타입이 다르므로 아래 함수들은 타입마다 따로 번역하지 않게 @nospecialize를 쓴다.
terminal_counts(@nospecialize(block::NuriSystem.Block)) = TerminalCounts(String[], NuriSystem.n_inputs(block), NuriSystem.n_outputs(block))

function terminal_counts(@nospecialize(component::NuriNetwork.Component))
    domains = tuple_items(NuriNetwork.port_domains(component))
    suffixes = tuple_items(NuriNetwork.port_node_suffixes(component))
    return TerminalCounts(user_port_domains(domains, suffixes), NuriNetwork.component_inputs(component),
        NuriNetwork.component_outputs(component))
end

# 튜플을 길이마다 번역하지 않고 목록으로 옮긴다.
tuple_items(@nospecialize(items::Tuple)) = Any[getfield(items, position) for position in 1:nfields(items)]

function user_port_domains(domains::Vector{Any}, suffixes::Vector{Any})
    names = String[]
    for (domain, suffix) in zip(domains, suffixes)
        if isempty(suffix)
            push!(names, domain_name(domain))
        end
    end
    return names
end

# 합성 부품의 신호는 하위 부품의 신호를 더하는 차례로 이은 것이다. 짝 절점이 있는 분야는 합성 부품의 바깥 포트에
# 쓰이지 않지만, 쓰더라도 짝은 이름이 없는 분야이므로 빠진다.
function terminal_counts(@nospecialize(composite::NuriNetwork.CompositeComponent))
    domains = String[]
    for domain in tuple_items(NuriNetwork.composite_port_domains(composite))
        if haskey(DOMAIN_NAMES, domain)
            push!(domains, DOMAIN_NAMES[domain])
        end
    end
    parts = NuriNetwork.composite_parts(composite)
    components = Any[getfield(parts[position], 2) for position in 1:length(parts)]
    return TerminalCounts(domains, signal_counts(components)...)
end

# 부품을 차례로 더했을 때의 입력과 출력의 수.
function signal_counts(components)
    inputs = 0
    outputs = 0
    for component in components
        inputs += NuriNetwork.component_inputs(component)::Int
        outputs += NuriNetwork.component_outputs(component)::Int
    end
    return inputs, outputs
end

# 포트의 수를 알려 주는 함수 없이 자기 `add_component!`로 펼치는 조립품 (작동기, 냉각판, 여러 칸 관).
const MAXIMUM_ASSEMBLY_PORTS = 64

"""
    terminal_counts(assembly)

조립품을 빈 회로망에 더해 보고, 받아들인 절점의 수와 절점의 분야를 읽는다. 풀이가 하는 일과 같다.
"""
function terminal_counts(@nospecialize(assembly))
    for port_count in 1:MAXIMUM_ASSEMBLY_PORTS
        nodes = ["port$i" for i in 1:port_count]
        network = NuriNetwork.PhysicalNetwork()
        if !applicable(NuriNetwork.add_component!, network, "part", assembly, nodes...)
            continue
        end
        try
            NuriNetwork.add_component!(network, "part", assembly, nodes...)
        catch exception
            # 절점의 수가 다르면 ArgumentError가 온다.
            if exception isa ArgumentError
                continue
            end
            rethrow()
        end
        return assembly_counts(network, nodes)
    end
    throw(ArgumentError("$(nameof(typeof(assembly)))의 포트를 셀 수 없습니다"))
end

function assembly_counts(network::NuriNetwork.PhysicalNetwork, nodes)
    unused = filter(node -> !haskey(network.nodes, node), nodes)
    if !isempty(unused)
        throw(ArgumentError("쓰지 않는 포트가 있습니다: $(join(unused, ", "))"))
    end
    domains = [domain_name(network.node_domains[network.nodes[node]]) for node in nodes]
    return TerminalCounts(domains, signal_counts(network.components)...)
end
