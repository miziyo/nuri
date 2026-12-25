# 식 부품의 모드: 모드마다 다른 식을 쓰고, 조건이 참이 되는 순간에 모드와 속도를 바꾼다.

"""
    EquationTransition(from, to, condition, velocity)

모드 번호 `from`에서 `to`로 가는 전환이다. `condition`은 여유 g를 주는 식이고 g > 0이면 조건이 참이다.
`velocity`는 전환 순간에 맞출 포트 1과 2의 상대 속도 식이다. 속도를 바꾸지 않으면 `nothing`이다.
"""
struct EquationTransition
    from::Int
    to::Int
    condition::Any
    velocity::Any
end

"""
    EquationModes

식 부품의 모드 정보다. `guard_steps`와 `velocity_steps`는 전환마다 여유와 목표 속도의 줄 번호 (없으면 0),
`mode_leaf`는 모드 번호를 넣는 줄, `switched_equation`은 모드에 따라 바뀌는 식의 번호다 (속도를 맞추는 전환이 있을 때만 쓴다).
"""
struct EquationModes
    names::Vector{String}
    transitions::Vector{EquationTransition}
    guard_steps::Vector{Int}
    velocity_steps::Vector{Int}
    mode_leaf::Int
    switched_equation::Int
end

EquationModes() = EquationModes(String[], EquationTransition[], Int[], Int[], 0, 0)

# 충격량을 구할 때 잠깐 쓰는 모드. 포트 1로 들어가는 흐름이 0과 1이다.
const EQUATION_FREE_MODE = -1
const EQUATION_PROBE_MODE = -2

"""
    margin_expression(node)

조건식을 참이면 양수인 여유 g의 식으로 바꾼다: `a > b`는 a − b, `a < b`는 b − a, `&&`는 작은 쪽, `||`는 큰 쪽이다.
"""
function margin_expression(node)
    if node isa Expr && node.head in (:&&, :||)
        return Expr(:call, node.head === :&& ? :min : :max, margin_expression.(node.args)...)
    elseif node isa Expr && node.head === :block
        parts = filter(part -> !isa(part, LineNumberNode), node.args)
        if length(parts) == 1
            return margin_expression(parts[1])
        end
    elseif node isa Expr && node.head === :call
        operation = node.args[1]
        if operation in (:>, :>=)
            return Expr(:call, :-, node.args[2], node.args[3])
        elseif operation in (:<, :<=)
            return Expr(:call, :-, node.args[3], node.args[2])
        elseif operation in (:&, :|)
            return Expr(:call, operation === :& ? :min : :max, margin_expression.(node.args[2:end])...)
        elseif operation === :!
            return Expr(:call, :*, -1.0, margin_expression(node.args[2]))
        end
    end
    throw(ArgumentError("transition conditions need <, >, &&, || or !, got $(node)"))
end

"""
    equation_transition(text, names)

`"모드 -> 모드: 조건"` 또는 `"모드 -> 모드: 조건; velocity = 식"`을 읽는다.
"""
function equation_transition(text, names)
    found = match(r"^\s*(\w+)\s*->\s*(\w+)\s*:([^;]+?)(?:;\s*velocity\s*=([^;]+))?\s*$", string(text))
    if found === nothing
        throw(ArgumentError("transition $(repr(text)) must look like \"free -> locked: v < 0; velocity = 0\""))
    end
    ends = map(name -> findfirst(==(name), names), found.captures[1:2])
    if any(isnothing, ends)
        throw(ArgumentError("transition $(repr(text)) uses a mode that is not in modes"))
    end
    velocity = found.captures[4] === nothing ? nothing : read_expression(strip(found.captures[4]))
    return EquationTransition(ends..., margin_expression(read_expression(strip(found.captures[3]))), velocity)
end

mentions_mode(node) = node === :mode || (node isa Expr && any(mentions_mode, node.args))

# 속도를 맞추는 전환이 있으면 자유 모드에서 끌 식을 찾는다.
function switched_equation(transitions, nodes, flow_steps)
    if all(transition -> transition.velocity === nothing, transitions)
        return 0
    end
    switched = findall(mentions_mode, nodes)
    if length(switched) != 1 || isempty(flow_steps) || flow_steps[1] == 0
        throw(ArgumentError("transitions with a velocity need one equation that uses mode and a flow at the first port"))
    end
    return only(switched)
end
