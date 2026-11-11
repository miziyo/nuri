# 이름 있는 블록을 추가하고 스칼라 포트를 연결한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
이름 있는 블록과 스칼라 연결을 보관한다.

수식: `dX/dt = F(X,t)는 각 블록의 방정식과 연결로 구성된다.`

인자와 단위: 인자 없는 생성자는 빈 시스템을 만든다. 물리 단위는 블록별로 정의한다.
반환값: 블록 시스템을 반환한다.
오류: 인자 없는 생성자에는 별도 오류 조건이 없다.
"""
struct BlockSystem
    names::Vector{String}
    blocks::Vector{Block}
    connections::Dict{Tuple{Int, Int}, Tuple{Int, Int}}
end

function BlockSystem()
    return BlockSystem(String[], Block[], Dict{Tuple{Int, Int}, Tuple{Int, Int}}())
end

"""
시스템에 고유한 이름의 블록을 추가한다.

수식: `dX/dt = F(X,t)의 블록 목록에 block을 덧붙인다.`

인자와 단위: system은 BlockSystem, name은 문자열, block은 SI 단위의 Block 객체다.
반환값: 갱신한 system을 반환한다.
오류: 이미 사용 중인 name이면 ArgumentError를 던진다.
"""
function add_block!(system::BlockSystem, name::String, block::Block)
    if name in system.names
        throw(ArgumentError("duplicate block $name"))
    end
    push!(system.names, name)
    push!(system.blocks, block)
    return system
end

function block_index(system, name)
    index = findfirst(==(name), system.names)
    if isnothing(index)
        throw(ArgumentError("unknown block $name"))
    end
    return index
end

"""
출력 포트 하나를 입력 포트 하나에 연결한다.

수식: `u_to[in_port] = y_from[out_port].`

인자와 단위: from과 to는 (블록 이름, 1부터 시작하는 정수 포트)의 튜플이다. 신호 단위는 호출자가 일치시킨다.
반환값: 갱신한 system을 반환한다.
오류: 없는 블록, 잘못된 포트 또는 이미 연결된 입력에는 ArgumentError를 던진다.
"""
function connect!(system::BlockSystem, from, to)
    source_index = block_index(system, from[1])
    target_index = block_index(system, to[1])
    if !(from[2] isa Integer && 1 <= from[2] <= n_outputs(system.blocks[source_index]))
        throw(ArgumentError("invalid output port $(from[2]) on $(from[1])"))
    end
    if !(to[2] isa Integer && 1 <= to[2] <= n_inputs(system.blocks[target_index]))
        throw(ArgumentError("invalid input port $(to[2]) on $(to[1])"))
    end
    key = (target_index, to[2])
    if haskey(system.connections, key)
        throw(ArgumentError("input $(to[1]):$(to[2]) already connected"))
    end
    system.connections[key] = (source_index, from[2])
    return system
end
