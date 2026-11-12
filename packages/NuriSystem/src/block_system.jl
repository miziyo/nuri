# 이름 있는 블록을 추가하고 스칼라 포트를 연결한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    BlockSystem()

이름 있는 블록과 스칼라 포트 연결을 보관하는 빈 시스템을 만든다.
블록별 SI 단위의 상태를 모아 전체 미분 방정식을 구성한다.

    dX/dt = F(X,t)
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
    add_block!(system::BlockSystem, name::String, block::Block)

시스템에 고유한 이름의 블록을 추가하고 갱신한 `system`을 반환한다.

# 인자
- `system`: 블록과 연결을 보관할 시스템.
- `name`: 시스템에서 고유한 블록 이름.
- `block`: 상태와 신호에 SI 단위를 사용하는 블록.

이미 사용 중인 이름이면 `ArgumentError`를 던진다.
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
    connect!(system::BlockSystem, from, to)

출력 포트 하나를 입력 포트 하나에 연결하고 갱신한 `system`을 반환한다.

    u_to[in_port] = y_from[out_port]

# 인자
- `system`: 연결할 블록을 보관한 시스템.
- `from`, `to`: (블록 이름, 1부터 시작하는 정수 포트) 튜플.

신호의 SI 단위는 호출자가 일치시킨다.
없는 블록, 잘못된 포트 또는 이미 연결된 입력에는 `ArgumentError`를 던진다.
"""
function connect!(system::BlockSystem, from, to)
    source_index = block_index(system, from[1])
    target_index = block_index(system, to[1])
    if !isa(from[2], Integer) || from[2] < 1 || from[2] > n_outputs(system.blocks[source_index])
        throw(ArgumentError("invalid output port $(from[2]) on $(from[1])"))
    end
    if !isa(to[2], Integer) || to[2] < 1 || to[2] > n_inputs(system.blocks[target_index])
        throw(ArgumentError("invalid input port $(to[2]) on $(to[1])"))
    end
    key = (target_index, to[2])
    if haskey(system.connections, key)
        throw(ArgumentError("input $(to[1]):$(to[2]) already connected"))
    end
    system.connections[key] = (source_index, from[2])
    return system
end
