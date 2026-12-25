# 직접 전달 의존 그래프의 강결합 성분을 Tarjan 알고리즘으로 찾는다.

mutable struct TarjanTraversal
    next_index::Int
    visit_indices::Vector{Int}
    low_links::Vector{Int}
    stack::Vector{Int}
    on_stack::BitVector
    groups::Vector{Vector{Int}}
    known_outputs::Set{Tuple{Int, Int}}     # 상태만으로 이미 아는 출력 (블록, 포트). 의존으로 세지 않는다.
end

function visit_block!(system, i, traversal)
    visit_index = traversal.next_index
    traversal.next_index += 1
    traversal.visit_indices[i] = visit_index
    traversal.low_links[i] = visit_index
    push!(traversal.stack, i)
    traversal.on_stack[i] = true

    # 현재 입력을 읽는 블록만 연결된 원천 출력에 의존한다.
    block = system.blocks[i]
    # system.blocks의 원소형은 추상형 Block이라 컴파일러가 반환형을 모른다.
    # 지역 변수의 형을 정해 아래 반복문을 정적으로 컴파일한다.
    is_direct::Bool = has_direct_feedthrough(block)
    input_count::Int = n_inputs(block)
    if is_direct
        for port in 1:input_count
            source = system.connections[(i, port)]
            source_index = source[1]
            if source in traversal.known_outputs
                continue
            end
            if traversal.visit_indices[source_index] == 0
                # 아직 방문하지 않은 원천의 탐색이 끝나면 그 하위 경로의 최솟값을 전파한다.
                visit_block!(system, source_index, traversal)
                traversal.low_links[i] = min(traversal.low_links[i], traversal.low_links[source_index])
            elseif traversal.on_stack[source_index]
                # 스택에 남은 원천으로 향하는 간선에는 그 원천의 방문 번호를 쓴다.
                traversal.low_links[i] = min(traversal.low_links[i], traversal.visit_indices[source_index])
            end
        end
    end

    # 더 이른 미확정 블록에 닿지 못하면 i가 이 성분의 첫 블록이다.
    if traversal.low_links[i] == visit_index
        group = Int[]
        while true
            member = pop!(traversal.stack)
            traversal.on_stack[member] = false
            push!(group, member)
            if member == i
                break
            end
        end
        sort!(group)
        push!(traversal.groups, group)
    end
    return nothing
end

"""
    evaluation_groups(system) -> Vector{Vector{Int}}

직접 전달 의존 그래프의 강결합 성분을 원천이 먼저 오는 순서로 반환한다.

    yᵢ = gᵢ(xᵢ, uᵢ, t),  uᵢ[port] = y_source[source_port]

블록과 입력 포트를 번호순으로 방문한다. 한 성분 안의 블록 번호도 오름차순이다.
연결되지 않은 입력에는 `ArgumentError`를 던진다.
"""
function evaluation_groups(system)
    for (i, block) in enumerate(system.blocks)
        # 블록 함수의 반환형을 지역 변수에 정해 반복문을 정적으로 컴파일한다.
        input_count::Int = n_inputs(block)
        for port in 1:input_count
            if !haskey(system.connections, (i, port))
                throw(ArgumentError("unconnected input $(system.names[i]):$port"))
            end
        end
    end

    block_count = length(system.blocks)
    traversal = TarjanTraversal(1, zeros(Int, block_count), zeros(Int, block_count),
        Int[], falses(block_count), Vector{Int}[], Set{Tuple{Int, Int}}())
    for i in eachindex(system.blocks)
        if traversal.visit_indices[i] == 0
            visit_block!(system, i, traversal)
        end
    end
    return traversal.groups
end

"""
    split_loop(system, group) -> Vector

대수 고리로 보이는 묶음에서 상태만으로 정해지는 출력을 먼저 구한다고 보고 다시 나눈다.
`StateOutputs`, 블록 번호, 남은 `AlgebraicLoop`를 실행할 차례로 늘어놓는다.
"""
function split_loop(system, group)
    state_ports = Dict{Int, Vector{Int}}(i => state_only_outputs(system.blocks[i]) for i in group)
    known_outputs = Set{Tuple{Int, Int}}()
    for i in group
        input_count::Int = n_inputs(system.blocks[i])
        for port in 1:input_count
            source_index, source_port = system.connections[(i, port)]
            if source_port in get(state_ports, source_index, Int[])
                push!(known_outputs, (source_index, source_port))
            end
        end
    end
    if isempty(known_outputs)
        return Any[AlgebraicLoop(system, group)]
    end

    # 묶음 밖의 블록은 이미 끝난 것으로 표시해 탐색하지 않는다.
    block_count = length(system.blocks)
    traversal = TarjanTraversal(1, fill(-1, block_count), zeros(Int, block_count),
        Int[], falses(block_count), Vector{Int}[], known_outputs)
    traversal.visit_indices[group] .= 0
    for i in group
        if traversal.visit_indices[i] == 0
            visit_block!(system, i, traversal)
        end
    end
    steps = Any[StateOutputs(i) for i in sort!(unique(first.(collect(known_outputs))))]
    for part in traversal.groups
        push!(steps, is_algebraic_loop(system, part, known_outputs) ? AlgebraicLoop(system, part, known_outputs) :
            only(part))
    end
    return steps
end

function is_algebraic_loop(system, group, known_outputs=())
    if length(group) > 1
        return true
    end
    i = only(group)
    block = system.blocks[i]
    # 블록 함수의 반환형을 지역 변수에 정해 반복문을 정적으로 컴파일한다.
    is_direct::Bool = has_direct_feedthrough(block)
    input_count::Int = n_inputs(block)
    if is_direct
        for port in 1:input_count
            source = system.connections[(i, port)]
            if source[1] == i && source ∉ known_outputs
                return true
            end
        end
    end
    return false
end
