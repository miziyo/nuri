# 블록 커널을 구체 타입별로 저장하고 의존 순서대로 평가한다.

struct BlockKernel{BlockType, InternalState, Workspace}
    index::Int
    block::BlockType
    internal_state::InternalState
    workspace::Workspace
    state_range::UnitRange{Int}
    direct_feedthrough::Bool
end

struct LoopKernel
    loop::AlgebraicLoop
end

struct StateOutputKernel{BlockType}
    index::Int
    block::BlockType
    state_range::UnitRange{Int}
end

function kernel_output!(kernel::StateOutputKernel, context, state, t, dx)
    state_outputs!(context.y[kernel.index], kernel.block, view(state, kernel.state_range), t)
    return nothing
end

function kernel_output!(kernel::BlockKernel, context, state, t, dx)
    i = kernel.index
    # 현재 입력이 출력에 직접 영향을 주는 블록만 연결된 출력을 읽는다.
    if kernel.direct_feedthrough
        inputs!(context.input_sources, context.y, context.u, i)
    end
    # 중앙 상태의 해당 구간에서 블록 출력을 계산한다.
    simulation_output!(context.y[i], kernel.block, view(state, kernel.state_range),
        context.u[i], t, kernel.internal_state, kernel.workspace)
    return nothing
end

function kernel_output!(kernel::LoopKernel, context, state, t, dx)
    # 루프에 속한 출력은 찢기 변수의 Newton 반복으로 함께 구한다.
    solve_algebraic_loop!(context, kernel.loop, state, t)
    return nothing
end

function kernel_derivatives!(kernel::BlockKernel, context, state, t, dx)
    i = kernel.index
    # 미분에 필요한 입력을 앞서 계산한 출력에서 읽는다.
    inputs!(context.input_sources, context.y, context.u, i)
    # 블록의 상태 미분을 중앙 미분 벡터의 해당 구간에 쓴다.
    simulation_derivatives!(view(dx, kernel.state_range), kernel.block,
        view(state, kernel.state_range), context.u[i], t, kernel.internal_state, kernel.workspace)
    return nothing
end

function run_in_group!(operation, kernel_groups::Tuple{}, group_number, position, context, state, t, dx)
    throw(ArgumentError("kernel group number out of range"))
end

# 튜플의 꼬리마다 타입이 다르다. 재귀를 인라인하면 각 분기에서 구체 커널 타입이 드러난다.
@inline function run_in_group!(operation, kernel_groups::Tuple, group_number, position, context, state, t, dx)
    if group_number == 1
        operation(first(kernel_groups)[position], context, state, t, dx)
        return nothing
    end
    # 첫 묶음을 제외하고 남은 튜플에서 번호를 하나 줄여 찾는다.
    run_in_group!(operation, Base.tail(kernel_groups), group_number - 1, position, context, state, t, dx)
    return nothing
end

# 연산을 직접 부르지 않고 넘기므로 where {F}로 함수 타입에 따른 특수화를 강제한다.
# @noinline은 반복문을 별도 함수로 유지하여 시제품과 같은 인라인 경계를 둔다.
@noinline function run_steps!(operation::F, context::SystemRHS, steps, state, t, dx) where {F}
    kernel_groups = context.kernel_groups
    for (group_number, position) in steps
        run_in_group!(operation, kernel_groups, group_number, position, context, state, t, dx)
    end
    return nothing
end

function place_kernel!(kernel_types, members, kernel)
    # 처음 나온 타입이면 묶음을 열고, 이미 나온 타입이면 기존 묶음을 찾는다.
    kernel_type = typeof(kernel)
    group_number = findfirst(==(kernel_type), kernel_types)
    if isnothing(group_number)
        push!(kernel_types, kernel_type)
        push!(members, Any[])
        group_number = length(kernel_types)
    end
    # 저장 위치를 돌려주어 평가 순서에서 같은 커널을 다시 가리킬 수 있게 한다.
    group = members[group_number]
    push!(group, kernel)
    return (group_number, length(group))
end

kernel_step(i::Int, block_steps, loop_steps) = block_steps[i]
kernel_step(group::Union{AlgebraicLoop, StateOutputs}, block_steps, loop_steps) = loop_steps[group]

function build_kernel_groups(blocks, groups, rhs_groups, ranges, internal_states, workspaces)
    kernel_types = DataType[]
    members = Vector{Any}[]
    block_steps = Vector{Tuple{Int, Int}}(undef, length(blocks))
    # 블록 번호 순서로 커널을 하나씩 만든다. 내부 상태와 작업 공간은 기존 객체를 공유한다.
    for (i, block) in enumerate(blocks)
        kernel = BlockKernel(i, block, internal_states[i], workspaces[i], ranges[i],
            has_direct_feedthrough(block))
        block_steps[i] = place_kernel!(kernel_types, members, kernel)
    end

    # 대수 루프와 상태 출력 단계마다 하나의 커널을 넣고 그 객체로 위치를 찾을 수 있게 한다.
    loop_steps = IdDict{Any, Tuple{Int, Int}}()
    for group in groups
        if group isa AlgebraicLoop
            loop_steps[group] = place_kernel!(kernel_types, members, LoopKernel(group))
        elseif group isa StateOutputs
            loop_steps[group] = place_kernel!(kernel_types, members,
                StateOutputKernel(group.block, blocks[group.block], ranges[group.block]))
        end
    end

    # 각 묶음의 저장 타입을 커널의 구체 타입으로 바꾼 뒤 순서대로 튜플에 넣는다.
    kernel_groups = Tuple(collect(kernel_types[i], members[i]) for i in eachindex(kernel_types))

    # 출력은 연결의 평가 순서를 따르고, 미분은 상태가 있는 블록의 번호 순서를 따른다.
    all_steps = Tuple{Int, Int}[kernel_step(group, block_steps, loop_steps) for group in groups]
    rhs_steps = Tuple{Int, Int}[kernel_step(group, block_steps, loop_steps) for group in rhs_groups]
    derivative_steps = Tuple{Int, Int}[block_steps[i] for i in eachindex(ranges) if !isempty(ranges[i])]
    return kernel_groups, all_steps, rhs_steps, derivative_steps
end
