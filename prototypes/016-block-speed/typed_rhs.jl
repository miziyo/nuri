# 시제품 016: 블록 종류를 컴파일러가 아는 우변 계산.
#
# 지금 main: system.blocks는 Vector{Block}(추상 타입)이다. 우변의 블록 반복마다
# 실행 중에 블록 종류를 찾아 함수를 고른다 (동적 호출). view 인자도 상자에 담겨 할당된다.
#
# 방식 A1 "tuple":   평가 순서대로 모든 블록 커널을 튜플 하나에 넣는다. 반복은 재귀로 펼친다.
#                     컴파일러가 블록마다 코드를 만든다 (블록 수에 비례하는 컴파일).
# 방식 A2 "grouped": 같은 구체 타입의 커널을 Vector 하나에 모은다. 묶음들은 튜플이다.
#                     평가 순서는 (묶음 번호, 묶음 안 위치) 목록이다. 묶음 번호는 if 사슬로
#                     고른다 (컴파일은 블록 종류 수에 비례).
#
# 두 방식 모두 블록 함수(simulation_output!, simulation_derivatives!)와 계산 순서는 그대로다.
# 그래서 결과가 main과 비트 단위로 같아야 한다.
#
# 사용: NURI_VARIANT=main|tuple|grouped 환경 변수를 정하고 이 파일을 include한다.

using NuriSystem
import NuriSystem as NS

const VARIANT = get(ENV, "NURI_VARIANT", "main")

# ------------------------------------------------------------ 원래 prepare_simulation 사본
# 원래 함수를 덮어쓰기 전에 같은 본문을 다른 이름으로 NuriSystem 안에 정의한다.
let source = read(joinpath(pkgdir(NuriSystem), "src", "simulate.jl"), String)
    start = findfirst("function prepare_simulation(system)", source)
    stop = findnext(r"\r?\nend\r?\n", source, first(start))
    body = source[first(start):last(stop)]
    body = replace(body, "function prepare_simulation(system)" => "function prepare_simulation_dynamic(system)")
    Core.eval(NS, Meta.parse(body))
end

# ------------------------------------------------------------ 블록 커널
struct BlockKernel{B, S, W}
    index::Int
    block::B
    internal_state::S
    workspace::W
    state_range::UnitRange{Int}
    direct_feedthrough::Bool
end

struct LoopKernel
    loop::NS.AlgebraicLoop
end

function kernel_output!(kernel::BlockKernel, base, state, t, dx)
    i = kernel.index
    if kernel.direct_feedthrough
        NS.inputs!(base.input_sources, base.y, base.u, i)
    end
    NS.simulation_output!(base.y[i], kernel.block, view(state, kernel.state_range), base.u[i], t,
        kernel.internal_state, kernel.workspace)
    return nothing
end

function kernel_output!(kernel::LoopKernel, base, state, t, dx)
    NS.solve_algebraic_loop!(base, kernel.loop, state, t)
    return nothing
end

function kernel_derivatives!(kernel::BlockKernel, base, state, t, dx)
    i = kernel.index
    NS.inputs!(base.input_sources, base.y, base.u, i)
    NS.simulation_derivatives!(view(dx, kernel.state_range), kernel.block, view(state, kernel.state_range),
        base.u[i], t, kernel.internal_state, kernel.workspace)
    return nothing
end

function make_kernel(base, i)
    block = base.system.blocks[i]
    return BlockKernel(i, block, base.internal_states[i], base.workspaces[i], base.ranges[i],
        NS.has_direct_feedthrough(block))
end

make_group_kernel(base, i::Int) = make_kernel(base, i)
make_group_kernel(base, loop::NS.AlgebraicLoop) = LoopKernel(loop)

# ------------------------------------------------------------ A1: 튜플 하나
struct TupleRHS{AllOutputs, RhsOutputs, Derivatives}
    base::NS.SystemRHS
    all_outputs::AllOutputs
    rhs_outputs::RhsOutputs
    derivatives::Derivatives
end

# 튜플의 첫 원소를 실행하고 나머지로 재귀한다. 컴파일러가 반복을 펼친다.
run_each!(operation, ::Tuple{}, base, state, t, dx) = nothing
function run_each!(operation, kernels::Tuple, base, state, t, dx)
    operation(first(kernels), base, state, t, dx)
    run_each!(operation, Base.tail(kernels), base, state, t, dx)
    return nothing
end

function tuple_rhs(base)
    all_outputs = Tuple(make_group_kernel(base, group) for group in base.groups)
    rhs_outputs = Tuple(make_group_kernel(base, group) for group in base.rhs_groups)
    derivatives = Tuple(make_kernel(base, i) for i in eachindex(base.system.blocks) if !isempty(base.ranges[i]))
    return TupleRHS(base, all_outputs, rhs_outputs, derivatives)
end

function NS.evaluate_outputs!(context::TupleRHS, groups, state, t)
    base = getfield(context, :base)
    if groups === base.rhs_groups
        run_each!(kernel_output!, getfield(context, :rhs_outputs), base, state, t, nothing)
    elseif groups === base.groups
        run_each!(kernel_output!, getfield(context, :all_outputs), base, state, t, nothing)
    else
        NS.evaluate_outputs!(base, groups, state, t)
    end
    return nothing
end

function (context::TupleRHS)(dx, state, t)
    base = getfield(context, :base)
    run_each!(kernel_output!, getfield(context, :rhs_outputs), base, state, t, nothing)
    fill!(dx, 0.0)
    run_each!(kernel_derivatives!, getfield(context, :derivatives), base, state, t, dx)
    return nothing
end

# ------------------------------------------------------------ A2: 종류별 묶음
struct GroupedRHS{Groups}
    base::NS.SystemRHS
    groups::Groups                       # 튜플: 묶음마다 Vector{구체 커널 타입}
    all_steps::Vector{Tuple{Int, Int}}   # 출력 평가 순서 (묶음 번호, 묶음 안 위치)
    rhs_steps::Vector{Tuple{Int, Int}}
    derivative_steps::Vector{Tuple{Int, Int}}
end

# 묶음 번호를 if 사슬로 골라 그 묶음의 커널을 실행한다. 사슬 길이는 블록 종류 수다.
run_in_group!(operation, ::Tuple{}, group_number, position, base, state, t, dx) =
    throw(ArgumentError("group number out of range"))
@inline function run_in_group!(operation, groups::Tuple, group_number, position, base, state, t, dx)
    if group_number == 1
        operation(first(groups)[position], base, state, t, dx)
        return nothing
    end
    run_in_group!(operation, Base.tail(groups), group_number - 1, position, base, state, t, dx)
    return nothing
end

# operation을 부르지 않고 넘기기만 하면 Julia는 특수화하지 않는다. where F로 특수화를 강제한다.
function run_steps!(operation::F, context::GroupedRHS, steps, state, t, dx) where {F}
    base = getfield(context, :base)
    groups = getfield(context, :groups)
    for (group_number, position) in steps
        run_in_group!(operation, groups, group_number, position, base, state, t, dx)
    end
    return nothing
end

function place_kernel!(kernel_types, members, kernel)
    kernel_type = typeof(kernel)
    group_number = findfirst(==(kernel_type), kernel_types)
    if group_number === nothing
        push!(kernel_types, kernel_type)
        push!(members, Any[])
        group_number = length(kernel_types)
    end
    push!(members[group_number], kernel)
    return (group_number, length(members[group_number]))
end

# 블록마다 커널을 한 번 만들고 (묶음 번호, 위치)를 블록 번호로 기억한다. 루프도 한 번씩만 만든다.
function grouped_rhs(base)
    kernel_types = DataType[]
    members = Vector{Any}[]
    block_place = [place_kernel!(kernel_types, members, make_kernel(base, i)) for i in eachindex(base.system.blocks)]
    loop_place = IdDict{NS.AlgebraicLoop, Tuple{Int, Int}}()
    for group in base.groups
        if group isa NS.AlgebraicLoop
            loop_place[group] = place_kernel!(kernel_types, members, LoopKernel(group))
        end
    end
    step_of(i::Int) = block_place[i]
    step_of(loop::NS.AlgebraicLoop) = loop_place[loop]
    all_steps = Tuple{Int, Int}[step_of(group) for group in base.groups]
    rhs_steps = Tuple{Int, Int}[step_of(group) for group in base.rhs_groups]
    derivative_steps = Tuple{Int, Int}[block_place[i] for i in eachindex(base.system.blocks) if !isempty(base.ranges[i])]
    groups = Tuple(collect(kernel_types[n], members[n]) for n in eachindex(kernel_types))
    return GroupedRHS(base, groups, all_steps, rhs_steps, derivative_steps)
end

function NS.evaluate_outputs!(context::GroupedRHS, groups, state, t)
    base = getfield(context, :base)
    if groups === base.rhs_groups
        run_steps!(kernel_output!, context, getfield(context, :rhs_steps), state, t, nothing)
    elseif groups === base.groups
        run_steps!(kernel_output!, context, getfield(context, :all_steps), state, t, nothing)
    else
        NS.evaluate_outputs!(base, groups, state, t)
    end
    return nothing
end

function (context::GroupedRHS)(dx, state, t)
    run_steps!(kernel_output!, context, getfield(context, :rhs_steps), state, t, nothing)
    fill!(dx, 0.0)
    run_steps!(kernel_derivatives!, context, getfield(context, :derivative_steps), state, t, dx)
    return nothing
end

# ------------------------------------------------------------ 공통: 원래 필드로 넘겨주기
const TypedRHS = Union{TupleRHS, GroupedRHS}

function Base.getproperty(context::TypedRHS, name::Symbol)
    return getproperty(getfield(context, :base), name)
end

function (context::TypedRHS)(state, t)
    dx = zeros(length(state))
    context(dx, state, t)
    return dx
end

if VARIANT == "tuple"
    Core.eval(NS, :(prepare_simulation(system) = Main.typed_prepare(system)))
    function typed_prepare(system)
        base, x = NS.prepare_simulation_dynamic(system)
        return tuple_rhs(base), x
    end
elseif VARIANT == "grouped"
    Core.eval(NS, :(prepare_simulation(system) = Main.typed_prepare(system)))
    function typed_prepare(system)
        base, x = NS.prepare_simulation_dynamic(system)
        return grouped_rhs(base), x
    end
elseif VARIANT != "main"
    throw(ArgumentError("unknown NURI_VARIANT $VARIANT"))
end

# ------------------------------------------------------------ 함수 장벽 (NURI_BARRIER=1)
# simulate 안에서는 우변의 구체 타입을 컴파일러가 모른다. 준비 뒤의 본문을 따로 함수로 빼면
# 그 함수가 우변 타입에 맞춰 한 번 컴파일되고, 안쪽 호출은 모두 정적 호출이 된다.
if get(ENV, "NURI_BARRIER", "0") == "1"
    let source = read(joinpath(pkgdir(NuriSystem), "src", "simulate.jl"), String)
        source = replace(source, "\r\n" => "\n")
        header = "function simulate(system::BlockSystem, method::ODEMethod; t_end, n_steps)"
        start = findfirst(header, source)
        stop = findnext("\nend\n", source, first(start))
        body = source[last(start) + 1:first(stop)]
        split_line = "    rhs, x = prepare_simulation(system)\n"
        head_part, tail_part = split(body, split_line)
        outer = header * head_part * split_line *
            "    return simulate_prepared(system, method, rhs, x, t_end, n_steps)\nend\n"
        inner = "function simulate_prepared(system, method, rhs, x, t_end, n_steps)\n" * tail_part * "end\n"
        Core.eval(NS, Meta.parse(inner))
        Core.eval(NS, Meta.parse(outer))
    end
end

# ------------------------------------------------------------ Sum 할당 없애기 (NURI_SUM_LOOP=1)
# 지금 Sum은 sum(signs .* u)로 임시 배열을 만든다 (블록마다 80 B). 같은 순서로 더하는 반복문으로 바꾼다.
if get(ENV, "NURI_SUM_LOOP", "0") == "1"
    function NS.outputs!(y, block::NS.Sum, x, u, t)
        total = 0.0
        for i in eachindex(block.signs)
            total += block.signs[i] * u[i]
        end
        y[1] = total
        return nothing
    end
end
