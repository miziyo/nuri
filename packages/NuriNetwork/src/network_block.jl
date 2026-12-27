# 회로망을 중앙 적분기가 호출하는 블록 하나로 만든다.

struct ComponentEntry{C <: Component}
    component::C
    view::LocalView
    index::Int
end

"""
    NetworkBlock(network; linear_solver=:auto)

회로망을 복사하고 F(z;x,u,t) = 0의 해로 dx/dt, 출력 y와 감시 함수 g를 계산하는 블록을 만든다.
입력, 출력, 상태, 감시 함수의 번호는 부품 추가 순서를 따른다.
`:auto`는 대수 미지수 100개 이상이면 희소 LU를 고른다. `:dense`와 `:sparse`는 경로를 고정한다.
"""
struct NetworkBlock{G <: Tuple, S <: NetworkLinearSolver} <: NuriSystem.Block
    groups::G
    components::Vector{Component}
    names::Vector{String}
    views::Vector{LocalView}
    initial::Vector{Float64}
    initial_algebraic::Vector{Float64}
    directions::Vector{Int}
    rest_directions::Vector{Int}
    owners::Vector{Int}
    initial_modes::Vector{Int}
    unknowns::Int
    input_count::Int
    output_count::Int
    linear::Bool
    state_dependent_coefficients::Bool
    linear_solver::S
    dependencies::Union{Nothing, NetworkDependencies}
end

function NetworkBlock(network::PhysicalNetwork; linear_solver=:auto)
    if isempty(network.components)
        throw(ArgumentError("cannot build a network with no components"))
    end
    network_copy = deepcopy(network)
    network_copy.components .= resolve_domain_parameters(network_copy)
    layout = network_layout(network_copy)
    groups = group_components(network_copy.components, layout.views)
    solver = network_linear_solver(linear_solver, layout.internal_end)
    # 절점은 분야의 공칭값에서, 내부 미지수는 부품의 시작값 (기본 0)에서 시작한다.
    initial_algebraic = zeros(layout.internal_end)
    for (i, domain) in enumerate(network_copy.node_domains)
        initial_algebraic[i] = nominal_across(domain)
    end
    for (i, component) in reverse(collect(enumerate(network_copy.components)))
        for (port, start) in enumerate(initial_across(component))
            node = port_node(layout.views[i], port)
            if start !== nothing && node != 0
                initial_algebraic[node] = start
            end
        end
        initial_algebraic[layout.views[i].internals] .= initial_internals(component)
    end
    start_point = NetworkPoint(initial_algebraic, layout.initial, zeros(layout.input_end), 0.0)
    for (i, component) in enumerate(network_copy.components)
        refine_starts!(initial_algebraic, component, layout.views[i], start_point, layout.modes[i])
    end
    block = NetworkBlock(groups, network_copy.components, network_copy.names, layout.views,
        layout.initial, initial_algebraic, layout.directions, layout.rest_directions, layout.owners, layout.modes,
        layout.internal_end, layout.input_end, layout.output_end, all(is_linear, network_copy.components),
        any(has_state_dependent_coefficients, network_copy.components), solver, nothing)
    dependencies = network_dependencies(block)
    if dependencies === nothing
        return block
    end
    return NetworkBlock(block.groups, block.components, block.names, block.views,
        block.initial, block.initial_algebraic, block.directions, block.rest_directions, block.owners, block.initial_modes,
        block.unknowns, block.input_count, block.output_count, block.linear, block.state_dependent_coefficients,
        solver, dependencies)
end

function group_components(components, views)
    groups = Vector[]
    group_numbers = Dict{DataType, Int}()
    for (i, component) in enumerate(components)
        number = get!(group_numbers, typeof(component)) do
            push!(groups, ComponentEntry{typeof(component)}[])
            return length(groups)
        end
        push!(groups[number], ComponentEntry(component, views[i], i))
    end
    return Tuple(groups)
end

NuriSystem.n_inputs(block::NetworkBlock) = block.input_count
NuriSystem.n_outputs(block::NetworkBlock) = block.output_count
NuriSystem.n_states(block::NetworkBlock) = length(block.initial)
NuriSystem.initial_state(block::NetworkBlock) = copy(block.initial)
NuriSystem.n_events(block::NetworkBlock) = length(block.directions)
NuriSystem.event_directions(block::NetworkBlock) = copy(block.directions)
NuriSystem.event_terminal(block::NetworkBlock) = fill(true, length(block.directions))

function NuriSystem.has_direct_feedthrough(block::NetworkBlock)
    return block.input_count > 0 && any(!isempty, NuriSystem.output_dependencies(block)[2])
end

function NuriSystem.simulation_internal_state(block::NetworkBlock{<:Tuple, DenseNetworkSolver})
    foreach(forget_component_history!, block.components)
    return NetworkWorkspace(copy(block.initial_algebraic), block.initial_modes, length(block.initial),
        block.input_count, length(block.directions))
end

function NuriSystem.simulation_internal_state(block::NetworkBlock{<:Tuple, SparseNetworkSolver})
    foreach(forget_component_history!, block.components)
    return SparseNetworkWorkspace(block)
end

NuriSystem.records_history(block::NetworkBlock) = any(has_delays, block.components)

function NuriSystem.record_history!(work::Union{NetworkWorkspace, SparseNetworkWorkspace}, block::NetworkBlock, x, u, t, new_segment)
    solve_network!(work, block, x, u, t)
    point = NetworkPoint(work.z, x, u, t)
    for (component, view, mode) in zip(block.components, block.views, work.modes)
        record_component_history!(component, view, point, mode, new_segment)
    end
    # 기록이 늘어 지난 값의 보간이 달라졌으므로 앞의 해를 다시 쓰지 않는다.
    work.cached = false
    return nothing
end

"""
    state_constraint_rows(block::NetworkBlock, workspace::NetworkWorkspace)

현재 작업 공간에서 C f(x,u,t) = 0의 계수 C = W_sᵀ ∂r/∂x를 그대로 반환한다.
현재 모드에 종속 상태 줄이기가 없으면 `nothing`을 반환한다.
"""
function NuriSystem.state_constraint_rows(::NetworkBlock, workspace::NetworkWorkspace)
    reduction = workspace.reduction
    if reduction === nothing || reduction isa VaryingConstraintReduction
        return nothing
    end
    return reduction.constraint_states
end

# F(z;x,u,t) = 0의 Newton 시작값과 캐시를 미리 할당해 둔 배열에 보관한다.
function save_network_recording_state!(work)
    copyto!(work.saved_z, work.z)
    work.saved_cached = work.cached
    work.saved_cache_time_s = work.cache_time_s
    copyto!(work.saved_cache_x, work.cache_x)
    copyto!(work.saved_cache_u, work.cache_u)
    copyto!(work.saved_cache_modes, work.cache_modes)
    return nothing
end

function restore_network_recording_state!(work)
    # 상태가 없는 회로망은 걸음 사이에 풀지 않으므로 기록 시각의 해를 다음 기록의 Newton 시작값으로 둔다.
    # 되돌리면 기록마다 처음 시작값에서 다시 풀어 Newton이 발산할 수 있다 (작업 175, 습공기·2상 밸브).
    if isempty(work.cache_x)
        return nothing
    end
    copyto!(work.z, work.saved_z)
    work.cached = work.saved_cached
    work.cache_time_s = work.saved_cache_time_s
    copyto!(work.cache_x, work.saved_cache_x)
    copyto!(work.cache_u, work.saved_cache_u)
    copyto!(work.cache_modes, work.saved_cache_modes)
    return nothing
end

function NuriSystem.save_recording_state!(work::NetworkWorkspace)
    return save_network_recording_state!(work)
end

function NuriSystem.restore_recording_state!(work::NetworkWorkspace)
    return restore_network_recording_state!(work)
end

function NuriSystem.save_recording_state!(work::SparseNetworkWorkspace)
    save_network_recording_state!(work)
    dense = work.dense
    if dense !== nothing
        NuriSystem.save_recording_state!(dense)
    end
    return nothing
end

function NuriSystem.restore_recording_state!(work::SparseNetworkWorkspace)
    dense = work.dense
    if dense !== nothing
        NuriSystem.restore_recording_state!(dense)
    end
    # 조밀 경로와 공유하는 z는 바깥 작업 공간에 저장한 값으로 마무리한다.
    restore_network_recording_state!(work)
    return nothing
end

# 조밀 경로는 상태가 적으므로 미분의 의존 구조를 줄이지 않는다.
function NuriSystem.derivative_dependencies(block::NetworkBlock{<:Tuple, S}) where {S <: NetworkLinearSolver}
    if block.dependencies === nothing || S === DenseNetworkSolver
        return invoke(NuriSystem.derivative_dependencies, Tuple{NuriSystem.Block}, block)
    end
    return block.dependencies.derivatives
end

function NuriSystem.output_dependencies(block::NetworkBlock)
    if block.dependencies === nothing
        # 의존 구조가 없으면 모든 입력과 상태에 의존한다고 본다.
        # 기본 메서드는 직통 여부를 다시 묻기 때문에 여기서 직접 반환한다.
        return NuriSystem.dense_dependency_rows(block.output_count, length(block.initial)),
            NuriSystem.dense_dependency_rows(block.output_count, block.input_count)
    end
    return block.dependencies.outputs
end

function NuriSystem.simulation_derivatives!(dx, block::NetworkBlock, x, u, t,
        work::Union{NetworkWorkspace, SparseNetworkWorkspace}, workspace)
    solve_network!(work, block, x, u, t)
    if work.linearization.ratio < 1.0
        return visit_linearized!(state_derivatives!, dx, work, block, x, u, t)
    end
    visit_network!(state_derivatives!, dx, block, NetworkPoint(work.z, x, u, t), work.modes)
    return nothing
end

function NuriSystem.simulation_output!(y, block::NetworkBlock, x, u, t,
        work::Union{NetworkWorkspace, SparseNetworkWorkspace}, workspace)
    solve_network!(work, block, x, u, t)
    if work.linearization.ratio < 1.0
        return visit_linearized!(component_outputs!, y, work, block, x, u, t)
    end
    visit_network!(component_outputs!, y, block, NetworkPoint(work.z, x, u, t), work.modes)
    return nothing
end

function NuriSystem.state_only_outputs(block::NetworkBlock)
    ports = Int[]
    for (component, view) in zip(block.components, block.views)
        append!(ports, view.outputs[state_output_range(component)])
    end
    return ports
end

function NuriSystem.state_outputs!(y, block::NetworkBlock, x, t)
    # 이 출력은 상태만 읽으므로 대수 미지수와 입력의 자리에는 처음 값과 빈 목록을 둔다.
    point = NetworkPoint(block.initial_algebraic, x, Float64[], t)
    visit_groups!(state_component_outputs!, (y,), block.groups, point, block.initial_modes)
    return nothing
end

# 회로망을 풀지 않고 처음 시작값 (분야의 공칭값)에서 읽은 출력이다.
function NuriSystem.starting_outputs!(y, block::NetworkBlock, x, u, t)
    point = NetworkPoint(block.initial_algebraic, x, zeros(block.input_count), t)
    visit_groups!(component_outputs!, (y,), block.groups, point, block.initial_modes)
    return nothing
end

"""
    block_maximum_step_s(block::NetworkBlock)

PWM의 같은 감시 함수가 한 걸음에 두 번 교차하지 않게 h ≤ min(Tᵢ / 2)로 제한한다.
평균 전압 모드에는 주기 사건이 없다. 사용자가 지정한 더 작은 최대 걸음은 유지한다.
"""
function NuriSystem.block_maximum_step_s(block::NetworkBlock)
    limit_s = Inf
    for component in block.components
        if component isa ControlledPWMVoltage && !component.averaged
            limit_s = min(limit_s, 0.5 / component.frequency_Hz)
        end
    end
    return limit_s
end

# 사건이 다음 걸음에 잡혀도 이번 걸음 끝에 찍는 표본에는 새 구간의 전압을 쓴다.
# 연속 상태와 사건 기록에는 영향을 주지 않는다. 넓이가 반올림과 비슷한 펄스는 제외한다.
function NuriSystem.record_boundary_modes!(changes, block::NetworkBlock, work, rhs, state, i, t)
    for owner in eachindex(block.components)
        component = block.components[owner]
        if !isa(component, ControlledPWMVoltage) || component.averaged
            continue
        end
        NuriSystem.inputs!(rhs.input_sources, rhs.y, rhs.u, i)
        point = NetworkPoint(work.z, view(state, rhs.ranges[i]), rhs.u[i], t)
        fraction = ee_pwm_width_fraction(component, block.views[owner], point)
        next = boundary_pwm_mode(component, fraction, t, work.modes[owner])
        if next == work.modes[owner]
            continue
        end
        if isnothing(changes)
            changes = Tuple{Vector{Int}, Int, Int}[]
        end
        push!(changes, (work.modes, owner, work.modes[owner]))
        work.modes[owner] = next
    end
    return changes
end

# PWM의 주기 시작과 펄스 끝은 새 구간에 속한다. 부동소수점 반올림 범위에서만
# 기록을 사건 처리 뒤로 미룬다. 매우 짧은 펄스와 다른 부품의 사건은 그대로 둔다.
function NuriSystem.record_rounded_event(block::NetworkBlock, work, x, u, t, gap_s, index)
    owner = block.owners[index]
    component = block.components[owner]
    if !isa(component, ControlledPWMVoltage) || component.averaged
        return false
    end
    if gap_s > 4 * eps(t)
        return false
    end
    point = NetworkPoint(work.z, x, u, t)
    fraction = ee_pwm_width_fraction(component, block.views[owner], point)
    if fraction == 0
        return false
    elseif fraction == 1
        return t <= component.delay_s && component.delay_s <= t + gap_s
    end
    return 4 * gap_s * component.frequency_Hz < min(fraction, 1 - fraction)
end

function NuriSystem.event_values!(g, block::NetworkBlock, x, u, t,
        work::Union{NetworkWorkspace, SparseNetworkWorkspace})
    solve_network!(work, block, x, u, t)
    visit_groups!(guards!, (g,), block.groups, NetworkPoint(work.z, x, u, t), work.modes)
    at_settled_point = t == work.settled_time_s
    for i in eachindex(g)
        direction = block.rest_directions[i]
        if at_settled_point && direction != 0
            g[i] = settled_guard_value(g[i], work.guard_values[i], direction)
        end
        # 경계 위에서 쉬던 물체가 움직이기 시작하는 사건을 놓치지 않게 한다.
        g[i] = NuriSystem.before_crossing(g[i], direction)
    end
    return nothing
end

# 모드를 정리한 순간에 0 가까이 남은 감시 함수는 아직 교차하지 않은 것으로 본다.
# 대수 고리 안의 값은 다시 풀 때마다 반올림만큼 다르다. 정리할 때 교차하지 않은 값이 다시 풀면 교차한 쪽일 수 있다.
# 그대로 두면 부호가 바뀌지 않아 사건을 놓친다. 이미 교차한 값으로 정리된 감시 함수는 바꾸지 않는다.
function settled_guard_value(value, settled_value, direction)
    if direction * settled_value > 0 || direction * value < -1e-9
        return value
    end
    return -direction * nextfloat(0.0)
end

function NuriSystem.apply_event!(x, block::NetworkBlock, u, t, index,
        work::Union{NetworkWorkspace, SparseNetworkWorkspace})
    owner = block.owners[index]
    local_view = block.views[owner]
    component = block.components[owner]
    local_guard = index - first(local_view.guards) + 1
    old_mode = work.modes[owner]
    solve_network!(work, block, x, u, t)
    point = NetworkPoint(work.z, x, u, t)
    request = velocity_reset(component, old_mode, local_guard, local_view, point)
    if request !== nothing
        return impulse_reset!(x, block, u, t, work, owner, component, local_view, request)
    end
    new_mode = next_mode(component, old_mode, local_guard, local_view, point)
    if new_mode != old_mode
        save_transition_state!(component, new_mode, local_view, point)
        work.modes[owner] = new_mode
        work.frozen[owner] = true
    end
    return nothing
end

function NuriSystem.refresh_mode!(work::Union{NetworkWorkspace, SparseNetworkWorkspace}, block::NetworkBlock, x, u, t)
    return settle_network_modes!(work, block, x, u, t; reset=true)
end

function NuriSystem.start_mode!(work::Union{NetworkWorkspace, SparseNetworkWorkspace},
        block::NetworkBlock, x, u, t, x_probe, u_probe, t_probe)
    return settle_network_modes!(work, block, x, u, t, (x_probe, u_probe, t_probe); reset=true)
end

# 도함수와 출력 계산은 상태 x를 바꾸면 안 되므로 충격량 되맞춤 없이 모드를 정리한다.
function NuriSystem.derivatives!(dx, block::NetworkBlock, x, u, t)
    work = NuriSystem.simulation_internal_state(block)
    settle_network_modes!(work, block, x, u, t; reset=false)
    return NuriSystem.simulation_derivatives!(dx, block, x, u, t, work, nothing)
end

function NuriSystem.outputs!(y, block::NetworkBlock, x, u, t)
    work = NuriSystem.simulation_internal_state(block)
    settle_network_modes!(work, block, x, u, t; reset=false)
    return NuriSystem.simulation_output!(y, block, x, u, t, work, nothing)
end
