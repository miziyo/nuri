# 연동 해석 블록의 독립 상태와 명시적 Jacobi 통신 인터페이스를 정의한다.

"""
    CoSimulationBlock

자기 솔버로 내부 상태를 전진시키는 블록의 추상 타입이다.
중앙 적분기의 상태 수는 0이고 현재 입력의 직접 전달은 없다.

    state_next = Φ(state, u(t), H)

`simulate`는 매크로 단계 [t_n, t_n + H]마다 명시적 Jacobi 연동을 다음 순서로 계산한다.

1. 모든 블록의 출력을 계산하고 기록한다. 연동 해석 블록의 출력은 내부 상태에서 읽는다.
2. 연동 해석 블록의 입력을 t_n의 값으로 복사한다.
3. 중앙 적분기로 모델 교환 상태를 전진시킨다. 연동 해석 블록의 출력은 고정된다.
4. 복사한 입력으로 연동 해석 블록의 내부 상태를 전진시킨다.

시간 간격 H는 [s], 상태와 포트는 블록별 SI 단위를 쓴다.
"""
abstract type CoSimulationBlock <: Block end

"""
    n_states(block::CoSimulationBlock)

중앙 적분기에 제공하는 상태 수 0을 반환한다. 내부 상태는 별도로 전진한다.

    state_next = Φ(state, u, H)
"""
n_states(::CoSimulationBlock) = 0

"""
    has_direct_feedthrough(block::CoSimulationBlock)

현재 입력과 무관하게 내부 상태만 출력하므로 false를 반환한다.

    y = g(state)
"""
has_direct_feedthrough(::CoSimulationBlock) = false

"""
    initial_cosimulation_state(block::CoSimulationBlock)

각 simulate 호출에서만 사용할 새 내부 상태를 만든다. 블록 자체는 바꾸지 않는다.

    state(0) = state_initial

`simulate`가 첫 출력을 기록하기 전에 한 번 호출한다.
"""
function initial_cosimulation_state end

"""
    cosimulation_step!(state, block::CoSimulationBlock, u, t, H)

고정한 입력 u로 내부 상태를 시각 t에서 t+H까지 전진시킨다.

    state_next = Φ(state, u(t), H)

`CoSimulationBlock`의 연동 순서에서 4단계를 담당한다. t와 H의 단위는 [s]다.
"""
function cosimulation_step! end

"""
    cosimulation_outputs!(y, block::CoSimulationBlock, state)

현재 내부 상태에서 출력 y를 읽는다. 현재 입력에는 의존하지 않는다.

    y = g(state)

`CoSimulationBlock`의 연동 순서에서 1단계와 3단계에 쓰인다.
3단계에서는 내부 상태가 바뀌지 않으므로 출력이 고정된다.
"""
function cosimulation_outputs! end

# 모델 교환 블록에는 별도 내부 상태나 통신 입력이 없다.
simulation_internal_state(::Block) = nothing
simulation_internal_state(block::CoSimulationBlock) = initial_cosimulation_state(block)

function simulation_output!(y, block::Block, x, u, t, internal_state, workspace)
    outputs!(y, block, x, u, t, workspace)
    return nothing
end

function simulation_output!(y, block::CoSimulationBlock, x, u, t, internal_state, workspace)
    cosimulation_outputs!(y, block, internal_state)
    return nothing
end

held_cosimulation_input(::Block, context, i) = nothing

function held_cosimulation_input(::CoSimulationBlock, context, i)
    inputs!(context.input_sources, context.y, context.u, i)
    return copy(context.u[i])
end

function advance_internal_state!(internal_state, ::Block, held_input, t, dt)
    return nothing
end

function advance_internal_state!(internal_state, block::CoSimulationBlock, held_input, t, dt)
    cosimulation_step!(internal_state, block, held_input, t, dt)
    return nothing
end
