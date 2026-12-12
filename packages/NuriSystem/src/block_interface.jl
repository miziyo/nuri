# 신호 블록의 상태와 입출력 인터페이스를 정의한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    Block

상태와 입출력을 갖는 신호 블록의 추상 타입이다.

    dx/dt = f(x,u,t)
    y = g(x,u,t)

시간 t는 [s], 상태 x와 신호 u, y는 블록별 SI 단위를 쓴다.
"""
abstract type Block end

"""
    n_inputs(block::Block)

블록의 스칼라 입력 포트 수 [무차원]를 반환한다.
사용자 정의 블록은 이 메서드를 구현해야 한다.
"""
function n_inputs end

"""
    n_outputs(block::Block)

블록의 스칼라 출력 포트 수 [무차원]를 반환한다.
사용자 정의 블록은 이 메서드를 구현해야 한다.
"""
function n_outputs end

"""
    n_states(block::Block)

블록의 상태 수 [무차원]를 반환한다. 기본값은 0이며 적분기는 1을 반환한다.
"""
function n_states(::Block)
    return 0
end

"""
    initial_state(block::Block)

블록별 SI 단위의 초기 상태 벡터를 반환한다.
기본값은 빈 Float64 벡터이며 적분기는 초기 상태 하나를 반환한다.

    x(0) = initial_state(block)
"""
function initial_state(::Block)
    return Float64[]
end

"""
    state_constraint_rows(block::Block, internal_state)

현재 모드의 블록 상태 제약 C x + c₀ = 0에서 C f(x,u,t) = 0을 만족하는
계수 행렬 C를 반환한다. C는 블록 상태 수만큼의 열을 가진 `Matrix{Float64}`다.
제약이 없으면 기본값 `nothing`을 반환한다. 제약 계수가 바뀌면 새 행렬을 반환한다.
"""
function state_constraint_rows(::Block, internal_state)
    return nothing
end

"""
    has_direct_feedthrough(block::Block)

현재 입력이 현재 출력에 직접 영향을 주는지 반환한다.
상태나 시간만으로 출력이 정해지면 `false`다.

    y = g(x,u,t)

사용자 정의 블록은 이 메서드를 구현해야 한다.
"""
function has_direct_feedthrough end

"""
    derivatives!(dx, block::Block, x, u, t)

블록의 상태 시간 미분을 저장소에 쓴다. `nothing`을 반환한다.
기본 무상태 블록은 저장소를 바꾸지 않는다.

    dx/dt = f(x,u,t)

# 인자
- `dx`: 상태 단위/[s]의 미분 저장소.
- `block`: 미분 방정식을 정의하는 블록.
- `x`: 블록별 SI 단위의 상태 벡터.
- `u`: 블록별 SI 단위의 입력 벡터.
- `t`: 시각 [s].
"""
function derivatives!(dx, ::Block, x, u, t)
    return nothing
end

"""
    outputs!(y, block::Block, x, u, t)

블록의 현재 출력을 저장소에 쓴다. `nothing`을 반환한다.
사용자 정의 블록은 이 메서드를 구현해야 한다.

    y = g(x,u,t)

# 인자
- `y`: 블록별 SI 단위의 출력 저장소.
- `block`: 출력 방정식을 정의하는 블록.
- `x`: 블록별 SI 단위의 상태 벡터.
- `u`: 블록별 SI 단위의 입력 벡터.
- `t`: 시각 [s].
"""
function outputs! end

"""
    save_recording_state!(internal_state)

기록 시각의 출력 y = g(x,u,t)를 계산하기 전에 풀이기의 내부 상태를 저장한다.
출력 기록은 이후 풀이 결과를 바꾸면 안 되므로, 출력 계산이 풀이기에 쓰는 내부 상태를
바꾸는 블록은 이 메서드를 구현한다. 기본 메서드는 `nothing`을 반환한다.
"""
function save_recording_state!(internal_state)
    return nothing
end

"""
    restore_recording_state!(internal_state)

기록 시각의 출력 y = g(x,u,t)를 복사한 뒤 저장한 내부 상태를 되돌린다.
출력 기록은 이후 풀이 결과를 바꾸면 안 된다. 기본 메서드는 `nothing`을 반환한다.
"""
function restore_recording_state!(internal_state)
    return nothing
end
