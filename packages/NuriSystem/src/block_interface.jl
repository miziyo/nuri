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
    state_only_outputs(block::Block) -> Vector{Int}

입력 없이 상태만으로 정해지는 출력 포트의 번호다. 입력이 출력에 영향을 주는 블록에도 이런 출력이 있을 수 있다
(예: 회로 안 체적의 압력). 기본값은 빈 목록이다. 이 목록을 내는 블록은 `state_outputs!`도 구현한다.
이 출력만 거쳐 돌아오는 신호는 대수 고리가 아니므로 반복 없이 차례로 푼다.
"""
state_only_outputs(::Block) = Int[]

"""
    state_outputs!(y, block::Block, x, t)

`state_only_outputs(block)`의 출력만 저장소에 쓴다. 다른 출력은 바꾸지 않는다.
"""
function state_outputs! end

"""
    starting_outputs!(y, block::Block, x, u, t)

대수 고리의 풀이를 시작할 출력의 어림값을 쓴다. 정확한 출력이 아니어도 된다.
기본 동작은 `y`를 그대로 두는 것이다. 0에서 식이 정해지지 않는 블록 (예: 압력 비를 구하는 회로)이 공칭값을 준다.
"""
starting_outputs!(y, ::Block, x, u, t) = nothing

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

"""
    start_block_linearization!(internal_state, block)

적분기가 우변의 야코비안을 차분하기 직전에 부른다. 안에서 대수식 F(z;x,u,t) = 0을 푸는 블록은 마지막으로 푼 점에서
선형으로 바꾼 식을 `finish_block_linearization!`까지 쓴다. 기본 메서드는 아무 일도 하지 않는다.
"""
start_block_linearization!(internal_state, block) = nothing

"차분이 끝나면 부른다. 블록은 다시 원래의 대수식을 푼다. 기본 메서드는 아무 일도 하지 않는다."
finish_block_linearization!(internal_state) = nothing
