# 블록별 감시 함수, 상태 재설정, 가변 모드의 인터페이스를 정의한다.

"""
    n_events(block::Block)

감시 조건 gᵢ(x,u,t) = 0의 개수를 반환한다. 기본값은 0이다.
"""
n_events(::Block) = 0

"""
    event_directions(block::Block)

gᵢ = 0의 하강(−1), 양쪽(0), 상승(+1) 교차 방향을 감시 함수 순서로 반환한다.
"""
event_directions(::Block) = Int[]

"""
    event_terminal(block::Block)

gᵢ = 0에서 x⁺ = R(x⁻,u⁻,t) 또는 모드 갱신으로 재시작할지 감시 함수 순서로 반환한다.
"""
event_terminal(::Block) = Bool[]

"""
    event_values!(g, block::Block, x, u, t, mode)

현재 모드에서 감시 함수 gᵢ(x,u,t)를 쓴다. t는 [s], 상태와 입력은 블록별 SI 단위다.
"""
function event_values! end

"""
    apply_event!(x, block::Block, u, t, index, mode)

종료 사건에서 x⁺ = Rᵢ(x⁻,u⁻,t)를 적용하고 필요하면 모드를 바꾼다.
입력 u⁻는 사건 전 값이며 t의 단위는 [s]다.
"""
function apply_event! end

"""
    refresh_mode!(mode, block::Block, x, u, t)

초기 상태 또는 재설정 뒤의 값에서 mode = M(x,u,t)를 갱신한다.
기본 메서드는 모드를 그대로 둔다. t의 단위는 [s]다.
"""
function refresh_mode!(mode, ::Block, x, u, t)
    return nothing
end

"""
    jump_mode!(mode, block::Block, x, u, t)

앞 블록의 사건으로 입력 u가 뛴 뒤의 모드 m = M(x,u,t)를 정한다. 뛴 입력이 문턱과 꼭 같으면 교차한 방향이 없으므로
출력 식의 값을 고른다. 기본 메서드는 `refresh_mode!`를 부른다. t의 단위는 [s]다.
"""
function jump_mode!(mode, block::Block, x, u, t)
    return refresh_mode!(mode, block, x, u, t)
end

"""
    start_mode!(mode, block::Block, x, u, t, x_probe, u_probe, t_probe)

초기 모드 m = M(x,u,t)를 정한다. 시작점에서 g = 0일 때 탐침점의 상태와 입력을 쓸 수 있다.
기본 메서드는 `refresh_mode!`를 부른다. t와 t_probe의 단위는 [s]다.
"""
function start_mode!(mode, block::Block, x, u, t, x_probe, u_probe, t_probe)
    return refresh_mode!(mode, block, x, u, t)
end

"""
    checks_edges(block::Block)

다른 사건으로 입력이 u⁻에서 u⁺로 뛸 때 가장자리를 검사하는 블록인지 반환한다.
기본값은 `false`다.
"""
checks_edges(::Block) = false

"""
    after_events!(x, block::Block, u, t, internal_state)

사건 뒤 입력 u⁺에서 가장자리를 검사하고, 동작하면 x⁺ = R(x,u⁺,t) 또는 내부
상태의 갱신을 적용하고 `true`를 반환한다. 기본값은 `false`다. t의 단위는 [s]다.
"""
after_events!(x, ::Block, u, t, internal_state) = false

edge_event_index(::Block) = 1

"""
    initializes_from_inputs(block::Block)

초기 상태 x(0) = I(u(0))를 입력으로 정하는 블록인지 반환한다. 기본값은 `false`다.
"""
initializes_from_inputs(::Block) = false

"""
    initialize_state!(x, block::Block, u, t)

시작 입력으로 x(t) = I(u(t))를 정한다. 기본 메서드는 상태를 그대로 둔다.
t는 [s], 상태와 입력은 블록별 SI 단위다.
"""
function initialize_state!(x, ::Block, u, t)
    return nothing
end

"""
    simulation_derivatives!(dx, block::Block, x, u, t, internal_state, workspace)

현재 모드를 고정한 상태에서 dx/dt = f(x,u,t)를 저장한다.
기본 메서드는 작업 공간을 받는 `derivatives!`를 부른다. t의 단위는 [s]다.
"""
@inline function simulation_derivatives!(dx, block::Block, x, u, t, internal_state, workspace)
    return derivatives!(dx, block, x, u, t, workspace)
end

function check_event_direction(direction)
    if !isa(direction, Integer) || direction < -1 || direction > 1
        throw(ArgumentError("event directions must be -1, 0 or 1"))
    end
    return nothing
end
