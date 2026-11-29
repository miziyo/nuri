# ---------- 가장자리 사건 블록 (E2) ----------
# 가장자리 상태: positive = (트리거 > 0)의 마지막 값, last_trigger = 마지막 트리거 값 (Either의 부호 비교),
# handled_s = 이 블록의 감시 함수 사건을 적용한 시각.
# 감시 함수 둘: 동작 방향의 교차(동작), 반대 방향의 교차(상태만 갱신). Either는 감시 함수 하나(양방향, 동작).
# after_events!: 다른 블록의 사건으로 트리거가 뛴 경우를 잡는다 (같은 시각에 자기 사건을 적용했으면 건너뜀).
after_events!(x, block::Block, u, t, s) = false
initializes_from_inputs(::Block) = false
initialize_state!(x, block::Block, u, t) = nothing

mutable struct EdgeState
    region::Int            # 포화 모드 (적분기만)
    positive::Bool
    last_trigger::Float64
    handled_s::Float64
    held::Float64          # Sample & Hold의 값
end
EdgeState() = EdgeState(0, false, 0.0, NaN, 0.0)

edge_guard_count(reset) = reset == :none ? 0 : (reset == :either ? 1 : 2)
function edge_directions(reset)
    if reset == :rising
        return [1, -1]
    elseif reset == :falling
        return [-1, 1]
    elseif reset == :either
        return [0]
    end
    return Int[]
end
# 트리거 값 r이 사건 없이 바뀌었을 때 동작하는가 (Simscape edge(R>0), edge(R<=0), 양쪽).
function edge_fires(reset, was_positive, r, previous_r)
    if reset == :rising
        return !was_positive && r > 0
    elseif reset == :falling
        return was_positive && r <= 0
    end
    return sign(r) != sign(previous_r)
end
# 자기 감시 함수 사건 뒤의 positive.
function positive_after_event(reset, index, r)
    if reset == :either
        return r > 0
    end
    acting = index == 1
    return reset == :rising ? acting : !acting
end

# Asynchronous Sample & Hold: 입력 (U, T). T > 0의 상승 가장자리에서 y = U. 처음 Y0 (시작에서는 잡지 않는다).
struct SampleHoldP <: Block
    y0::Float64
end
n_inputs(::SampleHoldP) = 2
n_outputs(::SampleHoldP) = 1
has_direct_feedthrough(::SampleHoldP) = false
n_events(::SampleHoldP) = 2
event_directions(::SampleHoldP) = [1, -1]
event_terminal(::SampleHoldP) = [true, true]
simulation_internal_state(b::SampleHoldP) = EdgeState(0, false, 0.0, NaN, b.y0)
outputs!(y, b::SampleHoldP, x, u, t) = (y[1] = b.y0; nothing)
simulation_output!(y, b::SampleHoldP, x, u, t, s, w) = (y[1] = s.held; nothing)
event_values!(g, b::SampleHoldP, x, u, t, s) = (g[1] = u[2]; g[2] = u[2]; nothing)
function apply_event!(x, b::SampleHoldP, u, t, i, s)
    if i == 1
        s.held = u[1]
    end
    s.positive = positive_after_event(:rising, i, u[2])
    s.handled_s = t
    nothing
end
start_mode!(s, b::SampleHoldP, x, u, t, xp, up, tp) = (s.positive = u[2] > 0; nothing)
function after_events!(x, b::SampleHoldP, u, t, s)
    if s.handled_s == t
        return false
    end
    now = u[2] > 0
    fires = !s.positive && now
    s.positive = now
    if fires
        s.held = u[1]
    end
    return fires
end

# 재설정·외부 처음값 적분기: 입력 (I, [R], [X0]). 포화 감시 함수 4개 (026 LimitedIntegrator) 뒤에 재설정 감시 함수.
struct ResetIntegratorP <: Block
    x0::Float64
    upper::Float64
    lower::Float64
    reset::Symbol
    external::Bool
end
reset_port(b) = b.reset == :none ? 0 : 2
ic_port(b) = b.external ? (b.reset == :none ? 2 : 3) : 0
n_inputs(b::ResetIntegratorP) = 1 + (b.reset != :none) + b.external
n_outputs(::ResetIntegratorP) = 1
n_states(::ResetIntegratorP) = 1
has_direct_feedthrough(::ResetIntegratorP) = false
initial_state(b::ResetIntegratorP) = [b.x0]
n_events(b::ResetIntegratorP) = 4 + edge_guard_count(b.reset)
event_directions(b::ResetIntegratorP) = vcat([1, -1, -1, 1], edge_directions(b.reset))
event_terminal(b::ResetIntegratorP) = fill(true, n_events(b))
simulation_internal_state(::ResetIntegratorP) = EdgeState()
outputs!(y, b::ResetIntegratorP, x, u, t) = (y[1] = x[1]; nothing)
derivatives!(dx, b::ResetIntegratorP, x, u, t) = (dx[1] = u[1]; nothing)
simulation_derivatives!(dx, b::ResetIntegratorP, x, u, t, s, w) = (dx[1] = s.region == 0 ? u[1] : 0.0; nothing)
initial_condition(b::ResetIntegratorP, u) = b.external ? u[ic_port(b)] : b.x0
function event_values!(g, b::ResetIntegratorP, x, u, t, s)
    g[1] = x[1] - b.upper
    g[2] = x[1] - b.lower
    g[3] = s.region == 1 ? u[1] : 1.0
    g[4] = s.region == -1 ? u[1] : -1.0
    for k in 1:edge_guard_count(b.reset)
        g[4 + k] = u[reset_port(b)]
    end
    nothing
end
function apply_event!(x, b::ResetIntegratorP, u, t, i, s)
    if i == 1 && s.region == 0
        s.region = 1
    elseif i == 2 && s.region == 0
        s.region = -1
    elseif i == 3 && s.region == 1
        s.region = 0
    elseif i == 4 && s.region == -1
        s.region = 0
    elseif i >= 5
        r = u[reset_port(b)]
        if i == 5
            # 동작: x = 처음값, 포화 모드를 지운다 (Simscape integrator.ssc).
            x[1] = initial_condition(b, u)
            s.region = 0
        end
        s.positive = positive_after_event(b.reset, i - 4, r)
        s.last_trigger = r
        s.handled_s = t
    end
    nothing
end
function start_mode!(s, b::ResetIntegratorP, x, u, t, xp, up, tp)
    if b.reset != :none
        s.positive = u[reset_port(b)] > 0
        s.last_trigger = u[reset_port(b)]
    end
    nothing
end
initializes_from_inputs(b::ResetIntegratorP) = b.external
initialize_state!(x, b::ResetIntegratorP, u, t) = (x[1] = u[ic_port(b)]; nothing)
function after_events!(x, b::ResetIntegratorP, u, t, s)
    if b.reset == :none
        return false
    end
    r = u[reset_port(b)]
    if s.handled_s == t
        return false
    end
    fires = edge_fires(b.reset, s.positive, r, s.last_trigger)
    s.positive = r > 0
    s.last_trigger = r
    if fires
        x[1] = initial_condition(b, u)
        s.region = 0
    end
    return fires
end

# 재설정·외부 처음값 전달 함수: 입력 (U, [R], [Y0]). lag 상태 y, leadlag 상태 X.
# 처음값(재설정 포함)은 y = IC가 되게 정한다: lag x = IC, leadlag X = (T2 IC − T1 U)/(T2 − T1) (U는 그 시각의 입력).
struct ResetTransferFunctionP <: Block
    kind::Symbol
    T::Float64
    T1::Float64
    T2::Float64
    y0::Float64
    reset::Symbol
    external::Bool
end
ic_port(b::ResetTransferFunctionP) = b.external ? (b.reset == :none ? 2 : 3) : 0
n_inputs(b::ResetTransferFunctionP) = 1 + (b.reset != :none) + b.external
n_outputs(::ResetTransferFunctionP) = 1
n_states(::ResetTransferFunctionP) = 1
has_direct_feedthrough(b::ResetTransferFunctionP) = b.kind == :leadlag
initial_state(b::ResetTransferFunctionP) = [b.y0]
n_events(b::ResetTransferFunctionP) = edge_guard_count(b.reset)
event_directions(b::ResetTransferFunctionP) = edge_directions(b.reset)
event_terminal(b::ResetTransferFunctionP) = fill(true, n_events(b))
simulation_internal_state(::ResetTransferFunctionP) = EdgeState()
time_constant(b::ResetTransferFunctionP) = b.kind == :lag ? b.T : b.T2
function outputs!(y, b::ResetTransferFunctionP, x, u, t)
    y[1] = b.kind == :lag ? x[1] : x[1] + (b.T1 / b.T2) * (u[1] - x[1])
    nothing
end
derivatives!(dx, b::ResetTransferFunctionP, x, u, t) = (dx[1] = (u[1] - x[1]) / time_constant(b); nothing)
function state_for_output(b::ResetTransferFunctionP, u)
    ic = b.external ? u[ic_port(b)] : b.y0
    return b.kind == :lag ? ic : (b.T2 * ic - b.T1 * u[1]) / (b.T2 - b.T1)
end
event_values!(g, b::ResetTransferFunctionP, x, u, t, s) = (fill!(g, u[reset_port(b)]); nothing)
function apply_event!(x, b::ResetTransferFunctionP, u, t, i, s)
    r = u[reset_port(b)]
    if i == 1
        x[1] = state_for_output(b, u)
    end
    s.positive = positive_after_event(b.reset, i, r)
    s.last_trigger = r
    s.handled_s = t
    nothing
end
function start_mode!(s, b::ResetTransferFunctionP, x, u, t, xp, up, tp)
    if b.reset != :none
        s.positive = u[reset_port(b)] > 0
        s.last_trigger = u[reset_port(b)]
    end
    nothing
end
initializes_from_inputs(b::ResetTransferFunctionP) = b.external || b.kind == :leadlag
initialize_state!(x, b::ResetTransferFunctionP, u, t) = (x[1] = state_for_output(b, u); nothing)
function after_events!(x, b::ResetTransferFunctionP, u, t, s)
    if b.reset == :none
        return false
    end
    r = u[reset_port(b)]
    if s.handled_s == t
        return false
    end
    fires = edge_fires(b.reset, s.positive, r, s.last_trigger)
    s.positive = r > 0
    s.last_trigger = r
    if fires
        x[1] = state_for_output(b, u)
    end
    return fires
end
