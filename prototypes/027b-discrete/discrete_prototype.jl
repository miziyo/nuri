# 시제품 027b: Simscape Foundation 물리 신호의 이산·난수·반복 원천과 가장자리 사건.
#   PS Counter, PS Random Number, PS Uniform Random Number, PS Repeating Sequence (E1),
#   PS Asynchronous Sample & Hold, Integrator·Transfer Function의 재설정과 외부 처음값 (E2).
# 제안하는 패키지 변경 (명세 027b):
#   1. 사건 뒤 가장자리 검사 `after_events!(x, block, u, t, s) -> Bool`: 다른 블록의 사건으로 입력이 뛰면
#      감시 함수가 교차를 잡지 못한다 (재시작 뒤 왼쪽 값을 사건 뒤 상태에서 읽는다). 사건을 적용하고
#      모드를 갱신한 뒤 모든 사건 블록에 부르고, 바뀐 것이 있으면 모드 갱신과 검사를 되풀이한다.
#   2. 입력으로 처음 상태를 정하는 `initialize_state!(x, block, u, t)` (외부 처음값, leadlag의 u(0)).
# 이 파일은 원천과 E1만 담는다. edges.jl (가장자리 블록), simulate_hooks.jl (훅과 E2), reference_e2.jl을 함께 읽는다 (b1.jl).
using NuriSystem
using NuriODE
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriSystem: n_inputs, n_outputs, has_direct_feedthrough, outputs!, n_states, initial_state, derivatives!,
    n_events, event_directions, event_terminal, event_values!, apply_event!, refresh_mode!, start_mode!,
    simulation_output!, simulation_internal_state, simulation_derivatives!

mutable struct IndexMode
    index::Int        # 표본 번호 k (offset 전이면 −1) 또는 반복 수열의 전체 구간 번호
end

# ---------- 표본 시각 (Counter, Random, Uniform) ----------
# t_k = offset + k P. k = −1은 t < offset. 감시 g = t − t_{k+1} (+1).
sample_time(period, offset, k) = offset + k * period
function sample_index(period, offset, t)
    if t < offset
        return -1
    end
    return Int(floor((t - offset) / period))
end
# 닫힌 구간 규칙: t가 [t_k, t_{k+1}] 안이면 k를 지킨다.
function refresh_sample!(s, period, offset, t)
    k = s.index
    lower = k < 0 ? -Inf : sample_time(period, offset, k)
    upper = sample_time(period, offset, k + 1)
    if t < lower || t > upper
        s.index = sample_index(period, offset, t)
    end
end

abstract type SampledP <: Block end
n_inputs(::SampledP) = 0
n_outputs(::SampledP) = 1
has_direct_feedthrough(::SampledP) = false
n_events(::SampledP) = 1
event_directions(::SampledP) = [1]
event_terminal(::SampledP) = [true]
event_values!(g, b::SampledP, x, u, t, s) = (g[1] = t - sample_time(b.period, b.offset, s.index + 1); nothing)
apply_event!(x, b::SampledP, u, t, i, s) = (s.index += 1; nothing)
refresh_mode!(s, b::SampledP, x, u, t) = (refresh_sample!(s, b.period, b.offset, t); nothing)
start_mode!(s, b::SampledP, x, u, t, xp, up, tp) = (s.index = sample_index(b.period, b.offset, t); nothing)
simulation_output!(y, b::SampledP, x, u, t, s, w) = (y[1] = sample_value(b, s, s.index); nothing)

# Counter: k < 1이면 init, 아니면 한 번에 1씩 늘고 max 다음은 reset (Simscape 출력으로 확인).
struct CounterP <: SampledP
    period::Float64
    offset::Float64
    init::Int
    reset::Int
    max::Int
end
simulation_internal_state(::CounterP) = IndexMode(-1)
outputs!(y, b::CounterP, x, u, t) = (y[1] = b.init; nothing)
function sample_value(b::CounterP, s, k)
    steps = max(k, 0)
    if b.init + steps <= b.max
        return Float64(b.init + steps)
    end
    after_first_reset = steps - (b.max - b.init) - 1
    return Float64(b.reset + mod(after_first_reset, b.max - b.reset + 1))
end

# 옛 MATLAB 생성기 mcg16807 (x ← 16807 x mod (2³¹ − 1)), 씨앗 s의 처음 상태 s·2¹⁶ mod m (s = 0이면 1144108930).
# 정규 분포는 극좌표법: 균일수 두 개 → v = 2u − 1, r = v₁² + v₂², 0 < r < 1이면 v₁ √(−2 ln r / r) (둘째 값은 버림).
const MCG_MODULUS = 2^31 - 1
mcg_state(seed) = seed == 0 ? 1144108930 : mod(seed * 65536, MCG_MODULUS)
mutable struct RandomState
    index::Int
    generator::Int
    samples::Vector{Float64}
end
function next_uniform!(r::RandomState)
    r.generator = mod(16807 * r.generator, MCG_MODULUS)
    return r.generator / MCG_MODULUS
end
function next_normal!(r::RandomState)
    while true
        v1 = 2 * next_uniform!(r) - 1
        v2 = 2 * next_uniform!(r) - 1
        radius = v1^2 + v2^2
        if radius < 1 && radius > 0
            return v1 * sqrt(-2 * log(radius) / radius)
        end
    end
end

struct RandomP <: SampledP
    kind::Symbol      # :normal (mean, variance) 또는 :uniform (minimum, maximum)
    a::Float64
    b::Float64
    seed::Int
    period::Float64
    offset::Float64
end
simulation_internal_state(b::RandomP) = RandomState(-1, mcg_state(b.seed), Float64[])
outputs!(y, b::RandomP, x, u, t) = (y[1] = 0.0; nothing)
function sample_value(b::RandomP, s, k)
    if k < 0
        return 0.0
    end
    while length(s.samples) <= k
        if b.kind == :normal
            push!(s.samples, b.a + sqrt(b.b) * next_normal!(s))
        else
            push!(s.samples, b.a + (b.b - b.a) * next_uniform!(s))
        end
    end
    return s.samples[k + 1]
end

# ---------- Repeating Sequence ----------
# t < offset이면 y_init. 아니면 주기 Σ durations로 되풀이한다. 구간 i (시작 cᵢ, 길이 dᵢ)의 값은 선형:
#   불연속: y_start[i] → y_end[i]. 연속: y_start[i] → y_start[i+1] (마지막은 y_start[1]).
# 모드는 전체 구간 번호 j (j = 주기 번호 × n + i − 1, offset 전이면 −1). 감시 g = t − (구간 j+1의 시작) (+1).
struct RepeatingSequenceP <: Block
    y_init::Float64
    offset::Float64
    continuous::Bool
    durations::Vector{Float64}
    y_start::Vector{Float64}
    y_end::Vector{Float64}
    starts::Vector{Float64}   # 주기 안 구간 시작 (0부터)
    period::Float64
end
function RepeatingSequenceP(y_init, offset, continuous, durations, y_start, y_end)
    starts = vcat(0.0, cumsum(durations)[1:end-1])
    return RepeatingSequenceP(y_init, offset, continuous, durations, y_start, y_end, starts, sum(durations))
end
n_inputs(::RepeatingSequenceP) = 0
n_outputs(::RepeatingSequenceP) = 1
has_direct_feedthrough(::RepeatingSequenceP) = false
n_events(::RepeatingSequenceP) = 1
event_directions(::RepeatingSequenceP) = [1]
event_terminal(::RepeatingSequenceP) = [true]
simulation_internal_state(::RepeatingSequenceP) = IndexMode(-1)
function segment_start(b::RepeatingSequenceP, j)
    if j < 0
        return -Inf
    end
    n = length(b.durations)
    return b.offset + div(j, n) * b.period + b.starts[mod(j, n) + 1]
end
function segment_index(b::RepeatingSequenceP, t)
    if t < b.offset
        return -1
    end
    n = length(b.durations)
    cycle = Int(floor((t - b.offset) / b.period))
    local_t = t - b.offset - cycle * b.period
    i = searchsortedlast(b.starts, local_t)
    return cycle * n + i - 1
end
outputs!(y, b::RepeatingSequenceP, x, u, t) = (y[1] = b.y_init; nothing)
function simulation_output!(y, b::RepeatingSequenceP, x, u, t, s, w)
    j = s.index
    if j < 0
        y[1] = b.y_init
        return nothing
    end
    n = length(b.durations)
    i = mod(j, n) + 1
    fraction = (t - segment_start(b, j)) / b.durations[i]
    finish = b.continuous ? b.y_start[mod(i, n) + 1] : b.y_end[i]
    y[1] = b.y_start[i] + (finish - b.y_start[i]) * fraction
    nothing
end
event_values!(g, b::RepeatingSequenceP, x, u, t, s) = (g[1] = t - segment_start(b, s.index + 1); nothing)
apply_event!(x, b::RepeatingSequenceP, u, t, i, s) = (s.index += 1; nothing)
function refresh_mode!(s, b::RepeatingSequenceP, x, u, t)
    if t < segment_start(b, s.index) || t > segment_start(b, s.index + 1)
        s.index = segment_index(b, t)
    end
    nothing
end
start_mode!(s, b::RepeatingSequenceP, x, u, t, xp, up, tp) = (s.index = segment_index(b, t); nothing)

# ---------- 시험 모델 E1 ----------
const STOP_S = Dict("E1" => 2.0, "E2" => 2.0)
function add!(system, name, block, inputs...)
    add_block!(system, name, block)
    for (port, source) in enumerate(inputs)
        connect!(system, (source, 1), (name, port))
    end
end
const E1_SOURCES = ("rnd", "uni", "cnt", "rsd", "rsc")
function build_e1()
    s = BlockSystem()
    add!(s, "rnd", RandomP(:normal, 0.5, 2.0, 0, 0.1, 0.03))
    add!(s, "uni", RandomP(:uniform, -1.0, 3.0, 7, 0.0731, 0.0123))
    add!(s, "cnt", CounterP(0.1, 0.05, 3, 1, 6))
    add!(s, "rsd", RepeatingSequenceP(-1.0, 0.13, false, [0.2, 0.3, 0.1], [0.0, 2.0, 5.0], [1.0, 4.0, -1.0]))
    add!(s, "rsc", RepeatingSequenceP(-1.0, 0.13, true, [0.2, 0.3, 0.1], [0.0, 2.0, 5.0], [1.0, 4.0, -1.0]))
    # 원천마다 1차 지연 (T 0.2 s, y0 0). 적분 대신 지연을 쓰는 이유: 구간별 상수·선형 입력의 적분은
    # DOPRI5와 ode45가 모든 허용 오차에서 정확해 같은 정확도 점이 없다 (문제 기록 027 2.7).
    for name in E1_SOURCES
        add!(s, "lag_" * name, TransferFunction(; type=:lag, T=0.2, y0=0.0), name)
    end
    return s
end
e1_outputs(r) = reduce(vcat, [vcat(r.outputs[n][1:1, :], r.outputs["lag_" * n][1:1, :]) for n in E1_SOURCES])

# ---------- 기준해 ----------
setprecision(BigFloat, 128)
B(x) = parse(BigFloat, string(x))
record_times(name) = [B(STOP_S[name]) * k / 100 for k in 0:100]

# 원천을 구간 목록 (시작, 끝, c0, c1)으로 나타낸다: 구간 안에서 u(s) = c0 + c1 (s − 시작).
function constant_pieces(value, before, period, offset, stop)
    pieces = Tuple{BigFloat, BigFloat, BigFloat, BigFloat}[]
    if offset > 0
        push!(pieces, (big(0), offset, B(before), big(0)))
    end
    k = 0
    while offset + k * period < stop
        push!(pieces, (offset + k * period, offset + (k + 1) * period, B(value(k)), big(0)))
        k += 1
    end
    return pieces
end
function repeating_pieces(b::RepeatingSequenceP, stop)
    offset = B(b.offset); durations = B.(b.durations); n = length(durations)
    pieces = Tuple{BigFloat, BigFloat, BigFloat, BigFloat}[(big(0), offset, B(b.y_init), big(0))]
    start = offset
    j = 0
    while start < stop
        i = mod(j, n) + 1
        finish_value = b.continuous ? B(b.y_start[mod(i, n) + 1]) : B(b.y_end[i])
        y0 = B(b.y_start[i])
        push!(pieces, (start, start + durations[i], y0, (finish_value - y0) / durations[i]))
        start += durations[i]
        j += 1
    end
    return pieces
end
# 입력 값과 1차 지연 T y′ + y = u (y(0) = 0)의 닫힌 꼴:
#   구간에서 y(s) = c0 + c1 (s − s₀) − c1 T + (y(s₀) − c0 + c1 T) e^{−(s − s₀)/T}.
function lag_reference(pieces, T, t)
    y = big(0)
    for (start, finish, c0, c1) in pieces
        if t < finish
            s = t - start
            value = c0 + c1 * s
            return value, value - c1 * T + (y - c0 + c1 * T) * exp(-s / T)
        end
        s = finish - start
        y = c0 + c1 * s - c1 * T + (y - c0 + c1 * T) * exp(-s / T)
    end
    error("time $t after the last piece")
end

function reference_e1()
    system = build_e1()
    blocks = Dict(name => system.blocks[findfirst(==(name), system.names)] for name in E1_SOURCES)
    rnd = blocks["rnd"]; uni = blocks["uni"]; cnt = blocks["cnt"]
    rnd_state = simulation_internal_state(rnd); uni_state = simulation_internal_state(uni)
    stop = B(STOP_S["E1"]) + 1
    pieces = [
        constant_pieces(k -> sample_value(rnd, rnd_state, k), 0.0, B(rnd.period), B(rnd.offset), stop),
        constant_pieces(k -> sample_value(uni, uni_state, k), 0.0, B(uni.period), B(uni.offset), stop),
        constant_pieces(k -> sample_value(cnt, nothing, k), cnt.init, B(cnt.period), B(cnt.offset), stop),
        repeating_pieces(blocks["rsd"], stop),
        repeating_pieces(blocks["rsc"], stop),
    ]
    rows = Vector{Vector{BigFloat}}()
    for t in record_times("E1")
        row = BigFloat[]
        for source_pieces in pieces
            append!(row, lag_reference(source_pieces, B(0.2), t))
        end
        push!(rows, row)
    end
    return reduce(hcat, rows)
end

# 출력마다 (최대 절대 오차) / (기준 최대 크기, 0이면 1)의 최대.
function relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = maximum(abs, reference[row, :])
        if scale == 0
            scale = 1.0
        end
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end
