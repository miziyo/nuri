# 시제품 027a: 과거 신호 값 보관(지연 버퍼)과 Simscape Foundation 물리 신호 블록 6개
# (PS Constant Delay, PS Variable Delay, PS Constant Offset Estimator, PS RMS Estimator,
#  PS Harmonic Estimator (Amplitude, Phase), PS Harmonic Estimator (Real, Imaginary))를 짧게 구현하고,
# 시험 모델 D1 (열린 회로), D2 (지연 되먹임), D3 (입력 도약, 작은 지연과 재진입, 고조파 n = 2, 3)을
# 기준해와 Simscape CSV에 비교한다.
# 제안하는 패키지 변경 (명세 027a):
#   1. NuriSystem: 받아들인 걸음마다 기록 블록의 `record_history!`를 부른다 (record_dense_outputs! 안).
#      걸음마다 마디 5개 (양 끝과 θ = 1/4, 1/2, 3/4). 사건 전 상태로 한 구간을 닫고, 사건 뒤 상태로 새 구간을 연다.
#   2. NuriODE: 최대 걸음 제한 (DOPRI5 maximum_step_s, BDF change_step!). 지연 τ보다 긴 걸음을 막는다.
#      시제품은 전역 STEP_CAP으로 덮어쓰지만, 명세는 방법의 키워드 maximum_step_s로 둔다.
# 사용 (저장소 최상위): julia --project=. prototypes/027-delay/delay_prototype.jl [기준 CSV 출력 폴더]
using NuriSystem
using NuriODE
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriSystem: n_inputs, n_outputs, has_direct_feedthrough, outputs!, n_states, initial_state, derivatives!,
    n_events, event_directions, event_terminal, event_values!, apply_event!, refresh_mode!, start_mode!,
    simulation_output!, simulation_internal_state, simulation_derivatives!

# ---------- 과거 값 보관 ----------
# 시각 ts와 값 vs (열 = 채널), 미분 ds (있으면 3차 Hermite, 없으면 4점 Lagrange). 구간 시작 번호 starts.
mutable struct HistoryP
    ts::Vector{Float64}
    vs::Vector{Vector{Float64}}
    ds::Vector{Vector{Float64}}
    starts::Vector{Int}
end
HistoryP() = HistoryP(Float64[], Vector{Float64}[], Vector{Float64}[], Int[])

function push_history!(h::HistoryP, t, values, derivatives, new_segment)
    if new_segment || isempty(h.ts)
        push!(h.starts, length(h.ts) + 1)
    end
    push!(h.ts, t)
    push!(h.vs, copy(values))
    push!(h.ds, copy(derivatives))
end

# 시각 τ의 값을 보간한다. τ가 기록 시작 전이면 nothing.
function lookup(h::HistoryP, tau)
    if isempty(h.ts) || tau < h.ts[1]
        return nothing
    end
    segment = findlast(s -> h.ts[s] <= tau, h.starts)
    first_index = h.starts[segment]
    last_index = segment == length(h.starts) ? length(h.ts) : h.starts[segment + 1] - 1
    if last_index == first_index
        return copy(h.vs[first_index])
    end
    # τ를 품는 구간 [i, i+1] (구간 끝을 넘으면 마지막 구간으로 외삽).
    i = searchsortedlast(view(h.ts, first_index:last_index), tau) + first_index - 1
    i = clamp(i, first_index, last_index - 1)
    if !isempty(h.ds[i])
        # 3차 Hermite (값과 미분).
        t0 = h.ts[i]; t1 = h.ts[i + 1]; dt = t1 - t0
        s = (tau - t0) / dt
        h00 = 2s^3 - 3s^2 + 1; h10 = s^3 - 2s^2 + s; h01 = -2s^3 + 3s^2; h11 = s^3 - s^2
        return h00 .* h.vs[i] .+ h10 * dt .* h.ds[i] .+ h01 .* h.vs[i + 1] .+ h11 * dt .* h.ds[i + 1]
    end
    # 5점 Lagrange (4차). 한 걸음의 점 5개 (왼쪽 끝, 안의 3개, 오른쪽 끝)만 쓴다.
    # 걸음마다 기록이 4개씩 쌓이므로 구간 시작에서 4개 단위로 걸음을 찾는다.
    # 걸음 경계를 넘는 묶음은 걸음마다 다른 밀집 출력 다항식을 섞어 정확도가 떨어졌다 (문제 기록 027 1.4).
    a = first_index + 4 * div(i - first_index, 4)
    b = min(last_index, a + 4)
    result = zeros(length(h.vs[i]))
    for j in a:b
        weight = 1.0
        for m in a:b
            if m != j
                weight *= (tau - h.ts[m]) / (h.ts[j] - h.ts[m])
            end
        end
        result .+= weight .* h.vs[j]
    end
    return result
end

# 기록 블록 인터페이스 (제안): records_history(block), record_history!(state, block, x, u, t, new_segment),
# maximum_step_s(block).
records_history(::Block) = false
maximum_step_s(::Block) = Inf

# ---------- 블록 ----------
mutable struct DelayStateP
    history::HistoryP
    region::Int
    breaks::Vector{Float64}   # 앞으로 올 끊김 시각 (Constant Delay만 쓴다)
end
DelayStateP(history, region) = DelayStateP(history, region, Float64[])
const PROPAGATE_JUMPS = Ref(true)

# 끊김 전파: 모든 구간 시작 + τ를 사건으로 두면 한 블록의 사건이 모든 블록의 구간을 나눠 사건이 연쇄로 늘었다
# (D1에서 6개 → 215개, 문제 기록 027 1.3). 그래서 첫 끊김 t = τ와, 새 구간을 열 때 이 블록의 입력 값이
# 실제로 뛴 경우의 (구간 시작 + τ)만 사건으로 둔다 (문제 기록 027 1.5).

# Constant Delay: t ≥ τ이면 y = u(t − τ), 아니면 InputHistory. 감시 g = t − τ (상승).
struct ConstantDelayP <: Block
    delay::Float64
    input_history::Float64
end
n_inputs(::ConstantDelayP) = 1
n_outputs(::ConstantDelayP) = 1
has_direct_feedthrough(::ConstantDelayP) = false
n_events(::ConstantDelayP) = 1
event_directions(::ConstantDelayP) = [1]
event_terminal(::ConstantDelayP) = [true]
simulation_internal_state(b::ConstantDelayP) = DelayStateP(HistoryP(), 0, [b.delay])
records_history(::ConstantDelayP) = true
maximum_step_s(b::ConstantDelayP) = b.delay
outputs!(y, b::ConstantDelayP, x, u, t) = (y[1] = b.input_history; nothing)
function simulation_output!(y, b::ConstantDelayP, x, u, t, s, w)
    value = s.region == 1 ? lookup(s.history, t - b.delay) : nothing
    y[1] = value === nothing ? b.input_history : value[1]
    nothing
end
event_values!(g, b::ConstantDelayP, x, u, t, s) = (g[1] = isempty(s.breaks) ? -1.0 : t - s.breaks[1]; nothing)
apply_event!(x, b::ConstantDelayP, u, t, i, s) = (s.region = 1; nothing)
function refresh_mode!(s, b::ConstantDelayP, x, u, t)
    s.region = t < b.delay ? 0 : 1
    while !isempty(s.breaks) && s.breaks[1] <= t
        popfirst!(s.breaks)
    end
    nothing
end
function record_history!(s::DelayStateP, b::ConstantDelayP, x, u, t, new_segment)
    if PROPAGATE_JUMPS[] && new_segment && !isempty(s.history.ts) && u[1] != s.history.vs[end][1]
        push!(s.breaks, t + b.delay)
    end
    push_history!(s.history, t, [u[1]], Float64[], new_segment)
end

# Variable Delay: 입력 (u, d, history). t − d ≥ 0이면 y = u(t − d), 아니면 y = history(t). 감시 g = t − d (양방향).
struct VariableDelayP <: Block
    maximum_delay::Float64
end
n_inputs(::VariableDelayP) = 3
n_outputs(::VariableDelayP) = 1
has_direct_feedthrough(::VariableDelayP) = true
n_events(::VariableDelayP) = 1
event_directions(::VariableDelayP) = [0]
event_terminal(::VariableDelayP) = [true]
simulation_internal_state(::VariableDelayP) = DelayStateP(HistoryP(), 0)
records_history(::VariableDelayP) = true
outputs!(y, b::VariableDelayP, x, u, t) = (y[1] = u[3]; nothing)
function simulation_output!(y, b::VariableDelayP, x, u, t, s, w)
    if u[2] < 0 || u[2] > b.maximum_delay
        throw(ArgumentError("delay time must be within [0, MaxDelayTime]"))
    end
    tau = t - u[2]
    if s.region == 0 || isempty(s.history.ts) || tau < s.history.ts[1]
        y[1] = u[3]
    elseif tau > s.history.ts[end]
        # 기록 끝을 넘는 조회 (d가 걸음보다 짧음): 마지막 구간의 끝 기록 4개와 현재 입력 (t, u)로 보간한다.
        # d = 0이면 y = u(t)가 정확하다. 외삽하지 않는다.
        h = s.history
        last_start = h.starts[end]
        first_index = max(last_start, length(h.ts) - 3)
        nodes = vcat(h.ts[first_index:end], t)
        values = vcat([v[1] for v in h.vs[first_index:end]], u[1])
        result = 0.0
        for j in eachindex(nodes)
            weight = 1.0
            for m in eachindex(nodes)
                if m != j
                    weight *= (tau - nodes[m]) / (nodes[j] - nodes[m])
                end
            end
            result += weight * values[j]
        end
        y[1] = result
    else
        y[1] = lookup(s.history, tau)[1]
    end
    nothing
end
event_values!(g, b::VariableDelayP, x, u, t, s) = (g[1] = t - u[2]; nothing)
apply_event!(x, b::VariableDelayP, u, t, i, s) = (s.region = 1 - s.region; nothing)
# 처음 모드: t − d ≥ 0이면 지연 구간 (Constant Delay의 t ≥ τ와 같은 쪽). d = 0이면 처음부터 y = u(t).
function start_mode!(s, b::VariableDelayP, x, u, t, x_probe, u_probe, t_probe)
    s.region = t - u[2] >= 0 ? 1 : 0
    nothing
end
function refresh_mode!(s, b::VariableDelayP, x, u, t)
    if t - u[2] > 0
        s.region = 1
    elseif t - u[2] < 0
        s.region = 0
    end
    nothing
end
record_history!(s::DelayStateP, b::VariableDelayP, x, u, t, new_segment) = push_history!(s.history, t, [u[1]], Float64[], new_segment)

# 주기 추정기: 상태 Z (적분 ∫ g(u,t) dt), 출력은 t < T에서 0, t ≥ T에서 f0 (Z(t) − Z(t − T))의 함수.
#   :offset   g = u,                         y = f0 ΔZ
#   :rms      g = u²,                        y = sqrt(|f0 ΔZ|)
#   :ampphase g = (u sin nωt, u cos nωt),    re = f0 ΔZ₁, im = f0 ΔZ₂, A = 2 sqrt(re² + im²), Φ = (A ≥ Amin) atan2(im, re)
#   :reim     같은 g,                          Re = 2 f0 ΔZ₁, Im = 2 f0 ΔZ₂
struct EstimatorP <: Block
    kind::Symbol
    f0::Float64
    harmonic::Int
    amplitude_minimum::Float64
end
EstimatorP(kind, f0) = EstimatorP(kind, f0, 1, 0.001)
estimator_states(b::EstimatorP) = b.kind in (:offset, :rms) ? 1 : 2
n_inputs(::EstimatorP) = 1
n_outputs(b::EstimatorP) = b.kind in (:offset, :rms) ? 1 : 2
has_direct_feedthrough(::EstimatorP) = false
n_states(b::EstimatorP) = estimator_states(b)
initial_state(b::EstimatorP) = zeros(estimator_states(b))
n_events(::EstimatorP) = 1
event_directions(::EstimatorP) = [1]
event_terminal(::EstimatorP) = [true]
simulation_internal_state(::EstimatorP) = DelayStateP(HistoryP(), 0)
records_history(::EstimatorP) = true
maximum_step_s(b::EstimatorP) = 1 / b.f0
function integrand(b::EstimatorP, u, t)
    if b.kind == :offset
        return [u]
    elseif b.kind == :rms
        return [u^2]
    end
    phase = 2pi * b.harmonic * b.f0 * t
    return [u * sin(phase), u * cos(phase)]
end
derivatives!(dx, b::EstimatorP, x, u, t) = (dx .= integrand(b, u[1], t); nothing)
outputs!(y, b::EstimatorP, x, u, t) = (fill!(y, 0.0); nothing)
function simulation_output!(y, b::EstimatorP, x, u, t, s, w)
    if s.region == 0
        fill!(y, 0.0)
        return nothing
    end
    past = lookup(s.history, t - 1 / b.f0)
    delta = x .- past
    if b.kind == :offset
        y[1] = b.f0 * delta[1]
    elseif b.kind == :rms
        y[1] = sqrt(abs(b.f0 * delta[1]))
    elseif b.kind == :ampphase
        re = b.f0 * delta[1]; im = b.f0 * delta[2]
        A = 2 * sqrt(re^2 + im^2)
        y[1] = A
        y[2] = A >= b.amplitude_minimum ? atan(im, re) : 0.0
    else
        y[1] = 2 * b.f0 * delta[1]; y[2] = 2 * b.f0 * delta[2]
    end
    nothing
end
event_values!(g, b::EstimatorP, x, u, t, s) = (g[1] = t - 1 / b.f0; nothing)
apply_event!(x, b::EstimatorP, u, t, i, s) = (s.region = 1; nothing)
refresh_mode!(s, b::EstimatorP, x, u, t) = (s.region = t < 1 / b.f0 ? 0 : 1; nothing)
record_history!(s::DelayStateP, b::EstimatorP, x, u, t, new_segment) = push_history!(s.history, t, collect(x), integrand(b, u[1], t), new_segment)

# 원천 (026 패키지 블록과 같은 식).
struct SineP <: Block
    amplitude::Float64
    bias::Float64
    angular_frequency::Float64
    phase::Float64
end
n_inputs(::SineP) = 0
n_outputs(::SineP) = 1
has_direct_feedthrough(::SineP) = false
outputs!(y, b::SineP, x, u, t) = (y[1] = b.amplitude * sin(b.angular_frequency * t + b.phase) + b.bias; nothing)
struct RampP <: Block
    slope::Float64
    initial::Float64
end
n_inputs(::RampP) = 0
n_outputs(::RampP) = 1
has_direct_feedthrough(::RampP) = false
outputs!(y, b::RampP, x, u, t) = (y[1] = b.initial + b.slope * t; nothing)

# ---------- 제안 패키지 변경 (시제품에서만 덮어씀) ----------
const STEP_CAP = Ref(Inf)

function record_history_all!(rhs, state, t, new_segment)
    NuriSystem.evaluate_all_outputs!(rhs, state, t)
    for (i, block) in enumerate(rhs.system.blocks)
        if records_history(block)
            NuriSystem.inputs!(rhs.input_sources, rhs.y, rhs.u, i)
            record_history!(rhs.internal_states[i], block, view(state, rhs.ranges[i]), rhs.u[i], t, new_segment)
        end
    end
end

function NuriSystem.record_dense_outputs!(recorded, rhs, integrator, initial_state, times)
    NuriSystem.record_dense_sample!(recorded, rhs, initial_state, first(times), 1)
    record_history_all!(rhs, initial_state, first(times), true)
    state = similar(initial_state)
    record_index = 2
    previous_s = first(times)
    while record_index <= length(times)
        NuriODE.advance_step!(integrator)
        right_s = NuriODE.integrator_time(integrator)
        NuriODE.interpolate_state!(state, integrator, right_s)
        if right_s == previous_s
            record_history_all!(rhs, state, right_s, true)        # 사건 뒤 상태로 새 구간을 연다
        else
            # 받아들인 걸음 안의 점 3개도 기록한다 (밀집 출력). 간격 h/4의 5점 보간이 걸음의 정확도를 따른다.
            # 사건으로 끝난 걸음도 같다: 오른쪽 끝(사건 전 상태)이 구간을 닫는다.
            left_s = previous_s
            for theta in (0.25, 0.5, 0.75)
                interior_s = left_s + theta * (right_s - left_s)
                NuriODE.interpolate_state!(state, integrator, interior_s)
                record_history_all!(rhs, state, interior_s, false)
            end
            NuriODE.interpolate_state!(state, integrator, right_s)
            record_history_all!(rhs, state, right_s, false)
        end
        previous_s = right_s
        while record_index <= length(times) && times[record_index] <= right_s
            recording_time_s = times[record_index]
            if integrator isa NuriODE.EventIntegrator && recording_time_s == right_s
                if NuriODE.event_pending(integrator)
                    break
                end
            end
            NuriODE.interpolate_state!(state, integrator, recording_time_s)
            NuriSystem.record_dense_sample!(recorded, rhs, state, recording_time_s, record_index)
            record_index += 1
        end
    end
    return nothing
end

# DOPRI5 최대 걸음.
function NuriODE.event_solver(problem, method::DormandPrince, first_stop_s)
    integrator = NuriODE.DormandPrinceIntegrator(problem, method, first_stop_s)
    integrator.maximum_step_s = min(integrator.maximum_step_s, STEP_CAP[])
    integrator.step_s = min(integrator.step_s, STEP_CAP[])
    return integrator
end
# BDF 최대 걸음: 간격을 바꿀 때 상한을 둔다.
function NuriODE.change_step!(integrator, step_s, ratio, q)
    if step_s > STEP_CAP[]
        ratio *= STEP_CAP[] / step_s
        step_s = STEP_CAP[]
    end
    if step_s != integrator.step_s || q != integrator.q
        NuriODE.reinterpolate_history!(integrator.history, integrator.interpolated, integrator.history_count, ratio, q)
        integrator.q = q
        integrator.step_s = step_s
        integrator.steps_at_size = 0
    end
    return nothing
end
function NuriODE.event_solver(problem, method::Union{BDF, NDF}, first_stop_s)
    integrator = NuriODE.BDFIntegrator(problem, method, first_stop_s)
    if integrator.step_s > STEP_CAP[]
        NuriODE.change_step!(integrator, STEP_CAP[], STEP_CAP[] / integrator.step_s, integrator.q)
    end
    return integrator
end

function simulate_capped(system, method; t_end, n_steps)
    STEP_CAP[] = minimum([maximum_step_s(b) for b in system.blocks]; init=Inf)
    try
        return simulate(system, method; t_end, n_steps)
    finally
        STEP_CAP[] = Inf
    end
end

# ---------- 시험 모델 ----------
const STOP_S = Dict("D1" => 3.0, "D2" => 2.0)
const F_IN = 1.3          # 입력 주파수 [Hz]
const F0 = 1.3            # 추정기 기본 주파수 [Hz]

function add!(system, name, block, inputs...)
    add_block!(system, name, block)
    for (port, source) in enumerate(inputs)
        connect!(system, (source, 1), (name, port))
    end
end

# D1: u = sin(2π 1.3 t + 0.4) + 0.3. 지연 τ 0.23 (history 0.5), 가변 지연 d = 0.15 + 0.1 sin(2π 0.5 t)
#     (history 입력 = 0.5 + 2t), 추정기 4개 (f0 1.3, n 1). 출력 8개: 지연, 가변 지연, offset, rms, A, Φ, Re, Im.
function build_d1()
    s = BlockSystem()
    add!(s, "u", SineP(1.0, 0.3, 2pi * F_IN, 0.4))
    add!(s, "d", SineP(0.1, 0.15, 2pi * 0.5, 0.0))
    add!(s, "hist", RampP(2.0, 0.5))
    add!(s, "delay", ConstantDelayP(0.23, 0.5), "u")
    add!(s, "vdelay", VariableDelayP(1.0), "u", "d", "hist")
    add!(s, "offset", EstimatorP(:offset, F0), "u")
    add!(s, "rms", EstimatorP(:rms, F0), "u")
    add!(s, "ampphase", EstimatorP(:ampphase, F0), "u")
    add!(s, "reim", EstimatorP(:reim, F0), "u")
    return s
end
function d1_outputs(result)
    o = result.outputs
    return vcat(o["delay"][1:1, :], o["vdelay"][1:1, :], o["offset"][1:1, :], o["rms"][1:1, :],
        o["ampphase"][1:2, :], o["reim"][1:2, :])
end

# D2: 지연 되먹임 dx/dt = 1 − 2 y, y = ConstantDelay(x; τ 0.21, history 0.5), x(0) = 0.
#     t < 0.21: y = 0.5. 출력 [x, y]. τ는 기록 시각(0.02 s 간격)과 겹치지 않게 고른다.
function build_d2()
    s = BlockSystem()
    add!(s, "one", Constant(1.0))
    add_block!(s, "x", Integrator(0.0))
    add!(s, "y", ConstantDelayP(0.21, 0.5), "x")
    add!(s, "twice", Gain(2.0), "y")
    add!(s, "err", Sum([1, -1]), "one", "twice")
    connect!(s, ("err", 1), ("x", 1))
    return s
end
d2_outputs(result) = vcat(result.outputs["x"][1:1, :], result.outputs["y"][1:1, :])

# D3 (2.5 s): 시제품의 가장자리 경우.
#   입력 도약: Step (0.3123 s, 0 → 1, 사건) → Constant Delay (τ 0.2537, history −0.5) → Integrator (x0 0).
#   작은 지연과 재진입: Variable Delay (MaxDelayTime 1)(sin(2π 1.7 t), d = 0.5 − 0.48 cos(2π t), history = 0.3 − t).
#     t − d는 0.0268 s에서 양, 0.0814 s에서 음, 0.6865 s에서 다시 양이 된다. d는 t = 0, 1, 2에서 0.02 s다.
#   고조파: u = 0.2 + sin(2π 1.1 t) + 0.3 sin(2π 2.2 t + 0.7) + 0.02 sin(2π 3.3 t + 1.1), f0 1.1.
#     Amplitude/Phase n = 2, n = 3 (amplitude_minimum 0.05 > 0.02이라 Φ = 0), Real/Imaginary n = 2.
#   출력 9개: 지연, 적분, 가변 지연, A₂, Φ₂, A₃, Φ₃, Re₂, Im₂.
const F3 = 1.1
function build_d3()
    s = BlockSystem()
    add!(s, "step", Step(0.3123, 0.0, 1.0; zero_crossing=true))
    add!(s, "delay", ConstantDelayP(0.2537, -0.5), "step")
    add!(s, "integral", Integrator(0.0), "delay")
    add!(s, "v", SineP(1.0, 0.0, 2pi * 1.7, 0.0))
    add!(s, "d", SineP(0.48, 0.5, 2pi, -pi / 2))
    add!(s, "hist", RampP(-1.0, 0.3))
    add!(s, "vdelay", VariableDelayP(1.0), "v", "d", "hist")
    add!(s, "h1", SineP(1.0, 0.2, 2pi * F3, 0.0))
    add!(s, "h2", SineP(0.3, 0.0, 2pi * 2 * F3, 0.7))
    add!(s, "h3", SineP(0.02, 0.0, 2pi * 3 * F3, 1.1))
    add!(s, "u", Sum([1, 1, 1]), "h1", "h2", "h3")
    add!(s, "ap2", EstimatorP(:ampphase, F3, 2, 0.001), "u")
    add!(s, "ap3", EstimatorP(:ampphase, F3, 3, 0.05), "u")
    add!(s, "ri2", EstimatorP(:reim, F3, 2, 0.001), "u")
    return s
end
function d3_outputs(result)
    o = result.outputs
    return vcat(o["delay"][1:1, :], o["integral"][1:1, :], o["vdelay"][1:1, :], o["ap2"][1:2, :],
        o["ap3"][1:2, :], o["ri2"][1:2, :])
end

const BUILDERS = Dict("D1" => build_d1, "D2" => build_d2, "D3" => build_d3)
const OUTPUTS = Dict("D1" => d1_outputs, "D2" => d2_outputs, "D3" => d3_outputs)
STOP_S["D3"] = 2.5

# ---------- 기준해 ----------
setprecision(BigFloat, 128)
B(x) = parse(BigFloat, string(x))
record_times(name) = [B(STOP_S[name]) * k / 100 for k in 0:100]

function reference_d1()
    w = 2 * big(pi) * B(F_IN); p = B(0.4); c = B(0.3)
    u(t) = sin(w * t + p) + c
    T = 1 / B(F0); f0 = B(F0); wn = 2 * big(pi) * B(F0)
    # 닫힌 꼴 적분: ∫ u, ∫ u², ∫ u sin(wn t), ∫ u cos(wn t) (w = wn이라 공명 항이 있다).
    Iu(a, b) = (-cos(w * b + p) + cos(w * a + p)) / w + c * (b - a)
    function Iu2(a, b)
        F(t) = t / 2 - sin(2 * (w * t + p)) / (4 * w) - 2 * c * cos(w * t + p) / w + c^2 * t
        return F(b) - F(a)
    end
    # u sin(wn t) = sin(wt+p) sin(wt) + c sin(wt) (w = wn) = [cos p − cos(2wt+p)]/2 + c sin wt
    Is(a, b) = (cos(p) * (b - a) / 2 - (sin(2w * b + p) - sin(2w * a + p)) / (4w)) + c * (-cos(w * b) + cos(w * a)) / w
    # u cos(wn t) = sin(wt+p) cos(wt) + c cos(wt) = [sin(2wt+p) + sin p]/2 + c cos wt
    Ic(a, b) = (sin(p) * (b - a) / 2 - (cos(2w * b + p) - cos(2w * a + p)) / (4w)) + c * (sin(w * b) - sin(w * a)) / w
    rows = Vector{Vector{BigFloat}}()
    for t in record_times("D1")
        delay = t < B(0.23) ? B(0.5) : u(t - B(0.23))
        d = B(0.15) + B(0.1) * sin(2 * big(pi) * B(0.5) * t)
        vdelay = t - d < 0 ? B(0.5) + 2 * t : u(t - d)
        if t < T
            est = zeros(BigFloat, 6)
        else
            a = t - T
            re = f0 * Is(a, t); im = f0 * Ic(a, t)
            A = 2 * sqrt(re^2 + im^2)
            est = [f0 * Iu(a, t), sqrt(abs(f0 * Iu2(a, t))), A, A >= B(0.001) ? atan(im, re) : big(0), 2re, 2im]
        end
        push!(rows, vcat([delay, vdelay], est))
    end
    return reduce(hcat, rows)
end

# D2: 단계법 (method of steps). 구간 [kτ, (k+1)τ]마다 x는 다항식이다. BigFloat 계수로 정확히 적분한다.
function reference_d2()
    tau = B(0.21)
    # 다항식은 국소 변수 s = t − kτ의 계수 벡터 (낮은 차수부터).
    polyval(c, s) = sum(c[i] * s^(i - 1) for i in eachindex(c))
    integrate(c) = vcat(big(0), [c[i] / i for i in eachindex(c)])
    pieces = Vector{Vector{BigFloat}}()
    # k = 0: x' = 1 − 2·0.5 = 0 → x = 0.
    x0 = big(0)
    push!(pieces, [x0])
    nintervals = Int(ceil(B(STOP_S["D2"]) / tau)) + 1
    for k in 1:nintervals
        prev = pieces[end]
        # x'(kτ + s) = 1 − 2 x((k−1)τ + s): 앞 구간의 다항식을 그대로 쓴다.
        rhs = vcat(big(1) - 2 * prev[1], -2 .* prev[2:end])
        xk = polyval(prev, tau)
        piece = integrate(rhs)
        piece[1] = xk
        push!(pieces, piece)
    end
    rows = Vector{Vector{BigFloat}}()
    for t in record_times("D2")
        k = Int(floor(t / tau))
        if k >= 1 && t == k * tau
            k -= 0   # 경계에서는 오른쪽 구간 (연속이라 같다)
        end
        s = t - k * tau
        x = polyval(pieces[k + 1], s)
        y = k == 0 ? B(0.5) : polyval(pieces[k], s)
        push!(rows, [x, y])
    end
    return reduce(hcat, rows)
end

# D3: 닫힌 꼴. 추정기는 t ≥ T에서 상수다 (창이 기본 주기 하나라서 다른 고조파와 직교한다):
#   A₂ = 0.3, Φ₂ = 0.7, A₃ = 0.02, Φ₃ = 0 (A₃ < 0.05), Re₂ = 0.3 cos 0.7, Im₂ = 0.3 sin 0.7.
function reference_d3()
    rows = Vector{Vector{BigFloat}}()
    t_step = B(0.3123); tau = B(0.2537); T = 1 / B(F3)
    for t in record_times("D3")
        delay = t < tau ? B(-0.5) : (t - tau < t_step ? big(0) : big(1))
        if t < tau
            integral = B(-0.5) * t
        elseif t < t_step + tau
            integral = B(-0.5) * tau
        else
            integral = B(-0.5) * tau + (t - t_step - tau)
        end
        d = B(0.5) - B(0.48) * cos(2 * big(pi) * t)
        vdelay = t - d < 0 ? B(0.3) - t : sin(2 * big(pi) * B(1.7) * (t - d))
        if t < T
            est = zeros(BigFloat, 6)
        else
            est = [B(0.3), B(0.7), B(0.02), big(0), B(0.3) * cos(B(0.7)), B(0.3) * sin(B(0.7))]
        end
        push!(rows, vcat([delay, integral, vdelay], est))
    end
    return reduce(hcat, rows)
end

# 출력마다 (기록 101개의 최대 절대 오차) / (기준 최대 크기)의 최대. 기준이 늘 0인 출력은 절대 오차를 쓴다.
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

function read_csv(path)
    rows = readlines(path)[2:end]
    return reduce(hcat, [parse.(Float64, split(r, ',')) for r in rows])
end

if abspath(PROGRAM_FILE) == (@__FILE__)
    references = Dict("D1" => Float64.(reference_d1()), "D2" => Float64.(reference_d2()), "D3" => Float64.(reference_d3()))
    if !isempty(ARGS)
        labels = Dict("D1" => "delay,vdelay,offset,rms,amplitude,phase,real,imag", "D2" => "x,y",
            "D3" => "delay,integral,vdelay,amplitude2,phase2,amplitude3,phase3,real2,imag2")
        for name in ("D1", "D2", "D3")
            open(joinpath(ARGS[1], "delay_reference_$name.csv"), "w") do io
                println(io, "t_s," * labels[name])
                for (k, t) in enumerate(range(0, STOP_S[name]; length=101))
                    println(io, join([@sprintf("%.17e", v) for v in vcat(t, references[name][:, k])], ","))
                end
            end
        end
    end
    for name in ("D1", "D2", "D3")
        system = BUILDERS[name]()
        line = name
        simscape_path = joinpath(@__DIR__, "..", "..", "benchmarks", "data", "simscape_delay_$name.csv")
        for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            for rtol in (1e-6, 1e-8, 1e-10)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate_capped(system, method; t_end=STOP_S[name], n_steps=100)
                outputs = OUTPUTS[name](result)
                line *= @sprintf(" %s %.0e %.2e", label, rtol, relative_error(outputs, references[name]))
                if rtol == 1e-10
                    line *= @sprintf(" [ev %d", length(result.events))
                    if isfile(simscape_path)
                        line *= @sprintf(" sim %.1e", relative_error(outputs, read_csv(simscape_path)[2:end, :]))
                    end
                    line *= "]"
                end
            end
        end
        println(line)
        flush(stdout)
    end
end
