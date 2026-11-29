# 시제품 026: Simscape Foundation 물리 신호 블록(스칼라) 27개를 블록 인터페이스로 짧게 구현하고,
# 시험 모델 P1~P4를 독립 기준해(닫힌 해, BigFloat 적분)와 Simscape CSV(benchmarks/matlab/simscape_signal.m)에 비교한다.
# 꺾이거나 끊기는 블록은 모드를 걸음 안에서 고정하고 감시 함수로 모드를 바꾼다 (025 문제 기록 1.2의 교훈).
# 사용 (저장소 최상위): julia --project=. prototypes/026-signal/signal_prototype.jl [기준 CSV 출력 폴더]
#   julia --project=. prototypes/026-signal/signal_prototype.jl measure  -> 기준 CSV를 읽어 B1만 잰다
using NuriSystem
using NuriNetwork
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriSystem: n_inputs, n_outputs, has_direct_feedthrough, outputs!, n_states, initial_state, derivatives!,
    n_events, event_directions, event_terminal, event_values!, apply_event!, refresh_mode!,
    simulation_output!, simulation_internal_state, simulation_derivatives!

mutable struct RegionP
    region::Int
end

# ---------- 원천 ----------
# Step: 감시 g = t − t_step (상승). 모드 0 = 전, 1 = 후.
struct StepP <: Block
    step_time::Float64
    initial_value::Float64
    final_value::Float64
end
n_inputs(::StepP) = 0
n_outputs(::StepP) = 1
has_direct_feedthrough(::StepP) = false
n_events(::StepP) = 1
event_directions(::StepP) = [1]
event_terminal(::StepP) = [true]
simulation_internal_state(::StepP) = RegionP(0)
outputs!(y, b::StepP, x, u, t) = (y[1] = t < b.step_time ? b.initial_value : b.final_value; nothing)
simulation_output!(y, b::StepP, x, u, t, m, w) = (y[1] = m.region == 0 ? b.initial_value : b.final_value; nothing)
event_values!(g, b::StepP, x, u, t, m) = (g[1] = t - b.step_time; nothing)
apply_event!(x, b::StepP, u, t, i, m) = (m.region = 1; nothing)
refresh_mode!(m, b::StepP, x, u, t) = (m.region = t < b.step_time ? 0 : 1; nothing)

# Ramp: t < start이면 y0, 아니면 y0 + slope (t − start). 감시 g = t − start (상승).
struct RampP <: Block
    slope::Float64
    start_time::Float64
    initial_output::Float64
end
n_inputs(::RampP) = 0
n_outputs(::RampP) = 1
has_direct_feedthrough(::RampP) = false
n_events(::RampP) = 1
event_directions(::RampP) = [1]
event_terminal(::RampP) = [true]
simulation_internal_state(::RampP) = RegionP(0)
ramp_value(b, region, t) = region == 0 ? b.initial_output : b.initial_output + b.slope * (t - b.start_time)
outputs!(y, b::RampP, x, u, t) = (y[1] = ramp_value(b, t < b.start_time ? 0 : 1, t); nothing)
simulation_output!(y, b::RampP, x, u, t, m, w) = (y[1] = ramp_value(b, m.region, t); nothing)
event_values!(g, b::RampP, x, u, t, m) = (g[1] = t - b.start_time; nothing)
apply_event!(x, b::RampP, u, t, i, m) = (m.region = 1; nothing)
refresh_mode!(m, b::RampP, x, u, t) = (m.region = t < b.start_time ? 0 : 1; nothing)

# Sine Wave: y = A sin(ω t + φ) + bias.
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

# ---------- 함수 ----------
struct BiasP <: Block
    bias::Float64
end
n_inputs(::BiasP) = 1
n_outputs(::BiasP) = 1
has_direct_feedthrough(::BiasP) = true
outputs!(y, b::BiasP, x, u, t) = (y[1] = u[1] + b.bias; nothing)

struct DivideP <: Block end
n_inputs(::DivideP) = 2
n_outputs(::DivideP) = 1
has_direct_feedthrough(::DivideP) = true
outputs!(y, b::DivideP, x, u, t) = (y[1] = u[1] / u[2]; nothing)

struct MathP <: Block
    choice::Symbol
    exponent::Float64
end
n_inputs(::MathP) = 1
n_outputs(::MathP) = 1
has_direct_feedthrough(::MathP) = true
function math_value(choice, v, I)
    choice == :sin && return sin(I)
    choice == :cos && return cos(I)
    choice == :exp && return exp(I)
    choice == :log && return log(I)
    choice == :pow10 && return 10.0^I
    choice == :log10 && return log10(I)
    choice == :square && return I^2
    choice == :sqrt && return sqrt(I)
    choice == :reciprocal && return 1 / I
    choice == :tanh && return tanh(I)
    choice == :pow && return I^v
    error("choice")
end
outputs!(y, b::MathP, x, u, t) = (y[1] = math_value(b.choice, b.exponent, u[1]); nothing)

# Signal Specification: 값을 그대로 넘긴다.
struct IdentityP <: Block end
n_inputs(::IdentityP) = 1
n_outputs(::IdentityP) = 1
has_direct_feedthrough(::IdentityP) = true
outputs!(y, b::IdentityP, x, u, t) = (y[1] = u[1]; nothing)

# Terminator: 입력 하나, 출력 없음.
struct TerminatorP <: Block end
n_inputs(::TerminatorP) = 1
n_outputs(::TerminatorP) = 0
has_direct_feedthrough(::TerminatorP) = false
outputs!(y, b::TerminatorP, x, u, t) = nothing

# ---------- 선형 ----------
# Transfer Function: 지연 T dy/dt = u − y (상태 y). 앞섬-지연 상태 X: dX/dt = (u − X)/T2, y = X + (T1/T2)(u − X).
struct LagP <: Block
    T::Float64
    y0::Float64
end
n_inputs(::LagP) = 1
n_outputs(::LagP) = 1
has_direct_feedthrough(::LagP) = false
n_states(::LagP) = 1
initial_state(b::LagP) = [b.y0]
outputs!(y, b::LagP, x, u, t) = (y[1] = x[1]; nothing)
derivatives!(dx, b::LagP, x, u, t) = (dx[1] = (u[1] - x[1]) / b.T; nothing)

struct LeadLagP <: Block
    T1::Float64
    T2::Float64
    y0::Float64
    u0::Float64   # 시작 시각의 입력 (초기 상태 X0 = (T2 y0 − T1 u0)/(T2 − T1))
end
n_inputs(::LeadLagP) = 1
n_outputs(::LeadLagP) = 1
has_direct_feedthrough(::LeadLagP) = true
n_states(::LeadLagP) = 1
initial_state(b::LeadLagP) = [(b.T2 * b.y0 - b.T1 * b.u0) / (b.T2 - b.T1)]
outputs!(y, b::LeadLagP, x, u, t) = (y[1] = x[1] + b.T1 / b.T2 * (u[1] - x[1]); nothing)
derivatives!(dx, b::LeadLagP, x, u, t) = (dx[1] = (u[1] - x[1]) / b.T2; nothing)

# State-Space (단일 입출력): E dx/dt = A x + B u, y = C x + D u. E는 정칙.
struct StateSpaceP <: Block
    Einv_A::Matrix{Float64}
    Einv_B::Vector{Float64}
    C::Vector{Float64}
    D::Float64
    x0::Vector{Float64}
end
StateSpaceP(A, B, C, D, E, x0) = StateSpaceP(E \ A, E \ B, C, D, x0)
n_inputs(::StateSpaceP) = 1
n_outputs(::StateSpaceP) = 1
has_direct_feedthrough(b::StateSpaceP) = b.D != 0
n_states(b::StateSpaceP) = length(b.x0)
initial_state(b::StateSpaceP) = copy(b.x0)
outputs!(y, b::StateSpaceP, x, u, t) = (y[1] = sum(b.C .* x) + b.D * u[1]; nothing)
derivatives!(dx, b::StateSpaceP, x, u, t) = (dx .= b.Einv_A * x .+ b.Einv_B .* u[1]; nothing)

# Integrator (포화): 모드 0 자유 dx/dt = u, 1 위 포화, −1 아래 포화 (dx/dt = 0).
#   Simscape: 위 포화는 x > xu 이고 u > 0이면 시작, u < 0이면 끝 (아래도 같은 꼴).
#   감시 함수 4개, 방향 고정: 1 = x − xu (상승, 위 포화 시작), 2 = x − xl (하강, 아래 포화 시작),
#   3 = u (하강, 위 포화 끝), 4 = u (상승, 아래 포화 끝). 해당 모드가 아닐 때 3, 4는 상수 1, −1로 둔다.
#   양방향 감시를 쓰면 포화를 벗어나는 순간 x − xu가 +ε에서 내려가는 것을 다시 들어가는 교차로 센다.
struct LimitedIntegratorP <: Block
    x0::Float64
    upper::Float64
    lower::Float64
end
n_inputs(::LimitedIntegratorP) = 1
n_outputs(::LimitedIntegratorP) = 1
has_direct_feedthrough(::LimitedIntegratorP) = false
n_states(::LimitedIntegratorP) = 1
initial_state(b::LimitedIntegratorP) = [b.x0]
n_events(::LimitedIntegratorP) = 4
event_directions(::LimitedIntegratorP) = [1, -1, -1, 1]
event_terminal(::LimitedIntegratorP) = [true, true, true, true]
simulation_internal_state(::LimitedIntegratorP) = RegionP(0)
outputs!(y, b::LimitedIntegratorP, x, u, t) = (y[1] = x[1]; nothing)
derivatives!(dx, b::LimitedIntegratorP, x, u, t) = (dx[1] = u[1]; nothing)
simulation_derivatives!(dx, b::LimitedIntegratorP, x, u, t, m, w) = (dx[1] = m.region == 0 ? u[1] : 0.0; nothing)
function event_values!(g, b::LimitedIntegratorP, x, u, t, m)
    g[1] = x[1] - b.upper
    g[2] = x[1] - b.lower
    g[3] = m.region == 1 ? u[1] : 1.0
    g[4] = m.region == -1 ? u[1] : -1.0
    nothing
end
function apply_event!(x, b::LimitedIntegratorP, u, t, i, m)
    if i == 1 && m.region == 0
        m.region = 1
    elseif i == 2 && m.region == 0
        m.region = -1
    elseif i == 3 && m.region == 1
        m.region = 0
    elseif i == 4 && m.region == -1
        m.region = 0
    end
    nothing
end
refresh_mode!(m, b::LimitedIntegratorP, x, u, t) = nothing

# ---------- 비선형 (구간 모드) ----------
# Abs: 모드 s = ±1, y = s u, 감시 u (양방향).
struct AbsP <: Block end
n_inputs(::AbsP) = 1
n_outputs(::AbsP) = 1
has_direct_feedthrough(::AbsP) = true
n_events(::AbsP) = 1
event_directions(::AbsP) = [0]
event_terminal(::AbsP) = [true]
simulation_internal_state(::AbsP) = RegionP(1)
outputs!(y, b::AbsP, x, u, t) = (y[1] = abs(u[1]); nothing)
simulation_output!(y, b::AbsP, x, u, t, m, w) = (y[1] = m.region * u[1]; nothing)
event_values!(g, b::AbsP, x, u, t, m) = (g[1] = u[1]; nothing)
apply_event!(x, b::AbsP, u, t, i, m) = (m.region = -m.region; nothing)
refresh_mode!(m, b::AbsP, x, u, t) = (u[1] != 0 && (m.region = u[1] > 0 ? 1 : -1); nothing)

# Sign: 모드 ±1 (u = 0에서 시작하면 0). y = 모드.
struct SignP <: Block end
n_inputs(::SignP) = 1
n_outputs(::SignP) = 1
has_direct_feedthrough(::SignP) = true
n_events(::SignP) = 1
event_directions(::SignP) = [0]
event_terminal(::SignP) = [true]
simulation_internal_state(::SignP) = RegionP(0)
outputs!(y, b::SignP, x, u, t) = (y[1] = sign(u[1]); nothing)
simulation_output!(y, b::SignP, x, u, t, m, w) = (y[1] = m.region; nothing)
event_values!(g, b::SignP, x, u, t, m) = (g[1] = u[1]; nothing)
apply_event!(x, b::SignP, u, t, i, m) = (m.region = m.region == 0 ? 0 : -m.region; nothing)
# 사건 직후의 갱신: 입력이 경계 위(0)이면 사건이 정한 모드를 지킨다.
function refresh_mode!(m, b::SignP, x, u, t)
    if u[1] != 0 && m.region * u[1] <= 0
        m.region = Int(sign(u[1]))
    end
    nothing
end

# Max/Min: 모드 1 = 첫 입력, 2 = 둘째 입력. 감시 u1 − u2 (양방향). Simscape: u1 ≥ u2이면 u1 (Max).
struct ExtremeP <: Block
    take_max::Bool
end
n_inputs(::ExtremeP) = 2
n_outputs(::ExtremeP) = 1
has_direct_feedthrough(::ExtremeP) = true
n_events(::ExtremeP) = 1
event_directions(::ExtremeP) = [0]
event_terminal(::ExtremeP) = [true]
simulation_internal_state(::ExtremeP) = RegionP(1)
outputs!(y, b::ExtremeP, x, u, t) = (y[1] = b.take_max ? max(u[1], u[2]) : min(u[1], u[2]); nothing)
simulation_output!(y, b::ExtremeP, x, u, t, m, w) = (y[1] = u[m.region]; nothing)
event_values!(g, b::ExtremeP, x, u, t, m) = (g[1] = u[1] - u[2]; nothing)
apply_event!(x, b::ExtremeP, u, t, i, m) = (m.region = 3 - m.region; nothing)
function refresh_mode!(m, b::ExtremeP, x, u, t)
    if u[1] != u[2]
        first_wins = b.take_max ? u[1] > u[2] : u[1] < u[2]
        m.region = first_wins ? 1 : 2
    end
    nothing
end

# Saturation / Dead Zone: 모드 −1 (아래), 0 (가운데), 1 (위). 감시 1 = u − upper, 감시 2 = u − lower (양방향).
struct LimitsP <: Block
    upper::Float64
    lower::Float64
    dead_zone::Bool
end
n_inputs(::LimitsP) = 1
n_outputs(::LimitsP) = 1
has_direct_feedthrough(::LimitsP) = true
n_events(::LimitsP) = 2
event_directions(::LimitsP) = [0, 0]
event_terminal(::LimitsP) = [true, true]
simulation_internal_state(::LimitsP) = RegionP(0)
function limits_value(b, region, I)
    if b.dead_zone
        return region == 1 ? I - b.upper : (region == -1 ? I - b.lower : 0.0)
    end
    return region == 1 ? b.upper : (region == -1 ? b.lower : I)
end
limits_region(b, I) = I > b.upper ? 1 : (I < b.lower ? -1 : 0)
outputs!(y, b::LimitsP, x, u, t) = (y[1] = limits_value(b, limits_region(b, u[1]), u[1]); nothing)
simulation_output!(y, b::LimitsP, x, u, t, m, w) = (y[1] = limits_value(b, m.region, u[1]); nothing)
event_values!(g, b::LimitsP, x, u, t, m) = (g[1] = u[1] - b.upper; g[2] = u[1] - b.lower; nothing)
apply_event!(x, b::LimitsP, u, t, i, m) = (m.region = i == 1 ? (m.region == 1 ? 0 : 1) : (m.region == -1 ? 0 : -1); nothing)
# 현재 모드의 닫힌 구간 안이면 모드를 지킨다 (경계 위에서 되돌아가지 않게).
function limits_consistent(b, region, I)
    region == 1 && return I >= b.upper
    region == -1 && return I <= b.lower
    return b.lower <= I <= b.upper
end
function refresh_mode!(m, b::LimitsP, x, u, t)
    if !limits_consistent(b, m.region, u[1])
        m.region = limits_region(b, u[1])
    end
    nothing
end

# Switch: u2 ≥ threshold이면 u1, 아니면 u3. 모드 1 = u1, 0 = u3. 감시 u2 − threshold (양방향).
struct PSSwitchP <: Block
    threshold::Float64
end
n_inputs(::PSSwitchP) = 3
n_outputs(::PSSwitchP) = 1
has_direct_feedthrough(::PSSwitchP) = true
n_events(::PSSwitchP) = 1
event_directions(::PSSwitchP) = [0]
event_terminal(::PSSwitchP) = [true]
simulation_internal_state(::PSSwitchP) = RegionP(0)
outputs!(y, b::PSSwitchP, x, u, t) = (y[1] = u[2] >= b.threshold ? u[1] : u[3]; nothing)
simulation_output!(y, b::PSSwitchP, x, u, t, m, w) = (y[1] = m.region == 1 ? u[1] : u[3]; nothing)
event_values!(g, b::PSSwitchP, x, u, t, m) = (g[1] = u[2] - b.threshold; nothing)
apply_event!(x, b::PSSwitchP, u, t, i, m) = (m.region = 1 - m.region; nothing)
function refresh_mode!(m, b::PSSwitchP, x, u, t)
    if u[2] > b.threshold
        m.region = 1
    elseif u[2] < b.threshold
        m.region = 0
    end
    nothing
end
# 시작에서는 u2 = threshold이면 u1 (Simscape: u2 ≥ threshold).
NuriSystem.start_mode!(m, b::PSSwitchP, x, u, t, xp, up, tp) = (m.region = u[2] >= b.threshold ? 1 : 0; nothing)

# Floor / Ceil / Round / Fix: 모드 = 출력 정수 k. 구간 [lo, hi)의 두 경계를 감시한다.
#   감시 1 = u − hi (상승 → k + 1), 감시 2 = u − lo (하강 → k − 1).
struct RoundingP <: Block
    kind::Symbol
end
n_inputs(::RoundingP) = 1
n_outputs(::RoundingP) = 1
has_direct_feedthrough(::RoundingP) = true
n_events(::RoundingP) = 2
event_directions(::RoundingP) = [1, -1]
event_terminal(::RoundingP) = [true, true]
simulation_internal_state(::RoundingP) = RegionP(0)
function rounding_value(kind, I)
    kind == :floor && return floor(I)
    kind == :ceil && return ceil(I)
    kind == :round && return round(I, RoundNearestTiesAway)
    return trunc(I)
end
function rounding_bounds(kind, k)
    kind == :floor && return (k, k + 1.0)
    kind == :ceil && return (k - 1.0, k)
    kind == :round && return (k - 0.5, k + 0.5)
    return (k > 0 ? k : k - 1.0, k < 0 ? k : k + 1.0)   # fix: 0을 향해 자른다
end
outputs!(y, b::RoundingP, x, u, t) = (y[1] = rounding_value(b.kind, u[1]); nothing)
simulation_output!(y, b::RoundingP, x, u, t, m, w) = (y[1] = m.region; nothing)
function event_values!(g, b::RoundingP, x, u, t, m)
    low, high = rounding_bounds(b.kind, m.region)
    g[1] = u[1] - high
    g[2] = u[1] - low
    nothing
end
apply_event!(x, b::RoundingP, u, t, i, m) = (m.region += i == 1 ? 1 : -1; nothing)
function refresh_mode!(m, b::RoundingP, x, u, t)
    low, high = rounding_bounds(b.kind, m.region)
    if u[1] < low || u[1] > high
        m.region = Int(rounding_value(b.kind, u[1]))
    end
    nothing
end
NuriSystem.start_mode!(m, b::RoundingP, x, u, t, xp, up, tp) = (m.region = Int(rounding_value(b.kind, u[1])); nothing)

# ---------- 시험 모델 ----------
const STOP_S = Dict("P1" => 1.0, "P2" => 2.0, "P3" => 2.0, "P4" => 3.0)
w(f) = 2pi * f

function add!(system, name, block, inputs...)
    add_block!(system, name, block)
    for (port, source) in enumerate(inputs)
        connect!(system, (source, 1), (name, port))
    end
end

# P1 (정적): 원천과 함수. 출력 블록 이름 = 출력 순서.
const P1_MATH = (:sin, :cos, :exp, :log, :pow10, :log10, :square, :sqrt, :reciprocal, :tanh, :pow)
function build_p1()
    s = BlockSystem()
    add!(s, "step", StepP(0.2372, 1.0, 3.0))
    add!(s, "ramp", RampP(2.0, 0.1013, 0.5))
    add!(s, "sine", SineP(2.0, 0.5, w(1.5), 0.3))
    add!(s, "const", Constant(0.7))
    add!(s, "two", Constant(2.0))
    add!(s, "w", SineP(0.5, 1.5, w(1.0), 0.0))
    add!(s, "y1", Sum([1, 1]), "step", "ramp")
    add!(s, "y2", Sum([1, -1]), "sine", "const")
    add!(s, "gain", Gain(-3.0), "sine")
    add!(s, "y3", BiasP(1.25), "gain")
    add!(s, "prod", Product(2), "sine", "ramp")
    add!(s, "den", Sum([1, 1]), "two", "step")
    add!(s, "y4", DivideP(), "prod", "den")
    for choice in P1_MATH
        add!(s, "m_$(choice)", MathP(choice, 1.7), "w")
    end
    add!(s, "y16", IdentityP(), "sine")
    add!(s, "term", TerminatorP(), "ramp")
    return s
end
p1_names() = vcat(["y1", "y2", "y3", "y4"], ["m_$(c)" for c in P1_MATH], ["y16"])

# P2 (선형): 적분기, 지연, 앞섬-지연, 상태 공간, 포화 적분기.
const P2_SS = (A=[0.0 1.0; -4.0 -0.8], B=[0.0, 1.0], C=[1.0, 0.0], D=0.5, E=[1.0 0.0; 0.0 2.0], x0=[0.1, -0.2])
function build_p2()
    s = BlockSystem()
    add!(s, "s1", SineP(1.3, 0.0, w(0.75), 0.0))
    add!(s, "step", StepP(0.4123, 0.0, 1.0))
    add!(s, "s2", SineP(3.0, -0.6, w(1.25), 0.0))
    add!(s, "o1", Integrator(0.2), "s1")
    add!(s, "o2", LagP(0.3, 0.1), "step")
    add!(s, "o3", LeadLagP(0.5, 0.2, 0.05, 0.0), "s1")
    add!(s, "o4", StateSpaceP(P2_SS.A, P2_SS.B, P2_SS.C, P2_SS.D, P2_SS.E, P2_SS.x0), "step")
    add!(s, "o5", LimitedIntegratorP(0.0, 0.4, -0.3), "s2")
    return s
end
p2_names() = ["o1", "o2", "o3", "o4", "o5"]

# P3 (비선형): u = 1.65 sin(2π t + 0.2) + 0.3, v = 0.9 sin(2π 1.6 t + 1.0). 출력은 각 블록 출력의 적분 (x0 = 0).
const P3_U = (A=1.65, bias=0.3, f=1.0, phase=0.2)
const P3_V = (A=0.9, bias=0.0, f=1.6, phase=1.0)
const P3_BLOCKS = ("abs", "sign", "max", "min", "saturation", "dead_zone", "switch", "floor", "ceil", "round", "fix")
function build_p3()
    s = BlockSystem()
    add!(s, "u", SineP(P3_U.A, P3_U.bias, w(P3_U.f), P3_U.phase))
    add!(s, "v", SineP(P3_V.A, P3_V.bias, w(P3_V.f), P3_V.phase))
    add!(s, "c", Constant(-0.25))
    add!(s, "abs", AbsP(), "u")
    add!(s, "sign", SignP(), "u")
    add!(s, "max", ExtremeP(true), "u", "v")
    add!(s, "min", ExtremeP(false), "u", "v")
    add!(s, "saturation", LimitsP(0.8, -0.6, false), "u")
    add!(s, "dead_zone", LimitsP(0.5, -0.4, true), "u")
    add!(s, "switch", PSSwitchP(0.1), "u", "v", "c")
    for kind in (:floor, :ceil, :round, :fix)
        add!(s, string(kind), RoundingP(kind), "u")
    end
    for name in P3_BLOCKS
        add!(s, "int_$name", Integrator(0.0), name)
    end
    return s
end
p3_names() = ["int_$name" for name in P3_BLOCKS]

# P4 (물리 결합): 제어 전압원 − 1 kΩ − 1 mF (이상 커패시터) − 기준, 전압 센서.
#   e = Step(0.05 s, 0 → 5 V) − v_C, 명령 = Saturation(4 e + z, ±12 V), dz/dt = 20 e.
function build_p4()
    net = PhysicalNetwork()
    add_component!(net, "Sensor", VoltageSensor(), "c", "ground")
    add_component!(net, "Source", ControlledVoltageSource(), "src", "ground")
    add_component!(net, "R", Resistor(1e3), "src", "c")
    add_component!(net, "C", Capacitor(; capacitance_F=1e-3, series_resistance_Ohm=0), "c", "ground")
    s = BlockSystem()
    add!(s, "setpoint", StepP(0.05, 0.0, 5.0))
    add_block!(s, "net", NetworkBlock(net; linear_solver=:sparse))
    add!(s, "error", Sum([1, -1]), "setpoint", "net")
    add!(s, "kp", Gain(4.0), "error")
    add!(s, "ki", Gain(20.0), "error")
    add!(s, "z", Integrator(0.0), "ki")
    add!(s, "sum", Sum([1, 1]), "kp", "z")
    add!(s, "sat", LimitsP(12.0, -12.0, false), "sum")
    connect!(s, ("sat", 1), ("net", 1))
    return s
end
p4_names() = ["net", "sat", "z"]

# 제안하는 패키지 변경 (명세 026 구현 2): 회로망 블록의 출력이 입력에 의존하지 않으면 (희소 경로의 출력 의존 구조)
# 직통이 없다고 알린다. 그러면 P4의 net → error → sat → net이 대수 루프가 아니다 (문제 기록 026 1.7).
# 조밀 경로의 output_dependencies는 has_direct_feedthrough를 불러 정하므로 (순환) 희소 경로에만 쓴다.
function NuriSystem.has_direct_feedthrough(b::NetworkBlock{<:Tuple, NuriNetwork.SparseNetworkSolver})
    return b.input_count > 0 && any(!isempty, NuriSystem.output_dependencies(b)[2])
end

const BUILDERS = Dict("P1" => build_p1, "P2" => build_p2, "P3" => build_p3, "P4" => build_p4)
const NAMES = Dict("P1" => p1_names, "P2" => p2_names, "P3" => p3_names, "P4" => p4_names)

function output_matrix(result, name)
    names = NAMES[name]()
    return reduce(vcat, [result.outputs[n][1:1, :] for n in names])
end

# ---------- 독립 기준해 ----------
setprecision(BigFloat, 128)
const BIGPI = big(pi)
bigw(f) = 2 * BIGPI * parse(BigFloat, string(f))
B(x) = parse(BigFloat, string(x))
record_times(name) = [B(STOP_S[name]) * k / 100 for k in 0:100]

# P1: 닫힌 해.
function reference_p1()
    rows = Vector{Vector{BigFloat}}()
    for t in record_times("P1")
        step = t < B(0.2372) ? big(1) : big(3)
        ramp = t < B(0.1013) ? B(0.5) : B(0.5) + 2 * (t - B(0.1013))
        sine = 2 * sin(bigw(1.5) * t + B(0.3)) + B(0.5)
        wv = B(0.5) * sin(bigw(1.0) * t) + B(1.5)
        math = [c == :pow10 ? big(10)^wv : c == :pow ? wv^B(1.7) : c == :reciprocal ? 1 / wv :
            c == :square ? wv^2 : getfield(Base, c)(wv) for c in P1_MATH]
        push!(rows, vcat([step + ramp, sine - B(0.7), -3 * sine + B(1.25), sine * ramp / (2 + step)], math, [sine]))
    end
    return reduce(hcat, rows)
end

# P2: 닫힌 해 (o1, o2, o3, o5)와 BigFloat RK4 (o4).
function reference_p2()
    A1 = B(1.3); w1 = bigw(0.75); ts = B(0.4123)
    T = B(0.3); T1 = B(0.5); T2 = B(0.2)
    X0 = (T2 * B(0.05) - 0) / (T2 - T1)
    gain = A1 / (1 + (w1 * T2)^2)
    Cx = X0 + gain * w1 * T2
    # o4: E x' = A x + B u (u = 0 → 1 at ts), RK4 h = 1e-5 s (2e5 걸음), 계단 시각에서 나눈다.
    Am = [big(0) big(1); big(-4) B(-0.8)]; Em = [big(1) big(0); big(0) big(2)]
    EA = Em \ Am; EB = Em \ [big(0), big(1)]
    times = record_times("P2")
    ss = Vector{BigFloat}(undef, 101)
    x = [B(0.1), B(-0.2)]; t = big(0); h = big(1) / 100000
    f(x, u) = EA * x .+ EB .* u
    function advance!(x, t, target)
        while target - t > h / 2
            dt = min(h, target - t)
            u = t < ts ? big(0) : big(1)
            k1 = f(x, u); k2 = f(x .+ dt / 2 .* k1, u); k3 = f(x .+ dt / 2 .* k2, u); k4 = f(x .+ dt .* k3, u)
            x .+= dt / 6 .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
            t += dt
        end
        return t
    end
    for (k, target) in enumerate(times)
        if t < ts && target > ts
            t = advance!(x, t, ts); t = ts
        end
        t = advance!(x, t, target); t = target
        ss[k] = x[1] + B(0.5) * (target < ts ? 0 : 1)
    end
    # o5: 포화 적분기 (s2 = 3 sin(ω2 t) − 0.6, 위 0.4, 아래 −0.3). 구간마다 닫힌 꼴, 사건은 이분법.
    w2 = bigw(1.25)
    F(t) = -3 * cos(w2 * t) / w2 - B(0.6) * t
    s2(t) = 3 * sin(w2 * t) - B(0.6)
    segments = limited_segments(F, s2, B(0.4), B(-0.3), B(2.0))
    rows = Vector{Vector{BigFloat}}()
    for (k, t) in enumerate(times)
        o1 = B(0.2) + A1 * (1 - cos(w1 * t)) / w1
        o2 = t < ts ? B(0.1) * exp(-t / T) : 1 + (B(0.1) * exp(-ts / T) - 1) * exp(-(t - ts) / T)
        U = A1 * sin(w1 * t)
        X = Cx * exp(-t / T2) + gain * (sin(w1 * t) - w1 * T2 * cos(w1 * t))
        o3 = X + T1 / T2 * (U - X)
        push!(rows, [o1, o2, o3, ss[k], limited_value(segments, F, t)])
    end
    return reduce(hcat, rows), [s[1] for s in segments[2:end]]
end

# 포화 적분기의 구간 목록: (시작 시각, 모드, 시작 값). 모드 0 = 자유, 1 = 위, −1 = 아래.
function bisect(f, a, b)
    fa = f(a)
    for iteration in 1:200
        m = (a + b) / 2
        if (f(m) > 0) == (fa > 0)
            a = m; fa = f(m)
        else
            b = m
        end
    end
    return b
end
function first_root(f, a, b; samples=20000)
    previous = f(a); ta = a
    for k in 1:samples
        tb = a + (b - a) * k / samples
        value = f(tb)
        if (value > 0) != (previous > 0) && previous != 0
            return bisect(f, ta, tb)
        end
        previous = value; ta = tb
    end
    return nothing
end
function limited_segments(F, s, upper, lower, stop)
    segments = Tuple{BigFloat, Int, BigFloat}[(BigFloat(0), 0, BigFloat(0))]
    while true
        start, mode, value = segments[end]
        if mode == 0
            x(t) = value + F(t) - F(start)
            hit_up = first_root(t -> x(t) - upper, start + big(1) / 10^30, stop)
            hit_low = first_root(t -> x(t) - lower, start + big(1) / 10^30, stop)
            candidates = [(h, m, b) for (h, m, b) in ((hit_up, 1, upper), (hit_low, -1, lower)) if h !== nothing]
            isempty(candidates) && break
            h, m, b = candidates[argmin([c[1] for c in candidates])]
            push!(segments, (h, m, x(h)))
        else
            leave = first_root(t -> mode * s(t), start + big(1) / 10^30, stop)
            leave === nothing && break
            push!(segments, (leave, 0, value))
        end
    end
    return segments
end
function limited_value(segments, F, t)
    index = findlast(s -> s[1] <= t, segments)
    start, mode, value = segments[index]
    return mode == 0 ? value + F(t) - F(start) : value
end

# P3: 각 블록 출력은 a u + b v + c 꼴의 조각 함수다. 경계(근)를 이분법으로 찾고 조각마다 닫힌 꼴로 적분한다.
function reference_p3()
    Au = B(P3_U.A); bu = B(P3_U.bias); wu = bigw(P3_U.f); pu = B(P3_U.phase)
    Av = B(P3_V.A); wv = bigw(P3_V.f); pv = B(P3_V.phase)
    u(t) = Au * sin(wu * t + pu) + bu
    v(t) = Av * sin(wv * t + pv)
    U(t) = -Au * cos(wu * t + pu) / wu + bu * t
    V(t) = -Av * cos(wv * t + pv) / wv
    stop = B(2.0)
    # 블록마다 (경계 함수 목록, 조각 선택 함수 (a, b, c) = f(t)).
    rounding(kind) = kind == :round ? RoundNearestTiesAway : (kind == :floor ? RoundDown : (kind == :ceil ? RoundUp : RoundToZero))
    levels(kind) = kind == :round ? [B(-1.5), B(-0.5), B(0.5), B(1.5)] : [big(-1), big(0), big(1)]
    specs = Dict(
        "abs" => ([u], t -> u(t) > 0 ? (1, 0, 0) : (-1, 0, 0)),
        "sign" => ([u], t -> (0, 0, u(t) > 0 ? 1 : -1)),
        "max" => ([t -> u(t) - v(t)], t -> u(t) >= v(t) ? (1, 0, 0) : (0, 1, 0)),
        "min" => ([t -> u(t) - v(t)], t -> u(t) <= v(t) ? (1, 0, 0) : (0, 1, 0)),
        "saturation" => ([t -> u(t) - B(0.8), t -> u(t) + B(0.6)], t -> u(t) > B(0.8) ? (0, 0, B(0.8)) : (u(t) < B(-0.6) ? (0, 0, B(-0.6)) : (1, 0, 0))),
        "dead_zone" => ([t -> u(t) - B(0.5), t -> u(t) + B(0.4)], t -> u(t) > B(0.5) ? (1, 0, B(-0.5)) : (u(t) < B(-0.4) ? (1, 0, B(0.4)) : (0, 0, 0))),
        "switch" => ([t -> v(t) - B(0.1)], t -> v(t) >= B(0.1) ? (1, 0, 0) : (0, 0, B(-0.25))),
    )
    for kind in (:floor, :ceil, :round, :fix)
        specs[string(kind)] = ([t -> u(t) - c for c in levels(kind)], t -> (0, 0, round(u(t), rounding(kind))))
    end
    times = record_times("P3")
    result = zeros(BigFloat, length(P3_BLOCKS), 101)
    crossings = Dict{String, Vector{BigFloat}}()
    for (row, name) in enumerate(P3_BLOCKS)
        boundaries, piece = specs[name]
        roots = BigFloat[]
        for g in boundaries
            a = big(0); ga = g(a)
            n = 40000
            for k in 1:n
                b = stop * k / n
                gb = g(b)
                if (gb > 0) != (ga > 0)
                    push!(roots, bisect(g, a, b))
                end
                a = b; ga = gb
            end
        end
        sort!(roots)
        crossings[name] = roots
        for (column, t) in enumerate(times)
            edges = vcat(big(0), filter(r -> r < t, roots), t)
            total = big(0)
            for k in 1:(length(edges) - 1)
                t1 = edges[k]; t2 = edges[k + 1]
                t2 > t1 || continue
                a, bcoef, c = piece((t1 + t2) / 2)
                total += a * (U(t2) - U(t1)) + bcoef * (V(t2) - V(t1)) + c * (t2 - t1)
            end
            result[row, column] = total
        end
    end
    return result, crossings
end

# P4: BigFloat RK4 (h = 1e-5 s)와 사건 이분법 (계단 시각, 포화 경계 4e + z = ±12).
function reference_p4()
    R = big(1000); Cap = big(1) / 1000
    function rhs(z, setpoint, mode)
        vc, zi = z
        e = setpoint - vc
        unsaturated = 4 * e + zi
        vs = mode == 1 ? big(12) : (mode == -1 ? big(-12) : unsaturated)
        return [(vs - vc) / (R * Cap), 20 * e]
    end
    command(z, setpoint) = 4 * (setpoint - z[1]) + z[2]
    function rk4(z, setpoint, mode, h)
        k1 = rhs(z, setpoint, mode); k2 = rhs(z .+ h / 2 .* k1, setpoint, mode)
        k3 = rhs(z .+ h / 2 .* k2, setpoint, mode); k4 = rhs(z .+ h .* k3, setpoint, mode)
        return z .+ h / 6 .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
    end
    mode_of(c) = c > 12 ? 1 : (c < -12 ? -1 : 0)
    guard(z, setpoint, mode) = mode == 1 ? 12 - command(z, setpoint) : (mode == -1 ? command(z, setpoint) + 12 :
        max(command(z, setpoint) - 12, -12 - command(z, setpoint)))
    h = big(1) / 100000
    z = BigFloat[0, 0]; t = BigFloat(0); mode = 0
    ts = B(0.05)
    rows = Vector{Vector{BigFloat}}(); events = BigFloat[]
    sat_output(z, sp, mode) = mode == 1 ? big(12) : (mode == -1 ? big(-12) : command(z, sp))
    times = record_times("P4")
    for target in times
        while target - t > h / 2
            sp = t < ts ? big(0) : big(5)
            dt = min(h, target - t)
            if t < ts && t + dt > ts
                dt = ts - t
            end
            znew = rk4(z, sp, mode, dt)
            if guard(znew, sp, mode) > 0
                low = big(0); high = dt
                for iteration in 1:120
                    middle = (low + high) / 2
                    if guard(rk4(z, sp, mode, middle), sp, mode) > 0
                        high = middle
                    else
                        low = middle
                    end
                end
                z = rk4(z, sp, mode, high); t += high
                mode = mode == 0 ? (command(z, sp) > 0 ? 1 : -1) : 0
                push!(events, t)
            else
                z = znew; t += dt
                if t == ts
                    mode = mode_of(command(z, big(5)))
                    push!(events, t)
                end
            end
        end
        sp = target < ts ? big(0) : big(5)
        push!(rows, [z[1], sat_output(z, sp, mode), z[2]])
    end
    return reduce(hcat, rows), events
end

function relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = maximum(abs, reference[row, :])
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

function read_csv(path)
    rows = readlines(path)[2:end]
    return reduce(hcat, [parse.(Float64, split(r, ',')) for r in rows])   # 열 = 기록, 첫 행 = t
end

if abspath(PROGRAM_FILE) == (@__FILE__)
    references = Dict{String, Matrix{Float64}}()
end
if abspath(PROGRAM_FILE) == (@__FILE__) && ARGS == ["measure"]
    for name in ("P1", "P2", "P3", "P4")
        references[name] = read_csv(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "signal_reference_$name.csv"))[2:end, :]
    end
elseif abspath(PROGRAM_FILE) == (@__FILE__)
    p1 = reference_p1(); references["P1"] = Float64.(p1)
    p2, p2_events = reference_p2(); references["P2"] = Float64.(p2)
    println("P2 limited integrator events: ", join([@sprintf("%.12f", Float64(e)) for e in p2_events], ", "))
    p3, p3_crossings = reference_p3(); references["P3"] = Float64.(p3)
    println("P3 crossings per block: ", join(["$(k)=$(length(v))" for (k, v) in sort(collect(p3_crossings))], " "))
    p4, p4_events = reference_p4(); references["P4"] = Float64.(p4)
    println("P4 events: ", join([@sprintf("%.12f", Float64(e)) for e in p4_events], ", "))
    flush(stdout)
    if !isempty(ARGS)
        for name in ("P1", "P2", "P3", "P4")
            open(joinpath(ARGS[1], "signal_reference_$name.csv"), "w") do io
                names = NAMES[name]()
                println(io, "t_s," * join(names, ","))
                for (k, t) in enumerate(range(0, STOP_S[name]; length=101))
                    println(io, join([@sprintf("%.17e", v) for v in vcat(t, references[name][:, k])], ","))
                end
            end
        end
    end
end
if abspath(PROGRAM_FILE) == (@__FILE__)
    for name in ("P1", "P2", "P3", "P4")
        system = BUILDERS[name]()
        line = name
        simscape_path = joinpath(@__DIR__, "..", "..", "benchmarks", "data", "simscape_signal_$name.csv")
        for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            for rtol in (1e-6, 1e-8, 1e-10)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=STOP_S[name], n_steps=100)
                outputs = output_matrix(result, name)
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
