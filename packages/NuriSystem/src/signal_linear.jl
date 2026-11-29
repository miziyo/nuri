# 상태가 있는 물리 신호 블록의 미분식과 초기값을 정의한다.

using SparseArrays: I, UniformScaling
import NuriCore: lu_factorize, lu_solve!

function signal_limits(lower, upper)
    if !isa(lower, Real) || !isa(upper, Real)
        throw(ArgumentError("signal limits must be real numbers"))
    end
    lower_limit = Float64(lower)
    upper_limit = Float64(upper)
    if isnan(lower_limit) || isnan(upper_limit) || lower_limit >= upper_limit
        throw(ArgumentError("lower limit must be less than upper limit"))
    end
    return lower_limit, upper_limit
end

"""
    LimitedIntegrator(; x0=0, upper=Inf, lower=-Inf, reset=:none, initial_condition=:internal)

y = x, x(0) = x0. 자유 모드(0)에서 dx/dt = u₁이며, 위(1)·아래(−1) 포화
모드에서는 dx/dt = 0이다. x와 한계는 출력의 SI 단위, u₁은 출력 단위/[s]다.
감시 함수 x − upper, x − lower는 각각 상승과 하강에서 포화로 전환한다.
포화 중에는 u₁의 안쪽 교차에서 자유 모드로 복귀한다. 사건 시각의 x를 보존한다.
입력은 적분할 신호, 선택적 재설정 신호 R, 선택적 외부 처음값 X0 순이다.
`:rising`, `:falling`, `:either`는 각각 R > 0, R ≤ 0, 부호 변화의 가장자리에서
x = IC로 놓고 포화를 지운다. IC는 x0 또는 외부 포트 X0의 현재 값이다.
"""
struct LimitedIntegrator <: Block
    x0::Float64
    upper::Float64
    lower::Float64
    reset::Symbol
    external::Bool

    function LimitedIntegrator(; x0=0, upper=Inf, lower=-Inf, reset=:none, initial_condition=:internal)
        check_signal_reset_options(reset, initial_condition)
        initial = signal_parameter(x0, "LimitedIntegrator initial state")
        lower_limit, upper_limit = signal_limits(lower, upper)
        external = initial_condition == :external
        if !external && (initial < lower_limit || initial > upper_limit)
            throw(ArgumentError("LimitedIntegrator initial state must be within the limits"))
        end
        return new(initial, upper_limit, lower_limit, reset, external)
    end
end

mutable struct IntegratorEdgeMode
    region::Int
    edge::SignalEdgeState
end

n_inputs(block::LimitedIntegrator) = 1 + (block.reset != :none) + block.external
n_outputs(::LimitedIntegrator) = 1
n_states(::LimitedIntegrator) = 1
has_direct_feedthrough(::LimitedIntegrator) = false
initial_state(block::LimitedIntegrator) = [block.x0]
n_events(block::LimitedIntegrator) = 4 + reset_guard_count(block.reset)
event_directions(block::LimitedIntegrator) = vcat([1, -1, -1, 1], reset_guard_directions(block.reset))
event_terminal(block::LimitedIntegrator) = fill(true, n_events(block))
checks_edges(block::LimitedIntegrator) = block.reset != :none
edge_event_index(::LimitedIntegrator) = 5
initializes_from_inputs(block::LimitedIntegrator) = block.external

function simulation_internal_state(block::LimitedIntegrator)
    if checks_edges(block)
        return IntegratorEdgeMode(0, SignalEdgeState())
    end
    return SignalMode(0)
end

function initialize_state!(x, block::LimitedIntegrator, u, t)
    if block.external
        initial = last(u)
        if initial < block.lower || initial > block.upper || !isfinite(initial)
            throw(ArgumentError("LimitedIntegrator external initial state must be finite and within the limits"))
        end
        x[1] = initial
    end
    return nothing
end

function outputs!(y, ::LimitedIntegrator, x, u, t)
    y[1] = x[1]
    return nothing
end

function derivatives!(dx, ::LimitedIntegrator, x, u, t)
    dx[1] = u[1]
    return nothing
end

function simulation_derivatives!(dx, ::LimitedIntegrator, x, u, t, mode, workspace)
    dx[1] = mode.region == 0 ? u[1] : 0.0
    return nothing
end

function event_values!(guards, block::LimitedIntegrator, x, u, t, mode)
    guards[1] = x[1] - block.upper
    guards[2] = x[1] - block.lower
    guards[3] = mode.region == 1 ? u[1] : 1.0
    guards[4] = mode.region == -1 ? u[1] : -1.0
    for i in 5:length(guards)
        guards[i] = u[2]
    end
    return nothing
end

function reset_integrator!(x, block, u, mode)
    x[1] = block.external ? last(u) : block.x0
    mode.region = 0
    return nothing
end

function apply_event!(x, block::LimitedIntegrator, u, t, index, mode)
    # 자유 모드에서 한계에 들어가고, 해당 포화 모드에서만 한계를 벗어난다.
    if index == 1 && mode.region == 0
        mode.region = 1
    elseif index == 2 && mode.region == 0
        mode.region = -1
    elseif index == 3 && mode.region == 1
        mode.region = 0
    elseif index == 4 && mode.region == -1
        mode.region = 0
    elseif index >= 5
        if index == 5
            reset_integrator!(x, block, u, mode)
        end
        mark_signal_edge!(mode.edge, block.reset, index - 4, u[2], t)
    end
    return nothing
end

function start_mode!(mode::IntegratorEdgeMode, ::LimitedIntegrator, x, u, t, x_probe, u_probe, t_probe)
    return start_signal_edge!(mode.edge, u[2])
end

function after_events!(x, block::LimitedIntegrator, u, t, mode::IntegratorEdgeMode)
    if jumped_signal_edge!(mode.edge, block.reset, u[2], t)
        reset_integrator!(x, block, u, mode)
        return true
    end
    return false
end

"""
    TransferFunction(; type=:lag, T=1, T1=2, T2=1, y0=0, reset=:none,
                     initial_condition=:internal, initial_input=nothing)

지연(:lag)은 T dy/dt = u₁ − y, y(0) = y0를 따른다.
앞섬-지연(:leadlag)은 dX/dt = (u₁ − X)/T2, y = X + (T1/T2)(u₁ − X)를
따른다. 처음 상태와 재설정 상태는 y = IC가 되게 X = (T2 IC − T1 u₁)/(T2 − T1)로 정한다.
내부 처음값에서 `initial_input`을 지정하면 시작할 때 그 값을 u₁ 대신 쓴다.
입력은 신호 U, 선택적 재설정 신호 R, 선택적 외부 처음값 Y0 순이다.
IC는 y0 또는 Y0의 현재 값이다. T, T1, T2는 [s]이며 상태와 신호의 SI 단위는 같다.
"""
struct TransferFunction{Kind} <: Block
    time_constant_s::Float64
    lead_ratio::Float64
    x0::Float64
    lead_time_s::Float64
    y0::Float64
    reset::Symbol
    external::Bool
    uses_actual_initial_input::Bool

    function TransferFunction(; type=:lag, T=1, T1=2, T2=1, y0=0, reset=:none,
                              initial_condition=:internal, initial_input=nothing)
        if type ∉ (:lag, :leadlag)
            throw(ArgumentError("invalid TransferFunction type: $type"))
        end
        check_signal_reset_options(reset, initial_condition)
        lag_time_s = signal_parameter(T, "TransferFunction T")
        lead_time_s = signal_parameter(T1, "TransferFunction T1")
        leadlag_time_s = signal_parameter(T2, "TransferFunction T2")
        initial_output = signal_parameter(y0, "TransferFunction initial output")
        use_actual_input = isnothing(initial_input)
        specified_input = use_actual_input ? 0.0 : signal_parameter(initial_input, "TransferFunction initial input")
        external = initial_condition == :external
        if lag_time_s <= 0 || lead_time_s <= 0 || leadlag_time_s <= 0
            throw(ArgumentError("TransferFunction time constants must be positive"))
        end
        if type == :lag
            return new{:lag}(lag_time_s, 0.0, initial_output, 0.0, initial_output, reset, external, false)
        end
        if lead_time_s == leadlag_time_s
            throw(ArgumentError("TransferFunction leadlag requires different T1 and T2"))
        end
        initial = (leadlag_time_s * initial_output - lead_time_s * specified_input) /
            (leadlag_time_s - lead_time_s)
        return new{:leadlag}(leadlag_time_s, lead_time_s / leadlag_time_s, initial,
            lead_time_s, initial_output, reset, external, use_actual_input)
    end
end

n_inputs(block::TransferFunction) = 1 + (block.reset != :none) + block.external
n_outputs(::TransferFunction) = 1
n_states(::TransferFunction) = 1
has_direct_feedthrough(::TransferFunction{:lag}) = false
has_direct_feedthrough(::TransferFunction{:leadlag}) = true
initial_state(block::TransferFunction) = [block.x0]
n_events(block::TransferFunction) = reset_guard_count(block.reset)
event_directions(block::TransferFunction) = reset_guard_directions(block.reset)
event_terminal(block::TransferFunction) = fill(true, n_events(block))
checks_edges(block::TransferFunction) = block.reset != :none
initializes_from_inputs(block::TransferFunction) = block.external || block.uses_actual_initial_input

function simulation_internal_state(block::TransferFunction)
    return checks_edges(block) ? SignalEdgeState() : nothing
end

function transfer_state_for_output(block::TransferFunction{:lag}, u)
    return block.external ? last(u) : block.y0
end

function transfer_state_for_output(block::TransferFunction{:leadlag}, u)
    initial_output = block.external ? last(u) : block.y0
    T2 = block.time_constant_s
    T1 = block.lead_time_s
    return (T2 * initial_output - T1 * u[1]) / (T2 - T1)
end

function initialize_state!(x, block::TransferFunction, u, t)
    if initializes_from_inputs(block)
        x[1] = transfer_state_for_output(block, u)
    end
    return nothing
end

function event_values!(guards, block::TransferFunction, x, u, t, edge::SignalEdgeState)
    fill!(guards, u[2])
    return nothing
end

function apply_event!(x, block::TransferFunction, u, t, index, edge::SignalEdgeState)
    if index == 1
        x[1] = transfer_state_for_output(block, u)
    end
    return mark_signal_edge!(edge, block.reset, index, u[2], t)
end

function start_mode!(edge::SignalEdgeState, ::TransferFunction, x, u, t, x_probe, u_probe, t_probe)
    return start_signal_edge!(edge, u[2])
end

function after_events!(x, block::TransferFunction, u, t, edge::SignalEdgeState)
    if jumped_signal_edge!(edge, block.reset, u[2], t)
        x[1] = transfer_state_for_output(block, u)
        return true
    end
    return false
end

function outputs!(y, block::TransferFunction, x, u, t)
    y[1] = x[1]
    if has_direct_feedthrough(block)
        y[1] += block.lead_ratio * (u[1] - x[1])
    end
    return nothing
end

function derivatives!(dx, block::TransferFunction, x, u, t)
    dx[1] = (u[1] - x[1]) / block.time_constant_s
    return nothing
end

"""
    StateSpace(A, B, C, D; E=I, x0=zeros(size(A, 1)))

단일 입출력에서 E dx/dt = A x + B u₁, y = C x + D u₁, x(0) = x0를 푼다.
시간은 [s], 상태와 신호는 성분별 SI 단위이며 계수의 단위는 각 식에 맞춘다.
A와 E는 n×n 행렬, B와 C는 길이 n의 벡터, D는 스칼라다.
생성할 때 E⁻¹A와 E⁻¹B를 구하고, D ≠ 0이면 직통을 사용한다.
"""
struct StateSpace <: Block
    Einv_A::Matrix{Float64}
    Einv_B::Vector{Float64}
    C::Vector{Float64}
    D::Float64
    x0::Vector{Float64}

    function StateSpace(A, B, C, D; E=I, x0=nothing)
        if !isa(A, AbstractMatrix) || size(A, 1) != size(A, 2)
            throw(ArgumentError("StateSpace A must be a square matrix"))
        end
        N = size(A, 1)
        coefficients = signal_parameter.(A, "StateSpace A")
        input_coefficients = state_space_vector(B, N, "B")
        output_coefficients = state_space_vector(C, N, "C")
        direct_coefficient = signal_parameter(D, "StateSpace D")
        initial = isnothing(x0) ? zeros(N) : state_space_vector(x0, N, "x0")
        if E === I
            return new(coefficients, input_coefficients, output_coefficients, direct_coefficient, initial)
        end
        if E isa UniformScaling
            E = Matrix(E, N, N)
        end
        if !isa(E, AbstractMatrix) || size(E) != (N, N)
            throw(ArgumentError("StateSpace E must have the same size as A"))
        end

        # E를 한 번 LU 분해하여 A의 각 열과 B를 별개의 우변으로 푼다.
        factorization = lu_factorize(signal_parameter.(E, "StateSpace E"))
        Einv_A = Matrix{Float64}(undef, N, N)
        Einv_B = Vector{Float64}(undef, N)
        for column in axes(Einv_A, 2)
            lu_solve!(view(Einv_A, :, column), factorization, view(coefficients, :, column))
        end
        lu_solve!(Einv_B, factorization, input_coefficients)
        return new(Einv_A, Einv_B, output_coefficients, direct_coefficient, initial)
    end
end

function state_space_vector(values, N, name)
    if !isa(values, AbstractVector) || length(values) != N
        throw(ArgumentError("StateSpace $name must be a vector of length $N"))
    end
    return signal_parameter.(values, "StateSpace $name")
end

n_inputs(::StateSpace) = 1
n_outputs(::StateSpace) = 1
n_states(block::StateSpace) = length(block.x0)
has_direct_feedthrough(block::StateSpace) = block.D != 0
initial_state(block::StateSpace) = copy(block.x0)

function outputs!(y, block::StateSpace, x, u, t)
    # y = C x + D u₁에서 직접 전달이 있을 때만 입력을 읽는다.
    output = 0.0
    for i in eachindex(block.C)
        output += block.C[i] * x[i]
    end
    if has_direct_feedthrough(block)
        output += block.D * u[1]
    end
    y[1] = output
    return nothing
end

function derivatives!(dx, block::StateSpace, x, u, t)
    # dx/dt = (E⁻¹A) x + (E⁻¹B) u₁.
    for row in eachindex(dx)
        state_term = 0.0
        for column in eachindex(x)
            state_term += block.Einv_A[row, column] * x[column]
        end
        dx[row] = state_term + block.Einv_B[row] * u[1]
    end
    return nothing
end
