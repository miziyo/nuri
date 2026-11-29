# 상수, 계단, 이득, 합산, 곱, 적분 블록의 방정식을 정의한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    Constant(value)

일정한 신호를 출력한다. `value`는 출력 신호의 SI 단위를 사용한다.

    y = value
"""
struct Constant <: Block
    value::Float64
end

function n_inputs(block::Constant)
    return 0
end

function n_outputs(::Constant)
    return 1
end

function has_direct_feedthrough(::Constant)
    return false
end

function outputs!(y, block::Constant, x, u, t)
    y[1] = block.value
    return nothing
end

"""
    Step(t_step, before, after; zero_crossing=false)

지정 시각에 출력값이 바뀌는 계단 신호를 정의한다.

    y = t < t_step ? before : after

zero_crossing을 켜면 걸음 안에서 전(0)·후(1) 모드를 고정하고
g = t − t_step의 상승 교차에서 모드 1로 전환한다.

# 인자
- `t_step`: 전환 시각 [s].
- `before`, `after`: 전환 전후의 출력값. 같은 SI 단위를 사용한다.
"""
struct Step <: Block
    t_step::Float64
    before::Float64
    after::Float64
    zero_crossing::Bool

    function Step(t_step, before, after; zero_crossing=false)
        return new(signal_parameter(t_step, "Step time"),
            signal_parameter(before, "Step before"), signal_parameter(after, "Step after"),
            zero_crossing)
    end
end

function n_inputs(block::Step)
    return 0
end

function n_outputs(::Step)
    return 1
end

function has_direct_feedthrough(::Step)
    return false
end

function outputs!(y, block::Step, x, u, t)
    y[1] = t < block.t_step ? block.before : block.after
    return nothing
end

"""
    Gain(k)

입력에 일정한 이득을 곱한다. `k`의 단위는 출력 단위/입력 단위다.

    y = k u
"""
struct Gain <: Block
    k::Float64
end

function n_inputs(block::Gain)
    return 1
end

function n_outputs(::Gain)
    return 1
end

function has_direct_feedthrough(::Gain)
    return true
end

function outputs!(y, block::Gain, x, u, t)
    y[1] = block.k*u[1]
    return nothing
end

function is_sum_sign(value)
    return value == 1 || value == -1
end

"""
    Sum(signs)

부호를 적용하여 같은 SI 단위의 입력들을 더한다.

    y = sum(signs .* u)

`u`의 각 항에 부호를 곱하고 입력 포트 번호 순서대로 더한다.
`signs`는 무차원 +1 또는 -1의 비어 있지 않은 벡터다.
빈 벡터나 ±1 이외의 값에는 `ArgumentError`를 던진다.
"""
struct Sum <: Block
    signs::Vector{Int}
    function Sum(signs)
        if isempty(signs)
            throw(ArgumentError("Sum signs must not be empty"))
        end
        if !all(is_sum_sign, signs)
            throw(ArgumentError("Sum signs must be +1 or -1"))
        end
        new(Int[signs...])
    end
end

function n_inputs(block::Sum)
    return length(block.signs)
end

function n_outputs(::Sum)
    return 1
end

function has_direct_feedthrough(::Sum)
    return true
end

function outputs!(y, block::Sum, x, u, t)
    # 부호가 적용된 항을 임시 배열에 담지 않고 왼쪽부터 누적한다.
    total = 0.0
    for i in eachindex(block.signs)
        total += block.signs[i] * u[i]
    end
    y[1] = total
    return nothing
end

"""
    Product(n_inputs)

현재 입력을 포트 번호 순서로 곱하는 무상태 블록이다.

    y = u₁ · u₂ · … · uₙ

출력의 단위는 각 입력의 SI 단위를 곱한 것이다.
입력 수가 양의 정수가 아니면 `ArgumentError`를 던진다.
"""
struct Product <: Block
    input_count::Int

    function Product(input_count)
        if !isa(input_count, Integer) || input_count isa Bool || input_count < 1
            throw(ArgumentError("Product input count must be a positive integer"))
        end
        return new(input_count)
    end
end

function n_inputs(block::Product)
    return block.input_count
end

function n_outputs(::Product)
    return 1
end

function has_direct_feedthrough(::Product)
    return true
end

function outputs!(y, ::Product, x, u, t)
    product = u[1]
    for port in 2:length(u)
        product *= u[port]
    end
    y[1] = product
    return nothing
end

"""
    Integrator(x0)

입력을 시간에 대해 적분한다. 초기 상태 `x0`는 상태의 SI 단위,
입력은 상태 단위/[s]를 사용한다.

    dx/dt = u
    y = x
    x(0) = x0
"""
struct Integrator <: Block
    x0::Float64
end

function n_inputs(block::Integrator)
    return 1
end

function n_outputs(::Integrator)
    return 1
end

function has_direct_feedthrough(::Integrator)
    return false
end

function outputs!(y, block::Integrator, x, u, t)
    y[1] = x[1]
    return nothing
end

function n_states(::Integrator)
    return 1
end

function initial_state(block::Integrator)
    return [block.x0]
end

function derivatives!(dx, ::Integrator, x, u, t)
    dx[1] = u[1]
    return nothing
end
