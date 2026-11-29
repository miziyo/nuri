# 입력의 대수식과 신호 연결의 끝점을 정의한다.

"""
    Bias(bias)

y = u₁ + bias를 계산한다. 입력, 바이어스, 출력은 같은 SI 단위를 쓴다.
"""
struct Bias <: Block
    bias::Float64

    function Bias(bias)
        return new(signal_parameter(bias, "Bias"))
    end
end

n_inputs(::Bias) = 1
n_outputs(::Bias) = 1
has_direct_feedthrough(::Bias) = true

function outputs!(y, block::Bias, x, u, t)
    y[1] = u[1] + block.bias
    return nothing
end

"""
    Divide()

y = u₁ / u₂를 계산한다. 출력의 단위는 두 입력의 SI 단위의 비다.
"""
struct Divide <: Block end

n_inputs(::Divide) = 2
n_outputs(::Divide) = 1
has_direct_feedthrough(::Divide) = true

function outputs!(y, ::Divide, x, u, t)
    y[1] = u[1] / u[2]
    return nothing
end

"""
    MathFunction(choice; exponent=1)

y = f(u₁)를 계산한다. f는 sin, cos, exp, log, pow10 (10^u₁), log10,
square (u₁²), sqrt, reciprocal (1/u₁), tanh, pow (u₁^exponent) 중 하나다.
삼각 함수의 입력은 [rad], 지수·로그·쌍곡선 함수의 인자와 지수는 무차원이다.
거듭제곱, 제곱근, 역수의 단위는 각 식을 따른다.
"""
struct MathFunction <: Block
    choice::Symbol
    exponent::Float64

    function MathFunction(choice; exponent=1)
        if choice ∉ (:sin, :cos, :exp, :log, :pow10, :log10, :square, :sqrt, :reciprocal, :tanh, :pow)
            throw(ArgumentError("invalid MathFunction choice: $choice"))
        end
        return new(choice, signal_parameter(exponent, "MathFunction exponent"))
    end
end

n_inputs(::MathFunction) = 1
n_outputs(::MathFunction) = 1
has_direct_feedthrough(::MathFunction) = true

function math_value(block, u)
    choice = block.choice
    if choice == :sin
        return sin(u)
    elseif choice == :cos
        return cos(u)
    elseif choice == :exp
        return exp(u)
    elseif choice == :log
        return log(u)
    elseif choice == :pow10
        return 10.0^u
    elseif choice == :log10
        return log10(u)
    elseif choice == :square
        return u^2
    elseif choice == :sqrt
        return sqrt(u)
    elseif choice == :reciprocal
        return 1.0 / u
    elseif choice == :tanh
        return tanh(u)
    end
    return u^block.exponent
end

function outputs!(y, block::MathFunction, x, u, t)
    y[1] = math_value(block, u[1])
    return nothing
end

"""
    SignalSpecification()

입력 신호와 같은 SI 단위로 y = u₁을 출력한다.
"""
struct SignalSpecification <: Block end

n_inputs(::SignalSpecification) = 1
n_outputs(::SignalSpecification) = 1
has_direct_feedthrough(::SignalSpecification) = true

function outputs!(y, ::SignalSpecification, x, u, t)
    y[1] = u[1]
    return nothing
end

"""
    Terminator()

SI 단위의 입력 한 개를 받아 버린다. 출력과 상태의 수는 n_y = n_x = 0이다.
"""
struct Terminator <: Block end

n_inputs(::Terminator) = 1
n_outputs(::Terminator) = 0
has_direct_feedthrough(::Terminator) = false

function outputs!(y, ::Terminator, x, u, t)
    return nothing
end
