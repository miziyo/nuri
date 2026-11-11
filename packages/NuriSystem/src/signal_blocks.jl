# 상수, 계단, 이득, 합산, 적분 블록의 방정식을 정의한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
상수 신호 블록을 정의한다.

수식: `y = value.`

인자와 단위: value는 신호의 SI 단위를 사용하는 실수다.
반환값: Constant 블록을 반환한다.
오류: 필드 변환 오류 외 별도 검사는 없다.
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
지정 시각에 값이 바뀌는 계단 신호를 정의한다.

수식: `y = t < t_step ? before : after.`

인자와 단위: t_step은 [s], before와 after는 신호의 같은 SI 단위를 쓴다.
반환값: Step 블록을 반환한다.
오류: 필드 변환 오류 외 별도 검사는 없다.
"""
struct Step <: Block
    t_step::Float64
    before::Float64
    after::Float64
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
입력에 일정한 이득을 곱하는 블록을 정의한다.

수식: `y = k*u.`

인자와 단위: k의 단위는 출력 SI 단위 / 입력 SI 단위다.
반환값: Gain 블록을 반환한다.
오류: 필드 변환 오류 외 별도 검사는 없다.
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
부호를 적용하여 여러 입력을 더하는 블록을 정의한다.

수식: `y = sum(signs .* u).`

인자와 단위: signs는 +1 또는 -1의 비어 있지 않은 벡터, 입력은 같은 SI 단위를 쓴다.
반환값: Sum 블록을 반환한다.
오류: 부호가 비어 있거나 ±1 이외의 값이 있으면 ArgumentError를 던진다.
"""
struct Sum <: Block
    signs::Vector{Int}
    function Sum(signs)
        if isempty(signs)
            throw(ArgumentError("Sum signs must not be empty"))
        end
        if !(all(is_sum_sign, signs))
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
    y[1] = sum(block.signs .* u)
    return nothing
end

"""
입력을 시간에 대해 적분하는 블록을 정의한다.

수식: `dx/dt = u, y = x, x(0) = x0.`

인자와 단위: x0는 상태의 SI 단위, u는 상태 단위 / [s]다.
반환값: Integrator 블록을 반환한다.
오류: 필드 변환 오류 외 별도 검사는 없다.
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
