# 블록이 적분기에 제공하는 편미분 구조와 재사용 작업 공간을 정의한다.

"""
    derivative_dependencies(block)

`dx/dt = f(x,u,t)`의 각 행에 대해 ∂f/∂x와 ∂f/∂u에서 0이 아닐 수 있는 열을
`(state_rows, input_rows)`로 반환한다. 번호는 블록 내부에서 1부터 센다.
기본값은 모든 상태와 입력이다. 예를 들어 `Integrator`의 f = u₁은
상태 열 없이 첫 입력 열만 반환한다.
사용자 정의 블록은 이 메서드로 구조를 줄일 수 있다. 실제 0이 아닌 위치를 모두
포함해야 하며, 여분의 열은 허용한다.
"""
function derivative_dependencies(block::Block)
    state_count = n_states(block)
    input_count = n_inputs(block)
    return dense_dependency_rows(state_count, state_count),
        dense_dependency_rows(state_count, input_count)
end

function derivative_dependencies(::Integrator)
    return [Int[]], [[1]]
end

"""
    output_dependencies(block)

`y = g(x,u,t)`의 출력 포트마다 ∂g/∂x와 ∂g/∂u에서 0이 아닐 수 있는 열을
`(state_rows, input_rows)`로 반환한다. 번호는 블록 내부에서 1부터 센다.
기본값은 모든 상태와, 직접 전달이 있을 때 모든 입력이다.
예를 들어 `Gain`의 y = k u₁은 상태 열 없이 첫 입력 열만 반환한다.
사용자 정의 블록은 이 메서드로 구조를 줄일 수 있다. 실제 0이 아닌 위치를 모두
포함해야 하며, 여분의 열은 허용한다.
"""
function output_dependencies(block::Block)
    output_count = n_outputs(block)
    input_count = has_direct_feedthrough(block) ? n_inputs(block) : 0
    return dense_dependency_rows(output_count, n_states(block)),
        dense_dependency_rows(output_count, input_count)
end

function dense_dependency_rows(row_count, column_count)
    return [collect(1:column_count) for row in 1:row_count]
end

"""
    simulation_workspace(block)

`dx/dt = f(x,u,t)`와 `y = g(x,u,t)`를 평가할 때 덮어쓸 작업 공간을 만든다.
기본값은 `nothing`이며 기존 5인자 `derivatives!`, `outputs!`를 사용한다.
작업 공간을 반환하는 블록은 이를 마지막 인자로 받는 메서드를 정의한다.
각 시뮬레이션은 블록별로 작업 공간을 새로 만든다.
"""
simulation_workspace(::Block) = nothing

function derivatives!(dx, block::Block, x, u, t, ::Nothing)
    return derivatives!(dx, block, x, u, t)
end

function outputs!(y, block::Block, x, u, t, ::Nothing)
    return outputs!(y, block, x, u, t)
end
