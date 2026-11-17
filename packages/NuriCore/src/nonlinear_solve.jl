# Newton 단계와 Armijo 선 탐색으로 비선형 잔차를 줄인다.

"""
    NonlinearSolver

비선형 방정식 `r(x) = 0`을 푸는 알고리즘의 추상 타입이다.
미지수와 잔차의 단위는 호출하는 물리식에 따른다.
"""
abstract type NonlinearSolver end

"""
    NewtonSolver(; absolute_tolerance=1e-10, relative_tolerance=1e-12,
                   max_iterations=50, max_halvings=40)

`J(x) Δ = -r(x)`를 풀고 Armijo 조건으로 단계 비율을 정한다.
단계의 최대 절댓값이 `absolute_tolerance + relative_tolerance * maximum(abs, x)`
이하면 수렴한다. 절대 허용값은 `x`의 단위, 상대 허용값은 무차원이다.
허용값은 유한한 음이 아닌 수이며 적어도 하나는 양수여야 한다.
반복 한도는 양수, 절반 감소 횟수 한도는 음이 아닌 정수여야 한다.
"""
struct NewtonSolver <: NonlinearSolver
    absolute_tolerance::Float64
    relative_tolerance::Float64
    max_iterations::Int
    max_halvings::Int

    function NewtonSolver(; absolute_tolerance=1e-10, relative_tolerance=1e-12,
                            max_iterations=50, max_halvings=40)
        absolute_tolerance = Float64(absolute_tolerance)
        relative_tolerance = Float64(relative_tolerance)
        if !isfinite(absolute_tolerance) || absolute_tolerance < 0
            throw(ArgumentError("absolute tolerance must be nonnegative and finite"))
        end
        if !isfinite(relative_tolerance) || relative_tolerance < 0
            throw(ArgumentError("relative tolerance must be nonnegative and finite"))
        end
        if absolute_tolerance == 0 && relative_tolerance == 0
            throw(ArgumentError("at least one tolerance must be positive"))
        end
        if max_iterations < 1
            throw(ArgumentError("max_iterations must be positive"))
        end
        if max_halvings < 0
            throw(ArgumentError("max_halvings must be nonnegative"))
        end
        return new(absolute_tolerance, relative_tolerance, max_iterations, max_halvings)
    end
end

"""
    NonlinearSolution(x, iterations)

`r(x) = 0`의 근사해와 수행한 일차방정식 풀이 횟수를 보관한다.
`x`의 단위는 원래 미지수와 같으며 `iterations`는 무차원이다.
"""
struct NonlinearSolution
    x::Vector{Float64}
    iterations::Int
end

"""
    ConvergenceError(msg)

`r(x) = 0`의 Newton 반복 또는 선 탐색이 실패했음을 나타낸다.
`msg`는 실패 원인을 설명하는 문자열이다.
"""
struct ConvergenceError <: Exception
    msg::String
end

function Base.showerror(io::IO, exception::ConvergenceError)
    print(io, exception.msg)
end

"""
    solve_nonlinear(solver::NewtonSolver, residual, jacobian, x0; admissible=x -> true)

`jacobian(x) = ∂residual/∂x`로 `J Δ = -r`를 풀어 `NonlinearSolution`을 반환한다.
입력 `x0`를 복사하며 이전 호출의 해를 저장하지 않는다.
시험점은 허용 조건, 유한한 잔차, 다음 Armijo 조건을 모두 만족해야 한다.

    ‖r(x + λΔ)‖₂ ≤ (1 - 1e-4 λ) ‖r(x)‖₂

초기값이 허용되지 않거나 초기 잔차가 유한하지 않으면 `ArgumentError`,
반복 또는 선 탐색 한도에 닿으면 `ConvergenceError`를 던진다.
특이 야코비안의 `solve_dense` 오류는 그대로 전달한다.
"""
function solve_nonlinear(solver::NewtonSolver, residual, jacobian, x0;
                         admissible=x -> true)
    x = copy(x0)
    if !admissible(x)
        throw(ArgumentError("initial guess is not admissible"))
    end
    for k in 1:solver.max_iterations
        residual_value = residual(x)
        if k == 1 && !all(isfinite, residual_value)
            throw(ArgumentError("initial residual is not finite"))
        end
        jacobian_value = jacobian(x)
        step = solve_dense(jacobian_value, -residual_value)

        # 단계 크기로 수렴을 검사한 뒤 보정까지 적용한 해를 반환한다.
        tolerance = solver.absolute_tolerance + solver.relative_tolerance * maximum(abs, x)
        if maximum(abs, step) <= tolerance
            return NonlinearSolution(x + step, k)
        end

        residual_norm = sqrt(sum(abs2, residual_value))
        step_fraction = 1.0
        accepted = false
        # 완전한 단계와 최대 max_halvings번 줄인 단계까지 시험한다.
        for halving in 0:solver.max_halvings
            trial = x + step_fraction * step
            if admissible(trial)
                trial_residual = residual(trial)
                if all(isfinite, trial_residual)
                    trial_norm = sqrt(sum(abs2, trial_residual))
                    if trial_norm <= (1 - 1e-4 * step_fraction) * residual_norm
                        x = trial
                        accepted = true
                        break
                    end
                end
            end
            if halving < solver.max_halvings
                step_fraction /= 2
            end
        end
        if !accepted
            throw(ConvergenceError("Newton line search failed after $(solver.max_halvings) halvings"))
        end
    end
    throw(ConvergenceError("Newton did not converge in $(solver.max_iterations) iterations"))
end
