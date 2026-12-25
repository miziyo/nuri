# 상태에 따라 바뀌는 숨은 제약을 푼다.

"""
    VaryingConstraintReduction

숨은 제약 조합 W(x)가 상태에 따라 바뀌거나 제약이 상태에 비선형인 회로망의 작업 공간.

캠이 질량을 직접 밀면 v = Y′(θ) ω다. 계수 Y′가 각도 θ에 따라 바뀌므로, 모드를 준비할 때 구한 W를 계속 쓸 수 없다.
`constraint_count`는 제약의 수, `row_weights`는 미분한 제약과 바꿀 행을 고르는 무게, 나머지는 `varying_constraint_rate!`의 임시 벡터다.
"""
struct VaryingConstraintReduction
    constraint_count::Int
    row_weights::Vector{Float64}
    state_rate::Vector{Float64}
    shifted_x::Vector{Float64}
    forward_residual::Vector{Float64}
    backward_residual::Vector{Float64}
    time_rate::Vector{Float64}
end

# 상태가 든 식 (질량의 속도 = 마디의 속도)을 먼저 뺀다. 상태가 없는 식 (고정한 마디의 속도 = 0)을 남기면 그 식은 정확히 지켜지고
# 적분 오차는 상태에만 남는다.
const STATELESS_ROW_WEIGHT = 1e-3

function VaryingConstraintReduction(constraint_count, N, state_matrix)
    state_count = size(state_matrix, 2)
    row_weights = [any(!iszero, view(state_matrix, row, :)) ? 1.0 : STATELESS_ROW_WEIGHT for row in 1:N]
    return VaryingConstraintReduction(constraint_count, row_weights, zeros(state_count), zeros(state_count),
        zeros(N), zeros(N), zeros(N))
end

# 상태를 도함수 방향으로 옮기는 차분의 상대 크기. 중앙 차분이라 ε^(1/3) 근처가 가장 정확하다.
const CONSTRAINT_DIFFERENCE_RATIO = 1e-5

# 상태가 모두 (1 + |x|)의 `CONSTRAINT_DIFFERENCE_RATIO`배보다 적게 움직이는 시간 [s].
function constraint_difference_time(state_rate, x)
    fastest = 0.0
    for index in eachindex(state_rate)
        fastest = max(fastest, abs(state_rate[index]) / (1.0 + abs(x[index])))
    end
    return fastest == 0.0 ? 1.0 : CONSTRAINT_DIFFERENCE_RATIO / fastest
end

"""
    varying_constraint_rate!(values, left_null, reduction, block, point, modes)

제약 g(x, t) = W(x)ᵀ F(z; x, t)의 시간 미분을 구한다. F(z; x, t) = 0이고 Wᵀ ∂F/∂z = 0인 점에서

    dg/dt = Wᵀ (∂F/∂x ẋ(z) + ∂F/∂t)

이다. W의 미분은 F = 0이라 사라진다. ∂F/∂x ẋ는 상태를 ẋ 방향으로 옮긴 중앙 차분으로 구한다.
"""
function varying_constraint_rate!(values, left_null, reduction, block, point, modes)
    state_rate = reduction.state_rate
    fill!(state_rate, 0.0)
    visit_groups!(state_derivatives!, (state_rate,), block.groups, point, modes)
    time_rate = reduction.time_rate
    fill!(time_rate, 0.0)
    visit_groups!(time_derivative!, (time_rate,), block.groups, point, modes)

    duration_s = constraint_difference_time(state_rate, point.x)
    shifted = reduction.shifted_x
    for (residual, signed_s) in ((reduction.forward_residual, duration_s), (reduction.backward_residual, -duration_s))
        for index in eachindex(shifted)
            shifted[index] = point.x[index] + signed_s * state_rate[index]
        end
        assemble_network!(residual, NoJacobian(), block, NetworkPoint(point.z, shifted, point.u, point.t), modes)
    end
    for constraint in axes(left_null, 2)
        value = 0.0
        for row in axes(left_null, 1)
            slope = (reduction.forward_residual[row] - reduction.backward_residual[row]) / (2.0 * duration_s)
            value += left_null[row, constraint] * (slope + time_rate[row])
        end
        values[constraint] = value
    end
    return nothing
end

# 영공간의 각 열을 가장 큰 성분이 1이 되게 맞춘다. 제약 식의 크기가 회로 식과 비슷해진다.
function normalize_columns!(left_null)
    for column in axes(left_null, 2)
        largest = maximum(abs, view(left_null, :, column))
        for row in axes(left_null, 1)
            left_null[row, column] /= largest
        end
    end
    return left_null
end

# 처음 상태가 제약을 지키는지 본다. `offset_residual`은 모드를 준비한 점의 F다. Wᵀ F는 z와 관계없다.
function prepare_varying_constraints(work, block, point, left_null, state_matrix)
    input_matrix = zeros(length(work.z), length(point.u))
    sample = similar(work.residual)
    offset = similar(work.residual)
    u = collect(point.u)
    input_point = NetworkPoint(point.z, point.x, u, point.t)
    scratch_jacobian = similar(work.jacobian)
    assemble_network!(offset, scratch_jacobian, block, input_point, work.modes)
    residual_partial!(input_matrix, sample, scratch_jacobian, offset, block, work.modes, input_point, u)
    check_input_constraints(left_null, input_matrix, block)
    check_state_constraints(left_null, offset, point.t)
    return VaryingConstraintReduction(size(left_null, 2), length(work.z), state_matrix)
end

"""
    solve_nonlinear_dependent_states!(work, block, point, reduction::VaryingConstraintReduction)

    F_keep(z) = 0,   W(x)ᵀ (∂F/∂x ẋ(z) + ∂F/∂t) + r W(x)ᵀ F(z) = 0

을 Newton 반복으로 푼다. W는 반복마다 J의 왼쪽 영공간으로 다시 구한다. 마지막 항은 적분 오차로 벌어진 제약을
r = `CONSTRAINT_RETURN_RATE_1_S`의 빠르기로 되돌린다.
"""
function solve_nonlinear_dependent_states!(work, block, point, reduction::VaryingConstraintReduction)
    N = length(work.z)
    count = reduction.constraint_count
    step = work.step
    values = zeros(count)
    shifted_values = zeros(count)
    last_step = Inf
    for iteration in 1:200
        assemble_network!(work.residual, work.jacobian, block, point, work.modes)
        if !all(isfinite, work.jacobian)
            singular_network(block, work.modes, point.t)
        end
        left_null = normalize_columns!(left_null_space(work.jacobian))
        if size(left_null, 2) != count
            throw(ArgumentError("the number of dependent states changed from $count to $(size(left_null, 2)) " *
                "(t = $(point.t)): $(network_mode_labels(block, work.modes))"))
        end
        pivots, _ = NuriCore.qr_column_pivoted!(Matrix(transpose(left_null .* reduction.row_weights)), 0.0)
        keep_rows = setdiff(1:N, pivots[1:count])
        coefficients = work.factorization.coefficients
        for (reduced_row, row) in enumerate(keep_rows)
            step[reduced_row] = work.residual[row]
            for column in 1:N
                coefficients[reduced_row, column] = work.jacobian[row, column]
            end
        end
        varying_constraint_rate!(values, left_null, reduction, block, point, work.modes)
        for constraint in 1:count
            drift = sum(left_null[row, constraint] * work.residual[row] for row in 1:N)
            step[N - count + constraint] = values[constraint] + CONSTRAINT_RETURN_RATE_1_S * drift
        end
        for column in 1:N
            original = work.z[column]
            increment = 1e-7 * (1.0 + abs(original))
            work.z[column] = original + increment
            varying_constraint_rate!(shifted_values, left_null, reduction, block, point, work.modes)
            work.z[column] = original
            for constraint in 1:count
                coefficients[N - count + constraint, column] = (shifted_values[constraint] - values[constraint]) / increment
            end
        end
        rhs = copy(step)
        factorize_network_coefficients!(work, block, point.t)
        NuriCore.lu_solve!(step, work.factorization, rhs)
        group_limit_step!(block.groups, point, step)
        scale = group_step_scale(block.groups, point, step) * cycle_step_scale!(work.previous_step, step, iteration)
        work.z .-= scale .* step
        if is_newton_finished(work.z, step, scale, last_step) || is_newton_stalled(work.z, step, iteration)
            return nothing
        end
        last_step = scale == 1.0 ? maximum(abs, step; init=0.0) : Inf
    end
    throw(NuriCore.ConvergenceError("network Newton iteration did not converge at t = $(point.t)"))
end
