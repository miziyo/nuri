# 숨은 상태 제약 Wᵀ b = 0을 찾아 시간 미분한 식으로 대수 행을 바꾼다.

struct DependentStateReduction
    left_null::Matrix{Float64}
    keep_rows::Vector{Int}
    state_matrix::Matrix{Float64}
    constraint_states::Matrix{Float64}
    derivative_matrix::Matrix{Float64}
    zero_z::Vector{Float64}
    offset_derivative::Vector{Float64}
    derivative_sample::Vector{Float64}
    constraint_rate::Vector{Float64}
end

function left_null_space(jacobian)
    scaled = copy(jacobian)
    row_scales = ones(size(scaled, 1))
    for row in axes(scaled, 1)
        row_scale = 0.0
        for column in axes(scaled, 2)
            row_scale = max(row_scale, abs(scaled[row, column]))
        end
        if row_scale != 0.0
            row_scales[row] = row_scale
            for column in axes(scaled, 2)
                scaled[row, column] /= row_scale
            end
        end
    end
    for column in axes(scaled, 2)
        column_scale = 0.0
        for row in axes(scaled, 1)
            column_scale = max(column_scale, abs(scaled[row, column]))
        end
        if column_scale != 0.0
            for row in axes(scaled, 1)
                scaled[row, column] /= column_scale
            end
        end
    end
    # Ĵ = R J C의 영공간 바탕 W₀를 원래 식의 바탕 W = R W₀로 되돌린다.
    left_null = NuriCore.null_space(transpose(scaled))
    for column in axes(left_null, 2), row in axes(left_null, 1)
        left_null[row, column] /= row_scales[row]
    end
    return left_null
end

function residual_partial!(matrix, sample, scratch_jacobian, offset_residual, block, modes, point, perturbed)
    for column in axes(matrix, 2)
        original = perturbed[column]
        perturbed[column] += 1.0
        assemble_network!(sample, scratch_jacobian, block, point, modes)
        for row in axes(matrix, 1)
            matrix[row, column] = sample[row] - offset_residual[row]
        end
        perturbed[column] = original
    end
    return nothing
end

function derivative_partial!(matrix, sample, offset, block, modes, point)
    for column in axes(matrix, 2)
        point.z[column] = 1.0
        fill!(sample, 0.0)
        visit_groups!(state_derivatives!, (sample,), block.groups, point, modes)
        for row in axes(matrix, 1)
            matrix[row, column] = sample[row] - offset[row]
        end
        point.z[column] = 0.0
    end
    return nothing
end

function check_input_constraints(left_null, input_matrix)
    tolerance = 1e-12 * max(1.0, maximum(abs, left_null; init=0.0) * maximum(abs, input_matrix; init=0.0))
    for column in axes(input_matrix, 2), constraint in axes(left_null, 2)
        value = 0.0
        for row in axes(left_null, 1)
            value += left_null[row, constraint] * input_matrix[row, column]
        end
        if abs(value) > tolerance
            throw(ArgumentError("dependent states driven by inputs are not supported (input derivatives are unknown)"))
        end
    end
    return nothing
end

function check_state_constraints(left_null, offset_residual, t)
    for constraint in axes(left_null, 2)
        value = 0.0
        scale = 0.0
        for row in axes(left_null, 1)
            contribution = left_null[row, constraint] * offset_residual[row]
            value += contribution
            scale += abs(contribution)
        end
        if abs(value) > 1e-9 * max(1.0, scale)
            throw(ArgumentError("inconsistent dependent states at t = $t"))
        end
    end
    return nothing
end

function constraint_state_coefficients(left_null, state_matrix)
    constraint_states = zeros(size(left_null, 2), size(state_matrix, 2))
    for state_index in axes(state_matrix, 2), constraint in axes(left_null, 2)
        for row in axes(left_null, 1)
            constraint_states[constraint, state_index] += left_null[row, constraint] * state_matrix[row, state_index]
        end
    end
    return constraint_states
end

function reduced_coefficients!(coefficients, jacobian, reduction)
    keep_rows = reduction.keep_rows
    constraint_states = reduction.constraint_states
    derivative_matrix = reduction.derivative_matrix
    for column in axes(jacobian, 2), row in eachindex(keep_rows)
        coefficients[row, column] = jacobian[keep_rows[row], column]
    end
    # 모드 준비에서 구한 Wᵀ B_x에 현재 D를 곱해 제약 행을 만든다.
    for column in axes(jacobian, 2), constraint in axes(constraint_states, 1)
        value = 0.0
        for state_index in axes(derivative_matrix, 1)
            value += constraint_states[constraint, state_index] * derivative_matrix[state_index, column]
        end
        coefficients[length(keep_rows) + constraint, column] = value
    end
    return nothing
end

"""
    refresh_dependent_coefficients!(work, block, zero_point, reduction)

숨은 제약 Wᵀ b(x) = 0이 x에 대해 일차라고 가정한다.
모드 준비 때의 Wᵀ B_x에 현재 상태의 D = ∂ẋ/∂z를 곱해 제약 행을 다시 만들고 분해한다.
일관성은 모드를 준비할 때 검사한다.
"""
function refresh_dependent_coefficients!(work, block, zero_point, reduction)
    # 갱신 중 오류가 나면 다음 호출에서 모드를 다시 준비한다.
    work.factorized = false
    derivative_partial!(reduction.derivative_matrix, reduction.derivative_sample,
        reduction.offset_derivative, block, work.modes, zero_point)
    reduced_coefficients!(work.factorization.coefficients, work.jacobian, reduction)
    factorize_network_coefficients!(work, block, zero_point.t)
    copyto!(work.reduction_x, zero_point.x)
    work.factorization_count += 1
    work.factorized = true
    return nothing
end

@noinline function prepare_dependent_states(work, block, point)
    left_null = left_null_space(work.jacobian)
    constraint_count = size(left_null, 2)
    if constraint_count == 0
        return nothing
    end
    if !block.linear
        labels = network_mode_labels(block, work.modes)
        throw(ArgumentError("dependent states in nonlinear networks are not supported (t = $(point.t)): $labels"))
    end

    N = length(work.z)
    zero_z = zeros(N)
    x = collect(point.x)
    u = collect(point.u)
    zero_point = NetworkPoint(zero_z, x, u, point.t)
    scratch_jacobian = similar(work.jacobian)
    offset_residual = zeros(N)
    sample = similar(offset_residual)
    assemble_network!(offset_residual, scratch_jacobian, block, zero_point, work.modes)
    # 선형 식의 편미분은 대수 미지수 0에서 단위 차분으로 구한다.
    state_matrix = zeros(N, length(x))
    residual_partial!(state_matrix, sample, scratch_jacobian, offset_residual, block, work.modes, zero_point, x)
    offset_derivative = zeros(length(x))
    visit_groups!(state_derivatives!, (offset_derivative,), block.groups, zero_point, work.modes)
    derivative_matrix = zeros(length(x), N)
    derivative_sample = similar(offset_derivative)
    derivative_partial!(derivative_matrix, derivative_sample, offset_derivative, block, work.modes, zero_point)
    input_matrix = zeros(N, length(u))
    residual_partial!(input_matrix, sample, scratch_jacobian, offset_residual, block, work.modes, zero_point, u)
    check_input_constraints(left_null, input_matrix)

    # Wᵀ의 독립 열에 해당하는 J의 행을 지운다.
    pivots, _ = NuriCore.qr_column_pivoted!(Matrix(transpose(left_null)), 0.0)
    keep_rows = setdiff(1:N, pivots[1:constraint_count])
    constraint_states = constraint_state_coefficients(left_null, state_matrix)
    reduction = DependentStateReduction(left_null, keep_rows, state_matrix, constraint_states, derivative_matrix,
        zero_z, offset_derivative, derivative_sample, sample)
    reduced_coefficients!(work.factorization.coefficients, work.jacobian, reduction)
    factorize_network_coefficients!(work, block, point.t)
    check_state_constraints(left_null, offset_residual, point.t)
    if block.state_dependent_coefficients
        work.reduction_x = x
    end
    return reduction
end

function solve_dependent_states!(work, block, point, reduction)
    offset_residual = work.residual
    zero_point = NetworkPoint(reduction.zero_z, point.x, point.u, point.t)
    assemble_network!(offset_residual, work.jacobian, block, zero_point, work.modes)
    offset = reduction.offset_derivative
    fill!(offset, 0.0)
    visit_groups!(state_derivatives!, (offset,), block.groups, zero_point, work.modes)
    if block.state_dependent_coefficients && point.x != work.reduction_x
        refresh_dependent_coefficients!(work, block, zero_point, reduction)
    end
    rate = reduction.constraint_rate
    fill!(rate, 0.0)
    visit_groups!(time_derivative!, (rate,), block.groups, zero_point, work.modes)

    # B_x d + b_t를 만든 뒤 Wᵀ를 곱해 미분한 제약의 우변을 얻는다.
    for state_index in eachindex(offset), row in eachindex(rate)
        rate[row] += reduction.state_matrix[row, state_index] * offset[state_index]
    end
    rhs = work.step
    keep_rows = reduction.keep_rows
    for row in eachindex(keep_rows)
        rhs[row] = -offset_residual[keep_rows[row]]
    end
    left_null = reduction.left_null
    for constraint in axes(left_null, 2)
        value = 0.0
        for row in eachindex(rate)
            value += left_null[row, constraint] * rate[row]
        end
        rhs[length(keep_rows) + constraint] = -value
    end
    NuriCore.lu_solve!(work.z, work.factorization, rhs)
    return nothing
end
