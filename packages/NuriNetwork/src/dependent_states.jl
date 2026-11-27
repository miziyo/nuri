# 숨은 상태 제약 Wᵀ b = 0을 찾아 시간 미분한 식으로 대수 행을 바꾼다.

struct DependentStateReduction
    left_null::Matrix{Float64}
    keep_rows::Vector{Int}
    state_matrix::Matrix{Float64}
    derivative_matrix::Matrix{Float64}
    zero_z::Vector{Float64}
    offset_derivative::Vector{Float64}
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

function reduced_coefficients!(coefficients, jacobian, reduction)
    keep_rows = reduction.keep_rows
    left_null = reduction.left_null
    state_matrix = reduction.state_matrix
    derivative_matrix = reduction.derivative_matrix
    for column in axes(jacobian, 2), row in eachindex(keep_rows)
        coefficients[row, column] = jacobian[keep_rows[row], column]
    end
    # 먼저 Wᵀ B_x를 조립한 뒤 D를 곱해 제약의 대수 미지수 계수를 얻는다.
    constraint_states = zeros(size(left_null, 2), size(state_matrix, 2))
    for state_index in axes(state_matrix, 2), constraint in axes(left_null, 2)
        for row in axes(left_null, 1)
            constraint_states[constraint, state_index] += left_null[row, constraint] * state_matrix[row, state_index]
        end
    end
    for column in axes(jacobian, 2), constraint in axes(left_null, 2)
        value = 0.0
        for state_index in axes(derivative_matrix, 1)
            value += constraint_states[constraint, state_index] * derivative_matrix[state_index, column]
        end
        coefficients[length(keep_rows) + constraint, column] = value
    end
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
    derivative_partial!(derivative_matrix, similar(offset_derivative), offset_derivative, block, work.modes, zero_point)
    input_matrix = zeros(N, length(u))
    residual_partial!(input_matrix, sample, scratch_jacobian, offset_residual, block, work.modes, zero_point, u)
    check_input_constraints(left_null, input_matrix)

    # Wᵀ의 독립 열에 해당하는 J의 행을 지운다.
    pivots, _ = NuriCore.qr_column_pivoted!(Matrix(transpose(left_null)), 0.0)
    keep_rows = setdiff(1:N, pivots[1:constraint_count])
    reduction = DependentStateReduction(left_null, keep_rows, state_matrix, derivative_matrix,
        zero_z, offset_derivative, sample)
    reduced_coefficients!(work.factorization.coefficients, work.jacobian, reduction)
    factorize_network_coefficients!(work, block, point.t)
    check_state_constraints(left_null, offset_residual, point.t)
    return reduction
end

function solve_dependent_states!(work, block, point, reduction)
    offset_residual = work.residual
    zero_point = NetworkPoint(reduction.zero_z, point.x, point.u, point.t)
    assemble_network!(offset_residual, work.jacobian, block, zero_point, work.modes)
    offset = reduction.offset_derivative
    fill!(offset, 0.0)
    visit_groups!(state_derivatives!, (offset,), block.groups, zero_point, work.modes)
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
