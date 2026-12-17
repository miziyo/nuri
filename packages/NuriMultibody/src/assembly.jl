# 처음 조립: 관절 처음값에서 잘린 관절 구속을 만족하는 상태를 찾는다.

"""
    initial_joint_state(model) -> Vector{Float64}

관절 블록의 처음값으로 상태 x = [q; v]를 만든다. 구속은 아직 검사하지 않는다.
"""
function initial_joint_state(model::MultibodyModel)
    state = zeros(model.n_positions + model.n_velocities)
    for body in eachindex(model.joints)
        joint = model.joints[body]
        state[model.position_ranges[body]] = joint.position0
        state[model.n_positions .+ model.velocity_ranges[body]] = joint.velocity0
    end
    return state
end

function free_velocity_indices(model::MultibodyModel)
    indices = Int[]
    for body in eachindex(model.joints)
        if model.joints[body].priority == :low
            append!(indices, model.velocity_ranges[body])
        end
    end
    return indices
end

function velocity_owner(model::MultibodyModel, velocity_index::Int)
    for body in eachindex(model.joints)
        velocity_range = model.velocity_ranges[body]
        if velocity_index in velocity_range
            return body, velocity_index - first(velocity_range) + 1
        end
    end
    throw(ArgumentError("velocity index $(velocity_index) is out of range"))
end

function moved_positions(model::MultibodyModel, positions::AbstractVector, velocity_index::Int, step::Real)
    body, local_index = velocity_owner(model, velocity_index)
    joint = model.joints[body]
    position_range = model.position_ranges[body]
    local_step = zeros(n_velocities(joint))
    local_step[local_index] = step
    moved = copy(positions)
    moved[position_range] = increment_position(joint, positions[position_range], local_step)
    return moved
end

"""
    independent_rows(matrix; relative_tolerance=1e-9) -> Vector{Int}

행렬의 독립 행 번호를 앞에서부터 고른다 (수정 Gram–Schmidt).
남은 행 성분의 노름이 relative_tolerance · max 행 노름보다 크면 독립으로 본다.
"""
function independent_rows(matrix::AbstractMatrix; relative_tolerance=1e-9)
    largest_norm = 0.0
    for row in 1:size(matrix, 1)
        largest_norm = max(largest_norm, norm(matrix[row, :]))
    end
    selected = Int[]
    basis = Vector{Float64}[]
    if largest_norm == 0
        return selected
    end
    for row in 1:size(matrix, 1)
        remainder = Vector{Float64}(matrix[row, :])
        for direction in basis
            remainder -= dot(direction, remainder) * direction
        end
        remainder_norm = norm(remainder)
        if remainder_norm > relative_tolerance * largest_norm
            push!(selected, row)
            push!(basis, remainder / remainder_norm)
        end
    end
    return selected
end

"""
    assemble!(model; tolerance=1e-12, maximum_iterations=100) -> Vector{Float64}

처음 상태 x₀를 조립한다.

1. 우선순위 `:high` 관절은 처음값을 지키고, `:low` 관절의 위치를 가우스-뉴턴으로 바꿔 φ(q) = 0을 푼다.
   δ = −J_φ⁺ φ (J_φ는 `:low` 관절 변위에 대한 중심 차분 야코비안, ⁺는 유사역).
2. 조립한 자세에서 독립 구속 행을 골라 `model.active_rows`에 둔다.
3. `:low` 관절 속도를 최소제곱으로 바꿔 J v = 0을 맞춘다.

구속을 만족하지 못하면 `ArgumentError`를 낸다. 질량 행렬이 양의 정부호가 아니면
(질량 없는 자유도) `ArgumentError`를 낸다.
"""
function assemble!(model::MultibodyModel; tolerance=1e-12, maximum_iterations=100)
    state = initial_joint_state(model)
    positions, velocities = split_state(model, state)
    matrix = mass_matrix(model, positions)
    if !isposdef(Symmetric(matrix))
        throw(ArgumentError("the mass matrix is not positive definite: a joint moves a massless body"))
    end
    if model.n_loop_rows == 0
        model.active_rows = Int[]
        return state
    end

    free_indices = free_velocity_indices(model)
    difference_step = 1e-7
    for iteration in 1:maximum_iterations
        position_error = loop_terms(model, positions, velocities).position_error
        if maximum(abs.(position_error)) <= tolerance
            break
        end
        if isempty(free_indices)
            break
        end
        # 중심 차분으로 ∂φ/∂δ를 만든다.
        error_jacobian = zeros(length(position_error), length(free_indices))
        for (column, velocity_index) in enumerate(free_indices)
            forward = moved_positions(model, positions, velocity_index, difference_step)
            backward = moved_positions(model, positions, velocity_index, -difference_step)
            forward_error = loop_terms(model, forward, velocities).position_error
            backward_error = loop_terms(model, backward, velocities).position_error
            error_jacobian[:, column] = (forward_error - backward_error) / (2 * difference_step)
        end
        step = -pinv(error_jacobian) * position_error
        for (column, velocity_index) in enumerate(free_indices)
            positions = moved_positions(model, positions, velocity_index, step[column])
        end
    end
    final_error = loop_terms(model, positions, velocities).position_error
    if maximum(abs.(final_error)) > 1e3 * tolerance
        throw(ArgumentError("cannot assemble the mechanism: loop position error $(maximum(abs.(final_error)))"))
    end

    jacobian = loop_terms(model, positions, velocities).jacobian
    model.active_rows = independent_rows(jacobian)

    # 속도 맞춤: J_free δv = −J v.
    if !isempty(free_indices)
        velocity_error = jacobian * velocities
        correction = -pinv(jacobian[:, free_indices]) * velocity_error
        velocities[free_indices] += correction
    end
    final_velocity_error = jacobian * velocities
    velocity_scale = max(1.0, maximum(abs.(velocities)))
    if maximum(abs.(final_velocity_error)) > 1e-9 * velocity_scale
        throw(ArgumentError("cannot assemble the mechanism velocities: loop velocity error $(maximum(abs.(final_velocity_error)))"))
    end
    return vcat(positions, velocities)
end
