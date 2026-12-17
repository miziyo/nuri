# 나무 구조 운동 방정식 (CRBA, RNEA)과 잘린 관절 구속 (KKT)을 계산한다.
# 물체 i의 좌표는 그 물체를 만든 관절의 종동 프레임 F 좌표다.

"""
    BodyKinematics

상태 하나에서 계산한 물체별 운동학이다.
`up_transforms[i]` = ⁱX_λ(i), `world_poses[i]` = ⁰P_i, `velocities[i]` = v_i (물체 좌표),
`bias_accelerations[i]` = v̇ = 0일 때 가속도 (중력 제외, 물체 좌표)다.
"""
struct BodyKinematics
    up_transforms::Vector{Matrix{Float64}}
    world_poses::Vector{Pose}
    velocities::Vector{Vector{Float64}}
    bias_accelerations::Vector{Vector{Float64}}
end

function split_state(model::MultibodyModel, state::AbstractVector)
    if length(state) != model.n_positions + model.n_velocities
        throw(ArgumentError("state must have $(model.n_positions + model.n_velocities) components"))
    end
    positions = state[1:model.n_positions]
    velocities = state[(model.n_positions + 1):end]
    return positions, velocities
end

"""
    body_kinematics(model, positions, velocities) -> BodyKinematics

앞 방향 재귀로 물체 운동학을 계산한다 (S가 상수인 관절, c_J = 0).

    ⁱX_λ = X_J(q_i) X_T(i),  v_i = ⁱX_λ v_λ + S_i v_J,  a_i = ⁱX_λ a_λ + v_i × S_i v_J
"""
function body_kinematics(model::MultibodyModel, positions::AbstractVector, velocities::AbstractVector)
    body_count = length(model.joints)
    up_transforms = Matrix{Float64}[]
    world_poses = Pose[]
    body_velocities = Vector{Float64}[]
    bias_accelerations = Vector{Float64}[]
    for body in 1:body_count
        joint = model.joints[body]
        joint_positions = positions[model.position_ranges[body]]
        joint_velocities = velocities[model.velocity_ranges[body]]
        relative_pose = joint_pose(joint, joint_positions)
        up_transform = motion_transform(relative_pose) * model.tree_transforms[body]
        parent = model.parents[body]
        joint_motion = motion_subspace(joint) * joint_velocities
        if parent == 0
            parent_pose = identity_pose()
            parent_velocity = zeros(6)
            parent_acceleration = zeros(6)
        else
            parent_pose = world_poses[parent]
            parent_velocity = body_velocities[parent]
            parent_acceleration = bias_accelerations[parent]
        end
        body_velocity = up_transform * parent_velocity + joint_motion
        bias_acceleration = up_transform * parent_acceleration + motion_cross(body_velocity) * joint_motion
        world_pose = compose(compose(parent_pose, model.base_poses[body]), relative_pose)
        push!(up_transforms, up_transform)
        push!(world_poses, world_pose)
        push!(body_velocities, body_velocity)
        push!(bias_accelerations, bias_acceleration)
    end
    return BodyKinematics(up_transforms, world_poses, body_velocities, bias_accelerations)
end

"""
    mass_matrix(model, positions; kinematics=nothing) -> Matrix{Float64}

복합 강체 알고리즘 (CRBA)으로 관절 공간 질량 행렬 M(q)를 만든다.

    I_λ^c += ⁱX_λᵀ I_i^c ⁱX_λ,  M_ii = S_iᵀ I_i^c S_i,  M_ij = (ʲX_i ... I_i^c S_i)ᵀ S_j (j는 조상)
"""
function mass_matrix(model::MultibodyModel, positions::AbstractVector; kinematics=nothing)
    if kinematics === nothing
        kinematics = body_kinematics(model, positions, zeros(model.n_velocities))
    end
    body_count = length(model.joints)
    composite_inertias = [copy(inertia) for inertia in model.inertias]
    for body in body_count:-1:1
        parent = model.parents[body]
        if parent != 0
            up_transform = kinematics.up_transforms[body]
            composite_inertias[parent] += transpose(up_transform) * composite_inertias[body] * up_transform
        end
    end
    matrix = zeros(model.n_velocities, model.n_velocities)
    for body in 1:body_count
        own_range = model.velocity_ranges[body]
        force_block = composite_inertias[body] * motion_subspace(model.joints[body])
        matrix[own_range, own_range] = transpose(motion_subspace(model.joints[body])) * force_block
        # 조상 관절로 올라가며 비대각 블록을 채운다.
        ancestor = body
        while model.parents[ancestor] != 0
            force_block = transpose(kinematics.up_transforms[ancestor]) * force_block
            ancestor = model.parents[ancestor]
            ancestor_range = model.velocity_ranges[ancestor]
            block = transpose(force_block) * motion_subspace(model.joints[ancestor])
            matrix[own_range, ancestor_range] = block
            matrix[ancestor_range, own_range] = transpose(block)
        end
    end
    return matrix
end

"""
    inverse_dynamics(model, positions, velocities, accelerations) -> Vector{Float64}

순환 뉴턴-오일러 알고리즘 (RNEA)으로 관절 힘 τ = M(q) v̇ + c(q, v)를 계산한다.
중력은 바닥 가속도 a₀ = [0; −g]로 넣는다.

    a_i = ⁱX_λ a_λ + S_i v̇_J + v_i × S_i v_J,  f_i = I_i a_i + v_i ×* I_i v_i
    τ_i = S_iᵀ f_i,  f_λ += ⁱX_λᵀ f_i
"""
function inverse_dynamics(model::MultibodyModel, positions::AbstractVector, velocities::AbstractVector,
        accelerations::AbstractVector)
    kinematics = body_kinematics(model, positions, velocities)
    body_count = length(model.joints)
    gravity_acceleration = vcat(zeros(3), -model.gravity_m_s2)
    body_accelerations = Vector{Float64}[]
    body_forces = Vector{Float64}[]
    for body in 1:body_count
        parent = model.parents[body]
        if parent == 0
            parent_acceleration = gravity_acceleration
        else
            parent_acceleration = body_accelerations[parent]
        end
        joint = model.joints[body]
        joint_velocities = velocities[model.velocity_ranges[body]]
        joint_accelerations = accelerations[model.velocity_ranges[body]]
        subspace = motion_subspace(joint)
        body_velocity = kinematics.velocities[body]
        body_acceleration = kinematics.up_transforms[body] * parent_acceleration +
            subspace * joint_accelerations + motion_cross(body_velocity) * (subspace * joint_velocities)
        inertia = model.inertias[body]
        body_force = inertia * body_acceleration + force_cross(body_velocity) * (inertia * body_velocity)
        push!(body_accelerations, body_acceleration)
        push!(body_forces, body_force)
    end
    joint_forces = zeros(model.n_velocities)
    for body in body_count:-1:1
        joint_forces[model.velocity_ranges[body]] = transpose(motion_subspace(model.joints[body])) * body_forces[body]
        parent = model.parents[body]
        if parent != 0
            body_forces[parent] += transpose(kinematics.up_transforms[body]) * body_forces[body]
        end
    end
    return joint_forces
end

"""
    bias_forces(model, positions, velocities) -> Vector{Float64}

원심·코리올리·중력 힘 c(q, v) = RNEA(q, v, v̇ = 0)을 반환한다.
"""
function bias_forces(model::MultibodyModel, positions::AbstractVector, velocities::AbstractVector)
    return inverse_dynamics(model, positions, velocities, zeros(model.n_velocities))
end

"""
    world_jacobian_columns(model, kinematics) -> Vector{Matrix{Float64}}

관절 i의 World 좌표 운동 부분공간 ⁰X_i S_i (6×n_v,i)를 반환한다.
물체 k의 World 좌표 공간 속도는 조상 관절 i에 대한 합 Σ ⁰X_i S_i v_J,i다.
"""
function world_jacobian_columns(model::MultibodyModel, kinematics::BodyKinematics)
    return [inverse_motion_transform(kinematics.world_poses[body]) * motion_subspace(model.joints[body])
        for body in eachindex(model.joints)]
end

"""
    body_world_jacobian(model, kinematics, columns, body) -> Matrix{Float64}

물체의 World 좌표 공간 속도 야코비안 J_k (6×n_v)를 반환한다. World (0)는 영행렬이다.
"""
function body_world_jacobian(model::MultibodyModel, columns, body::Int)
    jacobian = zeros(6, model.n_velocities)
    ancestor = body
    while ancestor != 0
        jacobian[:, model.velocity_ranges[ancestor]] = columns[ancestor]
        ancestor = model.parents[ancestor]
    end
    return jacobian
end

function body_world_pose(kinematics::BodyKinematics, body::Int)
    if body == 0
        return identity_pose()
    end
    return kinematics.world_poses[body]
end

function body_world_velocity(kinematics::BodyKinematics, body::Int)
    if body == 0
        return zeros(6)
    end
    return inverse_motion_transform(kinematics.world_poses[body]) * kinematics.velocities[body]
end

function body_world_bias_acceleration(kinematics::BodyKinematics, body::Int)
    if body == 0
        return zeros(6)
    end
    return inverse_motion_transform(kinematics.world_poses[body]) * kinematics.bias_accelerations[body]
end

"""
    LoopTerms

잘린 관절 구속의 위치 오차 φ, 야코비안 J, 가속도 치우침 κ (J v̇ + κ = 0)다. 모든 행을 담는다.
"""
struct LoopTerms
    position_error::Vector{Float64}
    jacobian::Matrix{Float64}
    bias::Vector{Float64}
end

"""
    loop_terms(model, positions, velocities; kinematics=nothing) -> LoopTerms

잘린 관절마다 World 좌표 구속 방향 W₀ = ⁰X*_B W로 구속을 세운다.
v_rel = v_b − v_a (World 좌표), W₀는 물체 a와 함께 돌므로 dW₀/dt = v_a ×* W₀이다.

    φ = loop_position_error(ᴮP_F),  J = W₀ᵀ (J_b − J_a)
    κ = W₀ᵀ (a_b⁰ − a_a⁰) + (v_a ×* W₀)ᵀ v_rel  (a⁰: v̇ = 0일 때 World 좌표 가속도)
"""
function loop_terms(model::MultibodyModel, positions::AbstractVector, velocities::AbstractVector;
        kinematics=nothing)
    if kinematics === nothing
        kinematics = body_kinematics(model, positions, velocities)
    end
    columns = world_jacobian_columns(model, kinematics)
    position_error = zeros(model.n_loop_rows)
    jacobian = zeros(model.n_loop_rows, model.n_velocities)
    bias = zeros(model.n_loop_rows)
    for (loop, rows) in zip(model.loops, model.loop_row_ranges)
        base_world_pose = compose(body_world_pose(kinematics, loop.base_body), loop.base_pose)
        follower_world_pose = compose(body_world_pose(kinematics, loop.follower_body), loop.follower_pose)
        relative_pose = compose(inverse_pose(base_world_pose), follower_world_pose)
        position_error[rows] = loop_position_error(loop.joint, relative_pose)

        world_basis = inverse_force_transform(base_world_pose) * loop.wrench_basis
        base_jacobian = body_world_jacobian(model, columns, loop.base_body)
        follower_jacobian = body_world_jacobian(model, columns, loop.follower_body)
        jacobian[rows, :] = transpose(world_basis) * (follower_jacobian - base_jacobian)

        base_velocity = body_world_velocity(kinematics, loop.base_body)
        relative_velocity = body_world_velocity(kinematics, loop.follower_body) - base_velocity
        relative_bias = body_world_bias_acceleration(kinematics, loop.follower_body) -
            body_world_bias_acceleration(kinematics, loop.base_body)
        basis_rate = force_cross(base_velocity) * world_basis
        bias[rows] = transpose(world_basis) * relative_bias + transpose(basis_rate) * relative_velocity
    end
    return LoopTerms(position_error, jacobian, bias)
end

"""
    joint_inputs(model, inputs) -> Vector{Float64}

구동 입력 신호 u를 관절 힘 벡터 τ (n_v개)로 펼친다. 구동하지 않는 관절은 0이다.
"""
function joint_inputs(model::MultibodyModel, inputs::AbstractVector)
    if length(inputs) != model.n_inputs
        throw(ArgumentError("expected $(model.n_inputs) actuator inputs, got $(length(inputs))"))
    end
    joint_forces = zeros(model.n_velocities)
    for (body, input_range) in zip(model.actuated_bodies, model.input_ranges)
        joint_forces[model.velocity_ranges[body]] = inputs[input_range]
    end
    return joint_forces
end

"""
    joint_accelerations(model, positions, velocities, inputs) -> Vector{Float64}

관절 가속도 v̇를 푼다. 잘린 관절이 없으면 M v̇ = τ − c를 촐레스키로 푼다.
있으면 독립 구속 행 (`active_rows`)으로 확장 시스템을 푼다.

    [M Jᵀ; J 0] [v̇; λ] = [τ − c; −κ − 2α J v − α² φ]
"""
function joint_accelerations(model::MultibodyModel, positions::AbstractVector, velocities::AbstractVector,
        inputs::AbstractVector)
    kinematics = body_kinematics(model, positions, velocities)
    matrix = mass_matrix(model, positions; kinematics=kinematics)
    generalized_force = joint_inputs(model, inputs) - bias_forces(model, positions, velocities)
    if isempty(model.active_rows)
        return cholesky(Symmetric(matrix)) \ generalized_force
    end
    terms = loop_terms(model, positions, velocities; kinematics=kinematics)
    rows = model.active_rows
    jacobian = terms.jacobian[rows, :]
    rate = model.stabilization_rate_1_s
    constraint_rhs = -terms.bias[rows] - 2 * rate * (jacobian * velocities) - rate^2 * terms.position_error[rows]
    row_count = length(rows)
    system_size = model.n_velocities + row_count
    system = zeros(system_size, system_size)
    system[1:model.n_velocities, 1:model.n_velocities] = matrix
    system[1:model.n_velocities, (model.n_velocities + 1):end] = transpose(jacobian)
    system[(model.n_velocities + 1):end, 1:model.n_velocities] = jacobian
    right_hand_side = vcat(generalized_force, constraint_rhs)
    solution = lu(system) \ right_hand_side
    return solution[1:model.n_velocities]
end

"""
    state_derivative!(derivative, model, state, inputs) -> derivative

상태 x = [q; v]의 시간 미분을 쓴다.

    dq/dt = position_rate(q, v),  dv/dt = joint_accelerations(q, v, u)
"""
function state_derivative!(derivative::AbstractVector, model::MultibodyModel, state::AbstractVector,
        inputs::AbstractVector)
    positions, velocities = split_state(model, state)
    for body in eachindex(model.joints)
        joint = model.joints[body]
        position_range = model.position_ranges[body]
        derivative[position_range] = position_rate(joint, positions[position_range],
            velocities[model.velocity_ranges[body]])
    end
    derivative[(model.n_positions + 1):end] = joint_accelerations(model, positions, velocities, inputs)
    return derivative
end

"""
    kinetic_energy_J(model, state) -> Float64

운동 에너지 T = ½ vᵀ M(q) v [J]를 반환한다.
"""
function kinetic_energy_J(model::MultibodyModel, state::AbstractVector)
    positions, velocities = split_state(model, state)
    return 0.5 * dot(velocities, mass_matrix(model, positions) * velocities)
end

"""
    potential_energy_J(model, state) -> Float64

중력 위치 에너지 V = −Σ m_i g · c_i⁰ [J]를 반환한다. c_i⁰는 물체 질량 중심의 World 위치다.
"""
function potential_energy_J(model::MultibodyModel, state::AbstractVector)
    positions, velocities = split_state(model, state)
    kinematics = body_kinematics(model, positions, velocities)
    energy_J = 0.0
    for body in eachindex(model.joints)
        pose = kinematics.world_poses[body]
        center_world_m = pose.translation_m + pose.rotation * model.body_centers_m[body]
        energy_J -= model.body_masses_kg[body] * dot(model.gravity_m_s2, center_world_m)
    end
    return energy_J
end

"""
    body_world_poses(model, state) -> Vector{Pose}

물체마다 World 좌표 자세 ⁰P_i를 반환한다.
"""
function body_world_poses(model::MultibodyModel, state::AbstractVector)
    positions, velocities = split_state(model, state)
    return body_kinematics(model, positions, velocities).world_poses
end

"""
    constraint_residual(model, state) -> Float64

잘린 관절 위치 오차의 최대 절댓값 max |φ|를 반환한다. 고리가 없으면 0이다.
"""
function constraint_residual(model::MultibodyModel, state::AbstractVector)
    if model.n_loop_rows == 0
        return 0.0
    end
    positions, velocities = split_state(model, state)
    return maximum(abs.(loop_terms(model, positions, velocities).position_error))
end
