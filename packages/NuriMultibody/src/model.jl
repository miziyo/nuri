# 블록으로 조립한 기구를 계산용 나무 모형 (물체, 관절, 관성, 잘린 관절 구속)으로 바꾼다.

"""
    LoopConstraint

잘린 관절 하나의 구속이다. 기준 프레임은 물체 a 안의 자세 ᵃP_B, 종동 프레임은 물체 b 안의 자세 ᵇP_F다.
W (6×n_c)는 기준 프레임 좌표로 쓴 구속 방향이다.
"""
struct LoopConstraint
    joint::Joint
    base_body::Int
    base_pose::Pose
    follower_body::Int
    follower_pose::Pose
    wrench_basis::Matrix{Float64}
end

"""
    MultibodyModel

계산용 기구 모형이다. 물체 i (1…N_B)의 부모 λ(i) < i, 나무 관절, 관절 기준 프레임 자세,
물체 좌표 공간 관성, 잘린 관절 구속, 구동 입력 순서를 가진다.
상태 x = [q; v]이며 q는 관절 위치 변수, v는 관절 속도 변수를 관절 순서대로 모은다.
`active_rows`는 처음 조립 때 고른 독립 구속 행이다.
"""
mutable struct MultibodyModel
    gravity_m_s2::Vector{Float64}
    parents::Vector{Int}
    joints::Vector{Joint}
    base_poses::Vector{Pose}
    tree_transforms::Vector{Matrix{Float64}}
    inertias::Vector{Matrix{Float64}}
    body_masses_kg::Vector{Float64}
    body_centers_m::Vector{Vector{Float64}}
    position_ranges::Vector{UnitRange{Int}}
    velocity_ranges::Vector{UnitRange{Int}}
    n_positions::Int
    n_velocities::Int
    loops::Vector{LoopConstraint}
    loop_row_ranges::Vector{UnitRange{Int}}
    n_loop_rows::Int
    actuated_bodies::Vector{Int}
    input_ranges::Vector{UnitRange{Int}}
    n_inputs::Int
    active_rows::Vector{Int}
    stabilization_rate_1_s::Float64
    solids::Vector{Solid}
    solid_bodies::Vector{Int}
    solid_poses::Vector{Pose}
end

"""
    compile_model(mechanism; stabilization_rate_1_s=20.0) -> MultibodyModel

기구를 계산용 모형으로 바꾼다. 물체 관성은 붙은 Solid의 공간 관성을 물체 좌표로 옮겨 더한다.

    I_body = Σ (ˢX_body)ᵀ I_solid ˢX_body

`stabilization_rate_1_s` α [1/s]는 잘린 관절 구속의 Baumgarte 안정화 속도다 (임계 감쇠).

    J v̇ = −J̇ v − 2α J v − α² φ
"""
function compile_model(mechanism::Mechanism; stabilization_rate_1_s=20.0)
    if stabilization_rate_1_s < 0
        throw(ArgumentError("stabilization rate must not be negative"))
    end
    body_count = length(mechanism.body_joints)
    if body_count == 0
        throw(ArgumentError("the mechanism has no joint"))
    end

    # 나무 관절: 관절 j가 만든 물체 i의 부모는 기준 프레임이 속한 물체다.
    parents = Int[]
    joints = Joint[]
    base_poses = Pose[]
    tree_transforms = Matrix{Float64}[]
    position_ranges = UnitRange{Int}[]
    velocity_ranges = UnitRange{Int}[]
    position_count = 0
    velocity_count = 0
    for body in 1:body_count
        connection = mechanism.joints[mechanism.body_joints[body]]
        joint = connection.joint
        base_pose = mechanism.frame_poses[connection.base.index]
        push!(parents, mechanism.frame_bodies[connection.base.index])
        push!(joints, joint)
        push!(base_poses, base_pose)
        push!(tree_transforms, motion_transform(base_pose))
        push!(position_ranges, (position_count + 1):(position_count + n_positions(joint)))
        push!(velocity_ranges, (velocity_count + 1):(velocity_count + n_velocities(joint)))
        position_count += n_positions(joint)
        velocity_count += n_velocities(joint)
    end

    # 물체 관성: Solid의 기준 프레임 자세로 공간 관성을 옮긴다.
    inertias = [zeros(6, 6) for body in 1:body_count]
    solid_bodies = Int[]
    solid_poses = Pose[]
    for (frame, solid) in zip(mechanism.solid_frames, mechanism.solids)
        body = mechanism.frame_bodies[frame.index]
        pose = mechanism.frame_poses[frame.index]
        solid_from_body = motion_transform(pose)
        inertias[body] += transpose(solid_from_body) * solid_spatial_inertia(solid) * solid_from_body
        push!(solid_bodies, body)
        push!(solid_poses, pose)
    end
    body_masses_kg = [inertia[6, 6] for inertia in inertias]
    body_centers_m = Vector{Float64}[]
    for body in 1:body_count
        mass_kg = body_masses_kg[body]
        if mass_kg > 0
            # 공간 관성의 오른쪽 위 블록은 m c̃이다.
            mass_center_skew = inertias[body][1:3, 4:6]
            push!(body_centers_m, [mass_center_skew[3, 2], mass_center_skew[1, 3], mass_center_skew[2, 1]] / mass_kg)
        else
            push!(body_centers_m, zeros(3))
        end
    end

    # 잘린 관절 구속.
    loops = LoopConstraint[]
    loop_row_ranges = UnitRange{Int}[]
    row_count = 0
    for connection in mechanism.joints
        if connection.is_loop
            basis = constraint_wrench_basis(connection.joint)
            loop = LoopConstraint(connection.joint,
                mechanism.frame_bodies[connection.base.index], mechanism.frame_poses[connection.base.index],
                mechanism.frame_bodies[connection.follower.index], mechanism.frame_poses[connection.follower.index],
                basis)
            push!(loops, loop)
            push!(loop_row_ranges, (row_count + 1):(row_count + size(basis, 2)))
            row_count += size(basis, 2)
        end
    end

    # 구동 입력은 관절 순서대로 모은다.
    actuated_bodies = Int[]
    input_ranges = UnitRange{Int}[]
    input_count = 0
    for body in 1:body_count
        input_size = n_actuator_inputs(joints[body])
        if input_size > 0
            push!(actuated_bodies, body)
            push!(input_ranges, (input_count + 1):(input_count + input_size))
            input_count += input_size
        end
    end

    return MultibodyModel(copy(mechanism.gravity_m_s2), parents, joints, base_poses, tree_transforms,
        inertias, body_masses_kg, body_centers_m, position_ranges, velocity_ranges,
        position_count, velocity_count, loops, loop_row_ranges, row_count,
        actuated_bodies, input_ranges, input_count, collect(1:row_count), Float64(stabilization_rate_1_s),
        copy(mechanism.solids), solid_bodies, solid_poses)
end

"""
    joint_index(model, name) -> Int

이름이 `name`인 나무 관절의 물체 번호를 반환한다.
"""
function joint_index(model::MultibodyModel, name::AbstractString)
    for body in eachindex(model.joints)
        if model.joints[body].name == name
            return body
        end
    end
    throw(ArgumentError("no tree joint named $(name)"))
end

"""
    joint_position(model, state, name) -> Vector{Float64}

상태 x에서 관절 `name`의 위치 변수 q (회전 [rad], 직선 [m], 구면 사원수)를 반환한다.
"""
function joint_position(model::MultibodyModel, state::AbstractVector, name::AbstractString)
    body = joint_index(model, name)
    return state[model.position_ranges[body]]
end

"""
    joint_velocity(model, state, name) -> Vector{Float64}

상태 x에서 관절 `name`의 속도 변수 v (회전 [rad/s], 직선 [m/s], 구면 F 좌표 ω)를 반환한다.
"""
function joint_velocity(model::MultibodyModel, state::AbstractVector, name::AbstractString)
    body = joint_index(model, name)
    return state[model.n_positions .+ model.velocity_ranges[body]]
end
