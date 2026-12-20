# 3D 회전, 자세, 공간 벡터 (Featherstone 2008)의 기본 연산을 정의한다.
# 공간 운동 벡터는 [ω; v_O], 공간 힘 벡터는 [n_O; f] 순서다.

using LinearAlgebra

"""
    skew(vector) -> Matrix{Float64}

3성분 벡터 a의 외적 행렬 ã를 반환한다. ã b = a × b다.

    ã = [0 −a₃ a₂; a₃ 0 −a₁; −a₂ a₁ 0]
"""
function skew(vector::AbstractVector)
    if length(vector) != 3
        throw(ArgumentError("skew needs a 3-component vector"))
    end
    a1 = vector[1]
    a2 = vector[2]
    a3 = vector[3]
    return [0.0 -a3 a2;
            a3 0.0 -a1;
            -a2 a1 0.0]
end

"""
    Pose(rotation, translation_m)

자식 프레임의 자세를 부모 프레임 좌표로 나타낸다.
점 좌표는 x_parent = R x_child + p로 바뀐다.
R은 자식 축을 부모 좌표로 쓴 3×3 회전 행렬, p [m]는 자식 원점의 부모 좌표다.
"""
struct Pose
    rotation::Matrix{Float64}
    translation_m::Vector{Float64}

    function Pose(rotation::AbstractMatrix, translation_m::AbstractVector)
        if size(rotation) != (3, 3)
            throw(ArgumentError("rotation must be a 3×3 matrix"))
        end
        if length(translation_m) != 3
            throw(ArgumentError("translation must have 3 components"))
        end
        if !all(isfinite, rotation) || !all(isfinite, translation_m)
            throw(ArgumentError("pose coordinates must be finite"))
        end
        return new(Matrix{Float64}(rotation), Vector{Float64}(translation_m))
    end
end

"""
    identity_pose() -> Pose

회전과 이동이 없는 자세 (R = 1, p = 0)를 반환한다.
"""
function identity_pose()
    return Pose(Matrix{Float64}(I, 3, 3), zeros(3))
end

"""
    compose(parent_pose, child_pose) -> Pose

자세 두 개를 잇는다. A의 자세 P_A, A 안에서 B의 자세 P_B이면

    R = R_A R_B,  p = p_A + R_A p_B
"""
function compose(parent_pose::Pose, child_pose::Pose)
    rotation = parent_pose.rotation * child_pose.rotation
    translation_m = parent_pose.translation_m + parent_pose.rotation * child_pose.translation_m
    return Pose(rotation, translation_m)
end

"""
    inverse_pose(pose) -> Pose

자세의 역을 반환한다.

    R⁻¹ = Rᵀ,  p⁻¹ = −Rᵀ p
"""
function inverse_pose(pose::Pose)
    rotation_transpose = transpose(pose.rotation)
    return Pose(rotation_transpose, -rotation_transpose * pose.translation_m)
end

"""
    rotation_z(angle_rad) -> Matrix{Float64}

z축 둘레로 각 θ [rad] 회전하는 행렬을 반환한다.

    R_z(θ) = [cos θ −sin θ 0; sin θ cos θ 0; 0 0 1]
"""
function rotation_z(angle_rad::Real)
    if !isfinite(angle_rad)
        throw(ArgumentError("rotation angle must be finite"))
    end
    cosine = cos(angle_rad)
    sine = sin(angle_rad)
    return [cosine -sine 0.0;
            sine cosine 0.0;
            0.0 0.0 1.0]
end

"""
    axis_angle_rotation(axis, angle_rad) -> Matrix{Float64}

단위축 n 둘레로 각 θ [rad] 회전하는 행렬 (Rodrigues 공식)을 반환한다.
축은 길이 1로 맞춘다.

    R = 1 + sin θ ñ + (1 − cos θ) ñ²
"""
function axis_angle_rotation(axis::AbstractVector, angle_rad::Real)
    if !isfinite(angle_rad)
        throw(ArgumentError("rotation angle must be finite"))
    end
    axis_length = norm(axis)
    if !isfinite(axis_length) || axis_length <= 0
        throw(ArgumentError("rotation axis must not be zero"))
    end
    unit_axis_skew = skew(axis / axis_length)
    identity_matrix = Matrix{Float64}(I, 3, 3)
    return identity_matrix + sin(angle_rad) * unit_axis_skew +
        (1 - cos(angle_rad)) * unit_axis_skew * unit_axis_skew
end

"""
    quaternion_rotation(quaternion) -> Matrix{Float64}

사원수 Q = [w, x, y, z]의 회전 행렬을 반환한다. Q는 길이 1로 맞춘 뒤 쓴다.

    R = (w² − |r|²) 1 + 2 r rᵀ + 2 w r̃,  r = [x, y, z]
"""
function quaternion_rotation(quaternion::AbstractVector)
    if length(quaternion) != 4
        throw(ArgumentError("quaternion must have 4 components"))
    end
    quaternion_length = norm(quaternion)
    if !isfinite(quaternion_length) || quaternion_length <= 0
        throw(ArgumentError("quaternion must not be zero"))
    end
    scalar = quaternion[1] / quaternion_length
    vector_part = quaternion[2:4] / quaternion_length
    identity_matrix = Matrix{Float64}(I, 3, 3)
    return (scalar^2 - dot(vector_part, vector_part)) * identity_matrix +
        2 * vector_part * transpose(vector_part) + 2 * scalar * skew(vector_part)
end

"""
    quaternion_from_axis_angle(axis, angle_rad) -> Vector{Float64}

단위축 n 둘레 각 θ [rad] 회전의 사원수를 반환한다.

    Q = [cos(θ/2), sin(θ/2) n]
"""
function quaternion_from_axis_angle(axis::AbstractVector, angle_rad::Real)
    if !isfinite(angle_rad)
        throw(ArgumentError("rotation angle must be finite"))
    end
    axis_length = norm(axis)
    if !isfinite(axis_length) || axis_length <= 0
        throw(ArgumentError("rotation axis must not be zero"))
    end
    unit_axis = axis / axis_length
    return vcat(cos(angle_rad / 2), sin(angle_rad / 2) * unit_axis)
end

"""
    quaternion_product(left, right) -> Vector{Float64}

사원수 곱 Q₁ ⊗ Q₂를 반환한다. 회전으로는 Q₂를 먼저, Q₁을 나중에 적용한다.

    [w₁w₂ − r₁·r₂, w₁ r₂ + w₂ r₁ + r₁ × r₂]
"""
function quaternion_product(left::AbstractVector, right::AbstractVector)
    left_scalar = left[1]
    right_scalar = right[1]
    left_vector = left[2:4]
    right_vector = right[2:4]
    scalar = left_scalar * right_scalar - dot(left_vector, right_vector)
    vector_part = left_scalar * right_vector + right_scalar * left_vector + cross(left_vector, right_vector)
    return vcat(scalar, vector_part)
end

"""
    quaternion_rate(quaternion, body_rate_rad_s) -> Vector{Float64}

물체 좌표 각속도 ω [rad/s]에서 사원수의 시간 미분을 반환한다.

    dQ/dt = ½ Q ⊗ [0; ω]
"""
function quaternion_rate(quaternion::AbstractVector, body_rate_rad_s::AbstractVector)
    return 0.5 * quaternion_product(quaternion, vcat(0.0, body_rate_rad_s))
end

"""
    rotation_vector_quaternion(rotation_vector_rad) -> Vector{Float64}

회전 벡터 θ n [rad]의 사원수 exp(θ n / 2)를 반환한다. 영벡터는 [1, 0, 0, 0]이다.
"""
function rotation_vector_quaternion(rotation_vector_rad::AbstractVector)
    angle_rad = norm(rotation_vector_rad)
    if angle_rad == 0
        return [1.0, 0.0, 0.0, 0.0]
    end
    return quaternion_from_axis_angle(rotation_vector_rad, angle_rad)
end

"""
    motion_transform(pose) -> Matrix{Float64}

부모 좌표의 공간 운동 벡터를 자식 좌표로 바꾸는 6×6 행렬 ᶜX_p를 반환한다.
E = Rᵀ (부모 좌표에서 자식 좌표로), r = p (자식 원점의 부모 좌표)다.

    ᶜX_p = [E 0; −E r̃ E]
"""
function motion_transform(pose::Pose)
    rotation_to_child = transpose(pose.rotation)
    offset_skew = skew(pose.translation_m)
    transform = zeros(6, 6)
    transform[1:3, 1:3] = rotation_to_child
    transform[4:6, 1:3] = -rotation_to_child * offset_skew
    transform[4:6, 4:6] = rotation_to_child
    return transform
end

"""
    inverse_motion_transform(pose) -> Matrix{Float64}

자식 좌표의 공간 운동 벡터를 부모 좌표로 바꾸는 6×6 행렬 ᵖX_c를 반환한다.

    ᵖX_c = [R 0; p̃ R R]
"""
function inverse_motion_transform(pose::Pose)
    rotation = pose.rotation
    transform = zeros(6, 6)
    transform[1:3, 1:3] = rotation
    transform[4:6, 1:3] = skew(pose.translation_m) * rotation
    transform[4:6, 4:6] = rotation
    return transform
end

"""
    inverse_force_transform(pose) -> Matrix{Float64}

자식 좌표의 공간 힘 벡터를 부모 좌표로 바꾸는 6×6 행렬 ᵖX*_c를 반환한다.

    ᵖX*_c = (ᶜX_p)ᵀ = [R p̃ R; 0 R]
"""
function inverse_force_transform(pose::Pose)
    return transpose(motion_transform(pose))
end

"""
    motion_cross(motion) -> Matrix{Float64}

공간 운동 벡터 v = [ω; v_O]의 운동 외적 행렬 v×를 반환한다.

    v× = [ω̃ 0; ṽ_O ω̃]
"""
function motion_cross(motion::AbstractVector)
    angular_skew = skew(motion[1:3])
    linear_skew = skew(motion[4:6])
    operator = zeros(6, 6)
    operator[1:3, 1:3] = angular_skew
    operator[4:6, 1:3] = linear_skew
    operator[4:6, 4:6] = angular_skew
    return operator
end

"""
    force_cross(motion) -> Matrix{Float64}

공간 운동 벡터 v의 힘 외적 행렬 v×* = −(v×)ᵀ를 반환한다.
"""
function force_cross(motion::AbstractVector)
    return -transpose(motion_cross(motion))
end

"""
    spatial_inertia(mass_kg, center_of_mass_m, inertia_about_center_kg_m2) -> Matrix{Float64}

프레임 원점에 대한 공간 관성을 반환한다. c [m]는 질량 중심, I_c [kg·m²]는 질량 중심 관성이다.

    I = [I_c + m c̃ c̃ᵀ  m c̃; m c̃ᵀ  m 1]
"""
function spatial_inertia(mass_kg::Real, center_of_mass_m::AbstractVector,
        inertia_about_center_kg_m2::AbstractMatrix)
    center_skew = skew(center_of_mass_m)
    inertia = zeros(6, 6)
    inertia[1:3, 1:3] = inertia_about_center_kg_m2 + mass_kg * center_skew * transpose(center_skew)
    inertia[1:3, 4:6] = mass_kg * center_skew
    inertia[4:6, 1:3] = mass_kg * transpose(center_skew)
    inertia[4:6, 4:6] = mass_kg * Matrix{Float64}(I, 3, 3)
    return inertia
end
