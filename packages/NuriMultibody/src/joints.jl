# 관절 블록 (Revolute, Prismatic, Spherical)의 운동학을 정의한다.
# 관절은 기준 프레임 B에 대한 종동 프레임 F의 상대 운동을 정한다 (Simscape 규약).

"""
    Joint

관절의 추상 타입이다. 관절마다 위치 변수 수 n_q, 속도 변수 수 n_v,
관절 자세 ᴮP_F(q), 운동 부분공간 S (F 좌표, 6×n_v)를 정의한다.
"""
abstract type Joint end

"""
    Revolute(; name="revolute", angle0_rad=0.0, rate0_rad_s=0.0, priority=:high, torque_input=false)

F가 B의 z축 둘레로 도는 회전 관절이다. 상태: 각 q [rad], 각속도 w [rad/s].
`priority`는 처음값 우선순위 (`:high` 고정, `:low` 조립 때 바꿀 수 있음)다.
`torque_input=true`이면 z축 토크 [N·m]를 입력 신호로 받는다.

    ᴮR_F = R_z(q),  ᴮp_F = 0,  S = [0 0 1 0 0 0]ᵀ
"""
struct Revolute <: Joint
    name::String
    position0::Vector{Float64}
    velocity0::Vector{Float64}
    priority::Symbol
    actuated::Bool
end

function Revolute(; name="revolute", angle0_rad=0.0, rate0_rad_s=0.0, priority=:high, torque_input=false)
    checked_priority(priority)
    if !isfinite(angle0_rad) || !isfinite(rate0_rad_s)
        throw(ArgumentError("joint initial conditions must be finite"))
    end
    return Revolute(String(name), [Float64(angle0_rad)], [Float64(rate0_rad_s)], priority, torque_input)
end

"""
    Prismatic(; name="prismatic", position0_m=0.0, velocity0_m_s=0.0, priority=:high, force_input=false)

F가 B의 z축을 따라 움직이는 직선 관절이다. 상태: 위치 p [m], 속도 v [m/s].
`force_input=true`이면 z축 힘 [N]을 입력 신호로 받는다.

    ᴮR_F = 1,  ᴮp_F = [0, 0, p],  S = [0 0 0 0 0 1]ᵀ
"""
struct Prismatic <: Joint
    name::String
    position0::Vector{Float64}
    velocity0::Vector{Float64}
    priority::Symbol
    actuated::Bool
end

function Prismatic(; name="prismatic", position0_m=0.0, velocity0_m_s=0.0, priority=:high, force_input=false)
    checked_priority(priority)
    if !isfinite(position0_m) || !isfinite(velocity0_m_s)
        throw(ArgumentError("joint initial conditions must be finite"))
    end
    return Prismatic(String(name), [Float64(position0_m)], [Float64(velocity0_m_s)], priority, force_input)
end

"""
    Spherical(; name="spherical", quaternion0=[1.0, 0.0, 0.0, 0.0], rate0_rad_s=zeros(3), priority=:high)

F가 B에 대해 원점을 공유하며 자유롭게 도는 구면 관절이다.
상태: 사원수 Q = [w, x, y, z] (4개), F 좌표 각속도 ω [rad/s] (3개).
첫 묶음에서는 구동 입력이 없다.

    ᴮR_F = R(Q),  ᴮp_F = 0,  S = [1₃; 0₃],  dQ/dt = ½ Q ⊗ [0; ω]
"""
struct Spherical <: Joint
    name::String
    position0::Vector{Float64}
    velocity0::Vector{Float64}
    priority::Symbol
    actuated::Bool
end

function Spherical(; name="spherical", quaternion0=[1.0, 0.0, 0.0, 0.0], rate0_rad_s=zeros(3), priority=:high)
    checked_priority(priority)
    if length(quaternion0) != 4
        throw(ArgumentError("spherical joint quaternion must have 4 components"))
    end
    if length(rate0_rad_s) != 3
        throw(ArgumentError("spherical joint rate must have 3 components"))
    end
    quaternion_length = norm(quaternion0)
    if !all(isfinite, rate0_rad_s)
        throw(ArgumentError("spherical joint rate must be finite"))
    end
    if !isfinite(quaternion_length) || quaternion_length <= 0
        throw(ArgumentError("spherical joint quaternion must not be zero"))
    end
    unit_quaternion = Vector{Float64}(quaternion0) / quaternion_length
    return Spherical(String(name), unit_quaternion, Vector{Float64}(rate0_rad_s), priority, false)
end

function checked_priority(priority)
    if priority != :high && priority != :low
        throw(ArgumentError("priority must be :high or :low"))
    end
    return priority
end

"""
    n_positions(joint) -> Int

관절 위치 변수 수 n_q를 반환한다 (회전·직선 1, 구면 4).
"""
n_positions(::Revolute) = 1
n_positions(::Prismatic) = 1
n_positions(::Spherical) = 4

"""
    n_velocities(joint) -> Int

관절 속도 변수 수 n_v (자유도)를 반환한다 (회전·직선 1, 구면 3).
"""
n_velocities(::Revolute) = 1
n_velocities(::Prismatic) = 1
n_velocities(::Spherical) = 3

"""
    n_actuator_inputs(joint) -> Int

관절의 구동 입력 신호 수를 반환한다. 구동하면 자유도 수, 아니면 0이다.
"""
function n_actuator_inputs(joint::Joint)
    if joint.actuated
        return n_velocities(joint)
    end
    return 0
end

"""
    joint_pose(joint, position) -> Pose

관절 위치 q에서 B에 대한 F의 자세 ᴮP_F(q)를 반환한다.
"""
function joint_pose(::Revolute, position::AbstractVector)
    return Pose(rotation_z(position[1]), zeros(3))
end

function joint_pose(::Prismatic, position::AbstractVector)
    return Pose(Matrix{Float64}(I, 3, 3), [0.0, 0.0, position[1]])
end

function joint_pose(::Spherical, position::AbstractVector)
    return Pose(quaternion_rotation(position), zeros(3))
end

"""
    motion_subspace(joint) -> Matrix{Float64}

F 좌표로 쓴 운동 부분공간 S (6×n_v)를 반환한다. 관절 상대 속도는 S v_J다.
첫 묶음의 관절은 S가 상수다.
"""
function motion_subspace(::Revolute)
    return reshape([0.0, 0.0, 1.0, 0.0, 0.0, 0.0], 6, 1)
end

function motion_subspace(::Prismatic)
    return reshape([0.0, 0.0, 0.0, 0.0, 0.0, 1.0], 6, 1)
end

function motion_subspace(::Spherical)
    return vcat(Matrix{Float64}(I, 3, 3), zeros(3, 3))
end

"""
    constraint_wrench_basis(joint) -> Matrix{Float64}

관절이 막는 방향의 기저 W (6×(6 − n_v))를 반환한다. Wᵀ S = 0이다.
잘린 관절의 속도 구속은 Wᵀ v_rel = 0이다. 첫 묶음의 관절은 좌표축 방향만 쓴다.
"""
function constraint_wrench_basis(joint::Joint)
    subspace = motion_subspace(joint)
    free_directions = [findfirst(!iszero, subspace[:, column]) for column in 1:size(subspace, 2)]
    blocked_directions = [direction for direction in 1:6 if direction ∉ free_directions]
    basis = zeros(6, length(blocked_directions))
    for (column, direction) in enumerate(blocked_directions)
        basis[direction, column] = 1.0
    end
    return basis
end

"""
    position_rate(joint, position, velocity) -> Vector{Float64}

관절 속도 v_J에서 위치 변수의 시간 미분 dq/dt를 반환한다.

    회전·직선: dq/dt = v,  구면: dQ/dt = ½ Q ⊗ [0; ω]
"""
function position_rate(::Revolute, position::AbstractVector, velocity::AbstractVector)
    return [velocity[1]]
end

function position_rate(::Prismatic, position::AbstractVector, velocity::AbstractVector)
    return [velocity[1]]
end

function position_rate(::Spherical, position::AbstractVector, velocity::AbstractVector)
    return quaternion_rate(position, velocity)
end

"""
    increment_position(joint, position, step) -> Vector{Float64}

속도 공간의 작은 변위 δ (n_v개)만큼 관절 위치를 옮긴다. 조립 뉴턴 반복에서 쓴다.

    회전·직선: q + δ,  구면: Q ⊗ exp(δ/2)를 길이 1로
"""
function increment_position(::Revolute, position::AbstractVector, step::AbstractVector)
    return position + step
end

function increment_position(::Prismatic, position::AbstractVector, step::AbstractVector)
    return position + step
end

function increment_position(::Spherical, position::AbstractVector, step::AbstractVector)
    moved = quaternion_product(position, rotation_vector_quaternion(step))
    return moved / norm(moved)
end

"""
    loop_position_error(joint, relative_pose) -> Vector{Float64}

잘린 관절의 위치 구속 φ를 반환한다. 행 순서는 `constraint_wrench_basis`와 같다.
ᴮP_F = (R, p)는 기준 프레임에 대한 종동 프레임의 자세다.
작은 오차에서 dφ/dt ≈ Wᵀ v_rel이 되도록 고른다.

    회전 (z축): [−R₂₃, R₁₃, p₁, p₂, p₃]  (z_F와 z_B의 어긋남, 원점 어긋남)
    직선 (z축): [vee(R − Rᵀ)/2; p₁; p₂]
    구면: p
"""
function loop_position_error(::Revolute, relative_pose::Pose)
    rotation = relative_pose.rotation
    translation_m = relative_pose.translation_m
    return [-rotation[2, 3], rotation[1, 3], translation_m[1], translation_m[2], translation_m[3]]
end

function loop_position_error(::Prismatic, relative_pose::Pose)
    rotation = relative_pose.rotation
    translation_m = relative_pose.translation_m
    rotation_error = 0.5 * [rotation[3, 2] - rotation[2, 3],
                            rotation[1, 3] - rotation[3, 1],
                            rotation[2, 1] - rotation[1, 2]]
    return vcat(rotation_error, translation_m[1], translation_m[2])
end

function loop_position_error(::Spherical, relative_pose::Pose)
    return copy(relative_pose.translation_m)
end
