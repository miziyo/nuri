# 프레임 블록 (World Frame, Rigid Transform, Weld, Solid, 관절)을 이어 기구를 만든다.
# 프레임은 물체 하나에 속하고, 관절은 새 물체를 만들거나 (나무) 고리를 닫는다 (잘린 관절).

"""
    FrameId

기구 안 프레임 포트의 번호다. 블록 함수가 돌려준 값을 다음 블록의 포트로 쓴다.
"""
struct FrameId
    index::Int
end

"""
    JointConnection

관절 블록 하나의 연결이다. `is_loop`가 참이면 고리를 닫는 잘린 관절이다.
"""
struct JointConnection
    joint::Joint
    base::FrameId
    follower::FrameId
    is_loop::Bool
end

"""
    Mechanism(; gravity_m_s2=[0.0, 0.0, -9.80665])

빈 기구를 만든다. World Frame과 Mechanism Configuration 블록을 함께 둔다.
중력 g [m/s²]는 World 좌표로 준다 (Simscape 기본값 [0, 0, −9.80665]).
프레임 1은 World 프레임이다 (`world_frame`).
"""
mutable struct Mechanism
    gravity_m_s2::Vector{Float64}
    frame_bodies::Vector{Int}
    frame_poses::Vector{Pose}
    frame_names::Vector{String}
    body_joints::Vector{Int}
    joints::Vector{JointConnection}
    solid_frames::Vector{FrameId}
    solids::Vector{Solid}
end

function Mechanism(; gravity_m_s2=[0.0, 0.0, -9.80665])
    if length(gravity_m_s2) != 3 || !all(isfinite, gravity_m_s2)
        throw(ArgumentError("gravity must have 3 finite components"))
    end
    return Mechanism(Vector{Float64}(gravity_m_s2), [0], [identity_pose()], ["world"], Int[],
        JointConnection[], FrameId[], Solid[])
end

"""
    world_frame(mechanism) -> FrameId

World Frame 블록의 포트 W를 반환한다. 물체 번호 0 (관성 기준)이다.
"""
function world_frame(::Mechanism)
    return FrameId(1)
end

function checked_frame(mechanism::Mechanism, frame::FrameId)
    if frame.index < 1 || frame.index > length(mechanism.frame_bodies)
        throw(ArgumentError("frame $(frame.index) does not exist in this mechanism"))
    end
    return frame
end

function add_frame!(mechanism::Mechanism, body::Int, pose::Pose, name)
    push!(mechanism.frame_bodies, body)
    push!(mechanism.frame_poses, pose)
    push!(mechanism.frame_names, String(name))
    return FrameId(length(mechanism.frame_bodies))
end

"""
    rigid_transform!(mechanism, base; rotation=I, translation_m=zeros(3), name="transform") -> FrameId

Rigid Transform 블록이다. 포트 B에 붙은 새 포트 F를 만든다. F는 B와 같은 물체에 속한다.
`rotation`은 F 축을 B 좌표로 쓴 회전 행렬, `translation_m` [m]는 F 원점의 B 좌표다.

    ᴮP_F = (R, p),  ᵇᵒᵈʸP_F = ᵇᵒᵈʸP_B ∘ ᴮP_F
"""
function rigid_transform!(mechanism::Mechanism, base::FrameId; rotation=Matrix{Float64}(I, 3, 3),
        translation_m=zeros(3), name="transform")
    checked_frame(mechanism, base)
    transform = Pose(rotation, translation_m)
    rotation_error = norm(transpose(transform.rotation) * transform.rotation - I)
    if rotation_error > 1e-9 || det(transform.rotation) <= 0
        throw(ArgumentError("rigid transform rotation must be a proper rotation matrix"))
    end
    body = mechanism.frame_bodies[base.index]
    pose = compose(mechanism.frame_poses[base.index], transform)
    return add_frame!(mechanism, body, pose, name)
end

"""
    weld!(mechanism, base; name="weld") -> FrameId

Weld 관절 블록이다. 자유도가 0이므로 항등 Rigid Transform과 같다.
"""
function weld!(mechanism::Mechanism, base::FrameId; name="weld")
    return rigid_transform!(mechanism, base; name=name)
end

"""
    add_solid!(mechanism, frame, solid) -> FrameId

Solid 블록의 기준 포트 R을 `frame`에 붙인다. 질량은 그 프레임의 물체에 더해진다.
"""
function add_solid!(mechanism::Mechanism, frame::FrameId, solid::Solid)
    checked_frame(mechanism, frame)
    if mechanism.frame_bodies[frame.index] == 0
        throw(ArgumentError("a solid attached to the world frame has no effect"))
    end
    push!(mechanism.solid_frames, frame)
    push!(mechanism.solids, solid)
    return frame
end

"""
    add_joint!(mechanism, joint, base; follower=nothing, name=joint.name) -> FrameId

관절 블록을 붙인다. `follower`가 없으면 새 물체를 만들고 그 물체의 기준 프레임 F를 반환한다 (나무 관절).
`follower`를 주면 이미 있는 두 프레임을 잇는 잘린 관절로 고리를 닫는다.
"""
function add_joint!(mechanism::Mechanism, joint::Joint, base::FrameId; follower=nothing)
    checked_frame(mechanism, base)
    if follower === nothing
        push!(mechanism.body_joints, length(mechanism.joints) + 1)
        body = length(mechanism.body_joints)
        follower_frame = add_frame!(mechanism, body, identity_pose(), joint.name)
        push!(mechanism.joints, JointConnection(joint, base, follower_frame, false))
        return follower_frame
    end
    checked_frame(mechanism, follower)
    if mechanism.frame_bodies[follower.index] == mechanism.frame_bodies[base.index]
        throw(ArgumentError("a loop-closing joint must connect two different bodies"))
    end
    if joint.actuated
        throw(ArgumentError("a loop-closing (cut) joint cannot be actuated in the first bundle"))
    end
    push!(mechanism.joints, JointConnection(joint, base, follower, true))
    return follower
end

"""
    revolute!(mechanism, base; follower=nothing, kwargs...) -> FrameId

Revolute 블록을 붙인다. 키워드는 `Revolute`와 같다.
"""
function revolute!(mechanism::Mechanism, base::FrameId; follower=nothing, kwargs...)
    return add_joint!(mechanism, Revolute(; kwargs...), base; follower=follower)
end

"""
    prismatic!(mechanism, base; follower=nothing, kwargs...) -> FrameId

Prismatic 블록을 붙인다. 키워드는 `Prismatic`과 같다.
"""
function prismatic!(mechanism::Mechanism, base::FrameId; follower=nothing, kwargs...)
    return add_joint!(mechanism, Prismatic(; kwargs...), base; follower=follower)
end

"""
    spherical!(mechanism, base; follower=nothing, kwargs...) -> FrameId

Spherical 블록을 붙인다. 키워드는 `Spherical`과 같다.
"""
function spherical!(mechanism::Mechanism, base::FrameId; follower=nothing, kwargs...)
    return add_joint!(mechanism, Spherical(; kwargs...), base; follower=follower)
end
