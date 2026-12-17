# NuriMultibody의 공개 API와 주제별 구현 파일을 연결한다.
# 3D 강체 기구 (Simscape Multibody 첫 묶음)를 상대 좌표로 푼다.
module NuriMultibody

using LinearAlgebra

export Pose, identity_pose, compose, inverse_pose, skew, rotation_z, axis_angle_rotation,
       quaternion_rotation, quaternion_from_axis_angle, quaternion_product
export SolidGeometry, Brick, Cylinder, Sphere, Solid, custom_solid, volume_m3
export Joint, Revolute, Prismatic, Spherical
export FrameId, Mechanism, world_frame, rigid_transform!, weld!, add_solid!, add_joint!,
       revolute!, prismatic!, spherical!
export MultibodyModel, compile_model, assemble!, joint_position, joint_velocity
export mass_matrix, inverse_dynamics, bias_forces, joint_accelerations, state_derivative!,
       kinetic_energy_J, potential_energy_J, body_world_poses, constraint_residual

include("spatial.jl")
include("solids.jl")
include("joints.jl")
include("mechanism.jl")
include("model.jl")
include("dynamics.jl")
include("assembly.jl")

end
