# 기구 전체를 NuriSystem 신호 블록 하나로 감싼다.
# 입력은 구동 관절의 토크·힘, 출력은 관절 센서 (위치, 속도)와 구속 잔차다.

import NuriSystem

"""
    MultibodyMechanism(mechanism; stabilization_rate_1_s=20.0)

기구를 컴파일하고 처음 조립한 신호 블록이다.

    dx/dt = [dq/dt(q, v); v̇(q, v, u)],  y = [q; v; max |φ|]

- 상태 x = [q; v]: 나무 관절 순서대로 관절 위치 변수와 속도 변수 (회전 [rad], [rad/s], 직선 [m], [m/s],
  구면 사원수와 F 좌표 각속도 [rad/s]).
- 입력 u: 구동 관절 (`torque_input`, `force_input`)의 토크 [N·m] 또는 힘 [N], 관절 순서대로.
- 출력 y: 상태 전체 (관절 위치·속도 센서)와 마지막에 잘린 관절 위치 오차 max |φ| [m 또는 무차원].
출력은 상태만으로 정해진다 (직접 통과 없음).
"""
struct MultibodyMechanism <: NuriSystem.Block
    model::MultibodyModel
    state0::Vector{Float64}
end

function MultibodyMechanism(mechanism::Mechanism; stabilization_rate_1_s=20.0)
    model = compile_model(mechanism; stabilization_rate_1_s=stabilization_rate_1_s)
    state0 = assemble!(model)
    return MultibodyMechanism(model, state0)
end

function NuriSystem.n_inputs(block::MultibodyMechanism)
    return block.model.n_inputs
end

function NuriSystem.n_outputs(block::MultibodyMechanism)
    return block.model.n_positions + block.model.n_velocities + 1
end

function NuriSystem.n_states(block::MultibodyMechanism)
    return block.model.n_positions + block.model.n_velocities
end

function NuriSystem.initial_state(block::MultibodyMechanism)
    return copy(block.state0)
end

function NuriSystem.has_direct_feedthrough(::MultibodyMechanism)
    return false
end

function NuriSystem.derivatives!(dx, block::MultibodyMechanism, x, u, t)
    state_derivative!(dx, block.model, x, u)
    return nothing
end

function NuriSystem.outputs!(y, block::MultibodyMechanism, x, u, t)
    state_count = length(x)
    y[1:state_count] = x
    y[state_count + 1] = constraint_residual(block.model, x)
    return nothing
end

"""
    output_names(block) -> Vector{String}

출력 포트 이름을 순서대로 반환한다. 예: `A.q`, `ball.Q1`…`ball.Q4`, `ball.w1`…, `constraint_residual`.
"""
function output_names(block::MultibodyMechanism)
    model = block.model
    position_names = String[]
    velocity_names = String[]
    for joint in model.joints
        if joint isa Spherical
            append!(position_names, ["$(joint.name).Q$(index)" for index in 1:4])
            append!(velocity_names, ["$(joint.name).w$(index)" for index in 1:3])
        elseif joint isa Prismatic
            push!(position_names, "$(joint.name).p")
            push!(velocity_names, "$(joint.name).v")
        else
            push!(position_names, "$(joint.name).q")
            push!(velocity_names, "$(joint.name).w")
        end
    end
    return vcat(position_names, velocity_names, "constraint_residual")
end
