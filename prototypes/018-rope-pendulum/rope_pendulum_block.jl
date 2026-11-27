# 시제품 018: ARGESIM C21 줄 진자를 NuriSystem 블록으로 만든다 (최대 상태 공간 방식).
# 상태 [φ, ω, x, ẋ, y, ẏ]. 흔들림 모드에서는 x, ẋ, y, ẏ의 미분이 0, 낙하 모드에서는 φ, ω의 미분이 0이다.
# 감시 함수: 1 F (줄 힘, 하강, 종료), 2 S (x² + y² − l², 상승, 종료), 3 꼭대기 φ̇ = 0 (양쪽),
#            4 가장 낮은 점 sin φ (양쪽, 반동이 있을 때만).
# 반동: 꼭대기 사건에서 |ψ| ≤ 반동 진폭이면 준비, 다음 가장 낮은 점(cos φ < 0)에서 ω ← γ ω (한 번).
module RopePendulumProto

using NuriSystem
import NuriSystem: n_inputs, n_outputs, n_states, initial_state, has_direct_feedthrough, n_events,
    event_directions, event_terminal, simulation_internal_state, outputs!, derivatives!,
    simulation_derivatives!, simulation_output!, event_values!, apply_event!, refresh_mode!,
    derivative_dependencies, output_dependencies, start_mode!

export RopePendulum

struct RopePendulum <: NuriSystem.Block
    mass_kg::Float64
    damping_kg_s::Float64
    length_m::Float64
    gravity_m_s2::Float64
    angle0_rad::Float64
    rate0_rad_s::Float64
    kick_factor::Float64
    kick_amplitude_rad::Float64
end

RopePendulum(; mass_kg=1.5, damping_kg_s=0.9, length_m=1.0, gravity_m_s2=9.81, angle0_rad=pi / 4,
    rate0_rad_s=15.0, kick_factor=1.0, kick_amplitude_rad=pi / 10) =
    RopePendulum(mass_kg, damping_kg_s, length_m, gravity_m_s2, angle0_rad, rate0_rad_s, kick_factor, kick_amplitude_rad)

mutable struct RopePendulumMode
    falling::Bool
    armed::Bool
    kicked::Bool
end

kicks(block::RopePendulum) = block.kick_factor != 1.0
n_inputs(::RopePendulum) = 0
n_outputs(::RopePendulum) = 8
n_states(::RopePendulum) = 6
function initial_state(block::RopePendulum)
    phi = block.angle0_rad
    omega = block.rate0_rad_s
    l = block.length_m
    return [phi, omega, l * sin(phi), l * omega * cos(phi), l * cos(phi), -l * omega * sin(phi)]
end
has_direct_feedthrough(::RopePendulum) = false
n_events(block::RopePendulum) = kicks(block) ? 4 : 3
event_directions(block::RopePendulum) = kicks(block) ? [-1, 1, 0, 0] : [-1, 1, 0]
event_terminal(block::RopePendulum) = kicks(block) ? [true, true, true, true] : [true, true, false]
simulation_internal_state(::RopePendulum) = RopePendulumMode(false, false, false)

wrap_angle(angle) = mod(angle, 2pi) > pi ? mod(angle, 2pi) - 2pi : mod(angle, 2pi)

function rope_force(block, x)
    return block.mass_kg * (block.length_m * x[2]^2 - block.gravity_m_s2 * cos(x[1]))
end

function pendulum_outputs!(y, block, x, falling)
    l = block.length_m
    if falling
        position_x = x[3]
        position_y = x[5]
        angle = atan(position_x, position_y)
        angle += 2pi * round((x[1] - angle) / 2pi)
        rate = (position_y * x[4] - position_x * x[6]) / (position_x^2 + position_y^2)
        y[6] = 0.0
        y[7] = position_x^2 + position_y^2 - l^2
        y[8] = 0.0
    else
        angle = x[1]
        rate = x[2]
        position_x = l * sin(angle)
        position_y = l * cos(angle)
        y[6] = rope_force(block, x)
        y[7] = 0.0
        y[8] = 1.0
    end
    y[1] = angle
    y[2] = rate
    y[3] = position_x
    y[4] = position_y
    y[5] = wrap_angle(angle - pi)
    return nothing
end

outputs!(y, block::RopePendulum, x, u, t) = pendulum_outputs!(y, block, x, false)
simulation_output!(y, block::RopePendulum, x, u, t, mode, workspace) = pendulum_outputs!(y, block, x, mode.falling)

function pendulum_derivatives!(dx, block, x, falling)
    rate_1_s = block.damping_kg_s / block.mass_kg
    if falling
        dx[1] = 0.0
        dx[2] = 0.0
        dx[3] = x[4]
        dx[4] = -rate_1_s * x[4]
        dx[5] = x[6]
        dx[6] = -block.gravity_m_s2 - rate_1_s * x[6]
    else
        dx[1] = x[2]
        dx[2] = block.gravity_m_s2 / block.length_m * sin(x[1]) - rate_1_s * x[2]
        dx[3] = 0.0
        dx[4] = 0.0
        dx[5] = 0.0
        dx[6] = 0.0
    end
    return nothing
end

derivatives!(dx, block::RopePendulum, x, u, t) = pendulum_derivatives!(dx, block, x, false)
simulation_derivatives!(dx, block::RopePendulum, x, u, t, mode::RopePendulumMode, workspace) =
    pendulum_derivatives!(dx, block, x, mode.falling)

function event_values!(g, block::RopePendulum, x, u, t, mode)
    l = block.length_m
    if mode.falling
        g[1] = 1.0
        g[2] = x[3]^2 + x[5]^2 - l^2
        g[3] = 1.0
        if kicks(block)
            g[4] = 1.0
        end
    else
        g[1] = rope_force(block, x)
        g[2] = -1.0
        g[3] = x[2]
        if kicks(block)
            g[4] = sin(x[1])
        end
    end
    return nothing
end

function apply_event!(x, block::RopePendulum, u, t, index, mode)
    l = block.length_m
    if index == 1
        phi = x[1]
        omega = x[2]
        x[3] = l * sin(phi)
        x[4] = l * omega * cos(phi)
        x[5] = l * cos(phi)
        x[6] = -l * omega * sin(phi)
        mode.falling = true
    elseif index == 2
        angle = atan(x[3], x[5])
        angle += 2pi * round((x[1] - angle) / 2pi)
        x[1] = angle
        x[2] = (x[5] * x[4] - x[3] * x[6]) / l^2
        mode.falling = false
    elseif index == 3
        if !mode.kicked && abs(wrap_angle(x[1] - pi)) <= block.kick_amplitude_rad
            mode.armed = true
        end
    elseif index == 4
        if mode.armed && !mode.kicked && cos(x[1]) < 0
            x[2] *= block.kick_factor
            mode.kicked = true
        end
    end
    return nothing
end

function start_mode!(mode, block::RopePendulum, x, u, t, x_probe, u_probe, t_probe)
    force = rope_force(block, x)
    if force == 0
        force = rope_force(block, x_probe)
    end
    mode.falling = force < 0
    return nothing
end

derivative_dependencies(::RopePendulum) = [[2], [1, 2], [4], [4], [6], [6]], [Int[], Int[], Int[], Int[], Int[], Int[]]
output_dependencies(::RopePendulum) = [[1, 3, 4, 5, 6] for i in 1:8], [Int[] for i in 1:8]

end
