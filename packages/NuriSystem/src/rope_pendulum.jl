# 줄이 팽팽한 흔들림과 줄이 느슨한 낙하를 고정된 상태 공간에서 계산한다.

"""
    RopePendulum(; mass_kg=1.5, damping_kg_s=0.9, length_m=1.0, gravity_m_s2=9.81,
        angle0_rad=π/4, rate0_rad_s=15.0, kick_factor=1.0, kick_amplitude_rad=π/10)

위쪽 수직에서 각도 φ [rad]를 잰다. 상태는 [φ, ω, x, ẋ, y, ẏ]이며 y는 위쪽이다.
흔들림에서는 φ̇ = ω, ω̇ = (g/l) sin φ − (k/m) ω이고 직교 상태의 미분은 0이다.
낙하에서는 φ와 ω를 고정하고 ẍ = −(k/m) ẋ, ÿ = −g − (k/m) ẏ를 따른다.
m, k, l, g의 단위는 각각 [kg], [kg/s], [m], [m/s²]다.

1. 줄 힘 F = m(lω² − g cos φ) [N]의 하강 교차에서 낙하를 시작한다.
   (x, y) ← (l sin φ, l cos φ), (ẋ, ẏ) ← (lω cos φ, −lω sin φ)로 바꾼다.
2. 느슨함 S = x² + y² − l² [m²]의 상승 교차에서 흔들림으로 돌아간다.
   φ ← atan(x, y)를 직전 흔들림 각에 가장 가깝게 펼치고 ω ← (yẋ − xẏ)/l²로 맞춘다.
3. 흔들림 중 ω = 0의 양쪽 교차를 기록한다. 반동을 쓰는 경우 이 사건은 종료 사건이며
   |ψ| ≤ kick_amplitude_rad에서 반동을 준비한다.
4. 반동을 쓰는 경우 sin φ = 0의 양쪽 교차가 종료 사건이다.
   준비한 뒤 cos φ < 0인 첫 교차에서 한 번만 ω ← kick_factor × ω를 적용한다.

입력은 없다. 출력은 φ [rad], φ̇ [rad/s], x [m], y [m], ψ [rad], F [N],
S [m²], 모드 [무차원, 흔들림 1·낙하 0] 순서다. ψ는 φ − π를 [−π, π]로 줄인 값이다.
낙하 중 φ는 직교 위치에서 구해 펼치고, φ̇ = (yẋ − xẏ)/(x² + y²), F = 0이다.
흔들림 중 위치는 φ에서 구하고 S = 0으로 둔다.
Euler(1차)는 낙하 직후 S 사건을 잘못 검출할 수 있다.
"""
struct RopePendulum <: Block
    mass_kg::Float64
    damping_kg_s::Float64
    length_m::Float64
    gravity_m_s2::Float64
    angle0_rad::Float64
    rate0_rad_s::Float64
    kick_factor::Float64
    kick_amplitude_rad::Float64

    function RopePendulum(; mass_kg=1.5, damping_kg_s=0.9, length_m=1.0, gravity_m_s2=9.81,
            angle0_rad=π/4, rate0_rad_s=15.0, kick_factor=1.0, kick_amplitude_rad=π/10)
        mass_kg = Float64(mass_kg)
        damping_kg_s = Float64(damping_kg_s)
        length_m = Float64(length_m)
        gravity_m_s2 = Float64(gravity_m_s2)
        angle0_rad = Float64(angle0_rad)
        rate0_rad_s = Float64(rate0_rad_s)
        kick_factor = Float64(kick_factor)
        kick_amplitude_rad = Float64(kick_amplitude_rad)
        if !all(isfinite, (mass_kg, damping_kg_s, length_m, gravity_m_s2,
                angle0_rad, rate0_rad_s, kick_factor, kick_amplitude_rad))
            throw(ArgumentError("rope pendulum needs finite parameters"))
        end
        if mass_kg <= 0
            throw(ArgumentError("rope pendulum mass must be positive"))
        end
        if length_m <= 0
            throw(ArgumentError("rope pendulum length must be positive"))
        end
        if damping_kg_s < 0
            throw(ArgumentError("rope pendulum damping must be nonnegative"))
        end
        if gravity_m_s2 < 0
            throw(ArgumentError("rope pendulum gravity must be nonnegative"))
        end
        if kick_amplitude_rad <= 0
            throw(ArgumentError("rope pendulum kick amplitude must be positive"))
        end
        return new(mass_kg, damping_kg_s, length_m, gravity_m_s2,
            angle0_rad, rate0_rad_s, kick_factor, kick_amplitude_rad)
    end
end

mutable struct RopePendulumMode
    falling::Bool
    armed::Bool
    kicked::Bool
end

n_inputs(::RopePendulum) = 0
n_outputs(::RopePendulum) = 8
n_states(::RopePendulum) = 6
has_direct_feedthrough(::RopePendulum) = false
simulation_internal_state(::RopePendulum) = RopePendulumMode(false, false, false)

pendulum_has_kick(block::RopePendulum) = block.kick_factor != 1.0
n_events(block::RopePendulum) = pendulum_has_kick(block) ? 4 : 3
event_directions(block::RopePendulum) = pendulum_has_kick(block) ? [-1, 1, 0, 0] : [-1, 1, 0]
event_terminal(block::RopePendulum) = pendulum_has_kick(block) ? [true, true, true, true] : [true, true, false]

function pendulum_cartesian_state(length_m, angle_rad, rate_rad_s)
    sine = sin(angle_rad)
    cosine = cos(angle_rad)
    return length_m * sine, length_m * rate_rad_s * cosine,
        length_m * cosine, -length_m * rate_rad_s * sine
end

function initial_state(block::RopePendulum)
    angle_rad = block.angle0_rad
    rate_rad_s = block.rate0_rad_s
    return [angle_rad, rate_rad_s, pendulum_cartesian_state(block.length_m, angle_rad, rate_rad_s)...]
end

function pendulum_rope_force_N(block, x)
    return block.mass_kg * (block.length_m * x[2]^2 - block.gravity_m_s2 * cos(x[1]))
end

function pendulum_bottom_angle_rad(angle_rad)
    shifted_rad = mod(angle_rad - π, 2π)
    if shifted_rad > π
        shifted_rad -= 2π
    end
    return shifted_rad
end

function pendulum_unwrapped_angle_rad(x)
    angle_rad = atan(x[3], x[5])
    # 낙하가 시작된 각도 x[1]과 가장 가까운 회전수를 고른다.
    return angle_rad + 2π * round((x[1] - angle_rad) / 2π)
end

function pendulum_angular_momentum_per_mass_m2_s(x)
    return x[5] * x[4] - x[3] * x[6]
end

function pendulum_radius_squared_m2(x)
    return x[3]^2 + x[5]^2
end

function pendulum_outputs!(y, block, x, falling)
    if falling
        radius_squared_m2 = pendulum_radius_squared_m2(x)
        y[1] = pendulum_unwrapped_angle_rad(x)
        y[2] = pendulum_angular_momentum_per_mass_m2_s(x) / radius_squared_m2
        y[3] = x[3]
        y[4] = x[5]
        y[6] = 0.0
        y[7] = radius_squared_m2 - block.length_m^2
        y[8] = 0.0
    else
        y[1] = x[1]
        y[2] = x[2]
        y[3] = block.length_m * sin(x[1])
        y[4] = block.length_m * cos(x[1])
        y[6] = pendulum_rope_force_N(block, x)
        y[7] = 0.0
        y[8] = 1.0
    end
    y[5] = pendulum_bottom_angle_rad(y[1])
    return nothing
end

outputs!(y, block::RopePendulum, x, u, t) = pendulum_outputs!(y, block, x, false)

function simulation_output!(y, block::RopePendulum, x, u, t, mode::RopePendulumMode, workspace)
    return pendulum_outputs!(y, block, x, mode.falling)
end

function derivatives!(dx, block::RopePendulum, x, u, t)
    damping_rate_1_s = block.damping_kg_s / block.mass_kg
    dx[1] = x[2]
    dx[2] = block.gravity_m_s2 / block.length_m * sin(x[1]) - damping_rate_1_s * x[2]
    dx[3] = 0.0
    dx[4] = 0.0
    dx[5] = 0.0
    dx[6] = 0.0
    return nothing
end

function simulation_derivatives!(dx, block::RopePendulum, x, u, t, mode::RopePendulumMode, workspace)
    # 걸음 안에서는 모드를 고정해 우변의 불연속을 사건에서만 처리한다.
    if !mode.falling
        return derivatives!(dx, block, x, u, t)
    end
    damping_rate_1_s = block.damping_kg_s / block.mass_kg
    dx[1] = 0.0
    dx[2] = 0.0
    dx[3] = x[4]
    dx[4] = -damping_rate_1_s * x[4]
    dx[5] = x[6]
    dx[6] = -block.gravity_m_s2 - damping_rate_1_s * x[6]
    return nothing
end

function event_values!(guards, block::RopePendulum, x, u, t, mode::RopePendulumMode)
    # 비활성 감시 함수에는 0을 지나지 않는 상수를 쓴다.
    if mode.falling
        guards[1] = 1.0
        guards[2] = pendulum_radius_squared_m2(x) - block.length_m^2
        guards[3] = 1.0
        if pendulum_has_kick(block)
            guards[4] = 1.0
        end
    else
        guards[1] = pendulum_rope_force_N(block, x)
        guards[2] = -1.0
        guards[3] = x[2]
        if pendulum_has_kick(block)
            guards[4] = sin(x[1])
        end
    end
    return nothing
end

function apply_event!(x, block::RopePendulum, u, t, index, mode::RopePendulumMode)
    if index == 1
        # 위치와 접선 속도를 직교 상태로 옮긴다.
        x[3], x[4], x[5], x[6] = pendulum_cartesian_state(block.length_m, x[1], x[2])
        mode.falling = true
    elseif index == 2
        # 줄이 팽팽해지면 반지름 방향 속도를 버린다.
        x[1] = pendulum_unwrapped_angle_rad(x)
        x[2] = pendulum_angular_momentum_per_mass_m2_s(x) / block.length_m^2
        mode.falling = false
    elseif index == 3
        if !mode.kicked && abs(pendulum_bottom_angle_rad(x[1])) <= block.kick_amplitude_rad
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

function start_mode!(mode::RopePendulumMode, block::RopePendulum, x, u, t, x_probe, u_probe, t_probe)
    force_N = pendulum_rope_force_N(block, x)
    if force_N == 0
        force_N = pendulum_rope_force_N(block, x_probe)
    end
    mode.falling = force_N < 0
    return nothing
end

function derivative_dependencies(::RopePendulum)
    return [[2], [1, 2], [4], [4], [6], [6]], [Int[] for i in 1:6]
end

function output_dependencies(::RopePendulum)
    return [collect(1:6) for i in 1:8], [Int[] for i in 1:8]
end
