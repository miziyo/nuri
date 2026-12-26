# 시간에 따라 변하는 유량의 유입 속도 모양. 앞에 같은 단면의 긴 관이 이어졌다고 본다.

# 유입 속도의 모양: 고른 속도, 발달한 속도 (유량이 변하면 모양도 변함), 유량이 변해도 모양이 그대로인 발달한 속도
const DEVELOPED_PROFILES = (:developed, :steady_developed)
const INFLOW_PROFILES = (:uniform, DEVELOPED_PROFILES...)

"""
    ChangingProfile(shape, stiffness, areas, mean_flow, nu)

포트 단면의 속도 w (안으로 들어오는 쪽이 양수, m/s)를 풀이와 함께 전진시킨다:

    ∂w/∂t = G(t) + ν ∇²w,  벽에서 w = 0,  ∫w dA = Q(t)

G (m/s²)는 유량을 맞추는 압력 기울기다. 유량이 빨리 변하면 모양은 포물선보다 평평해지고, 가운데가 벽 옆보다 늦게 따라온다
(둥근 관에서는 Womersley의 해). `stiffness`는 −∇² (1/m²)이고 벽 마찰은 풀이와 같은 계수다. `shape`는 유량이 1일 때 멈춘 모양이다.
"""
mutable struct ChangingProfile
    shape::Vector{Float64}
    stiffness::SparseMatrixCSC{Float64, Int}
    areas::Vector{Float64}
    mean_flow::Float64
    nu::Float64
    time::Float64
    speeds::Vector{Float64}
end

function ChangingProfile(shape, stiffness, areas, mean_flow::Real, nu::Real, first_factor::Real)
    unit_shape = shape ./ sum(shape .* areas)
    return ChangingProfile(unit_shape, stiffness, areas, Float64(mean_flow), Float64(nu), 0.0, first_factor * mean_flow .* unit_shape)
end

"""
    restart!(profile, factor) -> profile

시각 0의 유량으로 오래 흐른 모양에서 다시 시작한다.
"""
function restart!(profile::ChangingProfile, factor::Real)
    profile.time = 0.0
    profile.speeds .= factor * profile.mean_flow .* profile.shape
    return profile
end

# 2차 정확도이고 큰 확산에서도 흔들리지 않는 두 단계 음해법 (SDIRK2)의 계수
const PROFILE_STAGE = 1 - 1 / sqrt(2)

"""
    advance!(profile, time_factor, time) -> 속도의 목록

시각 `time`까지 전진한다. 이미 그 시각이면 가진 값을 준다. 앞의 시각이면 처음부터 다시 시작한다.
"""
function advance!(profile::ChangingProfile, time_factor, time::Real)
    if time < profile.time
        restart!(profile, time_factor(0.0))
    end
    dt = time - profile.time
    if dt <= 0
        return profile.speeds
    end
    step = PROFILE_STAGE * dt
    matrix = lu(sparse(1.0I, size(profile.stiffness)...) + step * profile.nu * profile.stiffness)
    pushed = matrix \ ones(length(profile.speeds))
    # 유량이 `wanted`가 되게 압력 기울기를 더한 단계의 답
    function stage(start, wanted)
        free = matrix \ start
        return free .+ (wanted - sum(profile.areas .* free)) / sum(profile.areas .* pushed) .* pushed
    end
    first_stage = stage(profile.speeds, profile.mean_flow * time_factor(profile.time + step))
    slope = (first_stage .- profile.speeds) ./ step
    profile.speeds = stage(profile.speeds .+ (1 - PROFILE_STAGE) * dt .* slope, profile.mean_flow * time_factor(time))
    profile.time = time
    return profile.speeds
end

# 유량이 변하는 발달한 유입의 모양. 모양이 그대로인 포트는 `nothing`이다. `stiffness`의 단위는 1/m²다.
function changing_profile(port, shape, stiffness, areas, nu::Real)
    if port.profile != :developed || is_steady_signal(port.time_factor)
        return nothing
    end
    return ChangingProfile(shape, stiffness, areas, port.velocity * port.area_m2, nu, port.time_factor(0.0))
end

# 시각 `time`의 유입 속도 (축의 양의 방향이 양수). 유량을 붙들어 두고 정상 흐름을 찾는 동안에는 멈춘 모양을 쓴다.
function inflow_velocities(opening, time::Real)
    port, profile = opening.port, opening.changing_profile
    if profile === nothing || is_steady_signal(port.time_factor)
        return port.time_factor(time) .* opening.velocities
    end
    return -port.side .* advance!(profile, port.time_factor, time)
end
