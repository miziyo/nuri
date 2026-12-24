# 움직이는 강체: 정해진 운동 (병진 진동, 등속 병진, 등속 회전)을 하는 몸.
# 몸의 운동은 시간의 함수로 주어진다 (유체가 몸을 밀지 않는다, 일방 연성).

"""
    RigidMotion(; center, velocity=(0,0,0), amplitude=(0,0,0), frequency_hz=0, angular_velocity=(0,0,0))

정해진 강체 운동. 기준점 c₀ (m, 회전 중심이자 처음 위치)의 변위와 회전으로 정한다.

    s(t) = U₀ t + A sin(2π f t)                  (변위, m)
    ṡ(t) = U₀ + 2π f A cos(2π f t)               (속도, m/s)
    s̈(t) = −(2π f)² A sin(2π f t)                (가속도, m/s²)
    R(t) = 축 Ω̂, 각도 |Ω| t의 회전 (Rodrigues)
    V(x, t) = ṡ(t) + Ω × (x − c₀ − s(t))         (몸 위 점 x의 속도)

`velocity` U₀ (m/s), `amplitude` A (m), `frequency_hz` f (Hz), `angular_velocity` Ω (rad/s).
c₀는 몸의 도심에 두어야 몸 운동량 변화가 ρ V_b s̈가 된다 (검사 체적 힘에서 쓴다).
"""
struct RigidMotion
    center::NTuple{3, Float64}
    velocity::NTuple{3, Float64}
    amplitude::NTuple{3, Float64}
    frequency_hz::Float64
    angular_velocity::NTuple{3, Float64}
end

function RigidMotion(; center, velocity=(0.0, 0.0, 0.0), amplitude=(0.0, 0.0, 0.0), frequency_hz::Real=0.0,
                     angular_velocity=(0.0, 0.0, 0.0))
    if frequency_hz < 0
        throw(ArgumentError("motion frequency must not be negative, got $(frequency_hz)"))
    end
    has_amplitude = any(a -> a != 0, amplitude)
    if has_amplitude && frequency_hz == 0
        throw(ArgumentError("an oscillation amplitude needs a positive frequency_hz"))
    end
    as_tuple(v) = (Float64(v[1]), Float64(v[2]), Float64(v[3]))
    return RigidMotion(as_tuple(center), as_tuple(velocity), as_tuple(amplitude), Float64(frequency_hz),
                       as_tuple(angular_velocity))
end

is_turning(::Nothing) = false
is_turning(motion::RigidMotion) = any(rate -> rate != 0, motion.angular_velocity)

"""
    body_displacement(motion, t) -> NTuple{3, Float64}

기준점 변위 s(t) = U₀ t + A sin(2π f t) (m).
"""
function body_displacement(motion::RigidMotion, t::Real)
    phase = 2 * pi * motion.frequency_hz * t
    return ntuple(a -> motion.velocity[a] * t + motion.amplitude[a] * sin(phase), 3)
end

"""
    body_translation_velocity(motion, t) -> NTuple{3, Float64}

기준점 속도 ṡ(t) = U₀ + 2π f A cos(2π f t) (m/s).
"""
function body_translation_velocity(motion::RigidMotion, t::Real)
    omega = 2 * pi * motion.frequency_hz
    return ntuple(a -> motion.velocity[a] + omega * motion.amplitude[a] * cos(omega * t), 3)
end

"""
    body_acceleration(motion, t) -> NTuple{3, Float64}

기준점 가속도 s̈(t) = −(2π f)² A sin(2π f t) (m/s²).
"""
function body_acceleration(motion::RigidMotion, t::Real)
    omega = 2 * pi * motion.frequency_hz
    return ntuple(a -> -omega^2 * motion.amplitude[a] * sin(omega * t), 3)
end

"""
    body_point_velocity(motion, x, t) -> NTuple{3, Float64}

몸에 붙은 점 x (m)의 속도 V = ṡ + Ω × (x − c₀ − s(t)) (m/s).
"""
function body_point_velocity(motion::RigidMotion, x, t::Real)
    translation = body_translation_velocity(motion, t)
    displacement = body_displacement(motion, t)
    arm = ntuple(a -> x[a] - motion.center[a] - displacement[a], 3)
    omega = motion.angular_velocity
    spin = (omega[2] * arm[3] - omega[3] * arm[2],
            omega[3] * arm[1] - omega[1] * arm[3],
            omega[1] * arm[2] - omega[2] * arm[1])
    return ntuple(a -> translation[a] + spin[a], 3)
end

# 벡터 v를 단위축 k 둘레로 각도 θ만큼 돌린다 (Rodrigues):
#   v' = v cos θ + (k × v) sin θ + k (k·v)(1 − cos θ)
function rotate_about(v, axis, angle)
    cosine = cos(angle)
    sine = sin(angle)
    cross = (axis[2] * v[3] - axis[3] * v[2], axis[3] * v[1] - axis[1] * v[3], axis[1] * v[2] - axis[2] * v[1])
    along = axis[1] * v[1] + axis[2] * v[2] + axis[3] * v[3]
    return ntuple(a -> v[a] * cosine + cross[a] * sine + axis[a] * along * (1 - cosine), 3)
end

"""
    body_frame_point(motion, x, t) -> NTuple{3, Float64}

공간 점 x를 처음 (t = 0) 몸 좌표로 되돌린다: X = c₀ + R(t)ᵀ (x − c₀ − s(t)).
"""
function body_frame_point(motion::RigidMotion, x, t::Real)
    displacement = body_displacement(motion, t)
    relative = ntuple(a -> x[a] - motion.center[a] - displacement[a], 3)
    omega = motion.angular_velocity
    rate = sqrt(omega[1]^2 + omega[2]^2 + omega[3]^2)
    if rate == 0
        return ntuple(a -> motion.center[a] + relative[a], 3)
    end
    axis = (omega[1] / rate, omega[2] / rate, omega[3] / rate)
    # Rᵀ = 반대 방향 회전
    turned = rotate_about(relative, axis, -rate * t)
    return ntuple(a -> motion.center[a] + turned[a], 3)
end

"""
    MovingShape(shape, motion, t)

시각 t의 몸: φ_t(x) = φ(X(x, t)), X는 `body_frame_point`. 강체 운동은 거리를 지키므로 φ_t도 부호 거리다.
"""
struct MovingShape{S <: Shape} <: Shape
    shape::S
    motion::RigidMotion
    time::Float64
end

NuriGeometry.signed_distance(moving::MovingShape, x) = signed_distance(moving.shape, body_frame_point(moving.motion, x, moving.time))

"""
    turning_extent(motion, box) -> (radius, low, high)

도는 몸의 처음 상자가 회전축에서 떨어진 가장 먼 거리와, 회전 중심에서 축을 따라 잰 범위 (m).
"""
function turning_extent(motion::RigidMotion, box::BoundingBox)
    rate = sqrt(sum(abs2, motion.angular_velocity))
    axis = ntuple(a -> motion.angular_velocity[a] / rate, 3)
    radius, low, high = 0.0, Inf, -Inf
    for corner in CartesianIndices((1:2, 1:2, 1:2))
        arm = ntuple(a -> (corner[a] == 1 ? box.lo[a] : box.hi[a]) - motion.center[a], 3)
        along = sum(arm[a] * axis[a] for a in 1:3)
        radius = max(radius, sqrt(max(sum(abs2, arm) - along^2, 0.0)))
        low, high = min(low, along), max(high, along)
    end
    return radius, low, high
end

# 회전이 있으면 처음 상자가 축 둘레를 돌며 지나는 원통을 감싸는 상자를 쓴다.
function NuriGeometry.bounding_box(moving::MovingShape)
    inner = bounding_box(moving.shape)
    motion = moving.motion
    displacement = body_displacement(motion, moving.time)
    omega = motion.angular_velocity
    if !is_turning(motion)
        return BoundingBox(ntuple(a -> inner.lo[a] + displacement[a], 3), ntuple(a -> inner.hi[a] + displacement[a], 3))
    end
    radius, low, high = turning_extent(motion, inner)
    rate = sqrt(sum(abs2, omega))
    center = ntuple(a -> motion.center[a] + displacement[a], 3)
    # 축을 따라 low … high, 축에 수직으로 radius인 원통의 각 좌표 범위
    across = ntuple(a -> radius * sqrt(max(1 - (omega[a] / rate)^2, 0.0)), 3)
    ends = ntuple(a -> minmax(low * omega[a] / rate, high * omega[a] / rate), 3)
    return BoundingBox(ntuple(a -> center[a] + ends[a][1] - across[a], 3), ntuple(a -> center[a] + ends[a][2] + across[a], 3))
end

"""
    swept_bounding_box(shape, motion, start_time, end_time; samples=64) -> BoundingBox

[start_time, end_time] 동안 몸이 지나는 영역을 감싸는 상자 (시각 표본의 합집합, 진동 한 주기 이상이면 주기 안의 표본).
"""
function swept_bounding_box(shape::Shape, motion::RigidMotion, start_time::Real, end_time::Real; samples::Integer=64)
    lo = [Inf, Inf, Inf]
    hi = [-Inf, -Inf, -Inf]
    for n in 0:samples
        t = start_time + (end_time - start_time) * n / samples
        box = bounding_box(MovingShape(shape, motion, t))
        for a in 1:3
            lo[a] = min(lo[a], box.lo[a])
            hi[a] = max(hi[a], box.hi[a])
        end
    end
    # 표본이 진동 끝점 (sin = ±1)을 모두 놓쳐도 덮이도록 진폭 전체를 더한다.
    for a in 1:3
        lo[a] -= abs(motion.amplitude[a])
        hi[a] += abs(motion.amplitude[a])
    end
    return BoundingBox(Tuple(lo), Tuple(hi))
end
