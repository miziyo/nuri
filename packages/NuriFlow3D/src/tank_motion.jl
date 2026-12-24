# 정해진 대로 흔들리는 수조. 격자는 수조에 붙어 있고, 물은 수조 좌표에서 푼다. 수조의 운동은 겉보기 힘으로 넣는다.

"""
    SmoothCurve(times, values)

표의 점을 지나는 3차 스플라인. 속도와 가속도가 이어진다. 양 끝의 2차 미분은 0이다. 표 밖의 시각은 오류다.
"""
struct SmoothCurve
    times::Vector{Float64}
    values::Vector{Float64}
    curvatures::Vector{Float64}
end

function SmoothCurve(times::AbstractVector, values::AbstractVector)
    table = TableSignal(times, values)
    count = length(table.times)
    curvatures = zeros(count)
    if count > 2
        gaps = diff(table.times)
        slopes = diff(table.factors) ./ gaps
        matrix = SymTridiagonal(2 .* (gaps[1:end-1] .+ gaps[2:end]), gaps[2:end-1])
        curvatures[2:end-1] .= matrix \ (6 .* diff(slopes))
    end
    return SmoothCurve(table.times, table.factors, curvatures)
end

"""
    value_and_rates(signal, t) -> (값, 1차 미분, 2차 미분)

시각 t (s)에서 신호의 값과 시간 미분.
"""
function value_and_rates(signal::SineSignal, t::Real)
    omega = 2 * pi * signal.frequency_hz
    wave = signal.amplitude * sin(omega * t)
    return (signal.mean + wave, omega * signal.amplitude * cos(omega * t), -omega^2 * wave)
end

value_and_rates(signal::ConstantSignal, t::Real) = (0.0, 0.0, 0.0)

function value_and_rates(curve::SmoothCurve, t::Real)
    times = curve.times
    allowance = 1e-9 * (times[end] - times[1])
    if t < times[1] - allowance || t > times[end] + allowance
        throw(ArgumentError("the tank motion table covers $(times[1]) to $(times[end]) s, but the time is $(t) s"))
    end
    upper = clamp(searchsortedlast(times, t) + 1, 2, length(times))
    gap = times[upper] - times[upper - 1]
    b = (t - times[upper - 1]) / gap
    a = 1 - b
    low, high = curve.values[upper - 1], curve.values[upper]
    bend_low, bend_high = curve.curvatures[upper - 1], curve.curvatures[upper]
    value = a * low + b * high + ((a^3 - a) * bend_low + (b^3 - b) * bend_high) * gap^2 / 6
    rate = (high - low) / gap + ((3 * b^2 - 1) * bend_high - (3 * a^2 - 1) * bend_low) * gap / 6
    return (value, rate, a * bend_low + b * bend_high)
end

"""
    TankMotion(; axis=1, center=(0, 0, 0), angle=ConstantSignal(), displacement=(ConstantSignal(), …))

수조의 운동. 수조 좌표의 점 x는 바깥 (정지한) 좌표에서 c + s(t) + R(t)(x − c)에 있다.
R은 `axis` (1, 2, 3 = x, y, z) 축 둘레로 `angle` (rad)만큼 돈 회전, s는 `displacement` (m, 바깥 좌표의 세 성분), c는 `center`다.
신호는 `SineSignal`이나 `SmoothCurve`다. `ConstantSignal`은 움직이지 않는다는 뜻이다.
"""
struct TankMotion
    axis::Int
    center::NTuple{3, Float64}
    angle::Union{ConstantSignal, SineSignal, SmoothCurve}
    displacement::NTuple{3, Union{ConstantSignal, SineSignal, SmoothCurve}}
end

function TankMotion(; axis::Integer=1, center=(0.0, 0.0, 0.0), angle=ConstantSignal(),
                    displacement=(ConstantSignal(), ConstantSignal(), ConstantSignal()))
    if axis ∉ 1:3
        throw(ArgumentError("the tank rotation axis must be 1, 2 or 3, got $(axis)"))
    end
    return TankMotion(Int(axis), Tuple(Float64.(center)), angle, Tuple(displacement))
end

"""
    TankFrame

한 시각의 수조 좌표: 회전축 위의 점 `center`, 각속도 Ω (rad/s), 각가속도 Ω̇ (rad/s²), 고른 가속도 `gravity` = Rᵀ(g − s̈) (m/s²).
수조 좌표의 물은 1 kg마다 다음 힘을 받는다:

    Rᵀ(g − s̈) − Ω̇ × r − Ω × (Ω × r) − 2 Ω × u,   r = x − c
"""
struct TankFrame
    center::NTuple{3, Float64}
    omega::NTuple{3, Float64}
    omega_rate::NTuple{3, Float64}
    gravity::NTuple{3, Float64}
    is_rotating::Bool
end

still_frame(gravity) = TankFrame((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), gravity, false)

function tank_frame(motion::TankMotion, gravity::NTuple{3, Float64}, t::Real)
    angle, rate, acceleration = value_and_rates(motion.angle, t)
    along(size) = ntuple(a -> a == motion.axis ? size : 0.0, 3)
    push = ntuple(a -> gravity[a] - value_and_rates(motion.displacement[a], t)[3], 3)
    return TankFrame(motion.center, along(rate), along(acceleration), turn_vector(push, motion.axis, -angle), rate != 0 || acceleration != 0)
end

# 벡터를 좌표축 둘레로 `angle` (rad)만큼 돌린다.
function turn_vector(vector::NTuple{3, Float64}, axis::Integer, angle::Float64)
    first_axis, second_axis = mod1(axis + 1, 3), mod1(axis + 2, 3)
    c, s = cos(angle), sin(angle)
    return ntuple(3) do a
        a == axis ? vector[a] : a == first_axis ? c * vector[first_axis] - s * vector[second_axis] : s * vector[first_axis] + c * vector[second_axis]
    end
end

# 속도와 관계없는 가속도 Rᵀ(g − s̈) − Ω̇ × r − Ω × (Ω × r)의 성분 d.
function frame_acceleration(frame::TankFrame, point, d::Integer)
    if !frame.is_rotating
        return frame.gravity[d]
    end
    arm = sub3(point, frame.center)
    return frame.gravity[d] - cross3(frame.omega_rate, arm)[d] - cross3(frame.omega, cross3(frame.omega, arm))[d]
end

# 전향력 −2 Ω × u의 성분 d. 면의 다른 두 속도 성분은 둘레 면 네 개의 평균이다.
function coriolis_acceleration(frame::TankFrame, u, cell::CartesianIndex{3}, d::Integer)
    if !frame.is_rotating
        return 0.0
    end
    below = cell - unit_offset(d)
    velocity = ntuple(3) do e
        side = unit_offset(e)
        e == d ? u[cell, e] : 0.25 * (u[cell, e] + u[cell + side, e] + u[below, e] + u[below + side, e])
    end
    return -2 * cross3(frame.omega, velocity)[d]
end

"""
    resting_liquid_velocity(motion) -> function

바깥에서 멈춘 물을 수조 좌표에서 본 처음 속도 x -> −Rᵀṡ(0) − Ω(0) × r (m/s). 수조가 처음부터 속도를 가지면 0이 아니다.
"""
function resting_liquid_velocity(motion::TankMotion)
    angle, rate, _ = value_and_rates(motion.angle, 0.0)
    slide = turn_vector(ntuple(a -> value_and_rates(motion.displacement[a], 0.0)[2], 3), motion.axis, -angle)
    omega = ntuple(a -> a == motion.axis ? rate : 0.0, 3)
    return point -> scale3(add3(slide, cross3(omega, sub3(point, motion.center))), -1.0)
end
