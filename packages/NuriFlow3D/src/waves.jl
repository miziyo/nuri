# 규칙파 만들기와 흡수: Stokes 2차 파, 파도 경계, 흡수 경계, 완화 구역.
# 완화 구역에서는 단계마다 속도와 수면을 목표값 쪽으로 당긴다 (Jacobsen 외 2012, waves2Foam). 목표는 이론 파도나 멈춘 물이다.

const STANDARD_WAVE_GRAVITY = 9.81
const RELAXATION_RATE = 10.0
const RELAXATION_POWER = 3.5
const BREAKING_STEEPNESS = 0.142
const LARGEST_SECOND_ORDER_URSELL = 26.0

"""
    StokesWave(; height, period, still_level, bottom, gravity=9.81, ramp_time=period)

깊이 d = `still_level` − `bottom`인 물의 Stokes 2차 규칙파. a = H/2, θ = k x − ω t + π/2일 때

    η = a cos θ + (k a²/4) cosh(kd) (2 + cosh 2kd)/sinh³(kd) cos 2θ
    u = a ω cosh(k z')/sinh(kd) cos θ + (3/4) k ω a² cosh(2k z')/sinh⁴(kd) cos 2θ,   z' = 바닥에서 잰 높이

연직 속도는 cosh → sinh, cos → sin으로 바꾼 식이다. ω² = g k tanh(kd). x는 파도 경계에서 잰 거리다.
처음 `ramp_time` (s) 동안 a를 0에서 키운다. Miche 한계보다 가파른 파도는 오류를 낸다.
"""
struct StokesWave
    height::Float64
    period::Float64
    still_level::Float64
    bottom::Float64
    wave_number::Float64
    ramp_time::Float64
end

function StokesWave(; height::Real, period::Real, still_level::Real, bottom::Real, gravity::Real=STANDARD_WAVE_GRAVITY, ramp_time::Real=period)
    if height <= 0 || period <= 0 || ramp_time < 0
        throw(ArgumentError("wave height and period must be positive, got height $(height), period $(period), ramp $(ramp_time)"))
    end
    depth = still_level - bottom
    if depth <= 0 || gravity <= 0
        throw(ArgumentError("a wave needs positive water depth and gravity, got depth $(depth), gravity $(gravity)"))
    end
    k = wave_number(2 * pi / period, Float64(depth), Float64(gravity))
    highest = BREAKING_STEEPNESS * 2 * pi / k * tanh(k * depth)
    if height > highest
        throw(ArgumentError("a wave of height $(height) m breaks: the limit is $(round(highest; sigdigits=3)) m for period $(period) s in $(depth) m of water"))
    end
    return StokesWave(Float64(height), Float64(period), Float64(still_level), Float64(bottom), k, Float64(ramp_time))
end

wave_length(wave::StokesWave) = 2 * pi / wave.wave_number

# 파도의 에너지가 가는 빠르기 c_g = (ω/k) (1 + 2kd/sinh 2kd)/2 (m/s).
function group_velocity(wave::StokesWave)
    kd = wave.wave_number * (wave.still_level - wave.bottom)
    return 2 * pi / wave.period / wave.wave_number * (1 + 2 * kd / sinh(2 * kd)) / 2
end

# 분산식 ω² = g k tanh(k d)의 해 k (1/m). 뉴턴 방법.
function wave_number(omega::Float64, depth::Float64, gravity::Float64)
    deep = omega^2 * depth / gravity
    x = deep / sqrt(tanh(deep))
    for _ in 1:50
        change = (x * tanh(x) - deep) / (tanh(x) + x / cosh(x)^2)
        x -= change
        if abs(change) < 1e-14 * x
            break
        end
    end
    return x / depth
end

# Ursell 수 H L²/d³. 크면 2차 식의 골에 가짜 마루가 생긴다.
ursell_number(wave::StokesWave) = wave.height * wave_length(wave)^2 / (wave.still_level - wave.bottom)^3

function wave_amplitude(wave::StokesWave, time::Float64)
    grown = wave.ramp_time == 0 ? 1.0 : clamp(time / wave.ramp_time, 0.0, 1.0)
    return wave.height / 2 * grown^2 * (3 - 2 * grown)
end

# 경계에서 `distance` (m) 떨어진 곳의 수면 높이 좌표 (m).
function surface_level(wave::StokesWave, distance::Float64, time::Float64)
    k = wave.wave_number
    a = wave_amplitude(wave, time)
    kd = k * (wave.still_level - wave.bottom)
    phase = k * distance - 2 * pi * time / wave.period + pi / 2
    second = k * a^2 / 4 * cosh(kd) * (2 + cosh(2 * kd)) / sinh(kd)^3
    return wave.still_level + a * cos(phase) + second * cos(2 * phase)
end

# (파도 진행 방향, 위쪽) 물 속도 (m/s). `height`는 높이 좌표다.
function wave_velocity(wave::StokesWave, distance::Float64, height::Float64, time::Float64)
    k = wave.wave_number
    omega = 2 * pi / wave.period
    a = wave_amplitude(wave, time)
    kd = k * (wave.still_level - wave.bottom)
    kz = k * max(height - wave.bottom, 0.0)
    phase = k * distance - omega * time + pi / 2
    first = a * omega / sinh(kd)
    second = 0.75 * k * omega * a^2 / sinh(kd)^4
    along = first * cosh(kz) * cos(phase) + second * cosh(2 * kz) * cos(2 * phase)
    upward = first * sinh(kz) * sin(phase) + second * sinh(2 * kz) * sin(2 * phase)
    return (along, upward)
end

"""
    WaveBC(wave, zone_length=wave_length(wave); vertical=3, upward=1.0)

옆 경계 면에서 규칙파를 만든다. 물이 닿는 면에 이론 속도를 주고, 경계에서 `zone_length` (m)까지 수면과 속도를
이론 파도 쪽으로 당긴다. 되돌아온 파도는 이 구역에서 사라진다. `vertical`은 높이 축, `upward`는 위쪽 부호다.
"""
struct WaveBC <: BoundaryCondition
    wave::StokesWave
    zone_length::Float64
    vertical::Int
    upward::Float64
end

WaveBC(wave::StokesWave, zone_length::Real=wave_length(wave); vertical::Integer=3, upward::Real=1.0) =
    WaveBC(wave, Float64(zone_length), Int(vertical), Float64(upward))

"""
    AbsorbingBC(still_level, zone_length, period)

파도를 흡수하는 옆 경계 면. 면은 미끄럼 벽이고, 경계에서 `zone_length` (m)까지 물을 높이 `still_level` (m)의 멈춘 물 쪽으로
당긴다. `period` (s)는 흡수할 파도의 주기다. 당기는 빠르기를 정한다. 구역의 길이는 파장보다 짧지 않아야 한다.
"""
struct AbsorbingBC <: BoundaryCondition
    still_level::Float64
    zone_length::Float64
    period::Float64
end

# 구역의 목표 수면과 목표 속도.
target_level(condition::WaveBC, distance, time) = surface_level(condition.wave, distance, time)
target_level(condition::AbsorbingBC, distance, time) = condition.still_level
target_velocity(condition::AbsorbingBC, distance, height, time) = (0.0, 0.0)

# 수면 위 공기의 목표 속도는 0이다.
function target_velocity(condition::WaveBC, distance, height, time)
    if height > surface_level(condition.wave, distance, time)
        return (0.0, 0.0)
    end
    return wave_velocity(condition.wave, distance, height, time)
end

zone_period(condition::WaveBC) = condition.wave.period
zone_period(condition::AbsorbingBC) = condition.period

function set_normal_component!(u, grid, condition::WaveBC, face, axis, side, t)
    height = condition.upward * face_center(grid, face, axis)[condition.vertical]
    level = surface_level(condition.wave, 0.0, Float64(t))
    # 수면이 지나는 면은 전체가 물 속도로 움직인다. 물의 몫은 `entering_liquid_share`가 센다.
    along = height - grid.h / 2 >= level ? 0.0 : wave_velocity(condition.wave, 0.0, min(height, level), Float64(t))[1]
    u[face, axis] = side == :lower ? along : -along
    return nothing
end

function set_normal_component!(u, grid, condition::AbsorbingBC, face, axis, side, t)
    u[face, axis] = 0.0
    return nothing
end

tangential_ghost_value(u, grid, condition::WaveBC, inner, d, axis, boundary_coordinate, t) = u[inner, d]
tangential_ghost_value(u, grid, condition::AbsorbingBC, inner, d, axis, boundary_coordinate, t) = u[inner, d]

"""
    relaxation_share(condition, distance, dt) -> Float64

한 단계에 목표값으로 옮기는 비율 1 − exp(−w Δt `RELAXATION_RATE`/T). w = (exp(s^3.5) − 1)/(e − 1)이고
s는 경계에서 1, 구역 끝에서 0이다. 구역 끝에서 서서히 0이 되므로 구역의 시작에서 파도가 되돌아가지 않는다.
"""
function relaxation_share(condition, distance::Float64, dt::Float64)
    s = 1 - distance / condition.zone_length
    if s <= 0
        return 0.0
    end
    weight = (exp(min(s, 1.0)^RELAXATION_POWER) - 1) / (exp(1) - 1)
    return 1 - exp(-weight * dt * RELAXATION_RATE / zone_period(condition))
end

# 완화 구역이 있는 면: (조건, 축, 쪽) 목록.
function relaxation_zones(boundaries::DomainBoundaries)
    zones = Tuple{Union{WaveBC, AbsorbingBC}, Int, Symbol}[]
    for axis in 1:3
        for (condition, side) in ((boundaries.lower[axis], :lower), (boundaries.upper[axis], :upper))
            if condition isa WaveBC || condition isa AbsorbingBC
                push!(zones, (condition, axis, side))
            end
        end
    end
    return zones
end

# 경계 면에서 안쪽으로 잰 거리 (m).
function zone_distance(grid::StaggeredGrid, position, axis::Integer, side::Symbol)
    return side == :lower ? position[axis] - grid.origin[axis] : domain_upper(grid)[axis] - position[axis]
end

# 구역에 드는 칸 번호. 면 배열에도 쓰도록 안쪽 칸만 고른다.
function zone_cells(grid::StaggeredGrid, condition, axis::Integer, side::Symbol)
    count = min(ceil(Int, condition.zone_length / grid.h), grid.dims[axis])
    span = side == :lower ? (2:count + 1) : (grid.dims[axis] + 2 - count:grid.dims[axis] + 1)
    return CartesianIndices(ntuple(d -> d == axis ? span : 2:grid.dims[d] + 1, 3))
end

"""
    relax_velocity!(u, grid, condition, axis, side, vertical, upward, time, dt)

구역 안 면 속도를 목표 속도 쪽으로 당긴다. 경계 면의 수직 속도는 경계 조건이 정하므로 건드려도 덮어쓴다.
"""
function relax_velocity!(u, grid::StaggeredGrid, condition, axis::Integer, side::Symbol, vertical::Integer, upward::Float64,
                         time::Float64, dt::Float64)
    inward = side == :lower ? 1.0 : -1.0
    threaded_slabs(zone_cells(grid, condition, axis, side)) do cell
        for d in 1:3
            position = face_center(grid, cell, d)
            distance = zone_distance(grid, position, axis, side)
            share = relaxation_share(condition, distance, dt)
            if share > 0
                along, rising = target_velocity(condition, distance, upward * position[vertical], time)
                target = d == axis ? inward * along : d == vertical ? upward * rising : 0.0
                @inbounds u[cell, d] += share * (target - u[cell, d])
            end
        end
    end
    return u
end

"""
    relax_level!(fraction, grid, condition, axis, side, vertical, upward, time, dt) -> (added, removed)

구역 안 물기둥의 높이를 목표 수면 쪽으로 당긴다. 모자라면 아래부터 덜 찬 칸을 채우고, 넘치면 위부터 물이 든 칸을 비운다.
부피 비율을 섞지 않으므로 수면이 번지지 않는다. 더한 물과 뺀 물 (칸 부피 단위)을 돌려준다.
"""
function relax_level!(fraction, grid::StaggeredGrid, condition, axis::Integer, side::Symbol, vertical::Integer, upward::Float64,
                      time::Float64, dt::Float64)
    layers = grid.dims[vertical]
    bottom = upward > 0 ? grid.origin[vertical] : -domain_upper(grid)[vertical]
    added = 0.0
    removed = 0.0
    cells = zone_cells(grid, condition, axis, side)
    columns = CartesianIndices(ntuple(d -> d == vertical ? (2:2) : cells.indices[d], 3))
    # 바닥에서 n번째 칸
    layer(column, n) = replace_index(column, vertical, upward > 0 ? n + 1 : layers + 2 - n)
    for column in columns
        distance = zone_distance(grid, cell_center(grid, column), axis, side)
        share = relaxation_share(condition, distance, dt)
        if share == 0
            continue
        end
        filled = sum(fraction[layer(column, n)] for n in 1:layers)
        change = share * ((target_level(condition, distance, time) - bottom) / grid.h - filled)
        if change > 0
            for n in 1:layers
                cell = layer(column, n)
                step = clamp(1 - fraction[cell], 0.0, change)
                fraction[cell] += step
                change -= step
                added += step
            end
        else
            for n in layers:-1:1
                cell = layer(column, n)
                step = clamp(fraction[cell], 0.0, -change)
                fraction[cell] -= step
                change += step
                removed += step
            end
        end
    end
    return (added, removed)
end
