# 부피 비율 (VOF)의 칸 안 기하: 평면이 자른 부피, 역함수, 부피 비율에서 경계면 법선 찾기.
# 칸은 단위 정육면체 [0, 1]³으로 줄여서 다룬다. 액체는 n·x ≤ α 쪽이다 (n은 액체에서 기체로 향한다).

const PLANE_TOLERANCE = 1e-12
# 가장 작은 법선 성분이 이보다 작으면 2D 평면 식을 쓴다 (부피 오차 약 m₁² ≤ 1e-12, 3차식의 자릿수 손실을 피한다).
const THIN_NORMAL = 1e-6

# 세 수를 작은 순서로 놓는다.
function sort_three(a::Float64, b::Float64, c::Float64)
    low, high = minmax(a, b)
    if c <= low
        return (c, low, high)
    elseif c >= high
        return (low, high, c)
    end
    return (low, c, high)
end

# 정규화된 평면 (0 ≤ m₁ ≤ m₂ ≤ m₃, Σm = 1, 0 ≤ α ≤ 1/2)이 자른 부피 (Scardovelli·Zaleski 2000).
function ordered_plane_volume(m1::Float64, m2::Float64, m3::Float64, alpha::Float64)
    pair = m1 + m2
    if alpha < m1
        return alpha^3 / (6 * m1 * m2 * m3)
    elseif alpha < m2
        first_volume = m1^2 / (6 * m2 * m3)
        return alpha * (alpha - m1) / (2 * m2 * m3) + first_volume
    elseif alpha >= pair
        # m₁ + m₂ ≤ α ≤ m₃: 자른 면이 m₃ 방향 기둥 네 개를 모두 지난다.
        return (alpha - pair / 2) / m3
    end
    if m1 < THIN_NORMAL
        # m₁이 0에 가까우면 아래 식의 나눗셈이 불안정하다. 이 구간 (m₂ ≤ α < m₁ + m₂)의 너비도 0에 가깝다.
        return (alpha - pair / 2) / m3
    end
    sum_of_cubes = alpha^3 - (alpha - m1)^3 - (alpha - m2)^3 - max(alpha - m3, 0.0)^3
    return sum_of_cubes / (6 * m1 * m2 * m3)
end

# 단조 3차식 α³ + a₂α² + a₁α + a₀ = 0의 가운데 근 (세 실근, 삼각함수 풀이).
function middle_cubic_root(a2::Float64, a1::Float64, a0::Float64)
    p = a1 / 3 - a2^2 / 9
    q = (a1 * a2 - 3 * a0) / 6 - a2^3 / 27
    if p >= 0
        return -a2 / 3
    end
    root = sqrt(-p)
    angle = acos(clamp(q / root^3, -1.0, 1.0)) / 3
    return root * (sqrt(3.0) * sin(angle) - cos(angle)) - a2 / 3
end

# `ordered_plane_volume`의 역함수 (0 ≤ V ≤ 1/2).
function ordered_plane_offset(m1::Float64, m2::Float64, m3::Float64, volume::Float64)
    pair = m1 + m2
    first_volume = m2 > PLANE_TOLERANCE ? m1^2 / (6 * m2 * m3) : 0.0
    if volume < first_volume
        return cbrt(6 * m1 * m2 * m3 * volume)
    end
    second_volume = first_volume + (m2 - m1) / (2 * m3)
    if volume < second_volume
        return 0.5 * (m1 + sqrt(m1^2 + 8 * m2 * m3 * (volume - first_volume)))
    end
    if pair <= m3 && volume >= pair / (2 * m3)
        return m3 * volume + pair / 2
    end
    if m1 < THIN_NORMAL
        return m3 * volume + pair / 2
    end
    squares = m1^2 + m2^2
    cubes = m1^3 + m2^3
    scaled = 6 * m1 * m2 * m3 * volume
    if pair > m3
        volume_at_m3 = ordered_plane_volume(m1, m2, m3, m3)
        if volume >= volume_at_m3
            squares += m3^2
            cubes += m3^3
            return middle_cubic_root(-1.5, 1.5 * squares, 0.5 * (scaled - cubes))
        end
    end
    return middle_cubic_root(-3 * pair, 3 * squares, scaled - cubes)
end

"""
    plane_volume(normal, alpha) -> Float64

단위 정육면체 [0, 1]³에서 n·x ≤ α인 부분의 부피. n의 부호와 크기는 자유다.

축을 뒤집어 (x_i → 1 − x_i) 모든 성분을 양수로 만들고 Σ|n_i| = 1로 줄인 뒤,
0 ≤ α ≤ 1/2에서 다음 식을 쓴다 (나머지는 대칭 V(α) = 1 − V(1 − α)):

    V(α) = [α³ − Σ_i max(α − m_i, 0)³ + Σ_{i<j} max(α − m_i − m_j, 0)³] / (6 m₁ m₂ m₃)
"""
function plane_volume(normal::NTuple{3, Float64}, alpha::Float64)
    a = abs(normal[1])
    b = abs(normal[2])
    c = abs(normal[3])
    total = a + b + c
    if total < PLANE_TOLERANCE
        return alpha >= 0 ? 1.0 : 0.0
    end
    shifted = alpha - min(normal[1], 0.0) - min(normal[2], 0.0) - min(normal[3], 0.0)
    offset = shifted / total
    if offset <= 0
        return 0.0
    elseif offset >= 1
        return 1.0
    end
    m1, m2, m3 = sort_three(a / total, b / total, c / total)
    if offset <= 0.5
        return ordered_plane_volume(m1, m2, m3, offset)
    end
    return 1 - ordered_plane_volume(m1, m2, m3, 1 - offset)
end

"""
    plane_offset(normal, volume) -> Float64

`plane_volume(normal, α) = volume`인 α (0 ≤ volume ≤ 1). Scardovelli·Zaleski (2000)의 닫힌 식이다.
"""
function plane_offset(normal::NTuple{3, Float64}, volume::Float64)
    a = abs(normal[1])
    b = abs(normal[2])
    c = abs(normal[3])
    total = a + b + c
    if total < PLANE_TOLERANCE
        throw(ArgumentError("plane normal must not be zero"))
    end
    m1, m2, m3 = sort_three(a / total, b / total, c / total)
    fraction = clamp(volume, 0.0, 1.0)
    offset = fraction <= 0.5 ? ordered_plane_offset(m1, m2, m3, fraction) :
                               1 - ordered_plane_offset(m1, m2, m3, 1 - fraction)
    return offset * total + min(normal[1], 0.0) + min(normal[2], 0.0) + min(normal[3], 0.0)
end

"""
    slab_volume(normal, alpha, axis, start, width) -> Float64

단위 칸의 얇은 판 x_axis ∈ [start, start + width] 안에서 n·x ≤ α인 부피.
판을 단위 정육면체로 늘이면 n'_axis = n_axis · width, α' = α − n_axis · start이고 부피는 `width`배다.
"""
function slab_volume(normal::NTuple{3, Float64}, alpha::Float64, axis::Integer, start::Float64, width::Float64)
    stretched = (axis == 1 ? normal[1] * width : normal[1],
                 axis == 2 ? normal[2] * width : normal[2],
                 axis == 3 ? normal[3] * width : normal[3])
    return width * plane_volume(stretched, alpha - normal[axis] * start)
end

# Youngs 법선: 3×3×3 칸의 부피 비율 기울기에 가중치 (1, 2, 1)을 곱해 더한 값의 음수.
function youngs_normal(fraction, cell::CartesianIndex{3})
    gradient_x = 0.0
    gradient_y = 0.0
    gradient_z = 0.0
    @inbounds for dz in -1:1
        for dy in -1:1
            for dx in -1:1
                value = fraction[cell + CartesianIndex(dx, dy, dz)]
                weight_x = 2 - abs(dx)
                weight_y = 2 - abs(dy)
                weight_z = 2 - abs(dz)
                gradient_x += dx * weight_y * weight_z * value
                gradient_y += dy * weight_x * weight_z * value
                gradient_z += dz * weight_x * weight_y * value
            end
        end
    end
    return (-gradient_x, -gradient_y, -gradient_z)
end

# 축 `axis`를 따라 세 칸을 더한 기둥 높이 (칸 크기 단위). `shift`는 옆 기둥으로의 이동이다.
function column_height(fraction, cell::CartesianIndex{3}, axis::Integer, shift::CartesianIndex{3})
    along = unit_offset(axis)
    @inbounds return fraction[cell + shift - along] + fraction[cell + shift] + fraction[cell + shift + along]
end

# 기둥 높이 법선: 축 `axis` 방향 높이 H의 중심 차분으로 n = (sign, −∂H/∂t₁, −∂H/∂t₂).
function column_normal(fraction, cell::CartesianIndex{3}, axis::Integer)
    along = unit_offset(axis)
    @inbounds upward = fraction[cell - along] >= fraction[cell + along]
    components = ntuple(3) do d
        if d == axis
            return upward ? 1.0 : -1.0
        end
        side = unit_offset(d)
        return 0.5 * (column_height(fraction, cell, axis, -side) - column_height(fraction, cell, axis, side))
    end
    return components
end

normalize_sum(n::NTuple{3, Float64}, total::Float64) = (n[1] / total, n[2] / total, n[3] / total)

"""
    interface_normal(fraction, cell) -> NTuple{3, Float64}

경계면 칸의 법선 (Σ|n_i| = 1, 액체에서 기체로). Youngs와 기둥 높이를 섞은 방법 (MYC, Aulisa 외 2007)이다.

1. 축마다 기둥 높이 법선을 만들고, 자기 축 성분 |n_axis| (Σ|n| = 1로 줄인 값)가 가장 큰 것을 고른다.
2. 그 값이 Youngs 법선의 가장 큰 성분보다 크면 기둥이 칸 묶음을 벗어난 것이므로 Youngs 법선을 쓴다.

기울기가 없으면 (떨어진 조각의 대칭) (0, 0, 0)을 돌려준다.
"""
function interface_normal(fraction, cell::CartesianIndex{3})
    youngs = youngs_normal(fraction, cell)
    youngs_total = abs(youngs[1]) + abs(youngs[2]) + abs(youngs[3])
    if youngs_total < PLANE_TOLERANCE
        return (0.0, 0.0, 0.0)
    end
    best = (0.0, 0.0, 0.0)
    best_strength = -1.0
    for axis in 1:3
        candidate = column_normal(fraction, cell, axis)
        total = abs(candidate[1]) + abs(candidate[2]) + abs(candidate[3])
        strength = 1 / total
        if strength > best_strength
            best_strength = strength
            best = normalize_sum(candidate, total)
        end
    end
    youngs_unit = normalize_sum(youngs, youngs_total)
    youngs_strength = max(abs(youngs_unit[1]), abs(youngs_unit[2]), abs(youngs_unit[3]))
    if best_strength > youngs_strength
        return youngs_unit
    end
    return best
end
