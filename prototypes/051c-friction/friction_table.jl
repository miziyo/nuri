# 051c 프로토타입: Simscape `tablelookup`의 1차원·2차원 표 (보간 linear/smooth, 외삽 linear/nearest).
# 값과 편미분을 함께 돌려준다 (해석 Jacobian용).
#
# 확인한 규칙 (Simscape R2026a 검은 상자, data/probe_V*.csv, probe_VT*.csv):
# 1차원
#   linear: 구간 직선. 외삽 linear는 끝 구간 직선의 연장, nearest는 끝 값.
#   smooth: MATLAB makima (에르미트 3차). 외삽 linear는 끝 makima 기울기의 직선, nearest는 끝 값.
# 2차원 (x = 첫째 축 온도, y = 둘째 축 속도, V[i, j])
#   linear: 쌍선형. 외삽 linear는 각 축으로 끝 칸의 쌍선형 식 연장, nearest는 각 축으로 자름.
#   smooth: 쌍삼차 에르미트 (MATLAB griddedInterpolant makima와 같음).
#     격자점 기울기 f_x는 열 j (x 방향)의 1차원 makima, f_y는 행 i (y 방향)의 1차원 makima.
#     교차 미분 f_xy는 Akima (1974) 가중 평균:
#       f_xy = (a1 b1 e_{i−1,j−1} + a1 b2 e_{i−1,j} + a2 b1 e_{i,j−1} + a2 b2 e_{i,j}) / ((a1 + a2)(b1 + b2)).
#     e_{k,l}은 칸의 교차 차분, (a1, a2)와 (b1, b2)는 열 j와 행 i의 makima 가중치다.
#     격자 밖 칸의 e는 각 축으로 직선 연장한다 (1차원 makima의 끝 기울기 연장과 같다).
#     외삽 linear는 끝 격자선의 값 + 끝 기울기 × 거리 (기울기도 다른 축으로 에르미트 보간), nearest는 자름.

# MATLAB makima 기울기 (packages/NuriNetwork/src/detents.jl의 `makima_slopes`와 같은 식).
function makima_slopes(positions, values)
    knot_count = length(positions)
    secants = zeros(knot_count - 1)
    for i in 1:(knot_count - 1)
        secants[i] = (values[i + 1] - values[i]) / (positions[i + 1] - positions[i])
    end
    # 늘인 기울기 열: 앞 두 개, 구간 기울기 n − 1개, 뒤 두 개.
    extended = vcat(3 * secants[1] - 2 * secants[2], 2 * secants[1] - secants[2], secants,
        2 * secants[end] - secants[end - 1], 3 * secants[end] - 2 * secants[end - 1])
    slopes = zeros(knot_count)
    for i in 1:knot_count
        two_before = extended[i]
        before = extended[i + 1]
        after = extended[i + 2]
        two_after = extended[i + 3]
        weight_after = abs(two_after - after) + abs(two_after + after) / 2
        weight_before = abs(before - two_before) + abs(before + two_before) / 2
        total_weight = weight_after + weight_before
        if total_weight == 0
            slopes[i] = 0.0
        else
            slopes[i] = (weight_after * before + weight_before * after) / total_weight
        end
    end
    return slopes
end

# makima 가중치 (s_i = (w_after δ_{i−1} + w_before δ_i)/(w_after + w_before))를 돌려준다.
function makima_weights(positions, values, i)
    n = length(positions)
    secants = [(values[k + 1] - values[k]) / (positions[k + 1] - positions[k]) for k in 1:(n - 1)]
    extended = vcat(3 * secants[1] - 2 * secants[2], 2 * secants[1] - secants[2], secants,
        2 * secants[end] - secants[end - 1], 3 * secants[end] - 2 * secants[end - 1])
    two_before = extended[i]
    before = extended[i + 1]
    after = extended[i + 2]
    two_after = extended[i + 3]
    weight_after = abs(two_after - after) + abs(two_after + after) / 2
    weight_before = abs(before - two_before) + abs(before + two_before) / 2
    return weight_after, weight_before
end

struct Table1D
    x::Vector{Float64}
    y::Vector{Float64}
    smooth::Bool
    nearest::Bool
    slopes::Vector{Float64}
end

function Table1D(x, y; smooth=false, nearest=false)
    x = Float64.(x)
    y = Float64.(y)
    if smooth
        slopes = makima_slopes(x, y)
    else
        slopes = Float64[]
    end
    return Table1D(x, y, smooth, nearest, slopes)
end

# 칸 번호: 0 (첫 점 아래), 1..n−1 (구간), n (끝 점 위). 경계는 왼쪽 칸에 넣는다 (q = x_k이면 k−1, 단 k = 1은 1).
function table_cell(x, q)
    if q < x[1]
        return 0
    elseif q > x[end]
        return length(x)
    end
    return clamp(searchsortedlast(x, q), 1, length(x) - 1)
end

# (값, dq 미분)을 돌려준다. cell을 주면 그 칸의 식을 칸 밖까지 연장한다 (사건 탐색용).
function evaluate_table(table::Table1D, q, cell=table_cell(table.x, q))
    x = table.x
    y = table.y
    n = length(x)
    if cell == 0
        if table.nearest
            return y[1], 0.0
        end
        slope = table.smooth ? table.slopes[1] : (y[2] - y[1]) / (x[2] - x[1])
        return y[1] + slope * (q - x[1]), slope
    elseif cell == n
        if table.nearest
            return y[n], 0.0
        end
        slope = table.smooth ? table.slopes[n] : (y[n] - y[n - 1]) / (x[n] - x[n - 1])
        return y[n] + slope * (q - x[n]), slope
    end
    h = x[cell + 1] - x[cell]
    t = (q - x[cell]) / h
    if !table.smooth
        slope = (y[cell + 1] - y[cell]) / h
        return y[cell] + slope * (q - x[cell]), slope
    end
    s0 = table.slopes[cell]
    s1 = table.slopes[cell + 1]
    h00 = 2t^3 - 3t^2 + 1
    h10 = t^3 - 2t^2 + t
    h01 = -2t^3 + 3t^2
    h11 = t^3 - t^2
    value = h00 * y[cell] + h10 * h * s0 + h01 * y[cell + 1] + h11 * h * s1
    d00 = (6t^2 - 6t) / h
    d10 = 3t^2 - 4t + 1
    d01 = (-6t^2 + 6t) / h
    d11 = 3t^2 - 2t
    derivative = d00 * y[cell] + d10 * s0 + d01 * y[cell + 1] + d11 * s1
    return value, derivative
end

struct Table2D
    x::Vector{Float64}          # 첫째 축 (온도 [K])
    y::Vector{Float64}          # 둘째 축 (속도 [rad/s 또는 m/s])
    v::Matrix{Float64}          # v[i, j]
    smooth::Bool
    nearest::Bool
    fx::Matrix{Float64}
    fy::Matrix{Float64}
    fxy::Matrix{Float64}
end

function Table2D(x, y, v; smooth=false, nearest=false)
    x = Float64.(x)
    y = Float64.(y)
    v = Float64.(v)
    nx = length(x)
    ny = length(y)
    fx = zeros(nx, ny)
    fy = zeros(nx, ny)
    fxy = zeros(nx, ny)
    if smooth
        for j in 1:ny
            fx[:, j] = makima_slopes(x, v[:, j])
        end
        for i in 1:nx
            fy[i, :] = makima_slopes(y, v[i, :])
        end
        # 칸 교차 차분 e[k, l] (k = −1..nx+1, l = −1..ny+1), 색인 이동 +2.
        cross = fill(NaN, nx + 3, ny + 3)
        for k in 1:(nx - 1), l in 1:(ny - 1)
            cross[k + 2, l + 2] = (v[k + 1, l + 1] - v[k + 1, l] - v[k, l + 1] + v[k, l]) /
                ((x[k + 1] - x[k]) * (y[l + 1] - y[l]))
        end
        for l in 3:(ny + 1)
            cross[2, l] = 2 * cross[3, l] - cross[4, l]
            cross[1, l] = 2 * cross[2, l] - cross[3, l]
            cross[nx + 2, l] = 2 * cross[nx + 1, l] - cross[nx, l]
            cross[nx + 3, l] = 2 * cross[nx + 2, l] - cross[nx + 1, l]
        end
        for k in 1:(nx + 3)
            cross[k, 2] = 2 * cross[k, 3] - cross[k, 4]
            cross[k, 1] = 2 * cross[k, 2] - cross[k, 3]
            cross[k, ny + 2] = 2 * cross[k, ny + 1] - cross[k, ny]
            cross[k, ny + 3] = 2 * cross[k, ny + 2] - cross[k, ny + 1]
        end
        for i in 1:nx, j in 1:ny
            a1, a2 = makima_weights(x, v[:, j], i)
            b1, b2 = makima_weights(y, v[i, :], j)
            # 한 축의 가중치 합이 0이면 (그 격자선이 평평하면) f_xy = 0이다 (MATLAB, data/flat_3).
            if a1 + a2 == 0 || b1 + b2 == 0
                fxy[i, j] = 0.0
                continue
            end
            numerator = a1 * b1 * cross[i + 1, j + 1] + a1 * b2 * cross[i + 1, j + 2] +
                a2 * b1 * cross[i + 2, j + 1] + a2 * b2 * cross[i + 2, j + 2]
            fxy[i, j] = numerator / ((a1 + a2) * (b1 + b2))
        end
    end
    return Table2D(x, y, v, smooth, nearest, fx, fy, fxy)
end

# 3차 에르미트 기저 (값용 4개, 미분용 4개). 미분 기저는 실제 좌표 기준이다.
function hermite_basis(t, h)
    basis = (2t^3 - 3t^2 + 1, (t^3 - 2t^2 + t) * h, -2t^3 + 3t^2, (t^3 - t^2) * h)
    derivative = ((6t^2 - 6t) / h, 3t^2 - 4t + 1, (-6t^2 + 6t) / h, 3t^2 - 2t)
    return basis, derivative
end

# 축 하나의 위치 q, 칸 cell에서 (격자 칸 번호 k, 칸 안 위치 qc, 연장 거리 d)를 정한다.
# 칸 0과 n은 끝 격자선에서 d만큼 바깥이다.
function axis_place(grid, q, cell)
    n = length(grid)
    if cell == 0
        return 1, grid[1], q - grid[1]
    elseif cell == n
        return n - 1, grid[n], q - grid[n]
    end
    return cell, q, 0.0
end

# (값, ∂/∂x, ∂/∂y)를 돌려준다.
function evaluate_table(table::Table2D, qx, qy, cellx=table_cell(table.x, qx), celly=table_cell(table.y, qy))
    x = table.x
    y = table.y
    v = table.v
    kx, px, dx = axis_place(x, qx, cellx)
    ky, py, dy = axis_place(y, qy, celly)
    hx = x[kx + 1] - x[kx]
    hy = y[ky + 1] - y[ky]
    tx = (px - x[kx]) / hx
    ty = (py - y[ky]) / hy
    if table.smooth
        bx, dbx = hermite_basis(tx, hx)
        by, dby = hermite_basis(ty, hy)
        # 칸 꼭짓점 자료: (값, f_x, f_y, f_xy).
        value = 0.0
        value_x = 0.0
        value_y = 0.0
        value_xy = 0.0
        for (ax, i, derivative_x) in ((1, kx, false), (2, kx, true), (3, kx + 1, false), (4, kx + 1, true))
            for (ay, j, derivative_y) in ((1, ky, false), (2, ky, true), (3, ky + 1, false), (4, ky + 1, true))
                if derivative_x && derivative_y
                    nodal = table.fxy[i, j]
                elseif derivative_x
                    nodal = table.fx[i, j]
                elseif derivative_y
                    nodal = table.fy[i, j]
                else
                    nodal = v[i, j]
                end
                value += bx[ax] * by[ay] * nodal
                value_x += dbx[ax] * by[ay] * nodal
                value_y += bx[ax] * dby[ay] * nodal
                value_xy += dbx[ax] * dby[ay] * nodal
            end
        end
    else
        # 쌍선형: 값, 두 편미분, 교차 미분.
        v00 = v[kx, ky]
        v10 = v[kx + 1, ky]
        v01 = v[kx, ky + 1]
        v11 = v[kx + 1, ky + 1]
        value = (1 - tx) * (1 - ty) * v00 + tx * (1 - ty) * v10 + (1 - tx) * ty * v01 + tx * ty * v11
        value_x = ((1 - ty) * (v10 - v00) + ty * (v11 - v01)) / hx
        value_y = ((1 - tx) * (v01 - v00) + tx * (v11 - v10)) / hy
        value_xy = (v11 - v10 - v01 + v00) / (hx * hy)
    end
    if table.nearest
        # 자름: 바깥 축의 기울기는 0이다.
        if dx != 0.0 || cellx == 0 || cellx == length(x)
            value_x = 0.0
            value_xy = 0.0
        end
        if dy != 0.0 || celly == 0 || celly == length(y)
            value_y = 0.0
            value_xy = 0.0
        end
        return value, value_x, value_y
    end
    # 직선 연장: f(edge) + f_x d_x + f_y d_y + f_xy d_x d_y.
    result = value + value_x * dx + value_y * dy + value_xy * dx * dy
    result_x = value_x + value_xy * dy
    result_y = value_y + value_xy * dx
    return result, result_x, result_y
end
