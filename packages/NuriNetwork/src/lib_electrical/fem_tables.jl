# 작업 313c: FEM 표 기계 (FEM-Parameterized PMSM, Synchronous Machine, Induction Machine)의 공통 표 도구.
#
# 식 출처: PC Simscape (R2026a) 측정 docs/problems/313c-pc-probe.md 1절 (블록 원본은 열지 않음).
# - 보간: 축마다 직선 (`:linear`) 또는 수정 Akima (`:smooth`, MATLAB `makima` 격자 보간과 같다고 측정됨).
#   여러 축은 첫 축부터 차례로 1차원 보간을 한다.
# - 표 밖: 직선으로 늘리거나 (`:linear`, smooth는 끝 마디 기울기) 끝 값으로 고정한다 (`:clamp`).
# - 주기 축: 주기 = 마지막 값 − 첫 값. 첫 조각과 마지막 조각의 값이 같아야 한다. smooth는 주기로 이어 붙인 표로 기울기를
#   정한다.
# - 자속 표에서 미분 표를 만들 때는 격자점에서 차분한다 (`fem_grid_derivative`).

"""
    FEMTable(axes, values; periodic=ntuple(false), extrapolation=:linear, method=:linear)

N차원 격자 표 F(x₁, …, x_N)다. `axes[d]`는 d번 축의 격자 (증가), `values`는 크기 (length(axes[1]), …)의 배열이다.
`periodic[d]`이면 x_d를 [x_first, x_last)로 접는다 (주기 P = x_last − x_first, 첫 조각과 마지막 조각이 같아야 한다).
`extrapolation`은 표 밖 처리다: `:linear`는 끝 구간 (smooth는 끝 마디 기울기)으로 늘리고, `:clamp`는 끝 값으로 고정한다.
`method`는 `:linear` (축마다 직선) 또는 `:smooth` (수정 Akima, MATLAB `makima`)다.
"""
struct FEMTable
    axes::Vector{Vector{Float64}}
    values::Array{Float64}
    periodic::Vector{Bool}
    clamp::Bool
    smooth::Bool
end

# 두 표는 축, 값, 주기 축, 바깥 처리, 보간이 모두 같으면 같다 (부품 안 Dict에 담긴 표를 값으로 비교하려고).
Base.:(==)(left::FEMTable, right::FEMTable) = left.axes == right.axes && left.values == right.values &&
    left.periodic == right.periodic && left.clamp == right.clamp && left.smooth == right.smooth
Base.isequal(left::FEMTable, right::FEMTable) = isequal(left.axes, right.axes) && isequal(left.values, right.values) &&
    left.periodic == right.periodic && left.clamp == right.clamp && left.smooth == right.smooth
Base.hash(table::FEMTable, seed::UInt) = hash((table.axes, table.values, table.periodic, table.clamp, table.smooth), seed)

function FEMTable(axes, values; periodic=nothing, extrapolation=:linear, method=:linear)
    grid = [Float64.(collect(axis)) for axis in axes]
    table = Array{Float64}(values)
    dimensions = length(grid)
    if ndims(table) != dimensions
        throw(ArgumentError("table has $(ndims(table)) dimensions but $dimensions axes are given"))
    end
    for d in 1:dimensions
        axis = grid[d]
        if length(axis) < 2
            throw(ArgumentError("table axis $d needs at least two points"))
        end
        if any(diff(axis) .<= 0)
            throw(ArgumentError("table axis $d must increase"))
        end
        if size(table, d) != length(axis)
            throw(ArgumentError("table size along axis $d is $(size(table, d)), axis has $(length(axis)) points"))
        end
    end
    if any(!isfinite, table)
        throw(ArgumentError("table values must be finite"))
    end
    wraps = periodic === nothing ? fill(false, dimensions) : collect(Bool, periodic)
    if length(wraps) != dimensions
        throw(ArgumentError("periodic needs one flag per axis"))
    end
    for d in 1:dimensions
        if wraps[d]
            first_slice = selectdim(table, d, 1)
            last_slice = selectdim(table, d, size(table, d))
            if maximum(abs.(first_slice .- last_slice); init=0.0) > 1e-9 * max(1.0, maximum(abs, table))
                throw(ArgumentError("periodic axis $d needs equal first and last slices"))
            end
        end
    end
    if extrapolation ∉ (:linear, :clamp)
        throw(ArgumentError("extrapolation must be :linear or :clamp"))
    end
    if method ∉ (:linear, :smooth)
        throw(ArgumentError("method must be :linear or :smooth"))
    end
    return FEMTable(grid, table, wraps, extrapolation == :clamp, method == :smooth)
end

# 한 축의 보간 조각: 쓰는 격자 번호, 그 좌표 (주기 축은 주기만큼 옮긴 좌표), 접거나 자른 좌표, 조각 안의 구간 시작 번호.
function fem_axis_stencil(table::FEMTable, d, x)
    axis = table.axes[d]
    count = length(axis)
    position = Float64(x)
    if table.periodic[d]
        period = axis[end] - axis[1]
        position = axis[1] + mod(position - axis[1], period)
        if position >= axis[end]
            position = axis[1]
        end
    elseif table.clamp
        position = clamp(position, axis[1], axis[end])
    end
    cell = clamp(searchsortedlast(axis, position), 1, count - 1)
    if !table.smooth
        return [cell, cell + 1], [axis[cell], axis[cell + 1]], position, 1
    end
    if table.periodic[d]
        # 주기 축: 번호를 주기로 이어 붙여 앞뒤 세 점씩 쓴다 (마지막 점은 첫 점과 같은 점이다).
        span = count - 1
        period = axis[end] - axis[1]
        indices = Int[]
        coordinates = Float64[]
        for j in (cell - 2):(cell + 3)
            shift = fld(j - 1, span)
            push!(indices, j - shift * span)
            push!(coordinates, axis[j - shift * span] + shift * period)
        end
        return indices, coordinates, position, 3
    end
    low = max(1, cell - 2)
    high = min(count, cell + 3)
    return collect(low:high), axis[low:high], position, cell - low + 1
end

# 조각 위의 1차원 보간 (직선 또는 수정 Akima Hermite).
function fem_line_value(coordinates, values, position, cell, smooth)
    if !smooth
        slope = (values[2] - values[1]) / (coordinates[2] - coordinates[1])
        return values[1] + slope * (position - coordinates[1])
    end
    slopes = ee_makima_slopes(coordinates, values)
    count = length(coordinates)
    if position <= coordinates[1] && cell == 1
        return values[1] + slopes[1] * (position - coordinates[1])
    elseif position >= coordinates[count] && cell == count - 1
        return values[count] + slopes[count] * (position - coordinates[count])
    end
    width = coordinates[cell + 1] - coordinates[cell]
    s = (position - coordinates[cell]) / width
    return (2s^3 - 3s^2 + 1) * values[cell] + (s^3 - 2s^2 + s) * width * slopes[cell] +
        (3s^2 - 2s^3) * values[cell + 1] + (s^3 - s^2) * width * slopes[cell + 1]
end

# 1차원 3차 Hermite 기저의 무게: 구간 [x_k, x_{k+1}]에서 (값 k, 값 k+1, 기울기 k, 기울기 k+1)에 곱하는 수.
# 표 밖 (첫 구간 왼쪽, 끝 구간 오른쪽)은 끝 마디의 값과 기울기로 곧게 늘린다.
function fem_hermite_weights(coordinates, position, cell)
    count = length(coordinates)
    if position < coordinates[1] && cell == 1
        return 1.0, 0.0, position - coordinates[1], 0.0
    elseif position > coordinates[count] && cell == count - 1
        return 0.0, 1.0, 0.0, position - coordinates[count]
    end
    width = coordinates[cell + 1] - coordinates[cell]
    s = (position - coordinates[cell]) / width
    return 2s^3 - 3s^2 + 1, 3s^2 - 2s^3, (s^3 - 2s^2 + s) * width, (s^3 - s^2) * width
end

# 한 마디의 좌우 두 구간씩으로 수정 Akima 기울기를 구한다. ee_makima_slopes와 같은 식이다.
@inline function fem_knot_slope(far_left, left, right, far_right)
    right_weight = abs(far_right - right) + abs(far_right + right) / 2
    left_weight = abs(left - far_left) + abs(left + far_left) / 2
    total = right_weight + left_weight
    if total > 0
        return (right_weight * left + left_weight * right) / total
    end
    return 0.0
end

# 보간 구간 양 끝에서 필요한 다섯 할선의 기울기만 구한다.
@inline function fem_cell_endpoints(line, axis, cell)
    count = length(axis)
    left = line[cell]
    right = line[cell + 1]
    middle = (right - left) / (axis[cell + 1] - axis[cell])
    if count == 2
        return (left, right, middle, middle)
    end
    if cell > 1
        before = (left - line[cell - 1]) / (axis[cell] - axis[cell - 1])
    else
        after = (line[cell + 2] - right) / (axis[cell + 2] - axis[cell + 1])
        before = 2 * middle - after
    end
    if cell + 1 < count
        after = (line[cell + 2] - right) / (axis[cell + 2] - axis[cell + 1])
    else
        after = 2 * middle - before
    end
    if cell > 2
        earlier = (line[cell - 1] - line[cell - 2]) / (axis[cell - 1] - axis[cell - 2])
    else
        earlier = 2 * before - middle
    end
    if cell + 2 < count
        later = (line[cell + 3] - line[cell + 2]) / (axis[cell + 3] - axis[cell + 2])
    else
        later = 2 * after - middle
    end
    slope_left = fem_knot_slope(earlier, before, middle, after)
    slope_right = fem_knot_slope(before, middle, after, later)
    return (left, right, slope_left, slope_right)
end

# 한 축의 값을 양 끝의 값 둘과 미분 둘로 바꾼다. 다음 축은 네 값에 각각 작용한다.
# 값을 먼저 보간하지 않으므로 축을 따라 차례로 미분한 원래 교차 미분이 남는다.
function fem_endpoint_axis(values::Array{Float64, N}, axis, cell, ::Val{dim}) where {N, dim}
    shape = size(values)
    result = Array{Float64}(undef, Base.setindex(shape, 4, dim))
    for index in CartesianIndices(Base.setindex(shape, 1, dim))
        selectors = ntuple(i -> i == dim ? Colon() : index[i], Val(N))
        line = view(values, selectors...)
        endpoints = fem_cell_endpoints(line, axis, cell)
        for i in 1:4
            slot = Base.setindex(Tuple(index), i, dim)
            result[slot...] = endpoints[i]
        end
    end
    return result
end

# 같은 점에서 같은 축의 기울기를 한 번만 구한다. 격자의 모든 도함수를 별도로 저장하지 않는다.
function fem_smooth_cell(block::Array{Float64, N}, stencils, weights) where N
    values = block
    for dim in 1:N
        values = fem_endpoint_axis(values, stencils[dim][2], stencils[dim][4], Val(dim))
    end
    total = 0.0
    for subset in 0:(2^N - 1)
        for corner in 0:(2^N - 1)
            index = ntuple(Val(N)) do dim
                upper = (corner >> (dim - 1)) & 1
                slope = (subset >> (dim - 1)) & 1
                1 + upper + 2 * slope
            end
            weight = 1.0
            for dim in 1:N
                weight *= weights[dim][index[dim]]
            end
            if weight != 0
                total += weight * values[index...]
            end
        end
    end
    return total
end

"""
    fem_interpolate(table, point)

표 `table`의 값 F(point)다.

- 직선: 축마다 F = F_k + (F_{k+1} − F_k)(x − x_k)/(x_{k+1} − x_k) (여러 축은 곱 꼴).
- smooth: 축마다 3차 Hermite 기저의 곱 F = Σ_구석 Σ_S Π_d h_d · ∂^S F. 격자점의 미분 ∂F/∂x_d는 d축을 따라 수정 Akima
  (`ee_makima_slopes`)로, 교차 미분 ∂²F/∂x_d∂x_e는 ∂F/∂x_d에 다시 e축 수정 Akima를 적용해 구한다 (MATLAB `makima`
  격자 보간과 같은 꼴).

표 밖은 `FEMTable`의 `extrapolation`을 따른다.
"""
function fem_interpolate(table::FEMTable, point)
    dimensions = length(table.axes)
    stencils = [fem_axis_stencil(table, d, point[d]) for d in 1:dimensions]
    block = table.values[(stencil[1] for stencil in stencils)...]
    if !table.smooth
        for d in 1:dimensions
            _, coordinates, position, cell = stencils[d]
            width = size(block, 1)
            rest = size(block)[2:end]
            flat = reshape(block, width, :)
            reduced = [fem_line_value(coordinates, view(flat, :, column), position, cell, false)
                       for column in axes(flat, 2)]
            block = isempty(rest) ? reduced : reshape(reduced, rest)
        end
        return block[1]
    end
    weights = [fem_hermite_weights(stencils[d][2], stencils[d][3], stencils[d][4]) for d in 1:dimensions]
    return fem_smooth_cell(block, stencils, weights)
end

"""
    fem_gradient(table, point, d)

표 값의 x_d 방향 기울기 ∂F/∂x_d (point에서)다. 직선 보간은 조각마다 일정한 기울기 (구간 경계에서는 오른쪽 구간)이고,
끝 값 고정 바깥에서는 0이다. smooth는 중앙 차분 (간격 = 축 폭의 1e-7)으로 구한다.
"""
function fem_gradient(table::FEMTable, point, d)
    axis = table.axes[d]
    position = Float64(point[d])
    if table.clamp && !table.periodic[d] && (position < axis[1] || position > axis[end])
        return 0.0
    end
    if table.smooth
        step = 1e-7 * (axis[end] - axis[1])
        upper = collect(Float64, point)
        lower = collect(Float64, point)
        upper[d] += step
        lower[d] -= step
        return (fem_interpolate(table, upper) - fem_interpolate(table, lower)) / (2step)
    end
    # 직선 보간은 x_d에 대해 구간마다 1차식이다: 구간 양 끝 격자의 값으로 기울기를 낸다.
    stencil = fem_axis_stencil(table, d, position)
    low = collect(Float64, point)
    high = collect(Float64, point)
    low[d] = stencil[2][1]
    high[d] = stencil[2][2]
    return (fem_interpolate(table, high) - fem_interpolate(table, low)) / (stencil[2][2] - stencil[2][1])
end

"""
    fem_grid_derivative(values, axis, d; periodic=false)

격자점에서 d번 축 방향 미분 표를 만든다 (측정 문서 1절). 안쪽 점은 (F_{k+1} − F_{k−1})/(x_{k+1} − x_{k−1}), 양 끝은 한쪽
차분 (F₂ − F₁)/(x₂ − x₁)이다. 주기 축은 첫 점과 마지막 점 (같은 점)도 이웃 점 x₂와 x_{n−1} − P로 중앙 차분한다.
"""
function fem_grid_derivative(values::AbstractArray, axis, d; periodic=false)
    count = length(axis)
    result = similar(Array{Float64}(values))
    for k in 1:count
        if periodic && (k == 1 || k == count)
            period = axis[end] - axis[1]
            after = selectdim(values, d, 2)
            before = selectdim(values, d, count - 1)
            slope = (after .- before) ./ (axis[2] - (axis[count - 1] - period))
        elseif k == 1
            slope = (selectdim(values, d, 2) .- selectdim(values, d, 1)) ./ (axis[2] - axis[1])
        elseif k == count
            slope = (selectdim(values, d, count) .- selectdim(values, d, count - 1)) ./ (axis[count] - axis[count - 1])
        else
            slope = (selectdim(values, d, k + 1) .- selectdim(values, d, k - 1)) ./ (axis[k + 1] - axis[k - 1])
        end
        selectdim(result, d, k) .= slope
    end
    return result
end

"""
    fem_akima_grid_derivative(values, axis, d)

격자점에서 d번 축 방향으로 원래 Akima (수정하지 않은 식)의 기울기 표를 만든다 (유도기 미분 표, 측정 문서 5절).
구간 기울기 m_k에서 t_k = (|m_{k+1} − m_k| m_{k−1} + |m_{k−1} − m_{k−2}| m_k)/(|m_{k+1} − m_k| + |m_{k−1} − m_{k−2}|)이고,
두 무게가 모두 0이면 (m_{k−1} + m_k)/2다. 양 끝은 구간 기울기를 두 개씩 직선으로 늘린다.
"""
function fem_akima_grid_derivative(values::AbstractArray, axis, d)
    count = length(axis)
    result = similar(Array{Float64}(values))
    flat = reshape(permutedims(Array{Float64}(values), vcat(d, setdiff(1:ndims(values), d))), count, :)
    slopes_flat = similar(flat)
    for column in axes(flat, 2)
        secants = diff(flat[:, column]) ./ diff(axis)
        if count == 2
            slopes_flat[:, column] .= secants[1]
            continue
        end
        first = 2secants[1] - secants[2]
        last = 2secants[end] - secants[end - 1]
        extended = vcat(2first - secants[1], first, secants, last, 2last - secants[end])
        for k in 1:count
            # 마디 k의 왼쪽 구간 기울기는 extended[k + 1], 오른쪽은 extended[k + 2]다.
            right_weight = abs(extended[k + 3] - extended[k + 2])
            left_weight = abs(extended[k + 1] - extended[k])
            total = right_weight + left_weight
            if total > 0
                slopes_flat[k, column] = (right_weight * extended[k + 1] + left_weight * extended[k + 2]) / total
            else
                slopes_flat[k, column] = (extended[k + 1] + extended[k + 2]) / 2
            end
        end
    end
    order = vcat(d, setdiff(1:ndims(values), d))
    shape = size(values)[order]
    result .= permutedims(reshape(slopes_flat, shape), invperm(order))
    return result
end

"""
    fem_park(electrical_rad, a, b, c)

Park 변환 (d, q, 0) = ((2/3) Σ x_k cos(θ_e − 2πk/3), −(2/3) Σ x_k sin(θ_e − 2πk/3), (1/3) Σ x_k), k = 0, 1, 2다.
"""
function fem_park(electrical_rad, a, b, c)
    d = (2 / 3) * (cos(electrical_rad) * a + cos(electrical_rad - 2pi / 3) * b + cos(electrical_rad + 2pi / 3) * c)
    q = -(2 / 3) * (sin(electrical_rad) * a + sin(electrical_rad - 2pi / 3) * b + sin(electrical_rad + 2pi / 3) * c)
    return d, q, (a + b + c) / 3
end

"""
    fem_inverse_park(electrical_rad, d, q, zero)

역 Park 변환 x_k = d cos(θ_e − 2πk/3) − q sin(θ_e − 2πk/3) + x_0, k = 0, 1, 2다.
"""
function fem_inverse_park(electrical_rad, d, q, zero)
    a = cos(electrical_rad) * d - sin(electrical_rad) * q + zero
    b = cos(electrical_rad - 2pi / 3) * d - sin(electrical_rad - 2pi / 3) * q + zero
    c = cos(electrical_rad + 2pi / 3) * d - sin(electrical_rad + 2pi / 3) * q + zero
    return a, b, c
end

"""
    fem_park_rule(rule, pole_pairs)

Park 규칙 (측정 문서 1절)에서 표를 읽는 좌표 변환 (기계각 오프셋 [rad], q 부호)을 낸다. 표는 (i_d, s·i_q, θ + Δθ)로 읽고
q축 자속은 s를 곱한다.

| 규칙 | s | Δθ |
|---|---|---|
| `:q_lead_a_d` (q 앞섬, A상이 d축) | +1 | 0 |
| `:q_lead_a_q` (q 앞섬, A상이 q축) | +1 | +π/(2N) |
| `:d_lead_a_d` (d 앞섬, A상이 d축) | −1 | 0 |
| `:d_lead_a_q` (d 앞섬, A상이 q축) | −1 | −π/(2N) |
"""
function fem_park_rule(rule, pole_pairs)
    if rule == :q_lead_a_d
        return 0.0, 1.0
    elseif rule == :q_lead_a_q
        return pi / (2 * pole_pairs), 1.0
    elseif rule == :d_lead_a_d
        return 0.0, -1.0
    elseif rule == :d_lead_a_q
        return -pi / (2 * pole_pairs), -1.0
    end
    throw(ArgumentError("park_rule must be :q_lead_a_d, :q_lead_a_q, :d_lead_a_d or :d_lead_a_q"))
end

"""
    fem_polar_to_dq_derivatives(d_current, d_advance, currents_A, advances_rad, current_dim, advance_dim)

극좌표 미분 표 (∂F/∂I, ∂F/∂β)를 격자점에서 (∂F/∂i_d, ∂F/∂i_q)로 바꾼다 (i_d = −I sin β, i_q = I cos β):

    ∂F/∂i_d = −sin β ∂F/∂I − (cos β / I) ∂F/∂β,   ∂F/∂i_q = cos β ∂F/∂I − (sin β / I) ∂F/∂β

I = 0인 줄은 다음 I 줄의 값을 복사한다.
"""
function fem_polar_to_dq_derivatives(d_current, d_advance, currents_A, advances_rad, current_dim, advance_dim)
    by_d = similar(d_current)
    by_q = similar(d_current)
    for index in CartesianIndices(d_current)
        current = currents_A[index[current_dim]]
        advance = advances_rad[index[advance_dim]]
        if current == 0
            continue
        end
        by_d[index] = -sin(advance) * d_current[index] - cos(advance) / current * d_advance[index]
        by_q[index] = cos(advance) * d_current[index] - sin(advance) / current * d_advance[index]
    end
    for k in eachindex(currents_A)
        if currents_A[k] == 0
            if k == length(currents_A)
                throw(ArgumentError("current magnitude vector must not end at 0"))
            end
            selectdim(by_d, current_dim, k) .= selectdim(by_d, current_dim, k + 1)
            selectdim(by_q, current_dim, k) .= selectdim(by_q, current_dim, k + 1)
        end
    end
    return by_d, by_q
end

"""
    fem_nested_array(value)

케이스 파일의 중첩 배열 (value[i][j]…)이나 Julia 배열을 Float64 배열로 바꾼다. 중첩 배열의 바깥 번호가 첫 축이다.
"""
function fem_nested_array(value)
    if value isa AbstractArray && !(eltype(value) <: AbstractArray) && !(eltype(value) == Any)
        return Array{Float64}(value)
    end
    if value isa AbstractVector && !isempty(value) && first(value) isa AbstractVector
        parts = [fem_nested_array(part) for part in value]
        inner = size(parts[1])
        if any(size(part) != inner for part in parts)
            throw(ArgumentError("nested table rows must have equal sizes"))
        end
        result = zeros(length(parts), inner...)
        for (k, part) in enumerate(parts)
            selectdim(result, 1, k) .= part
        end
        return result
    end
    return Float64.(collect(value))
end

# 작은 연립식 M y = b를 부분 피벗 가우스 소거로 푼다. 피벗이 0이면 오류다.
function fem_solve(matrix::AbstractMatrix, rhs::AbstractVector)
    size_n = length(rhs)
    work = Matrix{Float64}(matrix)
    result = Vector{Float64}(rhs)
    scale = max(maximum(abs, work), 1e-300)
    for column in 1:size_n
        pivot = column - 1 + argmax(abs.(work[column:size_n, column]))
        if abs(work[pivot, column]) <= 1e-14 * scale
            throw(ArgumentError("FEM machine inductance matrix is singular"))
        end
        if pivot != column
            work[[column, pivot], :] = work[[pivot, column], :]
            result[[column, pivot]] = result[[pivot, column]]
        end
        for row in (column + 1):size_n
            factor = work[row, column] / work[column, column]
            work[row, :] .-= factor .* work[column, :]
            result[row] -= factor * result[column]
        end
    end
    for row in size_n:-1:1
        known = 0.0
        for column in (row + 1):size_n
            known += work[row, column] * result[column]
        end
        result[row] = (result[row] - known) / work[row, row]
    end
    return result
end
