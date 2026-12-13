# 격자 칸을 모드로 고정하고 경계 교차에서 다음 칸으로 바꾼다.

"""
    LookupTable(grids, values; interpolation=:linear, extrapolation=:linear)

1~4개 축의 격자에서 스칼라 출력 `y`를 보간한다. 입력과 출력은 같은 SI 단위
또는 무차원이며 각 격자와 표 값은 해당 신호와 단위를 맞춘다.
`grids`는 실수 벡터의 튜플 또는 벡터이고, `values[i₁,…,i_D]`는 그 격자점의 값이다.
내림차순 격자는 대응하는 표의 축과 함께 뒤집는다.

`:linear`는 축마다 두 점 이상을 사용한다. 칸 c에서
w_d = (v_d − x_d,c)/(x_d,c+1 − x_d,c)이고,
y = Σ_b f[c+b] ∏_d (b_d w_d + (1 − b_d)(1 − w_d))다.
합은 각 칸의 모서리 b ∈ {0,1}^D를 돈다.

`:smooth`는 세 점 이상의 1차원 격자에서 수정 Akima 기울기 d_i를 쓴다.
할선 δ_i = (f_{i+1} − f_i)/(x_{i+1} − x_i)를 양 끝에서 두 칸씩 선형으로
연장한다. w₁ = |δ_{i+1} − δ_i| + |δ_{i+1} + δ_i|/2,
w₂ = |δ_{i−1} − δ_{i−2}| + |δ_{i−1} + δ_{i−2}|/2일 때
d_i = (w₁δ_{i−1} + w₂δ_i)/(w₁ + w₂)이며, 두 가중치가 0이면 d_i = 0이다.
h = x_{c+1} − x_c, s = (u − x_c)/h인 칸에서 3차 Hermite 식은
y = (2s³ − 3s² + 1)f_c + (−2s³ + 3s²)f_{c+1}
    + h((s³ − 2s² + s)d_c + (s³ − s²)d_{c+1})다.

`:linear` 외삽은 끝 칸의 다중선형 식 또는 끝점의 접선 f_i + d_i(u − x_i)를
연장한다. `:nearest`는 입력을 격자 범위로 자르고, `:error`는 범위 밖에서
`ArgumentError`를 던진다. 경계값은 허용한다.

걸음 안에서는 각 축의 칸 모드 k를 고정한다. 아래쪽 외부는 k = 0,
위쪽 외부는 k = N이며 출력에 쓰는 칸은 c = clamp(k, 1, N − 1)이다.
g₊ = u − x_{k+1}의 상승 교차에서 k + 1, g₋ = u − x_k의 하강 교차에서
k − 1로 바꾼다. 격자점에서 시작할 때는 탐침 입력이 향하는 쪽의 칸을 쓴다.
탐침 입력이 시작 입력과 같으면 내부 격자점은 오른쪽 칸, 마지막 격자점은 왼쪽 칸을 쓴다.
"""
struct LookupTable{D} <: Block
    grids::NTuple{D, Vector{Float64}}
    values::Array{Float64, D}
    interpolation::Symbol
    extrapolation::Symbol
    slopes::Vector{Float64}

    function LookupTable(grids, values; interpolation=:linear, extrapolation=:linear)
        if !isa(grids, Union{Tuple, AbstractVector})
            throw(ArgumentError("lookup table grids must be a tuple or vector of real vectors"))
        end
        D = length(grids)
        if D < 1 || D > 4
            throw(ArgumentError("lookup table must have one to four axes"))
        end
        if interpolation ∉ (:linear, :smooth)
            throw(ArgumentError("invalid lookup table interpolation: $interpolation"))
        end
        if interpolation === :smooth && D != 1
            throw(ArgumentError("smooth lookup table interpolation requires one axis"))
        end
        if extrapolation ∉ (:linear, :nearest, :error)
            throw(ArgumentError("invalid lookup table extrapolation: $extrapolation"))
        end
        if !all(grid -> grid isa AbstractVector, grids)
            throw(ArgumentError("lookup table grids must be real vectors"))
        end
        if !isa(values, AbstractArray) || size(values) != map(length, Tuple(grids))
            throw(ArgumentError("lookup table values must match the grid dimensions"))
        end

        minimum_points = interpolation === :smooth ? 3 : 2
        ascending_grids = map(grid -> map(lookup_finite_value, collect(grid)), Tuple(grids))
        table = map(lookup_finite_value, collect(values))
        for (axis, grid) in enumerate(ascending_grids)
            if length(grid) < minimum_points
                throw(ArgumentError("lookup table axis $axis must have at least $minimum_points points"))
            end
            if first(grid) > last(grid)
                reverse!(grid)
                table = reverse(table; dims=axis)
            end
            for i in 2:length(grid)
                if grid[i] <= grid[i - 1]
                    throw(ArgumentError("lookup table axis $axis must be strictly monotonic"))
                end
            end
        end
        slopes = interpolation === :smooth ? lookup_makima_slopes(only(ascending_grids), table) : Float64[]
        return new{D}(ascending_grids, table, interpolation, extrapolation, slopes)
    end
end

function lookup_finite_value(value)
    if !isa(value, Real)
        throw(ArgumentError("lookup table grids and values must contain finite real numbers"))
    end
    number = Float64(value)
    if !isfinite(number)
        throw(ArgumentError("lookup table grids and values must contain finite real numbers"))
    end
    return number
end

function lookup_makima_slopes(grid, values)
    N = length(grid)
    secants = Vector{Float64}(undef, N + 3)

    # δ_j는 secants[j + 2]에 저장한다. 양 끝에 할선 두 개씩을 연장한다.
    for i in 1:(N - 1)
        secants[i + 2] = (values[i + 1] - values[i]) / (grid[i + 1] - grid[i])
    end
    secants[2] = 2 * secants[3] - secants[4]
    secants[1] = 2 * secants[2] - secants[3]
    secants[N + 2] = 2 * secants[N + 1] - secants[N]
    secants[N + 3] = 2 * secants[N + 2] - secants[N + 1]

    slopes = zeros(N)
    for i in 1:N
        previous = secants[i + 1]
        following = secants[i + 2]
        outer_left = secants[i]
        outer_right = secants[i + 3]
        left_weight = abs(outer_right - following) + abs(outer_right + following) / 2
        right_weight = abs(previous - outer_left) + abs(previous + outer_left) / 2
        weight_sum = left_weight + right_weight
        if !iszero(weight_sum)
            slopes[i] = (left_weight * previous + right_weight * following) / weight_sum
        end
    end
    return slopes
end

struct LookupTableMode
    cells::Vector{Int}
end

n_inputs(::LookupTable{D}) where {D} = D
n_outputs(::LookupTable) = 1
has_direct_feedthrough(::LookupTable) = true
n_events(::LookupTable{D}) where {D} = 2 * D
event_directions(block::LookupTable) = repeat([1, -1], n_inputs(block))
event_terminal(block::LookupTable) = fill(true, n_events(block))
simulation_internal_state(block::LookupTable) = LookupTableMode(ones(Int, n_inputs(block)))

function check_lookup_cell(block, axis, k)
    if block.extrapolation === :error && (k == 0 || k == length(block.grids[axis]))
        throw(ArgumentError("lookup table input $axis is outside the table grid"))
    end
    return nothing
end

function lookup_cell(block, axis, u)
    grid = block.grids[axis]
    N = length(grid)
    if u < first(grid)
        k = 0
    elseif u > last(grid)
        k = N
    else
        k = min(searchsortedlast(grid, u; lt=(<)), N - 1)
    end
    check_lookup_cell(block, axis, k)
    return k
end

function lookup_linear_weight(block, axis, cell, u)
    grid = block.grids[axis]
    input_value = u
    if block.extrapolation === :nearest
        input_value = clamp(u, first(grid), last(grid))
    end
    return (input_value - grid[cell]) / (grid[cell + 1] - grid[cell])
end

function lookup_linear_value(block::LookupTable{D}, u, cells) where {D}
    base = ntuple(axis -> clamp(cells[axis], 1, length(block.grids[axis]) - 1), Val(D))
    weights = ntuple(axis -> lookup_linear_weight(block, axis, base[axis], u[axis]), Val(D))

    # 비트 하나가 해당 축의 위쪽 꼭짓점을 선택한다.
    total = 0.0
    for corner in 0:((1 << D) - 1)
        weight = 1.0
        for axis in 1:D
            bit = (corner >> (axis - 1)) & 1
            weight *= bit == 1 ? weights[axis] : 1 - weights[axis]
        end
        indices = ntuple(axis -> base[axis] + ((corner >> (axis - 1)) & 1), Val(D))
        total += weight * block.values[indices...]
    end
    return total
end

function lookup_smooth_value(block::LookupTable{1}, u, k)
    grid = only(block.grids)
    values = block.values
    N = length(grid)

    # 바깥 칸은 경계값을 유지하거나 끝점의 접선을 쓴다.
    if k == 0 || k == N
        endpoint_index = clamp(k, 1, N)
        if block.extrapolation === :nearest
            return values[endpoint_index]
        end
        return values[endpoint_index] + block.slopes[endpoint_index] * (u - grid[endpoint_index])
    end

    # 안쪽 칸의 두 표 값과 기울기를 Hermite 기저로 합친다.
    dx = grid[k + 1] - grid[k]
    fraction = (u - grid[k]) / dx
    h00 = 2 * fraction^3 - 3 * fraction^2 + 1
    h01 = -2 * fraction^3 + 3 * fraction^2
    h10 = fraction^3 - 2 * fraction^2 + fraction
    h11 = fraction^3 - fraction^2
    return h00 * values[k] + h01 * values[k + 1] +
        dx * (h10 * block.slopes[k] + h11 * block.slopes[k + 1])
end

lookup_value(block::LookupTable, u, cells) = lookup_linear_value(block, u, cells)

function lookup_value(block::LookupTable{1}, u, cells)
    if block.interpolation === :smooth
        return lookup_smooth_value(block, u[1], cells[1])
    end
    return lookup_linear_value(block, u, cells)
end

function outputs!(y, block::LookupTable{D}, x, u, t) where {D}
    cells = ntuple(axis -> lookup_cell(block, axis, u[axis]), Val(D))
    y[1] = lookup_value(block, u, cells)
    return nothing
end

function simulation_output!(y, block::LookupTable, x, u, t, mode::LookupTableMode, workspace)
    y[1] = lookup_value(block, u, mode.cells)
    return nothing
end

function event_values!(g, block::LookupTable, x, u, t, mode::LookupTableMode)
    for (axis, grid) in enumerate(block.grids)
        k = mode.cells[axis]
        g[2 * axis - 1] = k < length(grid) ? u[axis] - grid[k + 1] : -1.0
        g[2 * axis] = k > 0 ? u[axis] - grid[k] : 1.0
    end
    return nothing
end

function apply_event!(x, block::LookupTable, u, t, index, mode::LookupTableMode)
    axis = (index + 1) ÷ 2
    k = mode.cells[axis] + (isodd(index) ? 1 : -1)
    check_lookup_cell(block, axis, k)
    mode.cells[axis] = k
    return nothing
end

function refresh_mode!(mode::LookupTableMode, block::LookupTable, x, u, t)
    for (axis, grid) in enumerate(block.grids)
        k = mode.cells[axis]
        lower = k > 0 ? grid[k] : -Inf
        upper = k < length(grid) ? grid[k + 1] : Inf
        if u[axis] < lower || u[axis] > upper
            mode.cells[axis] = lookup_cell(block, axis, u[axis])
        else
            check_lookup_cell(block, axis, k)
        end
    end
    return nothing
end

function start_mode!(mode::LookupTableMode, block::LookupTable, x, u, t, x_probe, u_probe, t_probe)
    for (axis, grid) in enumerate(block.grids)
        input_value = u[axis]
        k = lookup_cell(block, axis, input_value)
        if 1 <= k < length(grid)
            # 마지막 격자점에서 칸 찾기는 왼쪽 칸을 반환한다.
            point_index = input_value == last(grid) ? length(grid) : k
            if input_value == grid[point_index]
                if u_probe[axis] < input_value
                    k = point_index - 1
                elseif u_probe[axis] > input_value
                    k = point_index
                end
            end
        end
        check_lookup_cell(block, axis, k)
        mode.cells[axis] = k
    end
    return nothing
end
