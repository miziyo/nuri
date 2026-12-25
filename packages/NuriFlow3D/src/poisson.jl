# 변수 계수 압력 방정식 ∇·(μ₀ ∇φ) = ∇·u* 의 풀이: 다중격자 전처리 켤레 기울기법 (MGPCG).
#
# 칸 I의 이산식 (양변에 h²를 곱한 꼴):
#   Σ_d [ L(I+e_d, d) (φ(I+e_d) − φ(I)) + L(I, d) (φ(I−e_d) − φ(I)) ] = b(I) = h² (∇·u*)(I)
# L(I, d)는 칸 I의 d 방향 아래 면 계수 (μ₀, 영역 경계 면은 0)다.

"""
    PoissonLevel

다중격자 한 층. `factor`는 바로 위 (가는) 층에서 방향마다 칸을 몇 개씩 묶었는지 (1 또는 2)이다.
`face_coefficient` L (무차원), `inverse_diagonal` 1/D (D = −Σ L, 고립 칸은 0),
풀이 배열 `solution`, 오른쪽 `source`, 잔차 `residual`.
`periodic_axes`는 되풀이되는 축이다. 유령 칸에 반대쪽 값을 넣고 연산자를 부른다.
`anchors`는 영역 안쪽에서 φ = 0인 면에 닿은 칸과 그 면의 계수다 (비스듬한 압력 포트). A에 −(계수) φ를 더한다.
"""
struct PoissonLevel
    dims::NTuple{3, Int}
    factor::NTuple{3, Int}
    face_coefficient::Array{Float64, 4}
    inverse_diagonal::Array{Float64, 3}
    solution::Array{Float64, 3}
    source::Array{Float64, 3}
    residual::Array{Float64, 3}
    anchors::Vector{Pair{CartesianIndex{3}, Float64}}
    periodic_axes::Vector{Int}
end

function PoissonLevel(dims::NTuple{3, Int}, factor::NTuple{3, Int}=(1, 1, 1); anchors=Pair{CartesianIndex{3}, Float64}[], periodic_axes=Int[])
    size3 = (dims[1] + 2, dims[2] + 2, dims[3] + 2)
    return PoissonLevel(dims, factor, zeros((size3..., 3)), zeros(size3), zeros(size3), zeros(size3), zeros(size3), anchors, periodic_axes)
end

level_cells(level::PoissonLevel) = CartesianIndices((2:level.dims[1] + 1, 2:level.dims[2] + 1, 2:level.dims[3] + 1))

# 줄이 이보다 짧으면 줄마다 드는 준비가 계산보다 크다.
const SHORTEST_ROW = 8

# 줄을 x 방향으로 잡는가. x 방향이 얇은 영역 (2D 문제)에서는 y 방향으로 잡는다.
has_rows_along_x(level::PoissonLevel) = level.dims[1] >= min(SHORTEST_ROW, level.dims[2])

"""
    for_each_cell_row(visit, level)

층의 칸을 줄로 나눠 줄마다 `visit(배열 자리의 범위)`를 부른다. 줄은 여러 스레드에 나눈다.
"""
function for_each_cell_row(visit, level::PoissonLevel)
    places = LinearIndices(level.solution)
    if has_rows_along_x(level)
        threaded_rows(level_cells(level)) do iy, iz
            first_cell = places[2, iy, iz]
            visit(first_cell:(first_cell + level.dims[1] - 1))
        end
    else
        step = size(level.solution, 1)
        threaded_rows(cells_across_y(level)) do ix, iz
            first_cell = places[ix, 2, iz]
            visit(first_cell:step:(first_cell + step * (level.dims[2] - 1)))
        end
    end
    return nothing
end

# 적흑 색 하나의 칸만 줄마다 부른다. 색은 번호의 합 (i + j + k)의 홀짝이다.
function for_each_color_row(visit, level::PoissonLevel, color::Integer)
    places = LinearIndices(level.solution)
    if has_rows_along_x(level)
        threaded_rows(level_cells(level)) do iy, iz
            first_cell = places[2, iy, iz]
            visit((first_cell + mod(color - iy - iz, 2)):2:(first_cell + level.dims[1] - 1))
        end
    else
        step = size(level.solution, 1)
        threaded_rows(cells_across_y(level)) do ix, iz
            first_cell = places[ix, 2, iz]
            visit((first_cell + step * mod(color - ix - iz, 2)):(2 * step):(first_cell + step * (level.dims[2] - 1)))
        end
    end
    return nothing
end

# y 방향 줄의 자리 (x, z 번호). `threaded_rows`는 뒤의 두 번호를 넘긴다.
cells_across_y(level::PoissonLevel) = CartesianIndices((2:level.dims[2] + 1, 2:level.dims[1] + 1, 2:level.dims[3] + 1))

"""
    MultigridPoisson

다중격자 층 목록 (가는 층부터)과 켤레 기울기법 작업 배열.
`fixed_pressure_sides`는 압력을 정해 둔 영역 경계 (축, `:lower` 또는 `:upper`)다. 그 면의 계수는 칸 중심에서 면까지가
반 칸이므로 2 L로 주고, 경계 값 φ_b는 풀이 배열의 유령 칸에 넣는다. 보정 배열의 유령 칸은 0이라 경계 값이 유지된다.
"""
struct MultigridPoisson
    levels::Vector{PoissonLevel}
    search_direction::Array{Float64, 3}
    operator_product::Array{Float64, 3}
    preconditioned::Array{Float64, 3}
    pre_smoothing::Int
    post_smoothing::Int
    fixed_pressure_sides::Vector{Tuple{Int, Symbol}}
end

"""
    MultigridPoisson(grid, fluid_fraction; minimum_cells=4, smoothing=2)

가는 층의 면 계수 L = μ₀ (영역 경계 면은 0)에서 거친 층을 만든다.
칸 수가 짝수이고 `minimum_cells`의 두 배 이상인 방향만 둘씩 묶는다 (얇은 영역은 그 방향을 그대로 둔다).
묶을 방향이 없으면 멈춘다.

거친 층 계수 (유한 체적 전도도 G = L A / d의 병렬 합): L_c = (1/f_d) Σ (거친 면에 닿는 가는 면의 L).
f_d는 d 방향 묶음 수다. 등방 묶음 (f = 2)이면 가는 면 4개의 합의 절반이다.
`anchors`는 φ = 0인 안쪽 면에 닿은 칸 => 계수 목록이다 (칸마다 하나, `PoissonLevel`).
"""
function MultigridPoisson(grid::StaggeredGrid, fluid_fraction::Array{Float64, 4}; minimum_cells::Integer=2, smoothing::Integer=2,
                          fixed_pressure_sides=Tuple{Int, Symbol}[], anchors=Pair{CartesianIndex{3}, Float64}[], periodic_axes=Int[])
    finest = PoissonLevel(grid.dims; anchors=anchors, periodic_axes=periodic_axes)
    set_finest_coefficients!(finest, fluid_fraction, fixed_pressure_sides)
    levels = [finest]
    while true
        current = levels[end].dims
        factor = [1, 1, 1]
        for d in 1:3
            if iseven(current[d]) && current[d] >= 2 * minimum_cells
                factor[d] = 2
            end
        end
        if factor == [1, 1, 1]
            break
        end
        coarse_dims = (current[1] ÷ factor[1], current[2] ÷ factor[2], current[3] ÷ factor[3])
        coarse = PoissonLevel(coarse_dims, Tuple(factor); anchors=coarse_anchors(levels[end], factor), periodic_axes=periodic_axes)
        restrict_coefficients!(coarse, levels[end])
        push!(levels, coarse)
    end
    for level in levels
        update_inverse_diagonal!(level)
    end
    size3 = size(finest.solution)
    return MultigridPoisson(levels, zeros(size3), zeros(size3), zeros(size3), smoothing, smoothing, fixed_pressure_sides)
end

# 가는 층 면 계수 L = μ₀. 영역 경계 면 (번호 2와 N+2)과 유령 면은 0: 경계에서 ∂φ/∂n = 0.
# 압력을 정한 경계 (`fixed_pressure_sides`)만 받은 계수를 그대로 둔다.
function set_finest_coefficients!(finest::PoissonLevel, fluid_fraction::Array{Float64, 4}, fixed_pressure_sides)
    finest.face_coefficient .= fluid_fraction
    for d in 1:3
        selector = Any[Colon(), Colon(), Colon()]
        for index in (1, 2, finest.dims[d] + 2)
            if (index == 2 && (d, :lower) in fixed_pressure_sides) || (index > 2 && (d, :upper) in fixed_pressure_sides)
                continue
            end
            selector[d] = index:index
            view(finest.face_coefficient, selector..., d) .= 0.0
        end
        # 되풀이되는 축: 면 2와 N+2는 같은 면이다. 칸이 하나뿐이면 자기 자신과 맞닿으므로 0으로 둔다.
        if d in finest.periodic_axes && finest.dims[d] > 1
            for index in (2, finest.dims[d] + 2)
                selectdim(view(finest.face_coefficient, :, :, :, d), d, index) .= selectdim(view(fluid_fraction, :, :, :, d), d, 2)
            end
        end
    end
    return finest
end

"""
    update_coefficients!(poisson, fluid_fraction) -> poisson

몸이 움직여 μ₀가 바뀌었을 때 모든 층의 면 계수와 대각 역수를 다시 만든다 (층 구조는 그대로).
"""
function update_coefficients!(poisson::MultigridPoisson, fluid_fraction::Array{Float64, 4})
    levels = poisson.levels
    set_finest_coefficients!(levels[1], fluid_fraction, poisson.fixed_pressure_sides)
    for n in 2:length(levels)
        restrict_coefficients!(levels[n], levels[n - 1])
    end
    for level in levels
        update_inverse_diagonal!(level)
    end
    return poisson
end

# 거친 층의 φ = 0 면 계수. 면 계수와 같이 자식의 합을 묶음 수로 나눈다.
function coarse_anchors(fine::PoissonLevel, factor)
    totals = Dict{CartesianIndex{3}, Float64}()
    for (cell, coefficient) in fine.anchors
        parent = CartesianIndex(ntuple(d -> factor[d] == 2 ? (cell[d] + 2) ÷ 2 : cell[d], 3))
        totals[parent] = get(totals, parent, 0.0) + coefficient / maximum(factor)
    end
    return sort!(collect(totals); by=first)
end

# 거친 칸 Ic의 첫 자식 칸 번호 (가는 층): 묶는 방향은 2 Ic − 2, 아니면 Ic.
function child_start(coarse::PoissonLevel, coarse_cell::CartesianIndex{3})
    return CartesianIndex(coarse.factor[1] == 2 ? 2 * coarse_cell[1] - 2 : coarse_cell[1],
                          coarse.factor[2] == 2 ? 2 * coarse_cell[2] - 2 : coarse_cell[2],
                          coarse.factor[3] == 2 ? 2 * coarse_cell[3] - 2 : coarse_cell[3])
end

# 자식 칸의 상대 번호 범위.
child_offsets(coarse::PoissonLevel) = CartesianIndices((0:coarse.factor[1] - 1, 0:coarse.factor[2] - 1, 0:coarse.factor[3] - 1))

# 거친 칸 줄 (iy, iz)의 자식 줄마다 `visit(그 줄의 첫 자식 칸 자리)`를 부른다.
function for_each_child_row(visit, coarse::PoissonLevel, fine_places, iy::Integer, iz::Integer)
    start = child_start(coarse, CartesianIndex(2, iy, iz))
    for shift_z in 0:(coarse.factor[3] - 1), shift_y in 0:(coarse.factor[2] - 1)
        visit(fine_places[start[1], start[2] + shift_y, start[3] + shift_z])
    end
    return nothing
end

# 거친 면의 계수: 그 위에 있는 가는 면 계수의 합을 d 방향 묶음 수로 나눈다.
function restrict_coefficients!(coarse::PoissonLevel, fine::PoissonLevel)
    for d in 1:3
        # d 방향의 면은 칸보다 하나 많다.
        last_index = (coarse.dims[1] + 1 + (d == 1), coarse.dims[2] + 1 + (d == 2), coarse.dims[3] + 1 + (d == 3))
        children = CartesianIndices((0:(d == 1 ? 0 : coarse.factor[1] - 1), 0:(d == 2 ? 0 : coarse.factor[2] - 1), 0:(d == 3 ? 0 : coarse.factor[3] - 1)))
        threaded_slabs(CartesianIndices((2:last_index[1], 2:last_index[2], 2:last_index[3]))) do coarse_cell
            start = child_start(coarse, coarse_cell)
            total = 0.0
            @inbounds for shift in children
                total += fine.face_coefficient[start + shift, d]
            end
            @inbounds coarse.face_coefficient[coarse_cell, d] = total / coarse.factor[d]
        end
    end
    return coarse
end

function update_inverse_diagonal!(level::PoissonLevel)
    coefficient, inverse_diagonal = level.face_coefficient, level.inverse_diagonal
    _, step_y, step_z = index_steps(inverse_diagonal)
    component_step = length(inverse_diagonal)
    for_each_cell_row(level) do cells
        @inbounds @simd ivdep for cell in cells
            in_y, in_z = cell + component_step, cell + 2 * component_step
            diagonal = -(coefficient[cell] + coefficient[cell + 1])
            diagonal -= coefficient[in_y] + coefficient[in_y + step_y]
            diagonal -= coefficient[in_z] + coefficient[in_z + step_z]
            inverse_diagonal[cell] = ifelse(abs(diagonal) > 1e-12, 1 / diagonal, 0.0)
        end
    end
    for (cell, coefficient) in level.anchors
        inverse = level.inverse_diagonal[cell]
        level.inverse_diagonal[cell] = 1 / ((inverse == 0 ? 0.0 : 1 / inverse) - coefficient)
    end
    return level
end

function wrap_level!(field, level::PoissonLevel)
    for axis in level.periodic_axes
        wrap_layers!(field, level.dims, axis)
    end
    return field
end

"""
    apply_operator!(result, level, field) -> result

result = A φ (모든 안쪽 칸).
"""
function apply_operator!(result, level::PoissonLevel, field)
    wrap_level!(field, level)
    coefficient = level.face_coefficient
    _, step_y, step_z = index_steps(field)
    component_step = length(field)
    for_each_cell_row(level) do cells
        @inbounds @simd ivdep for cell in cells
            in_y, in_z = cell + component_step, cell + 2 * component_step
            here = field[cell]
            total = coefficient[cell + 1] * (field[cell + 1] - here)
            total += coefficient[cell] * (field[cell - 1] - here)
            total += coefficient[in_y + step_y] * (field[cell + step_y] - here)
            total += coefficient[in_y] * (field[cell - step_y] - here)
            total += coefficient[in_z + step_z] * (field[cell + step_z] - here)
            total += coefficient[in_z] * (field[cell - step_z] - here)
            result[cell] = total
        end
    end
    for (cell, anchor) in level.anchors
        result[cell] -= anchor * field[cell]
    end
    return result
end

function compute_residual!(level::PoissonLevel)
    apply_operator!(level.residual, level, level.solution)
    (; residual, source) = level
    for_each_cell_row(level) do cells
        @inbounds @simd ivdep for cell in cells
            residual[cell] = source[cell] - residual[cell]
        end
    end
    return level
end

"""
    smooth!(level, sweeps, order)

적흑 Gauss–Seidel. 칸 (i+j+k)의 홀짝으로 색을 나눈다. 같은 색 칸은 서로 이웃이 아니므로 동시에 갱신한다:
φ(I) ← (b(I) − Σ L φ_이웃) / D(I).
`order = :red_first` (전 평활) 또는 `:black_first` (후 평활, 대칭 V 순환을 만든다).
"""
function smooth!(level::PoissonLevel, sweeps::Integer, order::Symbol)
    colors = order == :red_first ? (0, 1) : (1, 0)
    for sweep in 1:sweeps
        for color in colors
            smooth_color!(level, color)
        end
    end
    return level
end

function smooth_color!(level::PoissonLevel, color::Integer)
    coefficient = level.face_coefficient
    field = level.solution
    wrap_level!(field, level)
    source, inverse_diagonal = level.source, level.inverse_diagonal
    _, step_y, step_z = index_steps(field)
    component_step = length(field)
    for_each_color_row(level, color) do cells
        @inbounds @simd ivdep for cell in cells
            in_y, in_z = cell + component_step, cell + 2 * component_step
            neighbor_sum = coefficient[cell + 1] * field[cell + 1]
            neighbor_sum += coefficient[cell] * field[cell - 1]
            neighbor_sum += coefficient[in_y + step_y] * field[cell + step_y]
            neighbor_sum += coefficient[in_y] * field[cell - step_y]
            neighbor_sum += coefficient[in_z + step_z] * field[cell + step_z]
            neighbor_sum += coefficient[in_z] * field[cell - step_z]
            # 고립 칸 (몸 안)은 그대로 둔다.
            inverse = inverse_diagonal[cell]
            field[cell] = ifelse(inverse == 0.0, field[cell], (source[cell] - neighbor_sum) * inverse)
        end
    end
    return nothing
end

function restrict_residual!(coarse::PoissonLevel, fine::PoissonLevel)
    source, residual = coarse.source, fine.residual
    coarse_places, fine_places = LinearIndices(source), LinearIndices(residual)
    threaded_rows(level_cells(coarse)) do iy, iz
        coarse_start = coarse_places[2, iy, iz]
        @inbounds for cell in coarse_start:(coarse_start + coarse.dims[1] - 1)
            source[cell] = 0.0
        end
        for_each_child_row(coarse, fine_places, iy, iz) do fine_start
            add_child_row!(source, residual, coarse_start, fine_start, coarse.dims[1], coarse.factor[1])
        end
    end
    return coarse
end

# 자식 칸 한 줄의 값을 거친 칸에 더한다.
function add_child_row!(source, residual, coarse_start, fine_start, count, factor)
    if factor == 2
        @inbounds @simd ivdep for n in 0:(count - 1)
            source[coarse_start + n] = (source[coarse_start + n] + residual[fine_start + 2n]) + residual[fine_start + 2n + 1]
        end
    else
        @inbounds @simd ivdep for n in 0:(count - 1)
            source[coarse_start + n] += residual[fine_start + n]
        end
    end
    return nothing
end

function prolong_correction!(fine::PoissonLevel, coarse::PoissonLevel)
    solution, correction = fine.solution, coarse.solution
    coarse_places, fine_places = LinearIndices(correction), LinearIndices(solution)
    threaded_rows(level_cells(coarse)) do iy, iz
        for_each_child_row(coarse, fine_places, iy, iz) do fine_start
            add_parent_row!(solution, correction, fine_start, coarse_places[2, iy, iz], coarse.dims[1], coarse.factor[1])
        end
    end
    return fine
end

# 거친 칸 한 줄의 보정을 자식 칸에 더한다.
function add_parent_row!(solution, correction, fine_start, coarse_start, count, factor)
    if factor == 2
        @inbounds @simd ivdep for n in 0:(count - 1)
            solution[fine_start + 2n] += correction[coarse_start + n]
            solution[fine_start + 2n + 1] += correction[coarse_start + n]
        end
    else
        @inbounds @simd ivdep for n in 0:(count - 1)
            solution[fine_start + n] += correction[coarse_start + n]
        end
    end
    return nothing
end

"""
    v_cycle!(poisson, level_number)

V 순환: 전 평활 → 잔차를 거친 층으로 모음 (자식 칸의 합) → 거친 층 풀이 → 상수 보간으로 보정 → 후 평활.
가장 거친 층은 Gauss–Seidel을 여러 번 한다.
"""
function v_cycle!(poisson::MultigridPoisson, level_number::Integer)
    level = poisson.levels[level_number]
    if level_number == length(poisson.levels)
        coarse_sweeps = 4 * maximum(level.dims)
        smooth!(level, coarse_sweeps, :red_first)
        smooth!(level, coarse_sweeps, :black_first)
        return level
    end
    smooth!(level, poisson.pre_smoothing, :red_first)
    compute_residual!(level)
    coarse = poisson.levels[level_number + 1]
    restrict_residual!(coarse, level)
    coarse.solution .= 0.0
    v_cycle!(poisson, level_number + 1)
    prolong_correction!(level, coarse)
    smooth!(level, poisson.post_smoothing, :black_first)
    return level
end

# z = M⁻¹ r (V 순환 한 번, 초기값 0).
function precondition!(poisson::MultigridPoisson, output, input)
    finest = poisson.levels[1]
    finest.source .= input
    finest.solution .= 0.0
    v_cycle!(poisson, 1)
    output .= finest.solution
    return output
end

function interior_dot(level::PoissonLevel, first, second)
    places = LinearIndices(first)
    total = 0.0
    for iz in 2:(level.dims[3] + 1), iy in 2:(level.dims[2] + 1)
        first_cell = places[2, iy, iz]
        @inbounds @simd for cell in first_cell:(first_cell + level.dims[1] - 1)
            total += first[cell] * second[cell]
        end
    end
    return total
end

function interior_max_abs(level::PoissonLevel, field)
    places = LinearIndices(field)
    largest = 0.0
    for iz in 2:(level.dims[3] + 1), iy in 2:(level.dims[2] + 1)
        first_cell = places[2, iy, iz]
        @inbounds @simd for cell in first_cell:(first_cell + level.dims[1] - 1)
            largest = max(largest, abs(field[cell]))
        end
    end
    return largest
end

"""
    remove_null_space!(poisson, source)

모든 경계가 Neumann이면 A는 상수 φ를 0으로 보낸다. 풀이가 있으려면 Σ b = 0이어야 한다.
활성 칸 (D ≠ 0)의 평균을 빼고, 고립 칸 (몸 안, D = 0)의 b는 0으로 둔다.
압력을 정한 경계나 안쪽 면 (`anchors`)이 있으면 영공간이 없으므로 평균을 빼지 않는다.
"""
function remove_null_space!(poisson::MultigridPoisson, source)
    finest = poisson.levels[1]
    total = 0.0
    active = 0
    for cell in level_cells(finest)
        if finest.inverse_diagonal[cell] != 0.0
            total += source[cell]
            active += 1
        end
    end
    mean = active > 0 && isempty(poisson.fixed_pressure_sides) && isempty(finest.anchors) ? total / active : 0.0
    for cell in level_cells(finest)
        if finest.inverse_diagonal[cell] != 0.0
            source[cell] -= mean
        else
            source[cell] = 0.0
        end
    end
    return mean
end

"""
    solve_poisson!(poisson, solution, source; tolerance, max_iterations=200, coupling=nothing) -> (iterations, residual)

전처리 켤레 기울기법 (Hestenes·Stiefel 1952, 전처리 M⁻¹ = V 순환 한 번).
`solution`은 초기 추정값이며 결과로 덮어쓴다. 잔차 max |b − Aφ| ≤ `tolerance`에서 멈춘다.
`source`는 평균 제거로 바뀔 수 있다. `coupling`은 A에 더하는 낮은 계수 항이다 (떠 있는 몸, `add_coupling!`).
전처리에는 넣지 않는다. 계수가 6이므로 반복이 몇 번만 는다.
"""
function solve_poisson!(poisson::MultigridPoisson, solution, source; tolerance::Real, max_iterations::Integer=200, coupling=nothing)
    finest = poisson.levels[1]
    remove_null_space!(poisson, source)
    residual = finest.residual
    apply_operator!(residual, finest, solution)
    add_coupling!(residual, coupling, solution)
    for_each_cell_row(finest) do cells
        @inbounds @simd ivdep for cell in cells
            residual[cell] = source[cell] - residual[cell]
        end
    end
    residual_norm = interior_max_abs(finest, residual)
    if residual_norm <= tolerance
        return (0, residual_norm)
    end
    # residual 배열은 V 순환이 덮어쓰므로 켤레 기울기법 잔차는 따로 둔다.
    cg_residual = copy(residual)
    direction = poisson.search_direction
    product = poisson.operator_product
    preconditioned = poisson.preconditioned
    precondition!(poisson, preconditioned, cg_residual)
    direction .= preconditioned
    rho = interior_dot(finest, cg_residual, preconditioned)
    for iteration in 1:max_iterations
        apply_operator!(product, finest, direction)
        add_coupling!(product, coupling, direction)
        curvature = interior_dot(finest, direction, product)
        if curvature == 0
            return (iteration, residual_norm)
        end
        advance_solution!(finest, solution, cg_residual, direction, product, rho / curvature)
        residual_norm = interior_max_abs(finest, cg_residual)
        if residual_norm <= tolerance
            return (iteration, residual_norm)
        end
        precondition!(poisson, preconditioned, cg_residual)
        rho_next = interior_dot(finest, cg_residual, preconditioned)
        advance_direction!(finest, direction, preconditioned, rho_next / rho)
        rho = rho_next
    end
    return (max_iterations, residual_norm)
end

# 켤레 기울기법의 두 갱신: x ← x + α p, r ← r − α A p와 p ← z + β p.
function advance_solution!(level::PoissonLevel, solution, residual, direction, product, alpha)
    for_each_cell_row(level) do cells
        @inbounds @simd ivdep for cell in cells
            solution[cell] += alpha * direction[cell]
            residual[cell] -= alpha * product[cell]
        end
    end
    return nothing
end

function advance_direction!(level::PoissonLevel, direction, preconditioned, beta)
    for_each_cell_row(level) do cells
        @inbounds @simd ivdep for cell in cells
            direction[cell] = preconditioned[cell] + beta * direction[cell]
        end
    end
    return nothing
end
