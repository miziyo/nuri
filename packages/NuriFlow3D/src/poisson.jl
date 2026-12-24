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

function restrict_coefficients!(coarse::PoissonLevel, fine::PoissonLevel)
    coarse_faces = CartesianIndices((2:coarse.dims[1] + 2, 2:coarse.dims[2] + 2, 2:coarse.dims[3] + 2))
    for coarse_cell in coarse_faces
        start = child_start(coarse, coarse_cell)
        for d in 1:3
            # 거친 면이 영역 안이어야 한다 (다른 두 방향 번호가 안쪽).
            inside = true
            for e in 1:3
                if e != d && coarse_cell[e] > coarse.dims[e] + 1
                    inside = false
                end
            end
            if !inside
                continue
            end
            # 거친 면 위의 가는 면: d 방향 상대 번호는 0, 다른 방향은 자식 범위 전체.
            total = 0.0
            for shift in child_offsets(coarse)
                if shift[d] != 0
                    continue
                end
                total += fine.face_coefficient[start + shift, d]
            end
            coarse.face_coefficient[coarse_cell, d] = total / coarse.factor[d]
        end
    end
    return coarse
end

function update_inverse_diagonal!(level::PoissonLevel)
    level.inverse_diagonal .= 0.0
    for cell in level_cells(level)
        diagonal = 0.0
        for d in 1:3
            diagonal -= level.face_coefficient[cell, d] + level.face_coefficient[cell + unit_offset(d), d]
        end
        if abs(diagonal) > 1e-12
            level.inverse_diagonal[cell] = 1 / diagonal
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
    threaded_slabs(level_cells(level)) do cell
        total = 0.0
        @inbounds for d in 1:3
            offset = unit_offset(d)
            total += coefficient[cell + offset, d] * (field[cell + offset] - field[cell])
            total += coefficient[cell, d] * (field[cell - offset] - field[cell])
        end
        @inbounds result[cell] = total
    end
    for (cell, anchor) in level.anchors
        result[cell] -= anchor * field[cell]
    end
    return result
end

function compute_residual!(level::PoissonLevel)
    apply_operator!(level.residual, level, level.solution)
    threaded_slabs(level_cells(level)) do cell
        @inbounds level.residual[cell] = level.source[cell] - level.residual[cell]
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
    threaded_slabs(level_cells(level)) do cell
        if (cell[1] + cell[2] + cell[3]) % 2 != color
            return
        end
        @inbounds inverse = level.inverse_diagonal[cell]
        if inverse == 0.0
            return
        end
        neighbor_sum = 0.0
        @inbounds for d in 1:3
            offset = unit_offset(d)
            neighbor_sum += coefficient[cell + offset, d] * field[cell + offset]
            neighbor_sum += coefficient[cell, d] * field[cell - offset]
        end
        @inbounds field[cell] = (level.source[cell] - neighbor_sum) * inverse
    end
    return nothing
end

function restrict_residual!(coarse::PoissonLevel, fine::PoissonLevel)
    threaded_slabs(level_cells(coarse)) do coarse_cell
        start = child_start(coarse, coarse_cell)
        total = 0.0
        @inbounds for child in child_offsets(coarse)
            total += fine.residual[start + child]
        end
        @inbounds coarse.source[coarse_cell] = total
    end
    return coarse
end

function prolong_correction!(fine::PoissonLevel, coarse::PoissonLevel)
    threaded_slabs(level_cells(coarse)) do coarse_cell
        start = child_start(coarse, coarse_cell)
        @inbounds correction = coarse.solution[coarse_cell]
        @inbounds for child in child_offsets(coarse)
            fine.solution[start + child] += correction
        end
    end
    return fine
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
    total = 0.0
    @inbounds for cell in level_cells(level)
        total += first[cell] * second[cell]
    end
    return total
end

function interior_max_abs(level::PoissonLevel, field)
    largest = 0.0
    @inbounds for cell in level_cells(level)
        largest = max(largest, abs(field[cell]))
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
    for cell in level_cells(finest)
        residual[cell] = source[cell] - residual[cell]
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
        alpha = rho / curvature
        for cell in level_cells(finest)
            solution[cell] += alpha * direction[cell]
            cg_residual[cell] -= alpha * product[cell]
        end
        residual_norm = interior_max_abs(finest, cg_residual)
        if residual_norm <= tolerance
            return (iteration, residual_norm)
        end
        precondition!(poisson, preconditioned, cg_residual)
        rho_next = interior_dot(finest, cg_residual, preconditioned)
        beta = rho_next / rho
        rho = rho_next
        for cell in level_cells(finest)
            direction[cell] = preconditioned[cell] + beta * direction[cell]
        end
    end
    return (max_iterations, residual_norm)
end
