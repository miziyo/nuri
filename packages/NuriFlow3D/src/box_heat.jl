# 상자 안 유동의 온도와 부력. 흐름과 온도를 같은 시간 단계로 함께 전진한다.
#   ∂T/∂t + ∇·(u T) = α ∇²T
#   ∂u/∂t + ∇·(u u) = −∇p + ν ∇²u − β (T − T_ref) g   (Boussinesq: 밀도는 부력에서만 온도에 따라 변한다)
# p는 멈춘 유체의 압력 ρ_ref g·x를 뺀 값을 밀도로 나눈 것이다 (m²/s²). 균일 격자의 `FlowSimulation`에서만 쓴다.

"""
    SideHeat(kind, value)

상자 면의 열 조건. `kind = :temperature`이면 `value`는 벽 온도 T_b (K), `:gradient`이면 유체 안쪽으로 들어가는 열유속을
열전도율로 나눈 값 q/k (K/m)이다. `SideHeat(:gradient, 0.0)`은 단열이다.
"""
struct SideHeat
    kind::Symbol
    value::Float64

    function SideHeat(kind::Symbol, value::Real)
        if kind != :temperature && kind != :gradient
            throw(ArgumentError("unknown side heat kind $(repr(kind)); available: :temperature, :gradient"))
        end
        return new(kind, Float64(value))
    end
end

"""
    HeatPatch(axis, side, lower, upper, condition)

상자 면의 일부 (두 모서리 `lower`, `upper` (m) 사이의 네모)에만 주는 열 조건. `side`는 `:lower` 또는 `:upper`다.
칸 면의 중심이 네모 안에 있으면 그 칸에 준다.
"""
struct HeatPatch
    axis::Int
    side::Symbol
    lower::NTuple{3, Float64}
    upper::NTuple{3, Float64}
    condition::SideHeat
end

"""
    BoxHeat(grid; diffusivity, expansion=0.0, reference_temperature, gravity=(0, 0, -9.80665), initial_temperature,
            lower, upper, patches=HeatPatch[])

상자 유동의 온도 상태.

- `diffusivity`: 열확산율 α = k / (ρ c) (m²/s)
- `expansion`: 부피 팽창률 β (1/K). 0이면 온도가 흐름을 바꾸지 않는다.
- `reference_temperature`: 부력이 0인 온도 T_ref (K)
- `initial_temperature`: 처음 온도 (K). 수 또는 함수 `x -> T`
- `lower[a]`, `upper[a]`: a 방향 아래와 위 면의 `SideHeat`. 유입 면에는 들어오는 유체의 온도를 준다.
- `temperature`: 칸 중심 온도 (K), 유령 칸 한 겹을 둔다.
"""
mutable struct BoxHeat
    diffusivity::Float64
    expansion::Float64
    reference_temperature::Float64
    gravity::NTuple{3, Float64}
    temperature::Array{Float64, 3}
    start::Array{Float64, 3}
    rate::Array{Float64, 3}
    side_conditions::Dict{Tuple{Int, Symbol}, Array{SideHeat, 3}}
end

function BoxHeat(grid::StaggeredGrid; diffusivity::Real, expansion::Real=0.0, reference_temperature::Real,
                 gravity=(0.0, 0.0, -STANDARD_GRAVITY), initial_temperature, lower, upper, patches=HeatPatch[])
    if diffusivity <= 0
        throw(ArgumentError("thermal diffusivity must be positive, got $(diffusivity)"))
    end
    temperature = scalar_field(grid)
    for cell in CartesianIndices(temperature)
        temperature[cell] = initial_temperature isa Real ? initial_temperature : initial_temperature(cell_center(grid, cell))
    end
    conditions = Dict{Tuple{Int, Symbol}, Array{SideHeat, 3}}()
    for axis in 1:3
        conditions[(axis, :lower)] = side_condition_field(grid, axis, :lower, lower[axis], patches)
        conditions[(axis, :upper)] = side_condition_field(grid, axis, :upper, upper[axis], patches)
    end
    heat = BoxHeat(Float64(diffusivity), Float64(expansion), Float64(reference_temperature), Tuple(Float64.(gravity)),
                   temperature, similar(temperature), similar(temperature), conditions)
    apply_heat_sides!(heat, grid)
    return heat
end

# 점이 조각의 네모 안에 있는가. 면에 수직인 방향은 보지 않는다.
covers(patch::HeatPatch, point) = all(a -> a == patch.axis || patch.lower[a] <= point[a] <= patch.upper[a], 1:3)

# 면 하나의 칸마다 열 조건. 겹치는 조각은 뒤에 적은 것을 쓴다.
function side_condition_field(grid::StaggeredGrid, axis::Integer, side::Symbol, base::SideHeat, patches)
    field = fill(base, size(boundary_plane(grid, axis)))
    for patch in patches
        if patch.axis != axis || patch.side != side
            continue
        end
        covered = 0
        for plane_cell in boundary_plane(grid, axis)
            if covers(patch, cell_center(grid, plane_cell))
                field[plane_cell] = patch.condition
                covered += 1
            end
        end
        if covered == 0
            throw(ArgumentError("the heat patch $(patch.lower) .. $(patch.upper) covers no cell face; use smaller cells or a larger patch"))
        end
    end
    return field
end

"""
    apply_heat_sides!(heat, grid) -> heat

유령 칸의 온도로 면의 조건을 맞춘다: 온도를 정한 면은 T_g = 2 T_b − T_c, 열유속을 정한 면은 T_g = T_c + (q/k) h.
"""
function apply_heat_sides!(heat::BoxHeat, grid::StaggeredGrid)
    temperature = heat.temperature
    for ((axis, side), field) in heat.side_conditions
        ghost_index = ghost_cell_index(grid, axis, side)
        inner_index = adjacent_cell_index(grid, axis, side)
        for plane_cell in boundary_plane(grid, axis)
            condition = field[plane_cell]
            inner = temperature[replace_index(plane_cell, axis, inner_index)]
            ghost = condition.kind == :temperature ? 2 * condition.value - inner : inner + condition.value * grid.h
            temperature[replace_index(plane_cell, axis, ghost_index)] = ghost
        end
    end
    return heat
end

"""
    heat_rate!(rate, heat, u, open_fraction, grid, scheme) -> rate

온도의 변화율 (K/s): r = Σ_e (F_e(I) − F_e(I + e_e)) / h, F_e = u_e T_면 − α μ₀ (T(I) − T(I − e_e)) / h.
μ₀ (`open_fraction`)는 면의 유체 비율이다. 몸 속에서 0이므로 몸은 단열이다.
"""
function heat_rate!(rate, heat::BoxHeat, u, open_fraction, grid::StaggeredGrid, scheme::ConvectionScheme)
    h, dims = grid.h, grid.dims
    field = heat.temperature
    steps = index_steps(field)
    fill!(rate, 0.0)
    threaded_rows(interior_cells(grid)) do iy, iz
        first_cell = LinearIndices(field)[2, iy, iz]
        for e in 1:3
            face_shift = (e - 1) * length(field)
            add_row = (columns, near_lower, near_upper) ->
                add_heat_differences!(rate, scheme, field, u, open_fraction, first_cell + first(columns) - 1, face_shift, length(columns), steps[e],
                                      near_lower, near_upper, h, heat.diffusivity)
            for_each_row_part(add_row, dims, e, iy, iz)
        end
        @inbounds @simd ivdep for cell in first_cell:(first_cell + dims[1] - 1)
            rate[cell] /= h
        end
    end
    return rate
end

# 줄 하나에서 e 방향 열 플럭스의 차이 F(I) − F(I + e_e)를 더한다. `face_shift`는 온도의 자리에서 속도 성분 e의 자리까지의 거리다.
function add_heat_differences!(rate, scheme, field, u, open_fraction, first_cell, face_shift, count, step, near_lower::Bool, near_upper::Bool, h, alpha)
    @inbounds @simd ivdep for cell in first_cell:(first_cell + count - 1)
        rate[cell] += heat_flux(scheme, field, u, open_fraction, cell, cell + face_shift, step, near_lower, h, alpha)
        rate[cell] -= heat_flux(scheme, field, u, open_fraction, cell + step, cell + step + face_shift, step, near_upper, h, alpha)
    end
    return rate
end

# 칸 `cell`의 e 방향 아래 면 (`face`는 그 면의 속도 자리)을 지나는 열 플럭스를 ρ c로 나눈 값 (K m/s).
Base.@propagate_inbounds function heat_flux(scheme, field, u, open_fraction, cell, face, step, is_near_boundary::Bool, h, alpha)
    advecting = u[face]
    value = row_face_value(scheme, field, cell, step, advecting, is_near_boundary)
    return advecting * value - alpha * open_fraction[face] * (field[cell] - field[cell - step]) / h
end

"""
    add_buoyancy!(rhs, heat, grid) -> rhs

부력 가속도 −β (T_면 − T_ref) g_d를 면 속도의 변화율에 더한다. T_면은 두 칸의 평균이다.
"""
function add_buoyancy!(rhs, heat::BoxHeat, grid::StaggeredGrid)
    if heat.expansion == 0
        return rhs
    end
    temperature = heat.temperature
    for d in 1:3
        strength = -heat.expansion * heat.gravity[d]
        if strength == 0
            continue
        end
        offset = unit_offset(d)
        threaded_slabs(interior_cells(grid)) do cell
            @inbounds face_temperature = 0.5 * (temperature[cell] + temperature[cell - offset])
            @inbounds rhs[cell, d] += strength * (face_temperature - heat.reference_temperature)
        end
    end
    return rhs
end

# 온도를 풀지 않는 유동에서는 아무 일도 하지 않는다.
add_buoyancy!(rhs, ::Nothing, grid::StaggeredGrid) = rhs
predict_heat!(::Nothing, simulation, dt) = nothing
correct_heat!(::Nothing, simulation, dt) = nothing

"""
    predict_heat!(heat, simulation, dt)

Heun 예측: T* = T⁰ + dt r(T⁰, u⁰). u⁰는 `simulation.u_start`다.
"""
function predict_heat!(heat::BoxHeat, simulation, dt::Real)
    grid = simulation.grid
    heat.start .= heat.temperature
    heat_rate!(heat.rate, heat, simulation.u_start, simulation.body.fluid_fraction, grid, simulation.scheme)
    @. heat.temperature = heat.start + dt * heat.rate
    apply_heat_sides!(heat, grid)
    return nothing
end

"""
    correct_heat!(heat, simulation, dt)

Heun 보정: T = (T* + T⁰ + dt r(T*, u*)) / 2. u*는 투영을 끝낸 예측 속도 `simulation.u`다.
"""
function correct_heat!(heat::BoxHeat, simulation, dt::Real)
    grid = simulation.grid
    heat_rate!(heat.rate, heat, simulation.u, simulation.body.fluid_fraction, grid, simulation.scheme)
    @. heat.temperature = 0.5 * (heat.temperature + heat.start + dt * heat.rate)
    apply_heat_sides!(heat, grid)
    return nothing
end

"""
    buoyant_speed(heat, grid) -> Float64

자연 대류의 속도 크기 U = √(|g| β ΔT L) (m/s). ΔT는 정한 온도와 처음 온도의 가장 큰 차이, L은 중력 방향의 영역 길이다.
"""
function buoyant_speed(heat::BoxHeat, grid::StaggeredGrid)
    lowest, highest = temperature_range(heat, grid)
    size_g = sqrt(sum(abs2, heat.gravity))
    if size_g == 0
        return 0.0
    end
    height = sum(abs(heat.gravity[a]) / size_g * grid.dims[a] * grid.h for a in 1:3)
    return sqrt(size_g * abs(heat.expansion) * (highest - lowest) * height)
end

# 처음 온도와 온도를 정한 면의 최솟값과 최댓값 (K).
function temperature_range(heat::BoxHeat, grid::StaggeredGrid)
    lowest, highest = extrema(view(heat.temperature, interior_cells(grid)))
    for field in values(heat.side_conditions)
        for condition in field
            if condition.kind == :temperature
                lowest = min(lowest, condition.value)
                highest = max(highest, condition.value)
            end
        end
    end
    return (lowest, highest)
end

"""
    side_heat_flow(simulation, axis, side; patch=nothing) -> Float64

상자 면 하나 (또는 그 면의 조각 `patch`)에서 전도로 유체에 들어가는 열을 ρ c로 나눈 값 α ∫ ∂T/∂n dA (K m³/s). ρ c를 곱하면 W다.
온도를 정한 면의 기울기는 벽 온도와 안쪽 두 칸을 지나는 2차식으로 잰다: (8 T_b − 9 T₁ + T₂) / (3 h).
풀이가 쓰는 칸 하나의 기울기 2 (T_b − T₁) / h보다 정확하다.
"""
function side_heat_flow(simulation, axis::Integer, side::Symbol; patch=nothing)
    heat = simulation.heat
    grid = simulation.grid
    inner_index = adjacent_cell_index(grid, axis, side)
    next_index = side == :lower ? inner_index + 1 : inner_index - 1
    field = heat.side_conditions[(axis, side)]
    total = 0.0
    for plane_cell in boundary_plane(grid, axis)
        if any(a -> a != axis && !(2 <= plane_cell[a] <= grid.dims[a] + 1), 1:3)
            continue
        end
        if patch !== nothing && !covers(patch, cell_center(grid, plane_cell))
            continue
        end
        condition = field[plane_cell]
        if condition.kind == :gradient
            total += condition.value
        else
            first_cell = heat.temperature[replace_index(plane_cell, axis, inner_index)]
            second_cell = heat.temperature[replace_index(plane_cell, axis, next_index)]
            total += (8 * condition.value - 9 * first_cell + second_cell) / (3 * grid.h)
        end
    end
    return heat.diffusivity * total * grid.h^2
end
