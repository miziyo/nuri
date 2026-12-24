# 점탄성 유체 (고분자 용액): 용매의 점성에 더해, 유체가 늘어난 것을 기억하는 응력 τ (밀도로 나눈 값, m²/s²)를 푼다.
#   ∂u/∂t + ∇·(u u) = −∇p + ν ∇²u + ∇·τ
#   ∂τ/∂t + u·∇τ − G τ − τ Gᵀ = (ν_p/λ) (G + Gᵀ) − τ/λ,   G_de = ∂u_d/∂x_e      (Oldroyd-B. ν = 0이면 위 대류 Maxwell 모형)
# 균일 격자의 `FlowSimulation`에서만 쓴다. 수직 응력은 칸 중심, 전단 응력은 칸 모서리에 둔다. 그래서 속도와 응력이 어긋나 흔들리지 않는다.

"""
    PolymerModel(viscosity, relaxation_time)

고분자가 더하는 동점성 계수 ν_p (m²/s)와 응력이 풀리는 시간 λ (s). 전체 점성은 `nu` + ν_p다.
"""
struct PolymerModel
    viscosity::Float64
    relaxation_time::Float64

    function PolymerModel(viscosity, relaxation_time)
        if viscosity <= 0 || relaxation_time <= 0
            throw(ArgumentError("a polymer needs a positive viscosity and relaxation_time, got $(viscosity) and $(relaxation_time)"))
        end
        return new(viscosity, relaxation_time)
    end
end

"""
    BoxPolymer(grid, model, periodic_axes)

- `normal[칸, d]`: 칸 중심의 τ_dd (m²/s²)
- `shear[칸, a]`: 칸의 아래쪽 모서리 가운데 축 a와 나란한 것의 τ_de. d, e는 `edge_directions(a)`
- `gradient[칸, d, e]`: 칸 중심의 ∂u_d/∂x_e (1/s), `mean_shear`: 칸 중심으로 평균한 전단 응력
"""
struct BoxPolymer
    model::PolymerModel
    periodic_axes::Vector{Int}
    normal::Array{Float64, 4}
    shear::Array{Float64, 4}
    normal_start::Array{Float64, 4}
    shear_start::Array{Float64, 4}
    normal_rate::Array{Float64, 4}
    shear_rate::Array{Float64, 4}
    mean_shear::Array{Float64, 4}
    gradient::Array{Float64, 5}
end

BoxPolymer(grid::StaggeredGrid, model::PolymerModel, periodic_axes) =
    BoxPolymer(model, periodic_axes, (vector_field(grid) for _ in 1:7)..., zeros(array_size(grid)..., 3, 3))

# 축 a의 번호가 안쪽 (칸은 2..N+1, 모서리는 2..N+2)인가. 되풀이되는 축은 유령 칸도 쓸 수 있다.
@inline function is_stored(polymer::BoxPolymer, grid, index, a, last)
    return a in polymer.periodic_axes ? 1 <= index <= grid.dims[a] + 2 : 2 <= index <= last
end

# 상류 쪽으로 기운 2차 식의 u ∂φ/∂x. 이웃이 없으면 (경계) 기울기 0으로 본다.
@inline function carried_change(polymer::BoxPolymer, grid, field, index, component, a, speed, last)
    speed == 0 && return 0.0
    wrapped = a in polymer.periodic_axes
    @inline function value(shift, otherwise)
        place = wrapped ? mod(index[a] + shift - 2, grid.dims[a]) + 2 : index[a] + shift
        return 2 <= place <= last ? field[replace_index(index, a, place), component] : otherwise
    end
    own = field[index, component]
    direction = speed > 0 ? 1 : -1
    behind = value(-direction, own)
    ahead = value(direction, own)
    far = value(-2 * direction, behind)
    return abs(speed) * (limited_value(own, ahead, behind) - limited_value(behind, own, far)) / grid.h
end

"""
    polymer_rates!(polymer, u, grid)

지금 속도와 응력에서 ∂τ/∂t를 구한다.
"""
function polymer_rates!(polymer::BoxPolymer, u, grid::StaggeredGrid)
    (; normal, shear, mean_shear, gradient, normal_rate, shear_rate) = polymer
    h, relaxation = grid.h, polymer.model.relaxation_time
    stiffness = polymer.model.viscosity / relaxation
    threaded_slabs(interior_cells(grid)) do cell
        @inbounds for a in 1:3
            d, e = edge_directions(a)
            first, second = unit_offset(d), unit_offset(e)
            gradient[cell, a, a] = (u[cell + unit_offset(a), a] - u[cell, a]) / h
            corners = (cell, cell + first, cell + second, cell + first + second)
            gradient[cell, d, e] = sum(corner -> u[corner, d] - u[corner - second, d], corners) / (4 * h)
            gradient[cell, e, d] = sum(corner -> u[corner, e] - u[corner - first, e], corners) / (4 * h)
            mean_shear[cell, a] = sum(corner -> shear[corner, a], corners) / 4
        end
    end
    for a in polymer.periodic_axes
        wrap_layers!(gradient, grid, a)
        wrap_layers!(mean_shear, grid, a)
    end
    threaded_slabs(interior_cells(grid)) do cell
        @inbounds for d in 1:3
            stretched = normal[cell, d] * gradient[cell, d, d]
            for e in 1:3
                if e != d
                    stretched += mean_shear[cell, 6 - d - e] * gradient[cell, d, e]
                end
            end
            carried = 0.0
            for a in 1:3
                carried += carried_change(polymer, grid, normal, cell, d, a, 0.5 * (u[cell, a] + u[cell + unit_offset(a), a]), grid.dims[a] + 1)
            end
            normal_rate[cell, d] = 2 * stretched + 2 * stiffness * gradient[cell, d, d] - normal[cell, d] / relaxation - carried
        end
    end
    threaded_slabs(CartesianIndices(ntuple(a -> 2:(grid.dims[a] + 2), 3))) do index
        @inbounds for a in 1:3
            if index[a] <= grid.dims[a] + 1
                shear_rate[index, a] = edge_rate(polymer, u, grid, index, a, stiffness)
            end
        end
    end
    return polymer
end

@inline function edge_rate(polymer::BoxPolymer, u, grid, index, a, stiffness)
    (; normal, shear, mean_shear, gradient) = polymer
    h = grid.h
    d, e = edge_directions(a)
    first, second, along = unit_offset(d), unit_offset(e), unit_offset(a)
    slope_first = (u[index, d] - u[index - second, d]) / h
    slope_second = (u[index, e] - u[index - first, e]) / h
    # 모서리에 닿은 칸의 평균: G_dd, G_ee, G_da, G_ea, τ_dd, τ_ee, τ_da, τ_ea
    totals = ntuple(_ -> 0.0, 8)
    touching = 0
    third_speed = 0.0
    for cell in (index, index - first, index - second, index - first - second)
        if is_stored(polymer, grid, cell[d], d, grid.dims[d] + 1) && is_stored(polymer, grid, cell[e], e, grid.dims[e] + 1)
            touching += 1
            totals = totals .+ (gradient[cell, d, d], gradient[cell, e, e], gradient[cell, d, a], gradient[cell, e, a],
                                normal[cell, d], normal[cell, e], mean_shear[cell, e], mean_shear[cell, d])
        end
        third_speed += (u[cell, a] + u[cell + along, a]) / 8
    end
    stretch_first, stretch_second, slope_da, slope_ea, normal_first, normal_second, shear_da, shear_ea = totals ./ touching
    own = shear[index, a]
    stretched = stretch_first * own + slope_first * normal_second + slope_da * shear_ea +
                slope_second * normal_first + stretch_second * own + slope_ea * shear_da
    carried = carried_change(polymer, grid, shear, index, a, d, 0.5 * (u[index, d] + u[index - second, d]), grid.dims[d] + 2) +
              carried_change(polymer, grid, shear, index, a, e, 0.5 * (u[index, e] + u[index - first, e]), grid.dims[e] + 2) +
              carried_change(polymer, grid, shear, index, a, a, third_speed, grid.dims[a] + 1)
    return stretched + stiffness * (slope_first + slope_second) - own / polymer.model.relaxation_time - carried
end

"""
    add_polymer_stress!(rhs, polymer, grid) -> rhs

속도 면마다 ∇·τ (m/s²)를 더한다.
"""
function add_polymer_stress!(rhs, polymer::BoxPolymer, grid::StaggeredGrid)
    (; normal, shear) = polymer
    threaded_slabs(interior_cells(grid)) do cell
        @inbounds for d in 1:3
            total = normal[cell, d] - normal[cell - unit_offset(d), d]
            for e in 1:3
                if e != d
                    total += shear[cell + unit_offset(e), 6 - d - e] - shear[cell, 6 - d - e]
                end
            end
            rhs[cell, d] += total / grid.h
        end
    end
    return rhs
end

# 응력도 속도와 같은 두 단계 (Heun)로 전진한다. 단계마다 그 단계의 속도로 변화율을 잰 뒤에 부른다.
function predict_polymer!(polymer::BoxPolymer, u, grid, dt)
    polymer.normal_start .= polymer.normal
    polymer.shear_start .= polymer.shear
    polymer_rates!(polymer, u, grid)
    @. polymer.normal += dt * polymer.normal_rate
    @. polymer.shear += dt * polymer.shear_rate
    return fill_polymer_ghosts!(polymer, grid)
end

function correct_polymer!(polymer::BoxPolymer, u, grid, dt)
    polymer_rates!(polymer, u, grid)
    @. polymer.normal = 0.5 * (polymer.normal_start + polymer.normal + dt * polymer.normal_rate)
    @. polymer.shear = 0.5 * (polymer.shear_start + polymer.shear + dt * polymer.shear_rate)
    return fill_polymer_ghosts!(polymer, grid)
end

function fill_polymer_ghosts!(polymer::BoxPolymer, grid)
    for a in polymer.periodic_axes
        wrap_layers!(polymer.normal, grid, a)
        wrap_layers!(polymer.shear, grid, a)
    end
    return polymer
end

add_polymer_stress!(rhs, ::Nothing, grid) = rhs
predict_polymer!(::Nothing, u, grid, dt) = nothing
correct_polymer!(::Nothing, u, grid, dt) = nothing

# 응력이 정하는 변화율의 상한 (1/s): 응력이 풀리는 비율과, 전단파가 칸을 지나는 비율 √(ν_p/λ + τ)/h.
polymer_rate_limit(::Nothing, h) = 0.0
function polymer_rate_limit(polymer::BoxPolymer, h)
    largest = maximum(abs, polymer.normal)
    return 1 / polymer.model.relaxation_time + sqrt(3 * (polymer.model.viscosity / polymer.model.relaxation_time + largest)) / h
end
