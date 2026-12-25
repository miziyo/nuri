# 변형 속도에 따라 변하는 점성 (비뉴턴 유체). 균일 격자의 `FlowSimulation`에서만 쓴다.
#   ∂u/∂t + ∇·(u u) = −∇p + ∇·(ν(γ) (∇u + ∇uᵀ)),   γ = √(2 S:S),  S = (∇u + ∇uᵀ)/2
# 점성은 운동량 플럭스를 재는 자리 (칸 중심과 칸 모서리)에서 바로 잰다. 그래서 벽 위의 점성도 벽의 변형 속도로 정해진다.

"""
    ViscosityModel

변형 속도 γ (1/s)에서 동점성 계수 ν (m²/s)를 정하는 식. `model(γ)`로 부른다.
"""
abstract type ViscosityModel end

"""
    CrossViscosity(zero_shear, infinite_shear, time_constant, exponent)

ν = ν_∞ + (ν_0 − ν_∞) / (1 + (m γ)^n). OpenFOAM의 `CrossPowerLaw`와 같은 식이다.
"""
struct CrossViscosity <: ViscosityModel
    zero_shear::Float64
    infinite_shear::Float64
    time_constant::Float64
    exponent::Float64
end

(model::CrossViscosity)(rate::Real) =
    model.infinite_shear + (model.zero_shear - model.infinite_shear) / (1 + (model.time_constant * rate)^model.exponent)

"""
    CarreauViscosity(zero_shear, infinite_shear, time_constant, exponent)

ν = ν_∞ + (ν_0 − ν_∞) (1 + (k γ)²)^((n − 1)/2). OpenFOAM의 `BirdCarreau` (a = 2)와 같은 식이다.
"""
struct CarreauViscosity <: ViscosityModel
    zero_shear::Float64
    infinite_shear::Float64
    time_constant::Float64
    exponent::Float64
end

(model::CarreauViscosity)(rate::Real) =
    model.infinite_shear + (model.zero_shear - model.infinite_shear) * (1 + (model.time_constant * rate)^2)^((model.exponent - 1) / 2)

"""
    PowerLawViscosity(consistency, exponent, minimum, maximum)

ν = k γ^(n − 1)을 `minimum`과 `maximum` (m²/s) 사이로 자른다. k의 단위는 m²/s^(2 − n)이다.
"""
struct PowerLawViscosity <: ViscosityModel
    consistency::Float64
    exponent::Float64
    minimum::Float64
    maximum::Float64
end

(model::PowerLawViscosity)(rate::Real) = clamp(model.consistency * rate^(model.exponent - 1), model.minimum, model.maximum)

"""
    HerschelBulkleyViscosity(zero_shear, yield_stress, consistency, exponent)

ν = min(ν_0, (τ_0 + k γ^n) / γ). τ_0는 항복 응력을 밀도로 나눈 값 (m²/s²)이다. 항복하지 않은 자리는 점성이 ν_0인 유체로 본다.
"""
struct HerschelBulkleyViscosity <: ViscosityModel
    zero_shear::Float64
    yield_stress::Float64
    consistency::Float64
    exponent::Float64
end

(model::HerschelBulkleyViscosity)(rate::Real) =
    rate <= 0 ? model.zero_shear : min(model.zero_shear, (model.yield_stress + model.consistency * rate^model.exponent) / rate)

"""
    BoxViscosity(grid, model)

변하는 점성의 상태.

- `cell`: 칸 중심의 점성 (m²/s)
- `edge[칸, a]`: 칸의 아래쪽 모서리 가운데 축 a와 나란한 것의 점성 (m²/s)
- `largest`: 가장 큰 점성 (m²/s). 시간 간격에 쓴다.
"""
mutable struct BoxViscosity{M <: ViscosityModel}
    model::M
    cell::Array{Float64, 3}
    edge::Array{Float64, 4}
    shear::Array{Float64, 4}
    squares::Array{Float64, 4}
    largest::Float64
end

function BoxViscosity(grid::StaggeredGrid, model::ViscosityModel)
    return BoxViscosity(model, scalar_field(grid), vector_field(grid), vector_field(grid), zeros(array_size(grid)..., 4), 0.0)
end

# 축 a와 나란한 모서리에서 만나는 두 방향.
edge_directions(a::Integer) = a == 1 ? (2, 3) : (a == 2 ? (1, 3) : (1, 2))

"""
    update_viscosity!(viscosity, u, grid) -> viscosity

속도 u에서 점성을 다시 잰다. 모서리에서는 그 모서리에 바로 걸리는 전단 (∂u_d/∂x_e + ∂u_e/∂x_d)을 그대로 쓰고,
나머지 변형 속도는 닿은 안쪽 칸의 평균을 쓴다. 칸에서는 모서리 전단의 제곱을 네 모서리에서 평균한다.
"""
function update_viscosity!(viscosity::BoxViscosity, u, grid::StaggeredGrid)
    (; model, cell, edge, shear, squares) = viscosity
    h = grid.h
    with_upper_edges = CartesianIndices(ntuple(a -> 2:grid.dims[a] + 2, 3))
    threaded_slabs(with_upper_edges) do index
        for a in 1:3
            d, e = edge_directions(a)
            @inbounds shear[index, a] = (strain_rate(u, index, d, e) / h)^2
        end
    end
    threaded_slabs(interior_cells(grid)) do index
        normal = 0.0
        total = 0.0
        @inbounds for a in 1:3
            d, e = unit_offset.(edge_directions(a))
            mean_square = (shear[index, a] + shear[index + d, a] + shear[index + e, a] + shear[index + d + e, a]) / 4
            squares[index, a] = mean_square
            total += mean_square
            normal += 2 * ((u[index + unit_offset(a), a] - u[index, a]) / h)^2
        end
        @inbounds squares[index, 4] = normal
        @inbounds cell[index] = model(sqrt(total + normal))
    end
    upper = grid.dims
    threaded_slabs(with_upper_edges) do index
        for a in 1:3
            if index[a] > upper[a] + 1
                continue
            end
            others = edge_directions(a)
            nearby = 0.0
            touching = 0
            for back_first in 0:1, back_second in 0:1
                neighbor = index - back_first * unit_offset(others[1]) - back_second * unit_offset(others[2])
                if all(b -> 2 <= neighbor[b] <= upper[b] + 1, others)
                    touching += 1
                    @inbounds nearby += squares[neighbor, 4] + squares[neighbor, others[1]] + squares[neighbor, others[2]]
                end
            end
            @inbounds edge[index, a] = model(sqrt(shear[index, a] + nearby / touching))
        end
    end
    viscosity.largest = max(maximum(cell), maximum(edge))
    return viscosity
end

# 풀이 상태의 점성: 일정하면 수, 변하면 지금 속도로 다시 잰 `BoxViscosity`.
current_viscosity!(simulation, ::Nothing) = simulation.nu
current_viscosity!(simulation, viscosity::BoxViscosity) = update_viscosity!(viscosity, simulation.u, simulation.grid)

# 성분 d 검사 체적의 e 방향 아래 면의 점성 플럭스 (m²/s²). 점성이 일정하면 ∇·(∇uᵀ) = 0이므로 그 항을 뺀다.
Base.@propagate_inbounds viscous_flux(nu::Float64, u, cell, d, e, h) = nu * (u[cell, d] - u[cell - unit_offset(e), d]) / h

Base.@propagate_inbounds function viscous_flux(viscosity::BoxViscosity, u, cell, d, e, h)
    nu = d == e ? viscosity.cell[cell - unit_offset(d)] : viscosity.edge[cell, 6 - d - e]
    return nu * strain_rate(u, cell, d, e) / h
end

# 변형 속도 γ에서의 점성. 벽의 힘을 잴 때 쓴다.
viscosity_at_rate(simulation, rate::Real) = simulation.nu

# 점 하나의 점성: 속도 기울기로 변형 속도를 잰다.
viscosity_at(simulation, position) = simulation.nu

function strain_rate_at(simulation, position)
    total = 0.0
    for d in 1:3, e in 1:3
        total += (velocity_gradient(simulation, position, d, e) + velocity_gradient(simulation, position, e, d))^2 / 2
    end
    return sqrt(total)
end
