# 여러 구역의 열전달에서 고체의 전도를 암시적으로 푼다. 구리처럼 열이 빨리 퍼지는 고체가 시간 간격을 묶지 않게 한다.
#
# Rosenbrock 방법 ROS2 (Verwer 등, SIAM J. Sci. Comput. 20 (1999) 1456). M = I − γ Δt A이고 A는 고체에 닿은 면의 전도다.
#   M k₁ = f(T⁰),   T* = T⁰ + Δt k₁,   M k₂ = f(T*) − 2 k₁,   T¹ = T⁰ + (3 k₁ + k₂) Δt/2
# A를 무엇으로 골라도 2차 정확도다. 그래서 유체의 대류와 전도는 명시적으로 남긴다. A = 0이면 Heun 방법과 같다.

# γ = 1 − 1/√2이면 아주 빨리 퍼지는 모양이 한 간격에 사라진다 (L-안정).
const ROSENBROCK_GAMMA = 1 - 1 / sqrt(2)
# 명시적 한계의 몇 배까지 간격을 늘리는가. 처음에는 온도가 갑자기 바뀌는 자리가 있으므로 1배에서 시작해 한 간격마다 조금씩 늘린다.
const STRETCH_GROWTH = 1.2
const LARGEST_STRETCH = 50.0
const CONDUCTION_TOLERANCE = 1e-9

"""
    SolidConduction(grid, materials, zone, conductance)

고체에 닿은 면의 전도 A와, (I − γ Δt A) k = r을 켤레 기울기법으로 푸는 자리.

- `conductance`: 고체에 닿은 면의 열전도 (W/(m² K)). 다른 면은 0이다. `cells`: 그런 면이 있는 칸
- `fastest_rate`: 고체 칸의 전도 변화율 가운데 가장 큰 값 (1/s). `cfl` / `fastest_rate`가 명시적 한계다
- `stretch`: 지금 쓸 수 있는 간격의 배수 (명시적 한계의 몇 배)
- `capacity`: 칸마다 ρ c h / (γ Δt) (W/(m² K)). `diagonal`: 여기에 면의 열전도를 더한 값
- `first_rate`: 첫 단계의 답 k₁ (K/s)
"""
mutable struct SolidConduction
    conductance::Array{Float64, 4}
    cells::Vector{CartesianIndex{3}}
    fastest_rate::Float64
    stretch::Float64
    capacity::Array{Float64, 3}
    diagonal::Array{Float64, 3}
    first_rate::Array{Float64, 3}
    solution::Array{Float64, 3}
    residual::Array{Float64, 3}
    direction::Array{Float64, 3}
    product::Array{Float64, 3}
    last_iterations::Int
end

function SolidConduction(grid::StaggeredGrid, materials, zone, conductance)
    is_solid(cell) = zone[cell] > 0 && !is_fluid(materials[zone[cell]])
    touching = vector_field(grid)
    fastest = 0.0
    for cell in interior_cells(grid)
        for d in 1:3, face in (cell, cell + unit_offset(d))
            if is_solid(face) || is_solid(face - unit_offset(d))
                touching[face, d] = conductance[face, d]
            end
        end
        if is_solid(cell)
            material = materials[zone[cell]]
            fastest = max(fastest, exchange_rate(conductance, cell, material.density * material.specific_heat * grid.h))
        end
    end
    cells = [cell for cell in interior_cells(grid) if exchange_rate(touching, cell, 1.0) > 0]
    return SolidConduction(touching, cells, fastest, 1.0, ntuple(_ -> scalar_field(grid), 7)..., 0)
end

# 칸의 여섯 면을 지나는 전도가 온도를 바꾸는 빠르기 (1/s). `heat_capacity`는 ρ c h (J/(m² K))다.
function exchange_rate(conductance, cell, heat_capacity)
    total = 0.0
    for d in 1:3
        total += conductance[cell, d] + conductance[cell + unit_offset(d), d]
    end
    return total / heat_capacity
end

# 간격 `dt`와 지금의 밀도로 행렬을 준비한다.
function prepare_conduction!(solid::SolidConduction, flow, dt::Real)
    for cell in solid.cells
        material = flow.materials[flow.zone[cell]]
        solid.capacity[cell] = density_at(material, flow.temperature[cell]) * material.specific_heat * flow.grid.h / (ROSENBROCK_GAMMA * dt)
        solid.diagonal[cell] = solid.capacity[cell] + exchange_rate(solid.conductance, cell, 1.0)
    end
    return solid
end

"""
    solve_conduction!(solid, rate, stage)

고체에 닿은 칸의 `rate` = f(T) (K/s)를, 전도를 암시적으로 푼 변화율로 바꾼다.
1단계는 k₁이고, 2단계는 2 k₁ + k₂다. `advance_fields!`가 T¹ = (T⁰ + T* + Δt rate)/2를 셈하면 위의 T¹이 된다.
"""
function solve_conduction!(solid::SolidConduction, rate, stage::Integer)
    first_rate, solution = solid.first_rate, solid.solution
    for cell in solid.cells
        solution[cell] = stage == 1 ? rate[cell] : -first_rate[cell]
        solid.residual[cell] = solid.capacity[cell] * (stage == 1 ? rate[cell] : rate[cell] - 2 * first_rate[cell])
    end
    solve_conjugate_gradient!(solid)
    for cell in solid.cells
        if stage == 1
            first_rate[cell] = solution[cell]
        end
        rate[cell] = stage == 1 ? solution[cell] : 2 * first_rate[cell] + solution[cell]
    end
    return rate
end

# 행렬 곱 product = (ρ c h/(γ Δt) + 전도) direction.
function apply_conduction!(solid::SolidConduction, output, input)
    conductance = solid.conductance
    Threads.@threads for cell in solid.cells
        @inbounds begin
            total = solid.diagonal[cell] * input[cell]
            for d in 1:3
                step = unit_offset(d)
                total -= conductance[cell, d] * input[cell - step] + conductance[cell + step, d] * input[cell + step]
            end
            output[cell] = total
        end
    end
    return output
end

# `residual`에 오른쪽 변을, `solution`에 처음 어림을 넣고 부른다. 대각선으로 나누어 돕는 켤레 기울기법이다.
function solve_conjugate_gradient!(solid::SolidConduction)
    (; cells, solution, residual, direction, product, diagonal) = solid
    limit = CONDUCTION_TOLERANCE^2 * sum(cell -> residual[cell]^2 / diagonal[cell], cells)
    apply_conduction!(solid, product, solution)
    size_now = 0.0
    for cell in cells
        residual[cell] -= product[cell]
        direction[cell] = residual[cell] / diagonal[cell]
        size_now += residual[cell] * direction[cell]
    end
    iterations = 0
    while size_now > limit
        if iterations == length(cells) + 100
            throw(NuriCore.ConvergenceError("the implicit solid conduction did not converge in $(iterations) iterations"))
        end
        iterations += 1
        apply_conduction!(solid, product, direction)
        length_factor = size_now / sum(cell -> direction[cell] * product[cell], cells)
        size_next = 0.0
        for cell in cells
            solution[cell] += length_factor * direction[cell]
            residual[cell] -= length_factor * product[cell]
            size_next += residual[cell]^2 / diagonal[cell]
        end
        for cell in cells
            direction[cell] = residual[cell] / diagonal[cell] + size_next / size_now * direction[cell]
        end
        size_now = size_next
    end
    solid.last_iterations = iterations
    return solution
end
