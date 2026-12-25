# 난류가 나르는 열: 흐름 안에서는 난류의 확산 ν_t/Pr_t, 벽 옆에서는 온도의 벽 법칙 (Kader 1981).

# 난류의 프란틀 수. 관과 경계층의 실험에서 0.85쯤이다.
const TURBULENT_PRANDTL = 0.85

"""
    thermal_wall_law(y_plus, prandtl) -> Float64

벽에서 y⁺ = y u_τ/ν만큼 떨어진 곳의 온도 차이 T⁺ = (T_벽 − T) ρ c u_τ/q (Kader 1981). 전도만 있는 층 (T⁺ = Pr y⁺)과
로그 층 (2.12 ln y⁺ + β)을 잇는다. β는 벽 바로 옆의 전도하는 층의 열저항이고, 프란틀 수가 클수록 크다.
"""
function thermal_wall_law(y_plus::Real, prandtl::Real)
    if y_plus <= 0
        return 0.0
    end
    beta = (3.85 * cbrt(prandtl) - 1.3)^2 + 2.12 * log(prandtl)
    blend = 0.01 * (prandtl * y_plus)^4 / (1 + 5 * prandtl^3 * y_plus)
    return prandtl * y_plus * exp(-blend) + (2.12 * log1p(y_plus) + beta) * exp(-1 / blend)
end

# 칸 (cell − e_d)와 cell 사이의 면에서 난류가 열을 섞는 확산 계수 (m²/s)
heat_mixing(::Nothing, cell, d) = 0.0
heat_mixing(model::TurbulenceModel, cell, d) = (model.eddy_viscosity[cell] + model.eddy_viscosity[cell - unit_offset(d)]) / (2 * TURBULENT_PRANDTL)

"""
    WallTemperatureSample

난류에서 벽 조각 하나가 읽는 것: 온도를 읽는 칸 (온도 번호 => 무게), 벽에서 잰 그 점의 거리 (m), 난류 에너지를 읽는 벽 옆 칸.
"""
struct WallTemperatureSample
    weights::Vector{Pair{Int, Float64}}
    distance_m::Float64
    wall_cell::Union{Nothing, CartesianIndex{3}}
end

"""
    thermal_film(simulation, sample, diffusivity) -> Float64

난류에서 벽 조각의 열저항과 같은 저항을 갖는 멈춘 유체의 두께 δ (m). 벽에서 `WALL_SAMPLE_CELLS`칸 떨어진 점의 온도를 둘레 칸에서 읽는다 (칸 번호 => 무게). 벽 온도와 이 온도의 차이는
열유속 q에 비례한다: T_벽 − T = q δ/k, δ = α T⁺/u_τ.
그래서 벽 조건의 식은 층류와 같고 거리 자리에 δ가 들어간다.

속도의 크기로는 흐름의 벽 법칙과 같은 u* = 0.09^¼ √k를 쓴다 (`wall_scales`, 벽에 가장 가까운 칸의 k). 흐름이 벽에 부딪히거나 떨어지는 자리에서는
벽 응력이 0이지만 난류가 열을 섞는다. 벽 법칙의 u_τ와 둘 가운데 큰 것을 쓰면 칸마다 흔들리는 값의 큰 쪽만 골라서, 비스듬한 관의 열전달이 3 %쯤 커진다.
"""
function thermal_film(simulation::InternalFlowSimulation, sample::WallTemperatureSample, diffusivity::Real)
    nu = simulation.nu
    energy = sample.wall_cell === nothing ? 0.0 : simulation.turbulence.k[sample.wall_cell]
    speed = max(LOG_LAYER_CMU^0.25 * sqrt(energy), 1e-6 * simulation.reference_velocity)
    return diffusivity * thermal_wall_law(sample.distance_m * speed / nu, nu / diffusivity) / speed
end

function wall_temperature_sample(simulation::InternalFlowSimulation, solved, numbers, center, normal)
    grid = simulation.grid
    h = grid.h
    inward = scale3(normal, -1.0)
    sample = add3(center, scale3(inward, WALL_SAMPLE_CELLS * h))
    cells = sample_cells(simulation, solved, numbers, sample)
    if isempty(cells)
        # 좁은 틈: 읽을 칸이 없으면 벽에 가장 가까운 칸을 읽는다.
        nearest = nearest_solved_cell(cell -> numbers[cell], grid, center)
        cells = [CartesianIndex(findfirst(==(nearest), numbers)) => 1.0]
    end
    # 모서리에서는 옆벽이 더 가까울 수 있으므로, 가장 가까운 벽이 아니라 이 조각에서 수직으로 잰다.
    distance = max(sum(weight * dot3(sub3(cell_center(grid, cell), center), inward) for (cell, weight) in cells), SMALLEST_CELL_GAP * h)
    return WallTemperatureSample([numbers[cell] => weight for (cell, weight) in cells], distance, wall_energy_cell(simulation, center))
end

# 벽 조각의 목록에 맞춘 `WallTemperatureSample`의 목록
function wall_samples(simulation::InternalFlowSimulation, numbers, patches)
    solved = solved_faces(simulation)
    samples = Vector{WallTemperatureSample}(undef, length(patches))
    Threads.@threads for number in eachindex(patches)
        samples[number] = wall_temperature_sample(simulation, solved, numbers, patches[number].center, patches[number].normal)
    end
    return samples
end

# 점 둘레의 8칸과 무게. 중심이 벽 속에 있는 칸은 빼고 무게를 다시 나눈다.
function sample_cells(simulation::InternalFlowSimulation, solved, numbers, point)
    grid = simulation.grid
    lookup = UniformLookup(simulation, solved, grid)
    place = ntuple(a -> clamp((point[a] - grid.origin[a]) / grid.h + 1.5, 1.0, grid.dims[a] + 1.999), 3)
    base = map(p -> floor(Int, p), place)
    found = Pair{CartesianIndex{3}, Float64}[]
    for corner in CartesianIndices((0:1, 0:1, 0:1))
        cell = CartesianIndex(base) + corner
        weight = prod(a -> corner[a] == 1 ? place[a] - base[a] : 1 - (place[a] - base[a]), 1:3)
        if weight > 0 && numbers[cell] > 0 && center_distance(lookup, cell) > 0
            push!(found, cell => weight)
        end
    end
    total = sum(last, found; init=0.0)
    return total > 0 ? [cell => weight / total for (cell, weight) in found] : empty(found)
end
