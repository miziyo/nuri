# 부력이 있는 내부 유동: 흐름과 온도를 같은 시간 단계로 함께 전진한다.
#   ∂T/∂t + ∇·(u T) = ∇·((α + ν_t/Pr_t) ∇T)
#   ∂u/∂t + … = −∇p − β (T − T_ref) g   (Boussinesq: 밀도는 부력에서만 온도에 따라 변한다)
# 칸, 벽 조각, 열의 균형은 정상 온도 풀이 (`internal_heat.jl`)와 같은 목록과 식을 쓴다. p는 멈춘 유체의 압력을 뺀 값이다.

# 기체와 벽의 복사 (`GasRadiation`)
abstract type WallRadiation end

"""
    BuoyantHeat

흐름과 함께 전진하는 온도.

- `mesh`: 온도를 푸는 칸과 면과 벽 조각. 단계마다 면의 유량, 난류의 섞임, 벽 조각의 열저항을 지금 흐름의 값으로 바꾼다.
- `level_cells`: 온도 번호의 순서로 놓은 칸. 벽 옆을 나눈 격자이면 단계마다의 목록이 차례로 있고, 나누지 않은 격자이면 목록이 하나다.
- `volumes`: 칸마다 유체의 부피 (m³). 온전하지 않은 칸의 부피는 합친 칸에 더했다.
- `time_shares`: 칸이 한 걸음에 가는 시간의 비율. 벽 옆을 나눈 가는 단계만 1보다 작다 (`time_share`).
- `temperature`: 온도에서 `reference_temperature`를 뺀 값 (K). `boundaries`와 `port_temperatures`도 그만큼 옮겼다.
- `warmth`: 같은 값을 격자의 칸 배열에 넣은 것. 부력이 읽는다. 가는 단계의 배열은 그 단계의 `PatchWarmth`에 있다.
- `face_places`, `port_places`: `mesh`의 면이 격자에서 어느 면인지 (단계, 칸, 축) 또는 (칸, 축, 유량에 곱하는 부호).
- `sample_levels`: 벽 조각마다 읽는 단계. `samples`: 난류에서 벽 조각마다 온도를 읽는 칸과 무게, 벽에서 잰 거리, 난류 에너지를 읽는 칸.
- `wall_heights`: 벽 조각마다 유체가 벽을 따라 오르는 길이 (m). `outer_weights`: 데워진 층 밖의 온도를 읽는 온도 번호 => 무게 (`outer_samples`).
- `in_open_stream`: 데워진 층 밖으로 열린 흐름이 지나는 세운 벽의 조각 (`is_in_open_stream`).
- `radiation`: 기체의 복사 (`GasRadiation`). 없으면 `nothing`이다.
"""
mutable struct BuoyantHeat <: MarchingHeat
    mesh::HeatMesh
    boundaries::Vector{HeatBoundary}
    conductivity::Float64
    heat_capacity::Float64
    port_temperatures::Vector{Float64}
    expansion::Float64
    reference_temperature::Float64
    gravity::NTuple{3, Float64}
    span::Float64
    level_cells::Vector{Vector{CartesianIndex{3}}}
    volumes::Vector{Float64}
    time_shares::Vector{Float64}
    temperature::Vector{Float64}
    warmth::Array{Float64, 3}
    face_places::Vector{Tuple{Int, CartesianIndex{3}, Int}}
    port_places::Vector{Tuple{CartesianIndex{3}, Int, Int}}
    sample_levels::Vector{Int}
    samples::Vector{WallTemperatureSample}
    wall_heights::Vector{Float64}
    outer_weights::Vector{Vector{Pair{Int, Float64}}}
    in_open_stream::Vector{Bool}
    gradients::Vector{NTuple{3, Float64}}
    residual::Vector{Float64}
    damping::Vector{Float64}
    largest_rate::Float64
    radiation::Union{Nothing, WallRadiation}
end

"""
    add_buoyant_heat!(simulation, boundaries; conductivity, specific_heat, expansion, reference_temperature, initial_temperature,
                      port_temperatures=Float64[], gravity=(0, 0, -9.81)) -> simulation

멈춘 유체의 온도를 `initial_temperature` (K)로 두고, 그 뒤의 단계마다 온도와 부력을 함께 푼다. `expansion`은 부피 팽창률 β (1/K)이고,
`reference_temperature`에서 부력이 0이다. 온도가 `nothing`인 포트로 되돌아 들어오는 유체는
처음 온도다. 옆 칸의 온도로 두면 포트에서 데워진 유체가 스스로를 다시 데워 발산한다.
"""
function add_buoyant_heat!(simulation::InternalFlowSimulation, boundaries::Vector{HeatBoundary}; conductivity::Real, specific_heat::Real, expansion::Real,
                           reference_temperature::Real, initial_temperature::Real, port_temperatures=Float64[], gravity=(0.0, 0.0, -STANDARD_GRAVITY))
    if conductivity <= 0 || specific_heat <= 0
        throw(ArgumentError("conductivity and specific heat must be positive, got $(conductivity) and $(specific_heat)"))
    end
    check_heat_boundaries(simulation.region, boundaries)
    if length(port_temperatures) != length(simulation.openings)
        throw(ArgumentError("port_temperatures needs one value for each port"))
    end
    grid = simulation.grid
    capacity = simulation.density * specific_heat
    mesh = HeatMesh(simulation, boundaries, conductivity / capacity)
    numbers = heat_cells(simulation)[1]
    level_cells = heated_cells(simulation, numbers)
    volumes = zeros(length(mesh.centers))
    storage = closed_heat_mesh(simulation) ? physical_volumes(simulation, numbers) : open_volumes(simulation, numbers)
    for (cell, volume) in enumerate(storage)
        volumes[mesh.owners[cell]] += volume
    end
    # 연장 포트와 벽 옆 세분 격자에서는 열린 면에 빠진 벽의 모멘트를 한 번만 더한다.
    if !closed_heat_mesh(simulation)
        for patch in mesh.patches
            reach = dot3(sub3(patch.center, mesh.centers[patch.cell]), patch.normal)
            volumes[mesh.owners[patch.cell]] += patch.area_m2 * reach / 3
        end
        volumes .= max.(volumes, 0.0)
    end
    time_shares = [is_refined(level) ? level.refined.time_share : 1.0 for (level, cells) in zip(flow_levels(simulation), level_cells) for _ in cells]
    port_places = [(face, d, -side) for opening in simulation.openings for (_, face, d, side) in opening_faces(opening)]
    samples = simulation.turbulence === nothing ? WallTemperatureSample[] : wall_samples(simulation, numbers, mesh.patches)
    moved = [HeatBoundary(boundary.name, boundary.faces, move_temperature(boundary.condition, -reference_temperature), boundary.within) for boundary in boundaries]
    start = Float64(initial_temperature - reference_temperature)
    ports = Float64[value === nothing ? start : value - reference_temperature for value in port_temperatures]
    fluxes = [abs(boundary.condition.flux_W_m2) for boundary in boundaries if boundary.condition isa WallHeatFlux]
    pull = norm3(Tuple(Float64.(gravity))) * abs(expansion) * capacity / (simulation.nu * conductivity)
    heated = flux_excess(maximum(fluxes; init=0.0), conductivity, pull, simulation.nu * capacity / conductivity)
    levels = [start; ports; [level for boundary in moved for level in condition_temperatures(boundary.condition)]]
    count = length(mesh.centers)
    heights = isempty(samples) ? Float64[] : wall_heights(simulation, boundaries, Tuple(Float64.(gravity)))
    chosen = sample_levels(simulation, numbers, mesh.patches)
    heat = BuoyantHeat(mesh, moved, Float64(conductivity), capacity, ports, Float64(expansion), Float64(reference_temperature), Tuple(Float64.(gravity)),
                       max(maximum(levels) - minimum(levels), heated, 1e-6), level_cells, volumes, time_shares, fill(start, count), scalar_field(grid),
                       heated_faces(simulation, numbers), port_places, chosen, samples, heights,
                       outer_samples(simulation, numbers, mesh.patches, samples, heights, chosen),
                       [is_in_open_stream(simulation, mesh.patches[number], heights[number], flow_levels(simulation)[chosen[number]].grid.h) for number in eachindex(heights)],
                       fill((0.0, 0.0, 0.0), count), zeros(count), zeros(count), 0.0, nothing)
    simulation.heat = heat
    add_patch_warmth!(simulation, heat)
    spread_warmth!(simulation, heat)
    return simulation
end

condition_temperatures(condition::FixedWallTemperature) = [condition.temperature_K]
condition_temperatures(condition::WallTemperatureField) = condition.temperatures_K
condition_temperatures(condition::WallConvection) = [condition.ambient_K]
condition_temperatures(condition::WallHeatFlux) = Float64[]

# 열유속만 정한 벽이 자연 대류로 데워지는 정도 (K): q = C k (R ΔT)^(1/3) ΔT. `rayleigh_per_volume`은 온도 차이 1 K의 Ra/L³이다.
# 온도의 변화를 견주는 크기로만 쓴다.
function flux_excess(flux::Real, conductivity::Real, rayleigh_per_volume::Real, prandtl::Real)
    if flux == 0 || rayleigh_per_volume == 0
        return 0.0
    end
    return (flux / (upright_nusselt(prandtl) * conductivity * cbrt(rayleigh_per_volume)))^(3 / 4)
end

# 온도를 격자의 칸 배열에 옮긴다. 중심이 벽 속인 칸에는 옆의 온전한 칸의 값을 쓴다. 벽 너머로 이은 값은 부력을 튀게 한다.
function spread_warmth!(simulation::InternalFlowSimulation, heat::BuoyantHeat)
    owners, before = heat.mesh.owners, 0
    for (level, cells) in zip(flow_levels(simulation), heat.level_cells)
        warmth, first_number = level.heat.warmth, before
        Threads.@threads for position in eachindex(cells)
            @inbounds warmth[cells[position]] = heat.temperature[owners[first_number + position]]
        end
        before += length(cells)
    end
    exchange_warmth!(simulation)
    return heat
end

# 한 단계가 다음 단계로 넘기는 온도의 배열 (`marched_fields`)
marched_heat(::Nothing) = Array{Float64}[]
marched_heat(heat::BuoyantHeat) = Array{Float64}[heat.temperature, heat.warmth]

# 정상 해를 찾을 때 섞는 상태와, 온도가 변하는 빠르기 (온도 차이에 대한 비율, 1/s)
heat_state(heat::BuoyantHeat) = heat.temperature ./ heat.span

function set_heat_state!(simulation::InternalFlowSimulation, heat::BuoyantHeat, state)
    heat.temperature .= heat.span .* state
    return spread_warmth!(simulation, heat)
end

heat_change_rate(simulation) = 0.0
heat_change_rate(simulation::InternalFlowSimulation) = simulation.heat === nothing ? 0.0 : simulation.heat.largest_rate / simulation.heat.span

# 온도 차이가 없을 때 (멈춘 유체의 첫 단계)에도 시간 단계가 끝없이 커지지 않게 기준 속도의 이 비율은 지킨다.
const SMALLEST_SPEED_SHARE = 0.05

function slowest_speed(simulation, heat::BuoyantHeat)
    lowest, highest = extrema(heat.temperature)
    pull = norm3(heat.gravity) * abs(heat.expansion) * (highest - lowest)
    return max(sqrt(pull * simulation.grid.h), SMALLEST_SPEED_SHARE * simulation.reference_velocity)
end

# 면에서 부력의 가속도: −β (T − T_ref) g
struct Buoyancy
    warmth::Array{Float64, 3}
    pull::NTuple{3, Float64}
end

buoyancy(::Nothing) = nothing
buoyancy(heat::BuoyantHeat) = Buoyancy(heat.warmth, scale3(heat.gravity, -heat.expansion))

@inline lift(::Nothing, cell, d) = 0.0
@inline lift(force::Buoyancy, cell, d) = @inbounds force.pull[d] * (force.warmth[cell] + force.warmth[cell - unit_offset(d)]) / 2

# 면의 유량과 난류의 섞임, 벽 조각의 열저항을 지금 흐름의 값으로 바꾼다.
function refresh_heat_mesh!(simulation::InternalFlowSimulation, heat::BuoyantHeat)
    mesh, levels = heat.mesh, flow_levels(simulation)
    fluxes = heat_fluxes!(simulation)
    Threads.@threads for number in eachindex(mesh.faces)
        @inbounds begin
            face, (place, cell, d) = mesh.faces[number], heat.face_places[number]
            level = levels[place]
            mesh.faces[number] = HeatFace(face.lower, face.upper, d, face.position, face.area_m2, fluxes[place][cell, d] * level.grid.h^2, heat_mixing(level.turbulence, cell, d))
        end
    end
    for (number, (cell, d, side)) in enumerate(heat.port_places)
        face = mesh.port_faces[number]
        mesh.port_faces[number] = HeatPortFace(face.port, face.cell, face.position, side * fluxes[1][cell, d] * simulation.grid.h^2)
    end
    diffusivity = heat.conductivity / heat.heat_capacity
    Threads.@threads for number in eachindex(heat.samples)
        patch, sample = mesh.patches[number], heat.samples[number]
        condition = heat.boundaries[patch.boundary].condition
        film = natural_film(simulation, heat, patch, sample, condition, thermal_film(levels[heat.sample_levels[number]], sample, diffusivity), heat.wall_heights[number], heat.outer_weights[number], heat.in_open_stream[number])
        mesh.patches[number] = turbulent_wall_patch(patch, sample, film, condition)
    end
    return mesh
end

# 뜨거운 유체가 떠나는 쪽을 보는 벽 (위를 보는 뜨거운 바닥, 아래를 보는 찬 천장)의 Nu/Ra^(1/3) (Lloyd와 Moran 1974, Ra 1e7 이상)
const RISING_NUSSELT = 0.15

# 세운 벽의 Nu/Ra^(1/3): Churchill과 Chu (1975)의 식 √Nu = 0.825 + √C Ra^(1/6)에서 Ra가 큰 끝 C. Pr 0.7에서 0.105이다.
upright_nusselt(prandtl) = 0.387^2 / (1 + (0.492 / prandtl)^(9 / 16))^(16 / 27)

# 같은 식을 벽의 높이 L (m)까지 넣어 Nu/L (1/m)로 쓴 것. `rayleigh_per_volume`은 Ra/L³이다. 높이 0.2 m, Ra 1e7~1e8의 판에서는 큰 벽의 식보다 30~40 % 크다.
upright_conductance(prandtl, rayleigh_per_volume, height_m) =
    rayleigh_per_volume == 0 ? 0.0 : (0.825 / sqrt(height_m) + sqrt(upright_nusselt(prandtl)) * rayleigh_per_volume^(1 / 6))^2

# 부피 팽창률이 기준 온도의 역수이면 이상 기체로 본다. 이 비율만큼 달라도 된다 (값을 줄여 적은 만큼).
# 기체가 아니면 케이스가 준 성질이 온도와 무관하다고 본다. 그것이 Boussinesq 근사의 뜻이다.
const GAS_TOLERANCE = 0.05
is_ideal_gas(expansion, reference_temperature) = abs(expansion * reference_temperature - 1) <= GAS_TOLERANCE

# 얇은 층의 평균 온도 (벽과 흐름의 가운데)에서 기체의 Ra가 기준 온도의 Ra보다 줄어드는 비율. `warmth`는 그 온도에서 기준 온도를 뺀 값 (K)이다.
# 이상 기체의 밀도와 β는 모두 1/T로 변한다. μ, k, c_p는 그대로이므로 Ra ∝ ρ² β는 그 세제곱으로 변한다.
film_thinning(expansion, reference_temperature, warmth) =
    is_ideal_gas(expansion, reference_temperature) ? 1 / max(1 + expansion * warmth, SMALLEST_SWELLING)^3 : 1.0
const SMALLEST_SWELLING = 0.1   # 되풀이하는 도중의 지나친 온도에서 부호가 바뀌지 않게 막는다

# 벽 조각마다 유체가 벽을 따라 오르는 길이 (m): 벽에 나란한 중력의 방향으로 잰 면의 길이. 조건의 상자가 있으면 상자 안의 길이다.
# 세운 벽에서는 면의 높이다. 조금만 기운 바닥에서도 바닥의 길이여서 0에 가까워지지 않는다. 순서는 `HeatMesh`의 조각과 같다.
function wall_heights(simulation::InternalFlowSimulation, boundaries::Vector{HeatBoundary}, gravity::NTuple{3, Float64})
    catalog = simulation.region.wall_region.catalog
    heights = Float64[]
    for boundary in boundaries, face in sort(unique(boundary.faces))
        corners = unique(Tuple(Float64.(catalog.vertices[vertex])) for (triangle, owner) in zip(catalog.triangles, catalog.triangle_face) if owner == face for vertex in triangle)
        lengths = Dict{NTuple{3, Float64}, Float64}()   # 평평한 면에서는 방향이 하나다
        for (_, area_vector, area) in boundary_pieces(simulation, boundaries, boundary, [face])
            uphill = uphill_direction(scale3(area_vector, 1 / area), gravity)
            push!(heights, get!(() -> length_along(uphill, corners, boundary.within), lengths, uphill))
        end
    end
    return heights
end

# 벽에 나란한 중력의 단위 벡터 (소수 여섯째 자리까지). 벽이 수평이거나 중력이 없으면 0이다.
function uphill_direction(normal::NTuple{3, Float64}, gravity::NTuple{3, Float64})
    normal = scale3(normal, 1 / max(norm3(normal), floatmin()))
    along = add3(gravity, scale3(normal, -dot3(gravity, normal)))
    strength = norm3(along)
    return strength <= 1e-9 * norm3(gravity) ? (0.0, 0.0, 0.0) : round.(scale3(along, 1 / strength); digits=6) .+ 0.0
end

function length_along(direction::NTuple{3, Float64}, corners, within)
    if direction == (0.0, 0.0, 0.0)
        return Inf
    end
    low, high = extrema(corner -> dot3(direction, corner), corners)
    if within !== nothing
        ends = map((a, b, slope) -> minmax(a * slope, b * slope), within[1], within[2], direction)
        low, high = max(low, sum(first, ends)), min(high, sum(last, ends))
    end
    return high > low ? high - low : Inf
end

# 세운 벽을 따라 오르는 난류 자연 대류 층의 두께와 벽의 높이의 비. Eckert와 Jackson (1950)의 식 δ/x = 0.565 Gr^(−1/10) Pr^(−8/15) [1 + 0.494 Pr^(2/3)]^(−1/10)은
# 공기의 Gr 1e7~1e9에서 0.13~0.08이다.
const RISING_LAYER_SHARE = 0.1

# 벽 조각마다 데워진 층 밖의 온도를 읽는 칸 (온도 번호 => 무게). 벽 옆에서 읽은 점 (`sample`)에서 한 칸씩 층의 두께까지 나간다.
# 맞은편 벽이 더 가까워지거나 유체가 끝나면 멈춘다. 층이 벽 옆의 점보다 얇거나 벽이 수평이면 벽 옆의 점 그대로다.
# 벽 옆을 나눈 격자에서는 조각이 읽는 단계 (`chosen`)의 칸 크기로 나가고, 그 단계의 칸이 끝나면 굵은 단계의 칸을 읽는다.
function outer_samples(simulation::InternalFlowSimulation, numbers, patches, samples, heights, chosen=ones(Int, length(samples)))
    solved, levels = solved_faces(simulation), flow_levels(simulation)
    found = Vector{Vector{Pair{Int, Float64}}}(undef, length(samples))
    Threads.@threads for number in eachindex(samples)
        patch, weights, h = patches[number], samples[number].weights, levels[chosen[number]].grid.h
        depth = isfinite(heights[number]) ? RISING_LAYER_SHARE * heights[number] : 0.0
        for distance in (WALL_SAMPLE_CELLS * h):h:(depth + h)
            reach = min(distance, max(depth, WALL_SAMPLE_CELLS * h))
            point = add3(patch.center, scale3(patch.normal, -reach))
            cells = level_sample(levels, solved, numbers, chosen[number], point)
            if isempty(cells) || wall_distance(simulation.region, point, 2 * reach) < 0.9 * reach
                break
            end
            weights = cells
        end
        found[number] = weights
    end
    return found
end

# 점 둘레의 칸 (온도 번호 => 무게). 단계 `first_level`부터 굵은 쪽으로 찾아, 칸이 있는 첫 단계를 읽는다.
function level_sample(levels, solved, numbers, first_level::Integer, point)
    for level in first_level:-1:1
        cell_numbers = level_numbers(numbers, level)
        cells = sample_cells(levels[level], solved, cell_numbers, point)
        if !isempty(cells)
            return [cell_numbers[cell] => weight for (cell, weight) in cells]
        end
    end
    return Pair{Int, Float64}[]
end

# 세운 벽의 데워진 층 밖으로 열린 흐름이 지나는가. 층의 두께만큼 떨어진 점에서 맞은편 벽이 더 가까우면 (좁은 공동과 틈) 아니다.
# 수평한 벽도 아니다. 거기서는 벽이 만든 대류가 층 밖까지 젓고, 자연 대류의 식이 그 섞임을 이미 센다.
function is_in_open_stream(simulation::InternalFlowSimulation, patch::HeatWallPatch, height_m::Real, h::Real=simulation.grid.h)
    if !isfinite(height_m)
        return false
    end
    reach = max(RISING_LAYER_SHARE * height_m, WALL_SAMPLE_CELLS * h)
    point = add3(patch.center, scale3(patch.normal, -reach))
    return wall_distance(simulation.region, point, 2 * reach) >= 0.9 * reach
end

# 벽 온도와 흐름의 온도 차이 (K). 열유속이나 바깥 온도를 정한 벽에서는 막의 두께에 따라 달라진다.
wall_excess(condition::GivenWallTemperature, patch, level, film, conductivity) = given_temperature(condition, patch) - level
wall_excess(condition::WallHeatFlux, patch, level, film, conductivity) = condition.flux_W_m2 * film / conductivity
wall_excess(condition::WallConvection, patch, level, film, conductivity) = (condition.ambient_K - level) / (1 + conductivity / (max(condition.h_W_m2K, floatmin()) * film))

"""
    natural_film(simulation, heat, patch, sample, condition, forced_film, height_m=Inf, outer=sample.weights, in_open_stream=false) -> Float64

자연 대류를 함께 본 막의 두께 (m). 부력의 얇은 층이 칸 하나보다 훨씬 얇으면 벽 옆 칸의 난류 에너지가 거의 0이어서, 흐름의 벽 법칙만으로는 열이
수십 배 적게 나온다. 큰 벽의 난류 자연 대류는 벽의 길이와 무관하게 h = C k (g β ΔT/(ν α))^(1/3)이므로 이 식을 칸마다 쓸 수 있다.
세운 벽에서는 벽의 높이 `height_m`까지 본다 (`upright_conductance`). 작은 판에서는 층류의 얇은 층이 열을 더 잘 빼기 때문이다.
기체의 성질은 벽과 흐름의 가운데 온도에서 본다 (`film_thinning`).
식의 온도 차이는 벽과 데워진 층 밖 (`outer`)의 차이다. 막은 벽과 `sample` 사이의 저항이므로, 층 안에서 이미 푼 온도 차이의 몫을 뺀다.
층 밖으로 열린 흐름이 지나는 세운 벽 (`in_open_stream`)에서는 흐름과 자연 대류가 함께 열을 나른다: h³ = h_흐름³ + h_자연³ (Churchill 1977).
흐름의 몫은 h_흐름³ = h_벽 법칙³ − (k/거리)³이다. 벽에서 읽은 점까지의 전도 (k/거리)는 자연 대류의 식이 이미 세므로 뺀다. 층을 칸으로 푼 때와 흐름이 멎은 때에는 이 몫이 0이다.
좁은 틈과 수평한 벽에서는 벽 법칙이 읽는 난류가 자연 대류 자신의 것이라서 두 번 세지 않게 벽 법칙의 막 `forced_film`과 이 식의 막 가운데 얇은 쪽을 쓴다. 칸이 층보다 가늘면 벽 법칙의 막이 더 얇으므로 이 식은 저절로 빠진다.
"""
function natural_film(simulation::InternalFlowSimulation, heat::BuoyantHeat, patch::HeatWallPatch, sample::WallTemperatureSample, condition::WallHeat, forced_film::Real, height_m::Real=Inf, outer=sample.weights, in_open_stream::Bool=false)
    diffusivity = heat.conductivity / heat.heat_capacity
    level = sum(weight * heat.temperature[number] for (number, weight) in sample.weights)
    ambient = sum(weight * heat.temperature[number] for (number, weight) in outer)
    lift_up = scale3(heat.gravity, -heat.expansion / (simulation.nu * diffusivity))   # 온도 차이 1 K의 Ra/L³ (1/m³)
    away = -dot3(lift_up, patch.normal)
    along = norm3(add3(lift_up, scale3(patch.normal, away)))
    film = forced_film
    for _ in 1:(condition isa GivenWallTemperature ? 1 : FILM_SWEEPS)
        excess = wall_excess(condition, patch, level, film, heat.conductivity)
        whole = excess + level - ambient   # 벽과 층 밖의 온도 차이
        if whole * excess <= 0
            return forced_film
        end
        thinning = film_thinning(heat.expansion, heat.reference_temperature, ambient + whole / 2)
        conductance = max(RISING_NUSSELT * cbrt(max(away * whole * thinning, 0.0)),
                          upright_conductance(simulation.nu / diffusivity, along * abs(whole) * thinning, height_m))
        natural = clamp(excess / whole, SMALLEST_LAYER_SHARE, 1.0) / max(conductance, floatmin())
        stirred = in_open_stream ? max(1 / forced_film^3 - 1 / sample.distance_m^3, 0.0) : 0.0
        film = min(forced_film, 1 / cbrt(stirred + 1 / natural^3))
    end
    return film
end

# 벽 옆에서 읽은 점까지의 온도 차이는 전체의 이 몫보다 작게 보지 않는다. 층을 거의 다 푼 때에 막이 0이 되지 않게 막는다.
const SMALLEST_LAYER_SHARE = 0.5

# 막의 두께는 온도 차이의 세제곱근에만 달려 있어서 한 번 되풀이할 때마다 오차가 3분의 1이 된다.
const FILM_SWEEPS = 6

"""
    advance_heat!(simulation, heat::BuoyantHeat, dt) -> heat

지금 흐름으로 온도를 한 단계 전진한다 (Heun 두 단계). 확산은 난류의 섞임이 크면 시간 단계를 제한하므로 칸마다 음해법으로 줄여 더한다.
정상 해를 음해 전진으로 찾을 때는 대류까지 이웃과 함께 푼다 (`heat_changes!`). 시간의 흐름을 그대로 풀 때는 확산을 끝 시각의 값으로 세도록 되풀이한다 (`implicit_sweeps.jl`과 같은 방법).
"""
function advance_heat!(simulation::InternalFlowSimulation, heat::BuoyantHeat, dt::Real)
    mesh = refresh_heat_mesh!(simulation, heat)
    problem = HeatProblem(mesh, heat.boundaries, heat.conductivity, heat.heat_capacity, heat.port_temperatures)
    update_radiation!(heat, heat.radiation)
    add_radiation_damping!(measure_heat_damping!(heat, problem), heat, heat.radiation)
    start = copy(heat.temperature)
    march = current_march(simulation)
    if march === nothing
        middle = march_heat(heat, problem, start, start, dt)
        last_one = march_heat(heat, problem, middle, middle, dt)
        @. heat.temperature = (start + last_one) / 2
    else
        # 정상 전진 중에도 물리 시간용 반복이 켜져 있거나 포트가 있으면 평균을 바꾸지 않는다.
        closed_steady = simulation.turbulence.sweeps === nothing && isempty(simulation.openings)
        heat.temperature .+= heat_changes!(march.heat, heat, problem, dt; steady=closed_steady)
    end
    fill_gradients!(heat.gradients, mesh, heat.temperature)
    heat.largest_rate = maximum(cell -> abs(heat.temperature[cell] - start[cell]) / heat.time_shares[cell], eachindex(start)) / dt
    spread_warmth!(simulation, heat)
    return heat
end

# (칸의 열용량 + dt × 확산의 대각 성분) × 변화 = −dt × (칸에서 나가는 열 − 받는 복사)
function march_heat(heat::BuoyantHeat, problem::HeatProblem, start, now, dt::Real)
    residual = heat_residual!(heat.residual, problem, copy(now), heat.gradients)
    return [start[cell] - dt * (residual[cell] - radiation_source(heat.radiation, cell)) / (heat.heat_capacity * heat.volumes[cell] + dt * heat.damping[cell] + floatmin()) for cell in eachindex(start)]
end

# 확산과 벽으로 가는 열이 칸의 온도에 비례하는 정도 (W/K)
function measure_heat_damping!(heat::BuoyantHeat, problem::HeatProblem)
    mesh, damping = problem.mesh, heat.damping
    damping .= 0.0
    for face in mesh.faces
        conductance = face_conductance(problem, face)
        lower, upper = mesh.owners[face.lower], mesh.owners[face.upper]
        if lower != upper
            damping[lower] += conductance
            damping[upper] += conductance
        end
    end
    for patch in mesh.patches
        if problem.boundaries[patch.boundary].condition isa GivenWallTemperature
            damping[mesh.owners[patch.cell]] += problem.conductivity * patch.area_m2 / patch.film_m
        end
    end
    return damping
end

"""
    buoyant_solution(simulation) -> HeatSolution

함께 전진한 온도의 지금 값. 벽마다의 열과 온도, 포트의 온도를 정상 온도 풀이와 같은 모양으로 준다.
"""
function buoyant_solution(simulation::InternalFlowSimulation)
    heat = simulation.heat
    refresh_heat_mesh!(simulation, heat)
    boundaries = [HeatBoundary(boundary.name, boundary.faces, move_temperature(boundary.condition, heat.reference_temperature), boundary.within) for boundary in heat.boundaries]
    problem = HeatProblem(heat.mesh, boundaries, heat.conductivity, heat.heat_capacity, heat.port_temperatures .+ heat.reference_temperature)
    solution = heat_solution(simulation, problem, heat.temperature .+ heat.reference_temperature, 0)
    update_radiation!(heat, heat.radiation)
    return with_radiation(solution, heat, heat.radiation)
end
