# 기체의 복사: 빛을 고르게 빨아들이는 기체 (연기, 수증기, 이산화탄소)와 벽 사이의 열. 가장 간단한 P1 근사로 푼다.
#   ∇·(1/(3a) ∇G) + a (4σT⁴ − G) = 0,   기체가 받는 열 = a (G − 4σT⁴)   (G는 모든 방향에서 오는 복사의 합, W/m²)
#   벽 (Marshak): 벽이 내보내는 복사 = ε/(2(2 − ε)) (4σT_벽⁴ − G)
# 흐름과 함께 전진하는 온도 (`BuoyantHeat`)에서만 쓴다. 흩어짐은 없다고 본다.

const STEFAN_BOLTZMANN = 5.670374419e-8

# 빛을 내는 면 하나: 기체의 칸, 넓이, 칸에서 면까지의 저항 (G의 차이 / 열유속), 벽 조각의 번호 (포트는 −포트 번호)
struct RadiatingFace
    cell::Int
    area_m2::Float64
    resistance::Float64
    patch::Int
end

"""
    GasRadiation

- `absorption`: 흡수 계수 a (1/m). 빛이 1/a쯤 가면 대부분 빨려 든다. `emissivity`: 벽의 방사율.
- `reradiates`: 단열 벽이 받은 복사를 되돌려 주는지. 아니면 단열 벽은 옆 유체의 온도로 복사하고, 그 열은 사라진다 (OpenFOAM의 zeroGradient).
- `volumes`: 칸마다 유체의 부피 (m³). `incident`: 칸마다의 G. `diagonal`: G의 식의 대각 성분. `wall_temperatures`: 면마다의 온도 (K). `wall_heat_W_m2`: 면이 내보내는 복사 − 받는 복사.
"""
struct GasRadiation <: WallRadiation
    absorption::Float64
    emissivity::Float64
    reradiates::Bool
    faces::Vector{RadiatingFace}
    volumes::Vector{Float64}
    incident::Vector{Float64}
    diagonal::Vector{Float64}
    source::Vector{Float64}
    wall_temperatures::Vector{Float64}
    wall_heat_W_m2::Vector{Float64}
end

"""
    add_radiation!(simulation; absorption, emissivity=1, reradiates=true) -> simulation

온도를 함께 푸는 흐름 (`add_buoyant_heat!` 다음)에 기체의 복사를 넣는다. 벽도 복사를 주고받으므로 모든 벽에 열 조건이 있어야 한다 (단열이면 열유속 0).
포트로는 그 포트의 온도인 검은 바깥이 보인다고 본다.
"""
function add_radiation!(simulation::InternalFlowSimulation; absorption::Real, emissivity::Real=1.0, reradiates::Bool=true)
    heat = simulation.heat
    if heat === nothing
        throw(ArgumentError("gas radiation needs a temperature that changes the flow (add_buoyant_heat!)"))
    elseif absorption <= 0
        throw(ArgumentError("the absorption of the gas must be positive (1/m), got $(absorption)"))
    elseif emissivity <= 0 || emissivity > 1
        throw(ArgumentError("the emissivity of the walls must be above 0 and at most 1, got $(emissivity)"))
    end
    bare = setdiff(simulation.region.wall_region.numbers, (boundary.faces for boundary in heat.boundaries if boundary.within === nothing)...)
    if !isempty(bare)
        throw(ArgumentError("gas radiation needs a heat condition on every wall; wall faces $(bare) have none"))
    end
    mesh, grid = heat.mesh, simulation.grid
    reach(cell, center, normal) = max(dot3(sub3(center, mesh.centers[cell]), normal), SMALLEST_CELL_GAP * mesh.sizes[cell])
    resistance(distance, strength) = 2 * (2 - strength) / strength + 3 * absorption * distance
    faces = RadiatingFace[]
    for (number, patch) in enumerate(mesh.patches)
        cell = mesh.owners[patch.cell]
        push!(faces, RadiatingFace(cell, patch.area_m2, resistance(reach(cell, patch.center, patch.normal), emissivity), number))
    end
    for ((cell, d, _), port) in zip(heat.port_places, mesh.port_faces)
        push!(faces, RadiatingFace(mesh.owners[port.cell], simulation.cuts.aperture[cell, d] * grid.h^2, resistance(grid.h / 2, 1.0), -port.port))
    end
    # 열린 면의 넓이로 잰 부피에는 벽 조각이 빠져 있다. 발산 정리로 벽 조각의 몫 (넓이 × 칸 중심에서 벽까지의 거리 / 3)을 더한다.
    volumes = copy(heat.volumes)
    for patch in mesh.patches
        volumes[mesh.owners[patch.cell]] += patch.area_m2 * dot3(sub3(patch.center, mesh.centers[patch.cell]), patch.normal) / 3
    end
    volumes .= max.(volumes, 0.0)
    diagonal = absorption .* volumes
    for face in mesh.faces
        lower, upper = mesh.owners[face.lower], mesh.owners[face.upper]
        if lower != upper
            conductance = radiation_conductance(mesh, face, absorption)
            diagonal[lower] += conductance
            diagonal[upper] += conductance
        end
    end
    for face in faces
        diagonal[face.cell] += face.area_m2 / face.resistance
    end
    count = length(heat.temperature)
    start = fill(4 * STEFAN_BOLTZMANN * (heat.temperature[1] + heat.reference_temperature)^4, count)
    heat.radiation = GasRadiation(absorption, emissivity, reradiates, faces, volumes, start, diagonal, zeros(count), zeros(length(faces)), zeros(length(faces)))
    update_radiation!(heat, heat.radiation)
    return simulation
end

radiation_conductance(mesh::HeatMesh, face::HeatFace, absorption) =
    face.area_m2 / (3 * absorption * abs(mesh.centers[mesh.owners[face.upper]][face.axis] - mesh.centers[mesh.owners[face.lower]][face.axis]))

"""
    update_radiation!(heat, radiation) -> radiation

지금 온도에서 G를 풀고, 칸마다 기체가 받는 열 (`source`, W)을 구한다. 벽의 온도는 앞의 G로 정한다. 단계마다 되풀이하므로 정상 해에서는 서로 맞는다.
"""
update_radiation!(heat::BuoyantHeat, ::Nothing) = nothing
function update_radiation!(heat::BuoyantHeat, radiation::GasRadiation)
    mesh, absorption = heat.mesh, radiation.absorption
    emitted = [4 * STEFAN_BOLTZMANN * (value + heat.reference_temperature)^4 for value in heat.temperature]
    right = absorption .* radiation.volumes .* emitted
    for (number, face) in enumerate(radiation.faces)
        level = radiating_temperature(heat, radiation, face)
        radiation.wall_temperatures[number] = level
        right[face.cell] += face.area_m2 / face.resistance * 4 * STEFAN_BOLTZMANN * level^4
    end
    solve_incident!(radiation, mesh, right)
    @. radiation.source = absorption * radiation.volumes * (radiation.incident - emitted)
    for (number, face) in enumerate(radiation.faces)
        level = radiation.wall_temperatures[number]
        radiation.wall_heat_W_m2[number] = (4 * STEFAN_BOLTZMANN * level^4 - radiation.incident[face.cell]) / face.resistance
        if radiation.reradiates && face.patch > 0
            radiation.source[face.cell] += face.area_m2 * convection_change(heat, heat.mesh.patches[face.patch], level)
        end
    end
    return radiation
end

# 복사하는 면의 온도 (K)
function radiating_temperature(heat::BuoyantHeat, radiation::GasRadiation, face::RadiatingFace)
    if face.patch < 0
        return heat.port_temperatures[-face.patch] + heat.reference_temperature
    end
    patch = heat.mesh.patches[face.patch]
    condition = heat.boundaries[patch.boundary].condition
    level = patch_heat(patch, condition, heat.conductivity, heat.temperature)[2] + heat.reference_temperature
    if condition isa GivenWallTemperature || !radiation.reradiates
        return level
    end
    # 유체로 가는 열 + 내보내는 복사 = 벽에 준 열. 왼쪽은 벽 온도에 대해 볼록하게 커지므로 뉴턴 방법이 늘 닿는다.
    beside = fluid_level(patch, heat)
    conductance = heat.conductivity / patch.mean_distance_m
    incident = radiation.incident[face.cell]
    for _ in 1:WALL_NEWTON_STEPS
        given, slope = given_heat(condition, level - heat.reference_temperature)
        excess = conductance * (level - beside) + (4 * STEFAN_BOLTZMANN * level^4 - incident) / face.resistance - given
        change = excess / (conductance + 16 * STEFAN_BOLTZMANN * level^3 / face.resistance - slope)
        level = max(level - change, level / 2)
        if abs(change) < 1e-9 * level
            break
        end
    end
    return level
end

const WALL_NEWTON_STEPS = 30

# 벽 조각이 읽는 유체의 온도 (K)
fluid_level(patch::HeatWallPatch, heat::BuoyantHeat) =
    sum(weight * heat.temperature[number] for (number, weight) in patch.weights; init=0.0) + heat.reference_temperature

# 벽에 주는 열유속 (W/m²)과 벽 온도에 대한 기울기
given_heat(condition::WallHeatFlux, level) = condition.flux_W_m2, 0.0
given_heat(condition::WallConvection, level) = condition.h_W_m2K * (condition.ambient_K - level), -condition.h_W_m2K

# 복사 때문에 벽에서 유체로 가는 대류 열이 달라지는 양 (W/m²). 온도를 정한 벽에서는 달라지지 않는다.
convection_change(heat::BuoyantHeat, patch::HeatWallPatch, level::Real) = convection_change(heat, patch, heat.boundaries[patch.boundary].condition, level)
convection_change(heat, patch, condition::GivenWallTemperature, level) = 0.0
convection_change(heat, patch, condition::WallHeat, level) =
    heat.conductivity / patch.mean_distance_m * (level - fluid_level(patch, heat)) - patch_heat(patch, condition, heat.conductivity, heat.temperature)[1]

# G의 식 (대칭이고 양수인 행렬)을 앞의 답에서 시작해 켤레 기울기로 푼다.
function solve_incident!(radiation::GasRadiation, mesh::HeatMesh, right)
    incident, diagonal = radiation.incident, radiation.diagonal
    is_solved = diagonal .> 0
    residual = right .- incident_balance(radiation, mesh, incident)
    residual[.!is_solved] .= 0.0
    guess = ifelse.(is_solved, residual ./ diagonal, 0.0)
    direction = copy(guess)
    strength = dot(residual, guess)
    limit = INCIDENT_TOLERANCE^2 * sum(right[cell]^2 / diagonal[cell] for cell in eachindex(right) if is_solved[cell])
    for _ in 1:length(right)
        if strength <= limit
            break
        end
        image = incident_balance(radiation, mesh, direction)
        step = strength / dot(direction, image)
        incident .+= step .* direction
        residual .-= step .* image
        guess .= ifelse.(is_solved, residual ./ diagonal, 0.0)
        before, strength = strength, dot(residual, guess)
        direction .= guess .+ strength / before .* direction
    end
    for (cell, owner) in enumerate(mesh.owners)
        incident[cell] = incident[owner]
    end
    return incident
end

const INCIDENT_TOLERANCE = 1e-7

function incident_balance(radiation::GasRadiation, mesh::HeatMesh, incident)
    result = radiation.diagonal .* incident
    for face in mesh.faces
        lower, upper = mesh.owners[face.lower], mesh.owners[face.upper]
        if lower != upper
            conductance = radiation_conductance(mesh, face, radiation.absorption)
            result[lower] -= conductance * incident[upper]
            result[upper] -= conductance * incident[lower]
        end
    end
    return result
end

# 칸이 받는 복사의 열 (W)과, 그 열이 칸의 온도에 비례해 줄어드는 정도 (W/K)
radiation_source(::Nothing, cell) = 0.0
radiation_source(radiation::GasRadiation, cell) = radiation.source[cell]

add_radiation_damping!(damping, heat::BuoyantHeat, ::Nothing) = damping
function add_radiation_damping!(damping, heat::BuoyantHeat, radiation::GasRadiation)
    slope(level) = 16 * STEFAN_BOLTZMANN * level^3
    for (cell, volume) in enumerate(radiation.volumes)
        damping[cell] += radiation.absorption * volume * slope(heat.temperature[cell] + heat.reference_temperature)
    end
    if radiation.reradiates
        for (face, level) in zip(radiation.faces, radiation.wall_temperatures)
            damping[face.cell] += face.area_m2 * slope(level) / face.resistance
        end
    end
    return damping
end

"""
    with_radiation(solution, heat, radiation) -> HeatSolution

복사를 함께 푼 벽의 값으로 바꾼 결과. `wall_heat_W`는 대류로 유체에 들어가는 열이고, `wall_radiation_W`는 벽이 내보내는 복사 − 받는 복사다.
"""
with_radiation(solution::HeatSolution, heat::BuoyantHeat, ::Nothing) = solution
function with_radiation(solution::HeatSolution, heat::BuoyantHeat, radiation::GasRadiation)
    count = length(solution.boundaries)
    convected, radiated, area, warmth = zeros(count), zeros(count), zeros(count), zeros(count)
    levels = [Float64[] for _ in 1:count]
    wall = copy(solution.wall)
    for (face, level, flux) in zip(radiation.faces, radiation.wall_temperatures, radiation.wall_heat_W_m2)
        if face.patch < 0
            continue
        end
        sample, patch = wall[face.patch], heat.mesh.patches[face.patch]
        change = radiation.reradiates ? convection_change(heat, patch, level) : 0.0
        wall[face.patch] = WallHeatSample(sample.boundary, sample.center, sample.area_m2, sample.flux_W_m2 + change, level)
        convected[sample.boundary] += wall[face.patch].flux_W_m2 * sample.area_m2
        radiated[sample.boundary] += flux * sample.area_m2
        area[sample.boundary] += sample.area_m2
        warmth[sample.boundary] += level * sample.area_m2
        push!(levels[sample.boundary], level)
    end
    gained = sum(radiation.absorption * volume * (incident - 4 * STEFAN_BOLTZMANN * (value + heat.reference_temperature)^4)
                 for (volume, incident, value) in zip(radiation.volumes, radiation.incident, heat.temperature))
    balance = solution.balance_W + sum(solution.wall_heat_W) - sum(convected) - gained
    temperatures = [(warmth[index] / area[index], extrema(levels[index])...) for index in 1:count]
    return HeatSolution(solution.simulation, solution.temperature, solution.boundaries, solution.port_temperatures_K, convected, temperatures, wall,
                        solution.mean_temperature_K, solution.conductivity, balance, solution.iterations, radiated)
end
