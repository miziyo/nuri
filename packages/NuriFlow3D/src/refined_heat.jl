# 벽 옆만 가늘게 나눈 격자의 온도. 모든 단계의 칸과 면을 `HeatMesh` 하나에 모아 한 식으로 푼다.
#
# 칸의 번호는 압력 식의 번호와 같다 (`CompositePoisson`). 단계가 만나는 면은 가는 단계의 면이고, 아래 칸과 위 칸의 크기가 다르다.
# 면을 지나는 열은 한 번만 세므로 단계 사이에서 열이 새지 않는다.

"""
    LevelNumbers

단계마다 칸의 온도 번호. 그 단계에서 풀지 않는 칸은 0이다.
"""
struct LevelNumbers
    levels::Vector{Array{Int, 3}}
end

"""
    LevelTemperature

벽 옆을 나눈 격자의 온도 (K). 배열로 읽으면 첫 단계의 칸이고, 나눈 칸에는 가는 칸의 평균이 있다. `levels`는 단계마다의 배열이다.
"""
struct LevelTemperature <: AbstractArray{Float64, 3}
    levels::Vector{Array{Float64, 3}}
end

Base.size(temperature::LevelTemperature) = size(temperature.levels[1])
Base.getindex(temperature::LevelTemperature, indices::Vararg{Int, 3}) = temperature.levels[1][indices...]

function refined_heat_cells(simulation::InternalFlowSimulation)
    numbers = LevelNumbers(Array{Int, 3}[])
    solved = solved_faces(simulation)
    centers, sizes, inside = NTuple{3, Float64}[], Float64[], Bool[]
    for (level, cells) in zip(flow_levels(simulation), simulation.poisson.cells)
        grid = level.grid
        places = zeros(Int, array_size(grid))
        places[cells] = length(centers) .+ eachindex(cells)
        push!(numbers.levels, places)
        lookup = UniformLookup(level, solved, grid)
        append!(centers, [cell_center(grid, cell) for cell in cells])
        append!(sizes, fill(grid.h, length(cells)))
        append!(inside, [center_distance(lookup, cell) > 0 for cell in cells])
    end
    return numbers, centers, sizes, inside
end

function heat_faces(simulation::InternalFlowSimulation, numbers::LevelNumbers)
    levels = flow_levels(simulation)
    # 단계마다의 `face_flux`에 유량을 남긴다.
    gather_outflow!(levels, [level.u for level in levels], simulation.poisson)
    faces = HeatFace[]
    for (level, level_faces) in zip(levels, simulation.poisson.faces)
        grid, cuts = level.grid, level.cuts
        for face in level_faces
            cell, d = face.cell, face.axis
            push!(faces, HeatFace(face.lower, face.upper, d, open_center(grid, cuts.distance, cell, d), cuts.aperture[cell, d] * grid.h^2,
                                  level.face_flux[cell, d] * grid.h^2, heat_mixing(level.turbulence, cell, d)))
        end
    end
    return faces, heat_port_faces(simulation, numbers.levels[1], simulation.face_flux)
end

# 벽 조각은 그 자리를 푸는 단계의 칸만 읽는다. 그 단계에 유체 칸이 없으면 앞 단계를 본다.
function patch_level(levels, numbers::LevelNumbers, point)
    own = level_number(levels, point)
    return something(findlast(number -> patch_cell(levels[number], numbers.levels[number], point) > 0, 1:own), own)
end

function heat_patch(simulation::InternalFlowSimulation, solved, numbers::LevelNumbers, place::Tuple{Int, Int}, condition::WallHeat, piece, diffusivity::Real)
    moment, area_vector, area = piece
    center = scale3(moment, 1 / area)
    point = sub3(center, scale3(area_vector, simulation.region.nudge_m / norm3(area_vector)))
    levels = flow_levels(simulation)
    number = patch_level(levels, numbers, point)
    return heat_patch(levels[number], solved, numbers.levels[number], place, condition, piece, diffusivity)
end

# 번호 순서의 값을 단계마다의 배열에 놓고, 나눈 칸의 평균과 둘레 칸의 보간을 채운다.
function place_values(simulation::InternalFlowSimulation, numbers::LevelNumbers, values)
    levels = flow_levels(simulation)
    placed = [map(number -> number == 0 ? NaN : values[number], places) for places in numbers.levels]
    exchange_levels!(levels, placed, :mean_cells, :halo_cells)
    return LevelTemperature(placed)
end

# 점의 온도를 읽을 단계와 그 단계의 온도
temperature_level(solution::HeatSolution, point) = solution.simulation, solution.temperature
function temperature_level(solution::HeatSolution{LevelTemperature}, point)
    levels = flow_levels(solution.simulation)
    number = level_number(levels, point)
    return levels[number], solution.temperature.levels[number]
end
