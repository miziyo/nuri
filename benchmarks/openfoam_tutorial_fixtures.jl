# OpenFOAM 튜토리얼 비교의 공통 함수: 기준 CSV 읽기, 속도 차이, 물 자리 차이.
# 기준 자료: benchmarks/openfoam/tutorials.sh (OpenFOAM 1912). 이름의 _x4, _x3은 방향마다 칸을 4배, 3배로 나눈 풀이다.
module OpenFOAMTutorialFixtures

using NuriFlow3D
using TOML

const ROOT = normpath(joinpath(@__DIR__, ".."))

"""
    read_cells(name) -> Vector{NamedTuple}

칸마다 이름 붙은 값 (`x`, `y`, `U_x`, …). 단위는 SI다.
"""
function read_cells(name)
    lines = readlines(joinpath(@__DIR__, "data", "openfoam_tutorials", name * ".csv"))
    names = Tuple(Symbol.(replace.(split(lines[1], ','), "." => "_")))
    return [NamedTuple{names}(Tuple(parse.(Float64, split(line, ',')))) for line in lines[2:end]]
end

function solve_tutorial(name; changes...)
    params = TOML.parsefile(joinpath(ROOT, "examples", "openfoam_tutorials", name * ".toml"))
    for (table, values) in changes
        merge!(get!(params, String(table), Dict{String, Any}()), values)
    end
    return run_flow3d(params; base_directory=ROOT)
end

"""
    velocity_difference(simulation, cells; keep=cell -> true) -> Float64

기준 칸 중심에서 잰 속도의 상대 차이 √(Σ |u − u_기준|² / Σ |u_기준|²).
"""
function velocity_difference(simulation, cells; keep=cell -> true)
    middle = simulation.grid.h
    difference, scale = 0.0, 0.0
    for cell in cells
        if !keep(cell)
            continue
        end
        velocity = velocity_at(simulation, (cell.x, cell.y, middle))
        difference += (velocity[1] - cell.U_x)^2 + (velocity[2] - cell.U_y)^2
        scale += cell.U_x^2 + cell.U_y^2
    end
    return sqrt(difference / scale)
end

"""
    liquid_difference(simulation, cells) -> Float64

물이 있는 자리의 차이 Σ |f − f_기준| / Σ f_기준. 기준 격자의 칸 크기가 거의 같으므로 칸 수로 센다.
"""
function liquid_difference(simulation, cells)
    grid = simulation.grid
    difference, scale = 0.0, 0.0
    for cell in cells
        i = clamp(floor(Int, (cell.x - grid.origin[1]) / grid.h) + 2, 2, grid.dims[1] + 1)
        j = clamp(floor(Int, (cell.y - grid.origin[2]) / grid.h) + 2, 2, grid.dims[2] + 1)
        difference += abs(simulation.fraction[i, j, 2] - cell.alpha_water)
        scale += cell.alpha_water
    end
    return difference / scale
end

# 물의 앞끝 (m): f > 0.5인 칸 중심의 가장 큰 x.
liquid_front_x(cells::AbstractVector) = maximum(cell.x for cell in cells if cell.alpha_water > 0.5)

function liquid_front_x(simulation::FreeSurfaceSimulation)
    grid = simulation.grid
    return maximum(cell_center(grid, cell)[1] for cell in interior_cells(grid) if simulation.fraction[cell] > 0.5)
end

end
