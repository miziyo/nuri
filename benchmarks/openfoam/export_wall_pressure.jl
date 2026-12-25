# 벽 패치의 면마다 자리, 압력, 유체 바깥 넓이 벡터, 마찰력을 CSV로 쓴다. 압력은 벽에 닿은 칸의 값이다 (zeroGradient).
# 마찰력은 (ν + 벽 함수의 ν_t) × 벽에 닿은 칸의 접선 속도 / 거리 × 넓이다 (밀도 1).
# 쓰임: julia export_wall_pressure.jl <작업 폴더> <출력 CSV> <시각 폴더 이름> <패치 이름> <동점성 계수>
# 열: x, y (m), p (m²/s²), area_x, area_y (m²), friction_x, friction_y (m⁴/s²)
using LinearAlgebra
using Printf

include("patch_values.jl")

# 패치의 경계값 목록 (nonuniform List<scalar>)
function read_patch_values(path, patch_name)
    text = read(path, String)
    pattern = Regex("boundaryField.*?\\b$(patch_name)\\s*\\{[^}]*?nonuniform[^(]*\\(([^)]*)\\)", "s")
    return parse.(Float64, split(match(pattern, text)[1]))
end

function export_wall_pressure(case, output, time_name, patch_name, viscosity)
    (; mesh, areas, centers, cells, owner) = read_mesh(case)
    pressure = only.(read_internal_field(joinpath(case, time_name, "p")))
    velocity = read_internal_field(joinpath(case, time_name, "U"))
    eddy_viscosity = read_patch_values(joinpath(case, time_name, "nut"), patch_name)
    patch = only(patch for patch in read_patches(joinpath(mesh, "boundary")) if patch.name == patch_name)
    open(output, "w") do io
        println(io, "x,y,p,area_x,area_y,friction_x,friction_y")
        for (face, extra) in zip(patch.faces, eddy_viscosity)
            cell, size = owner[face], norm(areas[face])
            normal = areas[face] / size
            speed = collect(velocity[cell])
            tangential = speed - dot(speed, normal) * normal
            friction = (viscosity + extra) * size / dot(normal, centers[face] - cells[cell]) * tangential
            @printf(io, "%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g\n", centers[face][1], centers[face][2], pressure[cell], areas[face][1], areas[face][2], friction[1], friction[2])
        end
    end
    return output
end

export_wall_pressure(ARGS[1:4]..., parse(Float64, ARGS[5]))
