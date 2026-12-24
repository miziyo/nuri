# 벽 패치의 면마다 자리, 압력, 유체 바깥 넓이 벡터를 CSV로 쓴다. 압력은 벽에 닿은 칸의 값이다 (zeroGradient).
# 쓰임: julia export_wall_pressure.jl <작업 폴더> <출력 CSV> <시각 폴더 이름> <패치 이름>
# 열: x, y (m), p (m²/s²), area_x, area_y (m²)
using Printf

include("patch_values.jl")

function export_wall_pressure(case, output, time_name, patch_name)
    (; mesh, areas, centers, owner) = read_mesh(case)
    pressure = only.(read_internal_field(joinpath(case, time_name, "p")))
    patch = only(patch for patch in read_patches(joinpath(mesh, "boundary")) if patch.name == patch_name)
    open(output, "w") do io
        println(io, "x,y,p,area_x,area_y")
        for face in patch.faces
            @printf(io, "%.8g,%.8g,%.8g,%.8g,%.8g\n", centers[face][1], centers[face][2], pressure[owner[face]], areas[face][1], areas[face][2])
        end
    end
    return output
end

export_wall_pressure(ARGS...)
