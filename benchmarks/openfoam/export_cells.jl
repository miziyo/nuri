# OpenFOAM ASCII 결과의 칸 중심 좌표와 값을 CSV로 쓴다. 튜토리얼 비교 (long_openfoam_tutorials.jl)의 기준 자료를 만든다.
# 쓰임: julia export_cells.jl <작업 폴더> <출력 CSV> <시각 폴더 이름> <장 이름...>    예: ... cavity.csv 0.5 U p
# 열: x, y, z (m), 장마다 스칼라는 한 열, 벡터는 세 열 (U_x, U_y, U_z). z 방향 칸이 하나인 2D 결과는 z가 모두 같다.
# 환경 변수 EVERY=n이면 칸을 n개마다 하나씩만 적는다 (기본 1).
using Printf

include("patch_values.jl")

function export_cells(case, output, time_name, fields, every)
    cells = read_mesh(case).cells
    header = ["x", "y", "z"]
    columns = [[cell[a] for cell in cells] for a in 1:3]
    for field in fields
        values = read_internal_field(joinpath(case, time_name, field))
        width = length(first(values))
        for a in 1:width
            push!(header, width == 1 ? field : "$(field)_$(("x", "y", "z")[a])")
            push!(columns, [value[a] for value in values])
        end
    end
    mkpath(dirname(abspath(output)))
    open(output, "w") do io
        println(io, join(header, ","))
        for n in 1:every:length(cells)
            println(io, join((@sprintf("%.6g", column[n]) for column in columns), ","))
        end
    end
    return output
end

export_cells(ARGS[1], ARGS[2], ARGS[3], ARGS[4:end], parse(Int, get(ENV, "EVERY", "1")))
