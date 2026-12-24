# 점탄성 유체의 관로 (planarPoiseuille): 저장한 시각마다 대칭면 (y = 1 m)에 닿은 칸의 x 방향 속도를 CSV로 쓴다.
# 쓰임: julia benchmarks/openfoam/export_center_speed.jl <작업 폴더> <CSV>
include("patch_values.jl")

function main(case, output)
    cells = read_mesh(case).cells
    top = argmax(cell[2] for cell in cells)
    times = sort(filter(time -> time !== nothing && time > 0, tryparse.(Float64, readdir(case))))
    open(output, "w") do io
        println(io, "time,distance,U")
        for time in times
            name = isinteger(time) ? string(Int(time)) : string(time)
            @printf(io, "%g,%.6g,%.8g\n", time, 1 - cells[top][2], read_internal_field(joinpath(case, name, "U"))[top][1])
        end
    end
end

main(ARGS...)
