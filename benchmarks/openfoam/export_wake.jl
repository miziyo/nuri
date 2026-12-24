# 2D OpenFOAM 결과의 시간 평균 속도와 한 점의 속도 기록을 CSV로 쓴다. 흔들리는 후류 (porousBlockage)의 기준 자료를 만든다.
# 쓰임: julia export_wake.jl <작업 폴더> <평균 CSV> <기록 CSV> <시작 시각> <점 x> <점 y>
# 평균: 시작 시각 뒤에 쓴 모든 시각의 산술 평균. 열은 x, y, U_x, U_y. 기록: time, U_x, U_y (점에서 가장 가까운 칸들의 평균).
using Printf

include("patch_values.jl")

function export_wake(case, mean_output, history_output, start_time, point)
    cells = read_mesh(case).cells
    distances = [hypot(cell[1] - point[1], cell[2] - point[2]) for cell in cells]
    nearest = findall(<=(minimum(distances) * (1 + 1e-6)), distances)
    times = sort([(parse(Float64, name), name) for name in readdir(case) if tryparse(Float64, name) !== nothing])
    window = [entry for entry in times if entry[1] >= start_time]
    total = [zeros(2) for _ in cells]
    open(history_output, "w") do io
        println(io, "time,U_x,U_y")
        for (time, name) in window
            velocity = read_internal_field(joinpath(case, name, "U"))
            for n in eachindex(cells)
                total[n] .+= velocity[n][1:2]
            end
            @printf(io, "%.6g,%.6g,%.6g\n", time, sum(velocity[n][1] for n in nearest) / length(nearest), sum(velocity[n][2] for n in nearest) / length(nearest))
        end
    end
    open(mean_output, "w") do io
        println(io, "x,y,U_x,U_y")
        for n in eachindex(cells)
            @printf(io, "%.6g,%.6g,%.6g,%.6g\n", cells[n][1], cells[n][2], total[n][1] / length(window), total[n][2] / length(window))
        end
    end
    return nothing
end

export_wake(ARGS[1], ARGS[2], ARGS[3], parse(Float64, ARGS[4]), parse.(Float64, ARGS[5:6]))
