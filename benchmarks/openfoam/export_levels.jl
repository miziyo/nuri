# 2D interFoam 결과에서 자리마다 물의 높이 (m)의 기록을 CSV로 쓴다. 높이는 세로줄의 물의 비율을 더한 값이다. 칸 크기가 고른 격자에서만 맞다.
# 쓰임: julia export_levels.jl <작업 폴더> <출력 CSV> <수조의 높이 m> <자리 x m> [자리 x m ...]
include("patch_values.jl")

function export_levels(case, output, tank_height, places)
    cells = read_mesh(case).cells
    half_width = minimum(cell[1] for cell in cells)
    # 자리가 두 세로줄 사이에 있으면 두 줄의 평균을 낸다.
    columns = [findall(cell -> abs(cell[1] - x) < 1.02 * half_width, cells) for x in places]
    is_time(name) = tryparse(Float64, name) !== nothing && isfile(joinpath(case, name, "alpha.water"))
    times = sort(filter(is_time, readdir(case)); by=name -> parse(Float64, name))
    open(output, "w") do io
        println(io, "time,", join(("level_$(x)" for x in places), ","))
        for time in times
            share = first.(read_internal_field(joinpath(case, time, "alpha.water")))
            levels = [tank_height * sum(share[column]) / length(column) for column in columns]
            println(io, time, ",", join(round.(levels; digits=6), ","))
        end
    end
    return output
end

export_levels(ARGS[1], ARGS[2], parse(Float64, ARGS[3]), parse.(Float64, ARGS[4:end]))
