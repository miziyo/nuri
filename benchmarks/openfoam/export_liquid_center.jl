# interFoam 결과에서 물의 부피 (m³)와 부피 중심 (m)의 기록을 CSV로 쓴다. 자리는 처음 격자의 좌표다. 격자가 통째로 움직이는 풀이에서는 수조 좌표가 된다.
# 쓰임: julia export_liquid_center.jl <작업 폴더> <출력 CSV>
include("patch_values.jl")

function export_liquid_center(case, output)
    (; cells, volumes) = read_mesh(case)
    is_time(name) = tryparse(Float64, name) !== nothing && isfile(joinpath(case, name, "alpha.water"))
    times = sort(filter(is_time, readdir(case)); by=name -> parse(Float64, name))
    open(output, "w") do io
        println(io, "time,volume,x,y,z")
        for time in times
            water = first.(read_internal_field(joinpath(case, time, "alpha.water"))) .* volumes
            println(io, time, ",", round(sum(water); sigdigits=8), ",", join(round.(sum(water .* cells) / sum(water); sigdigits=7), ","))
        end
    end
    return output
end

export_liquid_center(ARGS[1], ARGS[2])
