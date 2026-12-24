# 둑을 넘는 물 (weirOverflow): 저장한 시각마다 둑 앞 (x = -9 m)과 둑 위 (x = 7.5 m)의 물 깊이를 CSV로 쓴다.
# 쓰임: julia benchmarks/openfoam/export_weir.jl <작업 폴더> <CSV>
include("patch_values.jl")

# `x`에 가장 가까운 칸 기둥의 번호. 둑 높이 (30 m) 위의 칸은 높이가 모두 같다.
function column_above_crest(cells, x)
    above = [number for (number, cell) in enumerate(cells) if cell[2] > 30]
    nearest = cells[above[argmin([abs(cells[number][1] - x) for number in above])]][1]
    return sort([number for number in above if abs(cells[number][1] - nearest) < 1e-6]; by=number -> cells[number][2])
end

function main(case, output)
    cells = read_mesh(case).cells
    columns = [column_above_crest(cells, x) for x in (-9.0, 7.5)]
    heights = [cells[column[2]][2] - cells[column[1]][2] for column in columns]
    times = sort(filter(time -> time !== nothing && time > 0, tryparse.(Float64, readdir(case))))
    open(output, "w") do io
        println(io, "time,upstream,crest")
        for time in times
            name = isinteger(time) ? string(Int(time)) : string(time)
            liquid = read_internal_field(joinpath(case, name, "alpha.water"))
            upstream, crest = [height * sum(liquid[number][1] for number in column) for (column, height) in zip(columns, heights)]
            @printf(io, "%g,%.4f,%.4f\n", time, 30 + upstream, crest)   # 둑 앞의 아래 30 m는 물로 가득하다.
        end
    end
end

main(ARGS...)
