# 3D OpenFOAM 결과의 부피 비율을 정육면체 묶음마다 평균해 CSV로 쓴다. 가는 격자의 기준 자료를 작게 줄인다.
# 쓰임: julia export_blocks.jl <작업 폴더> <출력 CSV> <시각 폴더 이름> <장 이름> <묶음의 폭 m>
# 열: x, y, z (묶음의 가운데 m), 장의 평균. 평균이 0.001보다 작은 묶음은 적지 않는다. 묶음 안의 칸은 크기가 같다고 본다.
using Printf

include("patch_values.jl")

function export_blocks(case, output, time_name, field, width)
    cells = read_mesh(case).cells
    values = read_internal_field(joinpath(case, time_name, field))
    totals = Dict{NTuple{3, Int}, Tuple{Float64, Int}}()
    for n in eachindex(cells)
        block = Tuple(floor.(Int, cells[n] ./ width))
        total, count = get(totals, block, (0.0, 0))
        totals[block] = (total + first(values[n]), count + 1)
    end
    open(output, "w") do io
        println(io, "x,y,z,", field)
        for block in sort(collect(keys(totals)); by=reverse)
            total, count = totals[block]
            if total / count >= 1e-3
                @printf(io, "%.6g,%.6g,%.6g,%.4g\n", ((block .+ 0.5) .* width)..., total / count)
            end
        end
    end
    return output
end

export_blocks(ARGS[1], ARGS[2], ARGS[3], ARGS[4], parse(Float64, ARGS[5]))
