# 여러 영역의 열전달 (chtMultiRegionFoam multiRegionHeater)의 결과를 CSV로 쓴다.
# 쓰임: julia benchmarks/openfoam/export_regions.jl <작업 폴더> <시간 기록 CSV> [마지막 시각의 칸 값 CSV]
# 시간 기록: 시각마다 영역의 부피 평균 온도 (K). 칸 값: 칸 중심, 영역 번호 (REGIONS의 차례), 온도, 속도 (고체는 0).
include("patch_values.jl")

const REGIONS = ["bottomWater", "topAir", "heater", "leftSolid", "rightSolid"]

function region_mesh(case, region)
    folder = mktempdir()
    mkpath(joinpath(folder, "constant"))
    symlink(realpath(joinpath(case, "constant", region, "polyMesh")), joinpath(folder, "constant", "polyMesh"))
    return read_mesh(folder)
end

function main(case, history_path, cells_path=nothing)
    meshes = [region_mesh(case, region) for region in REGIONS]
    times = sort(filter(time -> time !== nothing && time > 0, tryparse.(Float64, readdir(case))))
    folder(time) = joinpath(case, isinteger(time) ? string(Int(time)) : string(time))
    temperature(time, region) = only.(read_internal_field(joinpath(folder(time), region, "T")))
    open(history_path, "w") do io
        println(io, join(["time"; REGIONS], ","))
        for time in times
            means = [dot(mesh.volumes, temperature(time, region)) / sum(mesh.volumes) for (mesh, region) in zip(meshes, REGIONS)]
            println(io, join([time; round.(means; digits=4)], ","))
        end
    end
    cells_path === nothing && return
    open(cells_path, "w") do io
        println(io, "x,y,z,region,T,U.x,U.y,U.z")
        for (number, (mesh, region)) in enumerate(zip(meshes, REGIONS))
            path = joinpath(folder(times[end]), region, "U")
            velocities = isfile(path) ? read_internal_field(path) : [zeros(3) for _ in mesh.cells]
            for (center, value, velocity) in zip(mesh.cells, temperature(times[end], region), velocities)
                @printf(io, "%.6g,%.6g,%.6g,%d,%.6g,%.4g,%.4g,%.4g\n", center..., number, value, velocity...)
            end
        end
    end
end

main(ARGS...)
