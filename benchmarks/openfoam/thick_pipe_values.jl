# thick_pipe.sh의 결과에서 출구의 섞인 온도와 안쪽 벽의 평균 온도를 구한다 (유입 0, 바깥 면 1로 나눈 값).
# 쓰임: julia thick_pipe_values.jl <작업 폴더> <길이 칸 수> <단열 구간 칸 수> <유체 반지름 칸 수> <고체 두께 칸 수> <열전도율 비>
using Printf

include("read_openfoam.jl")

function main(case, along, sleeve, inside, across, ratio)
    folder = latest_time_directory(case)
    field(region, name) = first.(read_internal_field(joinpath(folder, region, name)))
    # 유체 칸은 앞 단열 구간, 고체가 두른 구간, 뒤 단열 구간의 순서다.
    first_cell = sleeve * inside
    temperature = field("fluid", "T") .- 300
    fluid = reshape(temperature[first_cell .+ (1:(along * inside))], along, inside)
    last_cells = (first_cell + along * inside) .+ sleeve .* (1:inside)
    solid = reshape(field("solid", "T") .- 300, along, across)
    rings = [j^2 - (j - 1)^2 for j in 1:inside]
    flow = rings .* field("fluid", "U")[last_cells]
    # 벽 온도: 두 옆 칸의 온도를 열전도율로 나눠 이은 값. 칸 크기는 양쪽이 같다.
    wall = (fluid[:, end] .+ ratio .* solid[:, 1]) ./ (1 + ratio)
    @printf("time %s outlet %.5f wall %.5f\n", basename(folder), sum(flow .* temperature[last_cells]) / sum(flow), sum(wall) / along)
end

main(ARGS[1], parse.(Int, ARGS[2:5])..., parse(Float64, ARGS[6]))
