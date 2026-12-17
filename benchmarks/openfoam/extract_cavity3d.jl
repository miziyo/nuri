# OpenFOAM 3D 뚜껑 공동 결과에서 중심선 속도를 CSV로 뽑는다.
# 쓰임: julia extract_cavity3d.jl <OpenFOAM 케이스 폴더> <N> <출력 CSV>
# 중심선: u_x(z) (x = y = 0.5), u_z(x) (y = z = 0.5). N이 짝수면 중심선이 칸 면 위에 있으므로
# 둘레 칸 4개의 평균을 쓴다.
include("read_openfoam.jl")

function extract(case, N, output)
    time_directory = latest_time_directory(case)
    centers = read_internal_field(joinpath(time_directory, "C"))
    velocity = read_internal_field(joinpath(time_directory, "U"))
    h = 1 / N
    # 칸 번호 (1부터) → 값
    field = Dict{NTuple{3, Int}, Vector{Float64}}()
    for (center, value) in zip(centers, velocity)
        index = (round(Int, center[1] / h + 0.5), round(Int, center[2] / h + 0.5), round(Int, center[3] / h + 0.5))
        field[index] = value
    end
    middle = N ÷ 2
    open(output, "w") do io
        println(io, "# OpenFOAM simpleFoam 3D cavity, N=$(N), source $(basename(case))")
        println(io, "line,coordinate,velocity")
        for k in 1:N
            total = 0.0
            for a in (middle, middle + 1)
                for b in (middle, middle + 1)
                    total += field[(a, b, k)][1]
                end
            end
            println(io, "ux_of_z,", (k - 0.5) * h, ",", total / 4)
        end
        for i in 1:N
            total = 0.0
            for b in (middle, middle + 1)
                for c in (middle, middle + 1)
                    total += field[(i, b, c)][3]
                end
            end
            println(io, "uz_of_x,", (i - 0.5) * h, ",", total / 4)
        end
    end
    return output
end

extract(ARGS[1], parse(Int, ARGS[2]), ARGS[3])
