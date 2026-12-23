# pipe_tank.sh의 결과에서 축 위 다섯 점 (x = 13, 16, 20, 24, 27 mm)의 속도를 유입 평균 속도로 나눠 쓴다.
# 쓰임: julia axis_velocity.jl <작업 폴더> <칸 크기 mm> <평균 속도 m/s>
# 첫 세 구역이 관이다 (x = 0..12, 12..28, 28..40 mm). 축 옆 첫 칸 층의 값을 x로 선형 보간한다.
using Printf

include("read_openfoam.jl")

function main(case, h, mean_velocity)
    velocity = first.(read_internal_field(joinpath(latest_time_directory(case), "U")))
    cells(length_mm) = floor(Int, length_mm / h + 0.5)
    x, u = Float64[], Float64[]
    offset, start = 0, 0.0
    for length_mm in (12.0, 16.0, 12.0)
        count = cells(length_mm)
        for i in 1:count
            push!(x, start + (i - 0.5) * length_mm / count)
            push!(u, velocity[offset + i])
        end
        offset += count * cells(2.0)
        start += length_mm
    end
    print("axis_velocity_over_U")
    for point in (13.0, 16.0, 20.0, 24.0, 27.0)
        n = searchsortedlast(x, point)
        share = (point - x[n]) / (x[n + 1] - x[n])
        @printf(" %.4f", ((1 - share) * u[n] + share * u[n + 1]) / mean_velocity)
    end
    println()
end

main(ARGS[1], parse(Float64, ARGS[2]), parse(Float64, ARGS[3]))
