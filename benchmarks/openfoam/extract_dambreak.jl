# interFoam 댐 붕괴 결과 (dambreak3d.sh)를 비교용 CSV 한 장으로 줄인다. 저장된 칸 값 (ASCII)을 읽는다.
# 쓰임: julia benchmarks/openfoam/extract_dambreak.jl <column|obstacle> <N> <작업 폴더> <CSV 경로>
# - column: time_s, front_m (바닥 첫 칸 층에서 f = 1/2인 x), left_height_m (왼쪽 벽 첫 칸 기둥의 ∫ f dz)
# - obstacle: time_s, H2_height_m, H4_height_m, P1_pressure_Pa, P3_pressure_Pa (압력은 자료 간격 앞뒤 절반의 평균)
using Printf

include("read_openfoam.jl")

# 칸 번호 (i, j, k) → 저장 순서. 상자가 차지한 칸은 0이다. blockMesh는 x, y, z 순서로 번호를 매기고 subsetMesh는 순서를 지킨다.
function cell_order(kind, N)
    if kind == "column"
        return reshape(collect(1:(64 * N^2)), 4N, 4, 4N)
    end
    order = zeros(Int, N, 5N ÷ 16, 5N ÷ 16)
    h, middle = 128 / N, 20
    number = 0
    for k in axes(order, 3), j in axes(order, 2), i in axes(order, 1)
        x, y, z = (i - 0.5) * h, (j - 0.5) * h - middle, (k - 0.5) * h
        in_box = 27 < x < 33 && abs(y) < 8 && z < 6
        if in_box
            continue
        end
        number += 1
        order[i, j, k] = number
    end
    return order
end

# 칸 중심 값의 선형 보간. 상자 안의 칸은 빼고 무게를 다시 맞춘다. point는 칸 크기로 잰 좌표다.
function interpolate(values, order, point)
    base = floor.(Int, point .+ 0.5)
    share = point .+ 0.5 .- base
    total, weight = 0.0, 0.0
    for corner in Iterators.product(0:1, 0:1, 0:1)
        cell = clamp.(base .+ corner, 1, size(order))
        number = order[cell...]
        portion = prod(ifelse.(corner .== 1, share, 1 .- share))
        if number > 0
            total += portion * values[number]
            weight += portion
        end
    end
    return total / weight
end

# 바닥 첫 칸 층에서 f가 1/2을 지나는 가장 먼 x (칸 단위). 마지막 칸까지 젖으면 벽의 자리다.
function front_position(row)
    last_wet = findlast(>=(0.5), row)
    if last_wet == length(row)
        return Float64(last_wet)
    end
    return last_wet - 0.5 + (row[last_wet] - 0.5) / (row[last_wet] - row[last_wet + 1])
end

scalar_field(folder, name) = only.(read_internal_field(joinpath(folder, name)))

function main(kind, N, case, output)
    times = sort(filter(>(0), [something(tryparse(Float64, name), 0.0) for name in readdir(case)]))
    folders = Dict(parse(Float64, name) => joinpath(case, name) for name in readdir(case) if tryparse(Float64, name) !== nothing)
    order = cell_order(kind, N)
    open(output, "w") do io
        if kind == "column"
            h = 0.146 / N
            println(io, "time_s,front_m,left_height_m")
            for t in times
                f = scalar_field(folders[t], "alpha.water")
                floor_row = [interpolate(f, order, (i - 0.5, 1.6, 0.5)) for i in 1:4N]
                height = sum(interpolate(f, order, (0.5, 1.6, k - 0.5)) for k in 1:4N) * h
                @printf(io, "%.4g,%.6g,%.6g\n", t, front_position(floor_row) * h, height)
            end
            return
        end
        h = 3.22 / N
        side = 5N / 32 + 0.3
        depth = 5N ÷ 16
        probes = [(33.5 * N / 128, side, z / h) for z in (0.025, 0.099)]
        pressures = Dict(t => (p = scalar_field(folders[t], "p"); [interpolate(p, order, probe) for probe in probes]) for t in times)
        println(io, "time_s,H2_height_m,H4_height_m,P1_pressure_Pa,P3_pressure_Pa")
        for t in times
            abs(t / 0.02 - round(t / 0.02)) < 1e-6 || continue
            f = scalar_field(folders[t], "alpha.water")
            heights = [sum(interpolate(f, order, (x / h, side, k - 0.5)) for k in 1:depth) * h for x in (1.0, 2.66)]
            # [t − 0.01, t + 0.01] 구간의 시간 평균 (사다리꼴)
            window = filter(time -> abs(time - t) <= 0.01 + 1e-9, times)
            weights = [abs(abs(time - t) - 0.01) < 1e-9 ? 0.5 : 1.0 for time in window]
            means = sum(weights .* [pressures[time] for time in window]) / sum(weights)
            @printf(io, "%.4g,%.6g,%.6g,%.6g,%.6g\n", t, heights..., means...)
        end
    end
end

main(ARGS[1], parse(Int, ARGS[2]), ARGS[3], ARGS[4])
