# interFoam 댐 붕괴 결과 (dambreak3d.sh)를 비교용 CSV 한 장으로 줄인다.
# 쓰임: julia benchmarks/openfoam/extract_dambreak.jl <column|obstacle> <작업 폴더> <CSV 경로>
# - column: time_s, front_m (바닥 첫 칸 층에서 f = 1/2인 x), left_height_m (왼쪽 벽 첫 칸 기둥의 ∫ f dz)
# - obstacle: time_s, H2_height_m, H4_height_m, P1_pressure_Pa, P3_pressure_Pa (압력은 자료 간격 앞뒤 절반의 평균)
using DelimitedFiles
using Printf

# 직선 표본의 ∫ f ds (사다리꼴).
function line_integral(table)
    total = 0.0
    for n in 2:size(table, 1)
        total += (table[n, 1] - table[n - 1, 1]) * (table[n, end] + table[n - 1, end]) / 2
    end
    return total
end

# f가 1/2을 지나는 가장 먼 위치.
function front_position(table)
    last_wet = findlast(>=(0.5), table[:, end])
    if last_wet == size(table, 1)
        return table[last_wet, 1]
    end
    share = (table[last_wet, end] - 0.5) / (table[last_wet, end] - table[last_wet + 1, end])
    return table[last_wet, 1] + share * (table[last_wet + 1, 1] - table[last_wet, 1])
end

# [t − w/2, t + w/2] 구간 압력의 시간 평균.
function window_mean(times, values, t, width)
    selected = findall(x -> abs(x - t) <= width / 2, times)
    if isempty(selected)
        return values[argmin(abs.(times .- t))]
    end
    return sum(values[selected]) / length(selected)
end

function main(kind, folder, output)
    lines = joinpath(folder, "postProcessing", "lines")
    names = sort(readdir(lines); by=name -> parse(Float64, name))
    open(output, "w") do io
        println(io, kind == "column" ? "time_s,front_m,left_height_m" : "time_s,H2_height_m,H4_height_m,P1_pressure_Pa,P3_pressure_Pa")
        gauges = kind == "column" ? nothing :
            readdlm(joinpath(folder, "postProcessing", "gauges", "0", "p"); comments=true, comment_char='#')
        for name in names
            t = parse(Float64, name)
            sample(set) = readdlm(joinpath(lines, name, "$(set)_alpha.water.xy"))
            if kind == "column"
                @printf(io, "%.4g,%.6g,%.6g\n", t, front_position(sample("floor")), line_integral(sample("left")))
            else
                times = Float64.(gauges[:, 1])
                first_probe = window_mean(times, Float64.(gauges[:, 2]), t, 0.02)
                second_probe = window_mean(times, Float64.(gauges[:, 3]), t, 0.02)
                @printf(io, "%.4g,%.6g,%.6g,%.6g,%.6g\n", t, line_integral(sample("H2")), line_integral(sample("H4")), first_probe, second_probe)
            end
        end
    end
    return output
end

main(ARGS...)
