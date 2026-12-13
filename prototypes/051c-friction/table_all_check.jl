# 051c 시험: friction_table.jl의 1차원·2차원 표를 Simscape 시험 V1~V5, VT1~VT4 전체 (외삽 포함)에 비교한다.
# 실행: julia --project=. prototypes/051c-friction/table_all_check.jl
using DelimitedFiles
include(joinpath(@__DIR__, "friction_table.jl"))

const DATA = joinpath(@__DIR__, "data")
const NORMAL_RADIUS = (100 - 1) * 0.13   # (N − N_min) r_eff [N·m], 문턱 1 N

speed_x = [0.0, 100, 400, 1000]
speed_y = [0.3, 0.22, 0.2, 0.19]
for (name, smooth, nearest, x, y, signed) in (
        ("V1", false, false, speed_x, speed_y, false), ("V2", true, false, speed_x, speed_y, false),
        ("V3", false, true, speed_x, speed_y, false), ("V4", true, true, speed_x, speed_y, false),
        ("V5", true, false, [-500.0, 0, 300, 500], [0.25, 0.3, 0.22, 0.2], true))
    table = Table1D(x, y; smooth, nearest)
    for suffix in ("p", "n")
        data = readdlm(joinpath(DATA, "probe_$(name)$(suffix).csv"), ',')
        worst = 0.0
        for i in axes(data, 1)
            q = signed ? data[i, 2] : abs(data[i, 2])
            worst = max(worst, abs(abs(data[i, 3]) / NORMAL_RADIUS - evaluate_table(table, q)[1]))
        end
        println(rpad("$(name)$(suffix)", 6), "max |Δμ| = ", worst)
    end
end

temps = [280.0, 295, 310, 325]
matrix = [0.34 0.30 0.29 0.27; 0.33 0.26 0.25 0.24; 0.30 0.25 0.2 0.19; 0.26 0.24 0.18 0.12]
for (name, smooth, nearest) in (("VT1", false, false), ("VT2", true, false), ("VT3", true, true), ("VT4", false, true))
    table = Table2D(temps, speed_x, matrix; smooth, nearest)
    data = readdlm(joinpath(DATA, "probe_$(name).csv"), ',')
    worst_in = 0.0
    worst_out = 0.0
    for i in axes(data, 1)
        T = data[i, 4]
        w = abs(data[i, 2])
        error = abs(abs(data[i, 3]) / NORMAL_RADIUS - evaluate_table(table, T, w)[1])
        if 280 <= T <= 325 && w <= 1000
            worst_in = max(worst_in, error)
        else
            worst_out = max(worst_out, error)
        end
    end
    println(rpad(name, 6), "max |Δμ| in range = ", worst_in, "   outside = ", worst_out)
end
