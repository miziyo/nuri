# 051c 시험: 속도·온도 2차원 마찰 표 (VT1~VT4)를 후보 식에 비교한다.
# 실행: julia --project=. prototypes/051c-friction/table2d_check.jl
include(joinpath(@__DIR__, "table_check.jl"))

const TEMPS = [280.0, 295, 310, 325]
const SPEEDS = [0.0, 100, 400, 1000]
const MATRIX = [0.34 0.30 0.29 0.27; 0.33 0.26 0.25 0.24; 0.30 0.25 0.2 0.19; 0.26 0.24 0.18 0.12]

# 속도 먼저: 온도 행마다 속도로 보간한 뒤, 그 값들을 온도로 보간한다.
function speed_first(T, w; smooth, extrap)
    column = [lookup(SPEEDS, MATRIX[i, :], w; smooth, extrap) for i in 1:4]
    return lookup(TEMPS, column, T; smooth, extrap)
end

# 온도 먼저: 속도 열마다 온도로 보간한 뒤, 속도로 보간한다.
function temperature_first(T, w; smooth, extrap)
    row = [lookup(TEMPS, MATRIX[:, j], T; smooth, extrap) for j in 1:4]
    return lookup(SPEEDS, row, w; smooth, extrap)
end

for (name, smooth, extrap) in (("VT1", false, :linear_slope), ("VT2", true, :linear_slope),
        ("VT3", true, :nearest), ("VT4", false, :nearest))
    data = readdlm(joinpath(DATA, "probe_$(name).csv"), ',')
    T = data[:, 4]
    w = abs.(data[:, 2])
    mu = abs.(data[:, 3]) ./ NORMAL_RADIUS
    a = maximum(abs(mu[i] - speed_first(T[i], w[i]; smooth, extrap)) for i in eachindex(T))
    b = maximum(abs(mu[i] - temperature_first(T[i], w[i]; smooth, extrap)) for i in eachindex(T))
    println(name, " T ", round(T[1]; digits=2), "→", round(T[end]; digits=2), "  speed-first ", a, "  temperature-first ", b)
end
