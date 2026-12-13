# 시제품 056a: Simscape Foundation PS Lookup Table (1D~4D)를 블록 인터페이스로 짧게 구현하고,
# 시험 모델 T1~T6을 독립 기준해 (출력은 닫힌 식, 적분은 꺾임 시각으로 나눈 Gauss–Legendre)와
# Simscape CSV (benchmarks/matlab/simscape_lookup_tables.m)에 비교한다.
# 칸 경계 (격자점)는 감시 함수로 잡고, 걸음 안에서는 칸 번호를 고정한다 (RoundingFunction과 같은 꼴).
# 사용 (저장소 최상위):
#   julia --project=. prototypes/056a-lookup/lookup_prototype.jl            -> B1, B2 측정
#   julia --project=. prototypes/056a-lookup/lookup_prototype.jl write DIR  -> 기준해 CSV를 DIR에 쓴다
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using LinearAlgebra
using Printf
import NuriSystem: n_inputs, n_outputs, has_direct_feedthrough, outputs!, n_events, event_directions, event_terminal,
    event_values!, apply_event!, refresh_mode!, start_mode!, simulation_output!, simulation_internal_state

# ---------- makima 격자점 기울기 (MATLAB makima와 같은 식) ----------
function makima_slopes(x, f)
    N = length(x)
    delta = [(f[i + 1] - f[i]) / (x[i + 1] - x[i]) for i in 1:N-1]
    # 양 끝에 두 개씩 늘린 기울기: δ₀ = 2δ₁ − δ₂, δ₋₁ = 2δ₀ − δ₁ (오른쪽도 같다)
    left0 = 2 * delta[1] - delta[2]
    left1 = 2 * left0 - delta[1]
    right0 = 2 * delta[end] - delta[end - 1]
    right1 = 2 * right0 - delta[end]
    extended = vcat(left1, left0, delta, right0, right1)   # extended[j + 2] = δ_j
    slopes = zeros(N)
    for i in 1:N
        dm2 = extended[i]       # δ_{i−2}
        dm1 = extended[i + 1]   # δ_{i−1}
        d0 = extended[i + 2]    # δ_i
        dp1 = extended[i + 3]   # δ_{i+1}
        w1 = abs(dp1 - d0) + abs(dp1 + d0) / 2
        w2 = abs(dm1 - dm2) + abs(dm1 + dm2) / 2
        if w1 + w2 == 0
            slopes[i] = 0.0
        else
            slopes[i] = (w1 * dm1 + w2 * d0) / (w1 + w2)
        end
    end
    return slopes
end

# ---------- 블록 ----------
struct LookupP{D} <: Block
    grids::NTuple{D, Vector{Float64}}   # 오름차순으로 바꾼 격자
    values::Array{Float64, D}           # 같은 순서로 뒤집은 표
    interpolation::Symbol               # :linear 또는 :smooth (smooth는 D = 1만)
    extrapolation::Symbol               # :linear, :nearest, :error
    slopes::Vector{Float64}             # smooth (1D)의 격자점 기울기
end

function LookupP(grids::Tuple, values; interpolation=:linear, extrapolation=:linear)
    D = length(grids)
    table = Float64.(collect(values))
    ascending = Vector{Vector{Float64}}(undef, D)
    for d in 1:D
        g = Float64.(collect(grids[d]))
        if g[1] > g[end]
            g = reverse(g)
            table = reverse(table; dims=d)
        end
        ascending[d] = g
    end
    slopes = interpolation == :smooth ? makima_slopes(ascending[1], vec(table)) : Float64[]
    return LookupP{D}(Tuple(ascending), table, interpolation, extrapolation, slopes)
end

mutable struct CellsP
    cells::Vector{Int}   # 축마다 칸 번호 k (0: x₁ 아래, N: x_N 위, 그 밖은 [x_k, x_{k+1}])
end

n_inputs(::LookupP{D}) where {D} = D
n_outputs(::LookupP) = 1
has_direct_feedthrough(::LookupP) = true
n_events(::LookupP{D}) where {D} = 2 * D
event_directions(::LookupP{D}) where {D} = repeat([1, -1], D)
event_terminal(::LookupP{D}) where {D} = fill(true, 2 * D)
simulation_internal_state(::LookupP{D}) where {D} = CellsP(zeros(Int, D))

function locate(grid, u)
    N = length(grid)
    if u < grid[1]
        return 0
    elseif u > grid[N]
        return N
    end
    return min(searchsortedlast(grid, u), N - 1)
end

function check_inside(block, d, k)
    N = length(block.grids[d])
    if block.extrapolation == :error && (k == 0 || k == N)
        throw(ArgumentError("lookup table input $d is outside the table grid"))
    end
end

function table_value(block::LookupP{D}, u, cells) where {D}
    if block.interpolation == :smooth
        return smooth_value(block, u[1], cells[1])
    end
    base = zeros(Int, D)
    weights = zeros(D)
    for d in 1:D
        grid = block.grids[d]
        N = length(grid)
        c = clamp(cells[d], 1, N - 1)
        value = block.extrapolation == :nearest ? clamp(u[d], grid[1], grid[N]) : u[d]
        base[d] = c
        weights[d] = (value - grid[c]) / (grid[c + 1] - grid[c])
    end
    total = 0.0
    for corner in 0:(2^D - 1)
        weight = 1.0
        index = zeros(Int, D)
        for d in 1:D
            bit = (corner >> (d - 1)) & 1
            weight *= bit == 1 ? weights[d] : 1 - weights[d]
            index[d] = base[d] + bit
        end
        total += weight * block.values[index...]
    end
    return total
end

function smooth_value(block, u, k)
    grid = block.grids[1]
    f = vec(block.values)
    N = length(grid)
    if k == 0
        if block.extrapolation == :nearest
            return f[1]
        end
        return f[1] + block.slopes[1] * (u - grid[1])
    elseif k == N
        if block.extrapolation == :nearest
            return f[N]
        end
        return f[N] + block.slopes[N] * (u - grid[N])
    end
    h = grid[k + 1] - grid[k]
    s = (u - grid[k]) / h
    h00 = 2s^3 - 3s^2 + 1
    h01 = -2s^3 + 3s^2
    h10 = s^3 - 2s^2 + s
    h11 = s^3 - s^2
    return h00 * f[k] + h01 * f[k + 1] + h * (h10 * block.slopes[k] + h11 * block.slopes[k + 1])
end

function outputs!(y, block::LookupP{D}, x, u, t) where {D}
    cells = [locate(block.grids[d], u[d]) for d in 1:D]
    y[1] = table_value(block, u, cells)
    return nothing
end

function simulation_output!(y, block::LookupP, x, u, t, mode, workspace)
    y[1] = table_value(block, u, mode.cells)
    return nothing
end

function event_values!(g, block::LookupP{D}, x, u, t, mode) where {D}
    for d in 1:D
        grid = block.grids[d]
        N = length(grid)
        k = mode.cells[d]
        # 위 경계 (상승): 칸 N에는 위 경계가 없다. 아래 경계 (하강): 칸 0에는 없다.
        g[2d - 1] = k < N ? u[d] - grid[k + 1] : -1.0
        g[2d] = k > 0 ? u[d] - grid[k] : 1.0
    end
    return nothing
end

function apply_event!(x, block::LookupP, u, t, index, mode)
    d = (index + 1) ÷ 2
    mode.cells[d] += isodd(index) ? 1 : -1
    check_inside(block, d, mode.cells[d])
    return nothing
end

function refresh_mode!(mode, block::LookupP{D}, x, u, t) where {D}
    for d in 1:D
        grid = block.grids[d]
        N = length(grid)
        k = mode.cells[d]
        lower = k > 0 ? grid[k] : -Inf
        upper = k < N ? grid[k + 1] : Inf
        if u[d] < lower || u[d] > upper
            mode.cells[d] = locate(grid, u[d])
            check_inside(block, d, mode.cells[d])
        end
    end
    return nothing
end

function start_mode!(mode, block::LookupP{D}, x, u, t, x_probe, u_probe, t_probe) where {D}
    for d in 1:D
        mode.cells[d] = locate(block.grids[d], u[d])
        check_inside(block, d, mode.cells[d])
    end
    return nothing
end

# ---------- 시험 모델 ----------
# 입력 u_d(t) = A sin(2π f t + φ) + b. (A, b, f [Hz], φ [rad])
const T_END_S = 1.0

# 표 값은 식으로 정한다 (명세에 그대로 옮길 수 있게).
table3(i, j, k) = sin(i + 2j) + 0.3k - 0.1 * i * k
table4(i, j, k, l) = cos(i + j) + 0.2k * l - 0.1i * l + 0.05j

function case(name)
    if name == "T1"
        return (grids=([0.0, 1, 2.5, 3, 5],), values=[0.0, 2, 1, 1.5, 0.5], interpolation=:linear, extrapolation=:linear,
                inputs=[(3.0, 2.4, 1.5, 0.0)])
    elseif name == "T2"
        return (grids=([0.0, 1, 2.5, 3, 5],), values=[0.0, 2, 1, 1.5, 0.5], interpolation=:smooth, extrapolation=:linear,
                inputs=[(3.0, 2.4, 1.5, 0.0)])
    elseif name == "T3"
        return (grids=([5.0, 4, 2.5, 2, 1],), values=[4.0, 1.5, 1, 3, 0], interpolation=:smooth, extrapolation=:nearest,
                inputs=[(3.5, 3.1, 1.0, 0.0)])
    elseif name == "T4"
        values = [0.0 1 0 2; 1 3 2 0; 2 0 1 1; 0 1 3 2; 1 2 0 4]
        return (grids=([0.0, 1, 2.5, 3, 5], [0.0, 0.5, 2, 4]), values=values, interpolation=:linear, extrapolation=:linear,
                inputs=[(3.0, 2.4, 1.0, 0.0), (2.5, 2.1, 1.7, 0.3)])
    elseif name == "T5"
        grids = ([0.0, 1, 2.5, 4], [3.0, 2, 0.5, 0], [0.0, 0.7, 1.5])
        values = [table3(i, j, k) for i in 1:4, j in 1:4, k in 1:3]
        return (grids=grids, values=values, interpolation=:linear, extrapolation=:nearest,
                inputs=[(2.6, 2.1, 1.1, 0.0), (2.0, 1.4, 1.75, 0.4), (1.2, 0.8, 0.8, 0.2)])
    end
    grids = ([0.0, 1, 2], [0.0, 0.5, 1.5], [2.0, 1, 0], [0.0, 1, 3])
    values = [table4(i, j, k, l) for i in 1:3, j in 1:3, k in 1:3, l in 1:3]
    return (grids=grids, values=values, interpolation=:linear, extrapolation=:linear,
            inputs=[(1.3, 1.1, 1.1, 0.0), (1.0, 0.8, 1.75, 0.4), (1.2, 0.9, 0.8, 0.2), (1.8, 1.4, 0.6, 0.1)])
end

const CASES = ("T1", "T2", "T3", "T4", "T5", "T6")

function build_system(name)
    c = case(name)
    D = length(c.grids)
    system = BlockSystem()
    for d in 1:D
        A, b, f, phase = c.inputs[d]
        add_block!(system, "u$d", SineWave(; amplitude=A, bias=b, frequency_Hz=f, phase_rad=phase))
    end
    add_block!(system, "table", LookupP(c.grids, c.values; interpolation=c.interpolation, extrapolation=c.extrapolation))
    add_block!(system, "integral", Integrator(0.0))
    for d in 1:D
        connect!(system, ("u$d", 1), ("table", d))
    end
    connect!(system, ("table", 1), ("integral", 1))
    return system
end

# ---------- 독립 기준해 ----------
input_value(spec, t) = spec[1] * sin(2π * spec[3] * t + spec[4]) + spec[2]

# u(t) = x를 푸는 시각들 (0 < t < T). sin(θ) = s의 두 해 계열을 2π마다 늘린다.
function crossing_times(spec, x, stop_s)
    A, b, f, phase = spec
    s = (x - b) / A
    times = Float64[]
    if abs(s) > 1
        return times
    end
    base = asin(s)
    for theta0 in (base, π - base)
        for n in -2:ceil(Int, f * stop_s) + 2
            t = (theta0 + 2π * n - phase) / (2π * f)
            if 0 < t < stop_s
                push!(times, t)
            end
        end
    end
    return times
end

function gauss_legendre(n)
    beta = [k / sqrt(4k^2 - 1) for k in 1:n-1]
    E = eigen(SymTridiagonal(zeros(n), beta))
    return E.values, 2 .* E.vectors[1, :] .^ 2
end
const GL_NODES, GL_WEIGHTS = gauss_legendre(20)

# 순수 함수 값: 칸을 매번 찾는다 (모드 없음).
function exact_value(block, c, t)
    u = [input_value(spec, t) for spec in c.inputs]
    y = zeros(1)
    outputs!(y, block, nothing, u, t)
    return y[1]
end

function integrate_piece(block, c, a, b)
    total = 0.0
    pieces = 8
    for p in 0:pieces-1
        left = a + (b - a) * p / pieces
        right = a + (b - a) * (p + 1) / pieces
        half = (right - left) / 2
        middle = (right + left) / 2
        for (node, weight) in zip(GL_NODES, GL_WEIGHTS)
            total += weight * half * exact_value(block, c, middle + half * node)
        end
    end
    return total
end

function reference(name)
    c = case(name)
    block = LookupP(c.grids, c.values; interpolation=c.interpolation, extrapolation=c.extrapolation)
    breaks = Float64[]
    for (d, spec) in enumerate(c.inputs)
        for x in block.grids[d]
            append!(breaks, crossing_times(spec, x, T_END_S))
        end
    end
    times = [T_END_S * k / 100 for k in 0:100]
    nodes = sort(unique(vcat(breaks, times)))
    nodes = nodes[nodes .>= 0]
    integral = 0.0
    values = zeros(2, 101)
    record = 1
    previous = 0.0
    for t in nodes
        if t > previous
            integral += integrate_piece(block, c, previous, t)
            previous = t
        end
        while record <= 101 && times[record] == t
            values[1, record] = exact_value(block, c, t)
            values[2, record] = integral
            record += 1
        end
    end
    return values, length(breaks)
end

function relative_error(outputs, ref)
    worst = 0.0
    for row in axes(ref, 1)
        scale = maximum(abs, ref[row, :])
        worst = max(worst, maximum(abs, outputs[row, :] .- ref[row, :]) / scale)
    end
    return worst
end

function read_csv(path)
    rows = readlines(path)[2:end]
    return reduce(hcat, [parse.(Float64, split(r, ',')) for r in rows])
end

output_matrix(result) = vcat(result.outputs["table"][1:1, :], result.outputs["integral"][1:1, :])

if abspath(PROGRAM_FILE) == (@__FILE__)
    references = Dict{String, Matrix{Float64}}()
    for name in CASES
        ref, count = reference(name)
        references[name] = ref
        println("$name kink crossings: $count")
    end
    if length(ARGS) == 2 && ARGS[1] == "write"
        for name in CASES
            open(joinpath(ARGS[2], "lookup_table_reference_$name.csv"), "w") do io
                println(io, "t_s,y,integral")
                for k in 1:101
                    t = T_END_S * (k - 1) / 100
                    println(io, join([@sprintf("%.17e", v) for v in vcat(t, references[name][:, k])], ","))
                end
            end
        end
    end
    for name in CASES
        system = build_system(name)
        line = name
        simscape_path = joinpath(@__DIR__, "..", "..", "benchmarks", "data", "simscape_lookup_table_$name.csv")
        for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            for rtol in (1e-6, 1e-8, 1e-10)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=T_END_S, n_steps=100)
                outputs = output_matrix(result)
                line *= @sprintf(" %s %.0e %.2e", label, rtol, relative_error(outputs, references[name]))
                if rtol == 1e-10
                    line *= @sprintf(" [ev %d", length(result.events))
                    if isfile(simscape_path)
                        line *= @sprintf(" sim %.2e", relative_error(outputs, read_csv(simscape_path)[2:end, :]))
                    end
                    line *= "]"
                end
            end
        end
        println(line)
        flush(stdout)
    end
end
