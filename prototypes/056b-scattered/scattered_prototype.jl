# 시제품 056b: Simscape Foundation PS Scattered Lookup Table (2D), (3D)의 모드와 감시 함수를
# 블록 인터페이스로 짧게 구현하고, 시험 모델 S1~S5를 MATLAB 기준해와 Simscape CSV에 비교한다.
# 들로네 삼각분할은 여기서 만들지 않는다. MATLAB delaunayTriangulation의 연결 목록
# (benchmarks/data/scattered_lookup_simplices_Sk.csv)을 읽는다. 구현 작업은 순수 Julia 들로네를 직접 만든다.
# 모드: 단체 번호 s > 0 (껍질 안) 또는 −j (껍질 밖, 가장 가까운 껍질 꼭짓점 j).
# 감시 함수 두 개 (둘 다 하강 교차):
#   안: g₁ = min λᵢ(u) (무게중심 좌표), g₂ = 1.
#   밖: g₁ = max_F (n_F·u − c_F) (껍질 면의 바깥 방향 거리), g₂ = min_{w≠v} (|u − w|² − |u − v|²).
# 사용 (저장소 최상위):
#   julia --project=. prototypes/056b-scattered/scattered_prototype.jl
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using LinearAlgebra
using Printf
import NuriSystem: n_inputs, n_outputs, has_direct_feedthrough, outputs!, n_events, event_directions, event_terminal,
    event_values!, apply_event!, refresh_mode!, start_mode!, simulation_output!, simulation_internal_state

struct ScatteredP <: Block
    points::Matrix{Float64}        # 행 = 점
    values::Vector{Float64}
    simplices::Matrix{Int}         # 행 = 단체의 꼭짓점 번호
    barycentric::Vector{Matrix{Float64}}  # 단체마다 λ = B [u; 1]
    planes::Matrix{Float64}        # 행 = [g; c₀], y = g·u + c₀
    facets::Vector{Vector{Int}}    # 껍질 면 (꼭짓점 번호)
    facet_simplex::Vector{Int}     # 면을 가진 단체
    facet_normals::Matrix{Float64} # 행 = 바깥 방향 단위 법선
    facet_offsets::Vector{Float64} # n·u − c = 0
    hull_vertices::Vector{Int}
    vertex_gradients::Matrix{Float64}
    nearest::Bool
end

function ScatteredP(points, values, simplices; extrapolation=:linear)
    D = size(points, 2)
    m = size(simplices, 1)
    barycentric = Matrix{Float64}[]
    planes = zeros(m, D + 1)
    volumes = zeros(m)
    for s in 1:m
        vertices = simplices[s, :]
        matrix = hcat(points[vertices, :], ones(D + 1))   # 행 i: [p_iᵀ 1]
        push!(barycentric, inv(Matrix(matrix')))          # [u; 1] = Mᵀ λ
        planes[s, :] = matrix \ values[vertices]
        volumes[s] = abs(det(matrix)) / factorial(D)
    end
    # 껍질 면: 한 단체에만 속하는 면.
    count = Dict{Vector{Int}, Vector{Int}}()
    for s in 1:m
        for i in 1:(D + 1)
            face = sort(deleteat!(collect(simplices[s, :]), i))
            push!(get!(count, face, Int[]), s)
        end
    end
    facets = Vector{Int}[]
    facet_simplex = Int[]
    for (face, owners) in count
        if length(owners) == 1
            push!(facets, face)
            push!(facet_simplex, owners[1])
        end
    end
    normals = zeros(length(facets), D)
    offsets = zeros(length(facets))
    for (k, face) in enumerate(facets)
        if D == 2
            edge = points[face[2], :] - points[face[1], :]
            normal = [edge[2], -edge[1]]
        else
            normal = cross(points[face[2], :] - points[face[1], :], points[face[3], :] - points[face[1], :])
        end
        normal ./= norm(normal)
        opposite = setdiff(simplices[facet_simplex[k], :], face)[1]
        if dot(normal, points[opposite, :] - points[face[1], :]) > 0
            normal = -normal
        end
        normals[k, :] = normal
        offsets[k] = dot(normal, points[face[1], :])
    end
    hull_vertices = sort(unique(reduce(vcat, facets)))
    gradients = zeros(length(hull_vertices), D)
    for (j, v) in enumerate(hull_vertices)
        attached = [s for s in 1:m if v in simplices[s, :]]
        weights = volumes[attached] ./ sum(volumes[attached])
        gradients[j, :] = vec(weights' * planes[attached, 1:D])
    end
    return ScatteredP(points, values, simplices, barycentric, planes, facets, facet_simplex, normals, offsets,
        hull_vertices, gradients, extrapolation == :nearest)
end

dimension(block::ScatteredP) = size(block.points, 2)
barycentric_coordinates(block, s, u) = block.barycentric[s] * vcat(u, 1.0)

function hull_distance(block, u)
    return maximum(block.facet_normals * u .- block.facet_offsets)
end

function nearest_hull_vertex(block, u)
    distances = [sum(abs2, u .- block.points[v, :]) for v in block.hull_vertices]
    return argmin(distances)
end

# 사건 직후의 입력은 경계 위에 있어 새 모드의 감시 값이 반올림으로 −1e-16쯤 된다.
# 이 크기의 음수는 유효로 보아야 한다 (S5에서 단체 3 → 6 직후 다시 3으로 되돌아가 사건을 놓쳤다).
const MODE_TOLERANCE = 1e-10

function locate(block, u)
    best = 0
    best_min = -Inf
    for s in axes(block.simplices, 1)
        smallest = minimum(barycentric_coordinates(block, s, u))
        if smallest > best_min
            best_min = smallest
            best = s
        end
    end
    # 자료점이나 면 위에서는 붙은 단체의 min λ가 모두 −1e-17쯤일 수 있다 (refresh_mode!와 같은 허용 오차).
    if best_min >= -MODE_TOLERANCE
        return best
    end
    return -nearest_hull_vertex(block, u)
end

function mode_value(block, mode, u)
    if mode > 0
        return dot(block.planes[mode, 1:end-1], u) + block.planes[mode, end]
    end
    v = block.hull_vertices[-mode]
    if block.nearest
        return block.values[v]
    end
    return block.values[v] + dot(block.vertex_gradients[-mode, :], u .- block.points[v, :])
end

n_inputs(block::ScatteredP) = dimension(block)
n_outputs(::ScatteredP) = 1
has_direct_feedthrough(::ScatteredP) = true
n_events(::ScatteredP) = 2
event_directions(::ScatteredP) = [-1, -1]
event_terminal(::ScatteredP) = [true, true]
simulation_internal_state(::ScatteredP) = Ref(1)

outputs!(y, block::ScatteredP, x, u, t) = (y[1] = mode_value(block, locate(block, collect(u)), collect(u)); nothing)
simulation_output!(y, block::ScatteredP, x, u, t, mode, workspace) = (y[1] = mode_value(block, mode[], collect(u)); nothing)

function vertex_margin(block, j, u)
    v = block.hull_vertices[j]
    own = sum(abs2, u .- block.points[v, :])
    margin = Inf
    for (k, w) in enumerate(block.hull_vertices)
        if k != j
            margin = min(margin, sum(abs2, u .- block.points[w, :]) - own)
        end
    end
    return margin
end

function event_values!(g, block::ScatteredP, x, u, t, mode)
    point = collect(u)
    if mode[] > 0
        g[1] = minimum(barycentric_coordinates(block, mode[], point))
        g[2] = 1.0
    else
        g[1] = hull_distance(block, point)
        g[2] = vertex_margin(block, -mode[], point)
    end
    return nothing
end

function apply_event!(x, block::ScatteredP, u, t, index, mode)
    point = collect(u)
    s = mode[]
    if s > 0
        # 가장 작은 λ의 맞은편 면을 건넌다: 이웃 단체 또는 껍질 밖.
        i = argmin(barycentric_coordinates(block, s, point))
        face = sort(deleteat!(collect(block.simplices[s, :]), i))
        neighbor = 0
        for other in axes(block.simplices, 1)
            if other != s && issubset(face, block.simplices[other, :])
                neighbor = other
            end
        end
        mode[] = neighbor > 0 ? neighbor : -nearest_hull_vertex(block, point)
    elseif index == 1
        # 껍질 면을 건너 들어온다: 바깥 방향 거리가 가장 큰 면의 단체.
        k = argmax(block.facet_normals * point .- block.facet_offsets)
        mode[] = block.facet_simplex[k]
    else
        # 다른 껍질 꼭짓점이 더 가까워졌다.
        j = -s
        v = block.hull_vertices[j]
        own = sum(abs2, point .- block.points[v, :])
        best = j
        best_margin = Inf
        for (k, w) in enumerate(block.hull_vertices)
            margin = sum(abs2, point .- block.points[w, :]) - own
            if k != j && margin < best_margin
                best_margin = margin
                best = k
            end
        end
        mode[] = -best
    end
    return nothing
end


function diameter(block)
    return maximum(norm(block.points[i, :] - block.points[j, :]) for i in axes(block.points, 1), j in axes(block.points, 1))
end

function refresh_mode!(mode, block::ScatteredP, x, u, t)
    point = collect(u)
    scale = diameter(block)
    if mode[] > 0
        valid = minimum(barycentric_coordinates(block, mode[], point)) >= -MODE_TOLERANCE
    else
        valid = hull_distance(block, point) >= -MODE_TOLERANCE * scale &&
            vertex_margin(block, -mode[], point) >= -MODE_TOLERANCE * scale^2
    end
    if !valid
        mode[] = locate(block, point)
    end
    return nothing
end

function start_mode!(mode, block::ScatteredP, x, u, t, x_probe, u_probe, t_probe)
    # 시작 직후 입력의 칸을 쓴다 (경계나 점 위에서 시작해도 진행 방향의 칸).
    mode[] = locate(block, collect(u_probe))
    return nothing
end

# ---------- 시험 모델 (benchmarks/matlab/scattered_lookup_models.m과 같다) ----------
const SPIKE2 = [6 2; 3.5 1.3; 3.5 2.7; 2.0 0.95; 2.0 3.05; 0.0 0.6; 0.1 3.4; -1 0.5; -1.05 3.5;
    0.3 1.4; 1.2 2.6; 2.4 1.9; 0.8 2.1; 1.6 1.4; -0.4 2.4; 2.7 2.5]
const RANDOM2 = [0.31 1.15; 3.12 3.64; 1.75 0.85; 2.89 1.81; 3.91 3.72; 2.15 0.1; 2 2.4; 0.29 3.8;
    1.07 0.92; 2 2.19; 2.72 3.64; 3.21 0.53; 1.52 2.09; 0.26 3; 0 0; 4 0; 4 4; 0 4.2; 2 -0.5]
const RANDOM3 = [0.36 0.04 1.44; 0.04 0.23 1.2; 0.93 0.63 1.1; 1.45 0.32 1.9; 0.84 1.52 1.97;
    0.97 1.64 0.68; 0.03 0.69 0.48; 0.97 0.64 1.59; 1.88 0.22 0.13; 1.7 0.17 0.73; 1.46 1.43 0.14;
    0.22 1.2 0.64; 1.79 0.11 0.14; 1.71 0.96 0.58; 0.33 0.8 1.58; 1.26 1.7 1.81;
    0 0 0; 2 0 0; 0 2 0; 0 0 2; 1.98 2 2.03]
const SPIKE3 = [6 2 2; 3.5 1.3 1.5; 3.5 2.7 1.6; 3.5 2.05 2.8; -1 0.241 0.731; -1 3.807 0.962;
    -1 2.129 3.96; 1.2 0.912 1.174; 1.3 3.059 1.386; 1.1 2.087 3.29; 0.2 1.6 1.7; 0.6 2.3 2.4;
    1.9 1.7 1.8; 0.9 2 1.5; 2.6 2.1 2; -0.3 2.5 1.8; 1.2 1.5 2.4]
value2(p) = sin(p[1]) + 0.5 * p[2]^2 - 0.3 * p[1] * p[2]
value3(p) = sin(p[1]) + p[2] * p[3] - 0.4 * p[1]^2

function case_spec(name)
    if name == "S1"
        return (points=SPIKE2, value=value2, extrapolation=:linear, simplices="S1",
            inputs=((3.3, 3.0, 1.0, 0.0), (0.3, 2.0, 1.5, 0.7)))
    elseif name == "S2"
        return (points=RANDOM2, value=value2, extrapolation=:nearest, simplices="S2",
            inputs=((3.5, 2.0, 0.6, 0.0), (3.2, 2.0, 0.85, 0.4)))
    elseif name == "S3"
        return (points=RANDOM3, value=value3, extrapolation=:nearest, simplices="S3",
            inputs=((1.6, 1.0, 0.5, 0.0), (1.5, 1.0, 0.7, 0.3), (1.4, 1.0, 0.9, 0.6)))
    elseif name == "S4"
        return (points=SPIKE3, value=value3, extrapolation=:linear, simplices="S4",
            inputs=((3.3, 3.0, 1.0, 0.0), (0.12, 2.01, 1.5, 0.7), (0.12, 1.97, 1.2, 0.2)))
    else
        return (points=SPIKE2, value=value2, extrapolation=:linear, simplices="S1",
            inputs=((3.4, 2.4, 1.0, 0.0), (0.2, 1.9, 1.5, 0.0)))
    end
end

read_csv(path; skip=1) = reduce(hcat, [parse.(Float64, split(r, ',')) for r in readlines(path)[(1 + skip):end]])

function build_system(name)
    c = case_spec(name)
    points = Float64.(c.points)
    values = [c.value(points[i, :]) for i in axes(points, 1)]
    simplices = Int.(read_csv(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "scattered_lookup_simplices_$(c.simplices).csv"); skip=0)')
    system = BlockSystem()
    for (d, (A, b, f, phase)) in enumerate(c.inputs)
        add_block!(system, "u$d", SineWave(; amplitude=A, bias=b, frequency_Hz=f, phase_rad=phase))
    end
    add_block!(system, "table", ScatteredP(points, values, simplices; extrapolation=c.extrapolation))
    add_block!(system, "integral", Integrator(0.0))
    for d in eachindex(c.inputs)
        connect!(system, ("u$d", 1), ("table", d))
    end
    connect!(system, ("table", 1), ("integral", 1))
    return system
end

function relative_error(outputs, ref)
    worst = 0.0
    for row in axes(ref, 1)
        scale = maximum(abs, ref[row, :])
        worst = max(worst, maximum(abs, outputs[row, :] .- ref[row, :]) / scale)
    end
    return worst
end

output_matrix(result) = vcat(result.outputs["table"][1:1, :], result.outputs["integral"][1:1, :])

if abspath(PROGRAM_FILE) == (@__FILE__)
    data = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
    for name in ("S1", "S2", "S3", "S4", "S5")
        system = build_system(name)
        reference = read_csv(joinpath(data, "scattered_lookup_reference_$name.csv"))[2:3, :]
        simscape = read_csv(joinpath(data, "simscape_scattered_lookup_$name.csv"))[2:3, :]
        switches = vec(read_csv(joinpath(data, "scattered_lookup_events_$name.csv")))
        line = name
        for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            for rtol in (1e-6, 1e-8, 1e-10)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=1.0, n_steps=100)
                outputs = output_matrix(result)
                line *= @sprintf(" %s %.0e %.2e", label, rtol, relative_error(outputs, reference))
                if rtol == 1e-10
                    times = [event.time_s for event in result.events]
                    timing = length(times) == length(switches) ? maximum(abs.(sort(times) .- switches)) : NaN
                    line *= @sprintf(" [ev %d/%d dt %.1e sim %.2e]", length(times), length(switches), timing,
                        relative_error(outputs, simscape))
                end
            end
        end
        println(line)
        flush(stdout)
    end
end
