# 시제품 028: Simscape Foundation 물리 신호의 벡터 블록 6개 (PS Concatenate, PS Dot Product, PS Sum of Elements,
# PS Selector, PS Three-Element Demux, PS Vector Norm)와 PS State-Space의 다입출력.
# 벡터·행렬 신호는 연속한 스칼라 포트 묶음이다. 행렬 m×n은 열 우선 순서 (MATLAB `A(:)`)로 펼친다.
# 시험 모델 V1을 기준해와 Simscape CSV에 비교한다.
# 사용 (저장소 최상위): julia --project=. prototypes/028-vector/vector_prototype.jl [기준 CSV 출력 폴더]
using NuriSystem
using NuriODE
using NuriODE: DormandPrince, BDF, NDF
using LinearAlgebra
using Printf
import NuriSystem: n_inputs, n_outputs, has_direct_feedthrough, outputs!, n_states, initial_state, derivatives!

# ---------- 블록 ----------
# Concatenate: 크기 (r₁, c₁), (r₂, c₂). 세로 [I1; I2] (c₁ = c₂) 또는 가로 [I1 I2] (r₁ = r₂).
struct ConcatenateP <: Block
    first_size::Tuple{Int, Int}
    second_size::Tuple{Int, Int}
    columns::Bool
end
n_inputs(b::ConcatenateP) = prod(b.first_size) + prod(b.second_size)
n_outputs(b::ConcatenateP) = n_inputs(b)
has_direct_feedthrough(::ConcatenateP) = true
function outputs!(y, b::ConcatenateP, x, u, t)
    n1 = prod(b.first_size)
    first = reshape(u[1:n1], b.first_size)
    second = reshape(u[n1+1:end], b.second_size)
    y .= vec(b.columns ? hcat(first, second) : vcat(first, second))
    nothing
end
concat_size(b::ConcatenateP) = b.columns ? (b.first_size[1], b.first_size[2] + b.second_size[2]) :
    (b.first_size[1] + b.second_size[1], b.first_size[2])

struct DotProductP <: Block
    width::Int
end
n_inputs(b::DotProductP) = 2 * b.width
n_outputs(::DotProductP) = 1
has_direct_feedthrough(::DotProductP) = true
outputs!(y, b::DotProductP, x, u, t) = (y[1] = dot(u[1:b.width], u[b.width+1:end]); nothing)

# Sum of Elements: MATLAB sum(I)는 첫 번째 크기가 1이 아닌 차원으로 더한다 (열 벡터·행 벡터 → 스칼라, 행렬 → 열 합 1×n).
struct SumOfElementsP <: Block
    size::Tuple{Int, Int}
    all::Bool
end
n_inputs(b::SumOfElementsP) = prod(b.size)
n_outputs(b::SumOfElementsP) = b.all || b.size[1] == 1 || b.size[2] == 1 ? 1 : b.size[2]
has_direct_feedthrough(::SumOfElementsP) = true
function outputs!(y, b::SumOfElementsP, x, u, t)
    if n_outputs(b) == 1
        y[1] = sum(u)
    else
        y .= vec(sum(reshape(u, b.size); dims=1))
    end
    nothing
end

struct SelectorP <: Block
    width::Int
    indices::Vector{Int}
end
n_inputs(b::SelectorP) = b.width
n_outputs(b::SelectorP) = length(b.indices)
has_direct_feedthrough(::SelectorP) = true
outputs!(y, b::SelectorP, x, u, t) = (y .= u[b.indices]; nothing)

struct DemuxP <: Block end
n_inputs(::DemuxP) = 3
n_outputs(::DemuxP) = 3
has_direct_feedthrough(::DemuxP) = true
outputs!(y, ::DemuxP, x, u, t) = (y .= u; nothing)

struct VectorNormP <: Block
    width::Int
end
n_inputs(b::VectorNormP) = b.width
n_outputs(::VectorNormP) = 1
has_direct_feedthrough(::VectorNormP) = true
outputs!(y, b::VectorNormP, x, u, t) = (y[1] = sqrt(dot(u, u)); nothing)

# 다입출력 State-Space: E dx/dt = A x + B u, y = C x + D u.
struct StateSpaceP <: Block
    A::Matrix{Float64}
    B::Matrix{Float64}
    C::Matrix{Float64}
    D::Matrix{Float64}
    x0::Vector{Float64}
end
n_inputs(b::StateSpaceP) = size(b.B, 2)
n_outputs(b::StateSpaceP) = size(b.C, 1)
n_states(b::StateSpaceP) = length(b.x0)
initial_state(b::StateSpaceP) = copy(b.x0)
has_direct_feedthrough(b::StateSpaceP) = any(!iszero, b.D)
outputs!(y, b::StateSpaceP, x, u, t) = (y .= b.C * x .+ b.D * u; nothing)
derivatives!(dx, b::StateSpaceP, x, u, t) = (dx .= b.A * x .+ b.B * u; nothing)

struct SineP <: Block
    amplitude::Float64
    bias::Float64
    frequency_Hz::Float64
    phase::Float64
end
n_inputs(::SineP) = 0
n_outputs(::SineP) = 1
has_direct_feedthrough(::SineP) = false
outputs!(y, b::SineP, x, u, t) = (y[1] = b.amplitude * sin(2pi * b.frequency_Hz * t + b.phase) + b.bias; nothing)

# ---------- 시험 모델 V1 ----------
# 벡터 연결: 출처 블록 출력 1..n을 대상 블록 입력 offset+1..offset+n에.
function connect_vector!(system, source, target, offset, width)
    for k in 1:width
        connect!(system, (source, k), (target, offset + k))
    end
end

const STOP_S = 2.0
const SS_A = [0.0 1.0; -4.0 -0.8]
const SS_B = [0.0 0.0; 1.0 0.5]
const SS_C = [1.0 0.0; 0.0 1.0; 1.0 1.0]
const SS_D = [0.0 0.0; 0.0 0.0; 0.2 0.0]
const SS_X0 = [0.1, -0.2]

# V1: a = sin(2πt) + 0.5, b = 0.7 sin(2π 1.7 t + 0.3), c = 0.4 sin(2π 0.6 t + 1) − 0.2, w = [1 −2 0.5].
#   v = [a [b c]] (가로 연결, 1×3: Simscape Three-Element Demux가 행 벡터를 받는다),
#   M = [[c a]; [b c]] (두 행 벡터의 세로 연결, 2×2, 열 우선으로 c, b, a, c). [a; b]는 세로 (State-Space 입력은 열). 출력 14개:
#   Demux(v) 3, Selector(v; [3 1]) 2, VectorNorm(v), DotProduct(v, w), SumOfElements(v), SumOfElements(M) 2 (열 합),
#   SumOfElements(M; 모두), State-Space([a; b]) 3.
function build_v1()
    s = BlockSystem()
    add_block!(s, "a", SineP(1.0, 0.5, 1.0, 0.0))
    add_block!(s, "b", SineP(0.7, 0.0, 1.7, 0.3))
    add_block!(s, "c", SineP(0.4, -0.2, 0.6, 1.0))
    add_block!(s, "w1", Constant(1.0))
    add_block!(s, "w2", Constant(-2.0))
    add_block!(s, "w3", Constant(0.5))
    add_block!(s, "bc", ConcatenateP((1, 1), (1, 1), true))
    connect!(s, ("b", 1), ("bc", 1)); connect!(s, ("c", 1), ("bc", 2))
    add_block!(s, "v", ConcatenateP((1, 1), (1, 2), true))
    connect!(s, ("a", 1), ("v", 1)); connect_vector!(s, "bc", "v", 1, 2)
    add_block!(s, "w23", ConcatenateP((1, 1), (1, 1), true))
    connect!(s, ("w2", 1), ("w23", 1)); connect!(s, ("w3", 1), ("w23", 2))
    add_block!(s, "w", ConcatenateP((1, 1), (1, 2), true))
    connect!(s, ("w1", 1), ("w", 1)); connect_vector!(s, "w23", "w", 1, 2)
    add_block!(s, "demux", DemuxP()); connect_vector!(s, "v", "demux", 0, 3)
    add_block!(s, "sel", SelectorP(3, [3, 1])); connect_vector!(s, "v", "sel", 0, 3)
    add_block!(s, "norm", VectorNormP(3)); connect_vector!(s, "v", "norm", 0, 3)
    add_block!(s, "dot", DotProductP(3)); connect_vector!(s, "v", "dot", 0, 3); connect_vector!(s, "w", "dot", 3, 3)
    add_block!(s, "sum", SumOfElementsP((1, 3), false)); connect_vector!(s, "v", "sum", 0, 3)
    add_block!(s, "M", ConcatenateP((1, 2), (1, 2), false)); connect_vector!(s, "sel", "M", 0, 2); connect_vector!(s, "bc", "M", 2, 2)
    add_block!(s, "colsum", SumOfElementsP((2, 2), false)); connect_vector!(s, "M", "colsum", 0, 4)
    add_block!(s, "allsum", SumOfElementsP((2, 2), true)); connect_vector!(s, "M", "allsum", 0, 4)
    add_block!(s, "ab", ConcatenateP((1, 1), (1, 1), false))
    connect!(s, ("a", 1), ("ab", 1)); connect!(s, ("b", 1), ("ab", 2))
    add_block!(s, "ss", StateSpaceP(SS_A, SS_B, SS_C, SS_D, SS_X0)); connect_vector!(s, "ab", "ss", 0, 2)
    return s
end
const V1_OUTPUTS = ("demux", "sel", "norm", "dot", "sum", "colsum", "allsum", "ss")
v1_outputs(r) = reduce(vcat, [r.outputs[n] for n in V1_OUTPUTS])

# ---------- 기준해 ----------
setprecision(BigFloat, 128)
B(x) = parse(BigFloat, string(x))
const BIGPI = big(pi)
# 정현 원천 A sin(ω t + φ) + bias를 (A, ω, φ, bias)로.
const SOURCES = Dict("a" => (B(1), 2BIGPI, big(0), B(0.5)), "b" => (B(0.7), 2BIGPI * B(1.7), B(0.3), big(0)),
    "c" => (B(0.4), 2BIGPI * B(0.6), big(1), B(-0.2)))
source(name, t) = (p = SOURCES[name]; p[1] * sin(p[2] * t + p[3]) + p[4])

# State-Space의 닫힌 꼴: x = x_p(t) + e^{At}(x0 − x_p(0)). 입력 [a; b]의 각 성분 (상수, 정현)에 대한 특수해:
#   상수 k: x_p = −A⁻¹ B e k. 정현 A sin(ωt + φ): x_p = Im(X e^{i(ωt+φ)}), X = (iωI − A)⁻¹ B e A.
# A의 고윳값 α ± iβ: e^{At} = e^{αt}[cos βt I + sin βt (A − αI)/β].
function state_space_reference(t)
    A = BigFloat.(SS_A); Bm = BigFloat.(SS_B)
    particular(tt) = begin
        x = zeros(BigFloat, 2)
        for (k, name) in enumerate(("a", "b"))
            amplitude, omega, phase, bias = SOURCES[name]
            e = Bm[:, k]
            x .+= -(A \ e) .* bias
            X = (im * omega * Matrix{Complex{BigFloat}}(I, 2, 2) .- A) \ (e .* amplitude)
            x .+= imag.(X .* exp(im * (omega * tt + phase)))
        end
        x
    end
    alpha = (A[1, 1] + A[2, 2]) / 2
    determinant = A[1, 1] * A[2, 2] - A[1, 2] * A[2, 1]
    beta = sqrt(determinant - alpha^2)
    expA = exp(alpha * t) .* (cos(beta * t) .* Matrix{BigFloat}(I, 2, 2) .+ sin(beta * t) .* (A - alpha * I) ./ beta)
    x = particular(t) .+ expA * (BigFloat.(SS_X0) .- particular(big(0)))
    u = [source("a", t), source("b", t)]
    return BigFloat.(SS_C) * x .+ BigFloat.(SS_D) * u
end

function reference_v1()
    rows = Vector{Vector{BigFloat}}()
    w = [B(1), B(-2), B(0.5)]
    for k in 0:100
        t = B(STOP_S) * k / 100
        a = source("a", t); b = source("b", t); c = source("c", t)
        v = [a, b, c]
        row = vcat(v, [c, a], sqrt(sum(v .^ 2)), sum(v .* w), sum(v), [c + b, a + c], c + a + b + c, state_space_reference(t))
        push!(rows, row)
    end
    return reduce(hcat, rows)
end

function relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = maximum(abs, reference[row, :])
        if scale == 0
            scale = 1.0
        end
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

function read_csv(path)
    rows = readlines(path)[2:end]
    return reduce(hcat, [parse.(Float64, split(r, ',')) for r in rows])
end

function main()
    reference = Float64.(reference_v1())
    labels = "d1,d2,d3,sel1,sel2,norm,dot,sum,colsum1,colsum2,allsum,ss1,ss2,ss3"
    if !isempty(ARGS)
        open(joinpath(ARGS[1], "vector_reference_V1.csv"), "w") do io
            println(io, "t_s," * labels)
            for k in 1:101
                println(io, join([@sprintf("%.17e", v) for v in vcat(STOP_S * (k - 1) / 100, reference[:, k])], ","))
            end
        end
    end
    simscape_path = joinpath(@__DIR__, "..", "..", "benchmarks", "data", "simscape_vector_V1.csv")
    line = "V1"
    for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
        for rtol in (1e-6, 1e-8, 1e-10)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(build_v1(), method; t_end=STOP_S, n_steps=100)
            outputs = v1_outputs(result)
            line *= @sprintf(" %s %.0e %.2e", label, rtol, relative_error(outputs, reference))
            if rtol == 1e-10 && isfile(simscape_path)
                line *= @sprintf(" [sim %.1e]", relative_error(outputs, read_csv(simscape_path)[2:end, :]))
            end
        end
    end
    println(line)
end

if abspath(PROGRAM_FILE) == (@__FILE__)
    main()
end
