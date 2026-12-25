# 벽 옆만 가늘게 나눈 격자의 자료 구조. 자리를 고르는 일은 `refined_patches.jl`, 풀이는 `refined_flow.jl`에 있다.

"""
    WallRefinement(; levels=2, faces=nothing, layer_cells=4, boxes=[])

벽 옆을 가늘게 나누는 방법. `levels`는 칸을 절반으로 나누는 횟수, `faces`는 벽 면의 번호 (`nothing`이면 모든 벽)다.
나눈 단계마다 벽에서 앞 단계 칸의 `layer_cells`배까지 나눈다. `boxes`는 벽과 관계없이 함께 나눌 상자의 두 꼭짓점 (m)이다.
"""
struct WallRefinement
    levels::Int
    faces::Union{Nothing, Vector{Int}}
    layer_cells::Float64
    boxes::Vector{NTuple{2, NTuple{3, Float64}}}
end

function WallRefinement(; levels::Integer=2, faces=nothing, layer_cells::Real=4, boxes=NTuple{2, NTuple{3, Float64}}[])
    if levels < 1 || layer_cells < 1
        throw(ArgumentError("wall refinement needs levels >= 1 and layer_cells >= 1, got $(levels) and $(layer_cells)"))
    end
    return WallRefinement(Int(levels), faces === nothing ? nothing : collect(Int, faces), Float64(layer_cells), collect(boxes))
end

"""
    Transfer

다른 단계의 값으로 채우는 자리의 목록: `target[targets[n]]` = Σ `weights[m]` · `source[sources[m]]`, m은 `starts[n]`부터 `starts[n + 1] − 1`까지.
"""
struct Transfer
    targets::Vector{Int}
    starts::Vector{Int}
    sources::Vector{Int}
    weights::Vector{Float64}
end

const TransferEntry = Pair{Int, Vector{Pair{Int, Float64}}}

function Transfer(entries::Vector{TransferEntry})
    terms = Pair{Int, Float64}[]
    for (_, nodes) in entries
        append!(terms, nodes)
    end
    return Transfer(first.(entries), cumsum([1; length.(last.(entries))]), first.(terms), last.(terms))
end

function fill_from!(target, transfer::Transfer, source)
    Threads.@threads for number in eachindex(transfer.targets)
        total = 0.0
        @inbounds for term in transfer.starts[number]:(transfer.starts[number + 1] - 1)
            total += transfer.weights[term] * source[transfer.sources[term]]
        end
        @inbounds target[transfer.targets[number]] = total
    end
    return target
end

"""
    SideMatch

굵은 운동량 칸 (속도 면 `cell`, 방향 `d`)의 e 방향 옆면 하나. `side`가 −1이면 아래 옆면, 1이면 위 옆면이다. `position`은 `WallCuts.faces[d]`의 번호다.
`parts`는 이 옆면에 맞닿은 가는 운동량 칸의 옆면 (칸, 넓이의 몫, 벽에 닿지 않는가)이다. 칸은 `side_flux[칸, d, e]`처럼 옆면의 위쪽 칸이다.
"""
struct SideMatch
    cell::CartesianIndex{3}
    d::Int
    e::Int
    side::Int
    position::Int
    parts::Vector{Tuple{CartesianIndex{3}, Float64, Bool}}
end

"""
    LevelExchange

이웃한 두 단계 사이에 값을 옮기는 목록. `mean_…`는 가는 값의 평균을 굵은 단계에, `halo_…`는 굵은 값의 보간을 가는 단계의 둘레에 쓴다.
`…_cells`는 k와 ε, `…_viscosity`는 벽 법칙으로 ν_t를 정하지 않는 칸이다. `side_matches`는 운동량을 맞출 옆면이다 (`match_side_momentum!`).
"""
struct LevelExchange
    mean_velocity::Transfer
    mean_flux::Transfer
    mean_cells::Transfer
    mean_viscosity::Transfer
    halo_velocity::Transfer
    halo_pressure::Transfer
    halo_cells::Transfer
    halo_viscosity::Transfer
    side_matches::Vector{SideMatch}
end

"""
    RefinedLevel

단계 하나가 푸는 자리와 다음 (더 가는) 단계. `is_own`은 이 단계에서 푸는 칸, `is_near`는 그 칸과 둘레 `PATCH_HALO_CELLS`칸이다.
`border_faces`는 앞 단계의 칸과 맞닿은 속도 면 (칸, 방향, 이 단계의 칸이 위쪽인가)이다. `time_share`는 첫 단계의 시간 단계에 대한 비율이고, `refinement`는 이 격자를 만든 방법이다.
"""
struct RefinedLevel{S}
    is_own::BitArray{3}
    is_near::BitArray{3}
    border_faces::Vector{Tuple{CartesianIndex{3}, Int, Bool}}
    time_share::Float64
    finer::S
    exchange::Union{Nothing, LevelExchange}
    refinement::WallRefinement
end

# 가는 단계의 압력은 첫 단계의 `CompositePoisson`이 함께 푼다. 여기에는 압력이 있는 칸만 적는다.
struct PatchPressure
    is_solved::BitArray{3}
end

# 압력 식의 면 하나: 속도 면 (`cell`, `axis`)과 양쪽 칸의 번호. 속도는 `slope` · (φ_위 − φ_아래)만큼 준다.
struct PressureFace
    cell::CartesianIndex{3}
    axis::Int
    lower::Int
    upper::Int
    slope::Float64
end

"""
    CompositePoisson

모든 단계의 칸을 함께 넣은 압력 식 Σ τ A (φ_이웃 − φ)/거리 · 넓이 = 나가는 유량. τ는 단계의 `time_share`다.
`cells[단계]`는 그 단계에서 푸는 칸이고, 번호는 단계의 차례대로 센다.
"""
struct CompositePoisson
    solver::OctreePoisson
    is_solved::BitArray{3}
    cells::Vector{Vector{CartesianIndex{3}}}
    faces::Vector{Vector{PressureFace}}
    solution::Vector{Float64}
    source::Vector{Float64}
end

has_pressure(poisson::MultigridPoisson, cell) = poisson.levels[1].inverse_diagonal[cell] != 0
has_pressure(poisson::Union{PatchPressure, CompositePoisson}, cell) = poisson.is_solved[cell]
