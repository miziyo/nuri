# 051c 시험 모델: Limited-Slip Differential (benchmarks/matlab/simscape_lsd.m과 같은 값).
# 차동은 051 models.jl의 `differential_parts` (Simscape differential.ssc의 맞물림 부품 셋)로 나타내고,
# S1 (B)와 S2 (F) 사이에 마찰 클러치를 더한다 (differential_limited_slip.ssc):
#   N = preload × nS [N], 문턱 0, 점성 0, s = N r [N·m].
#   미끄럼 S = ω_S2 − ω_S1. 미끄럼 중 τ = sign(S) s μ_k(q), 잠김 중 |τ| ≤ s μ_s.
#   q = |S| (속도 표 첫 값 ≥ 0) 또는 q = S (첫 값 < 0). τ는 S1에 작용하고 S2에는 −τ.
# 시제품 코드라서 코드 규칙을 따르지 않는다.
include(joinpath(@__DIR__, "..", "051-gears", "models.jl"))
include(joinpath(@__DIR__, "..", "051c-friction", "friction_table.jl"))

struct ClutchSpec
    scale::Float64            # N r [N·m]
    mu_static::Float64
    speeds::Vector{Float64}   # mu_w_vector [rad/s]
    mus::Vector{Float64}      # mu_coulomb_vector
    smooth::Bool
    nearest::Bool
    locked::Bool              # 처음 잠김
end

signed_table(c::ClutchSpec) = c.speeds[1] < 0
clutch_table(c::ClutchSpec) = Table1D(c.speeds, c.mus; smooth=c.smooth, nearest=c.nearest)

struct LSDModel
    name::String
    location::Symbol
    friction::Symbol           # :none 또는 :constant
    eff::Tuple{Float64, Float64}
    pth::Tuple{Float64, Float64}
    mu::Tuple{Float64, Float64}
    inertia::Union{Nothing, NamedTuple}
    clutch::ClutchSpec
    ext::Vector{Ext}
    t_end::Float64
end

# 바깥 마디: D 구동 토크 bias + amp sin(w t), 바퀴 S1, S2는 관성과 감쇠, 일정 부하 토크.
const LSD_EXT = ext([("D", 0.01, 0.0, 0.0, 5.0, 2.0), ("S1", 0.5, 1.0, 0.0, 0.0, 0.0), ("S2", 0.5, 3.0, -2.0, 0.0, 0.0)])

function build_lsd(name)
    # 기본 클러치: nS 4, 예압 25 N, r 0.1 m -> s = 10 N·m.
    scale = 25.0 * 4 * 0.1
    if name == "LS1"
        # 기본 속도 표 [0 100 1000] (미끄럼이 표 첫 구간 안), 손실 없음, 오른쪽.
        c = ClutchSpec(scale, 0.35, [0.0, 100, 1000], [0.3, 0.22, 0.19], false, false, false)
        return LSDModel(name, :right, :none, (1.0, 1.0), (0.001, 0.001), (0.0, 0.0), nothing, c, LSD_EXT, 4.0)
    elseif name == "LS2"
        # 미끄럼이 표 점을 지나는 표 (linear, 외삽 linear), 일정 효율.
        c = ClutchSpec(scale, 0.35, [0.0, 0.5, 2.0, 5.0], [0.3, 0.26, 0.22, 0.2], false, false, false)
        return LSDModel(name, :right, :constant, (0.85, 0.92), (0.5, 0.5), (0.01, 0.02), nothing, c, LSD_EXT, 4.0)
    elseif name == "LS3"
        # smooth, 외삽 nearest, 왼쪽, 관성 옵션.
        c = ClutchSpec(scale, 0.35, [0.0, 0.5, 2.0, 5.0], [0.3, 0.26, 0.22, 0.2], true, true, false)
        inertia = (sun=0.001, rS=0.05, carrier=0.002, planet=1e-4, mP=0.2)
        return LSDModel(name, :left, :none, (1.0, 1.0), (0.001, 0.001), (0.0, 0.0), inertia, c, LSD_EXT, 4.0)
    elseif name == "LS4"
        # 부호 있는 표 (첫 값 < 0), smooth, 외삽 linear, 처음 잠김, 일정 효율.
        c = ClutchSpec(scale, 0.35, [-3.0, -1.0, 0.0, 1.0, 3.0], [0.2, 0.25, 0.3, 0.27, 0.21], true, false, true)
        return LSDModel(name, :right, :constant, (0.85, 0.92), (0.5, 0.5), (0.01, 0.02), nothing, c, LSD_EXT, 4.0)
    end
    error("unknown model $name")
end

const LSD_NAMES = ["LS1", "LS2", "LS3", "LS4"]

# 051 Model로 바꾼다 (차동 부품, 안쪽 관성, 바깥 마디). 클러치는 따로 다룬다.
function differential_model(m::LSDModel)
    if m.friction === :none
        parts = differential_parts(; cd=4.0, location=m.location)
    else
        parts = differential_parts(; cd=4.0, location=m.location, eff=m.eff, pth=m.pth, mu=m.mu)
    end
    inertia = m.inertia === nothing ? Dict{String, Float64}() :
        differential_inertia(sun=m.inertia.sun, rS=m.inertia.rS, carrier=m.inertia.carrier, planet=m.inertia.planet, mP=m.inertia.mP)
    return Model(m.name, parts, inertia, m.ext, nothing)
end
