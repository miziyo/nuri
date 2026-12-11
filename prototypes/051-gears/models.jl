# 051 시험 모델 정의 (benchmarks/matlab/simscape_gears.m과 같은 값).
# 모든 기어를 범용 맞물림 부품 Part 하나로 나타낸다 (notes.md 2절의 통합 손실 식).
# 시제품 코드라서 코드 규칙을 따르지 않는다.

# 범용 맞물림 부품.
#   nodes: 포트 마디 이름. kin: 운동학 제약 Σ kin[i] v_i = 0의 계수 (포트 순서).
#   L: 손실 포트 번호. ref: 손실 식 속도의 기준 포트 (0이면 절대 속도 v_L).
#   transmit: 흐름 λ kin[j]를 받는 포트 번호들. balance: (포트, [포트들]) — 그 포트의 흐름은 −Σ (목록 포트의 맞물림 흐름).
#   손실 식: t_L c(x) = λ kin[L], x = 4 t_L (v_L − v_ref)/p_th, c = η_d (1 + tanh x)/2 + (1/η_r)(1 − tanh x)/2.
#   eta_d, eta_r: 일정 효율 (Float64) 또는 온도표 효율 벡터. 손실 없음은 eta_d = eta_r = 1.0.
#   viscous: (포트, 기준 포트 또는 0, μ). 흐름 +μ (v_i − v_j)는 i에, −μ (v_i − v_j)는 j에.
struct Part
    nodes::Vector{String}
    kin::Vector{Float64}
    L::Int
    ref::Int
    transmit::Vector{Int}
    balance::Union{Nothing, Tuple{Int, Vector{Int}}}
    eta_d::Union{Float64, Vector{Float64}}
    eta_r::Union{Float64, Vector{Float64}}
    pth::Float64
    viscous::Vector{Tuple{Int, Int, Float64}}
end

struct ThermalSpec
    mass::Float64
    T0::Float64
    tlu::Vector{Float64}
    Rth::Float64
    Tamb::Float64
end

# 바깥 마디: 관성 (회전 kg m², 직선 kg), 기준으로 가는 감쇠, 힘·토크 bias + amp sin(w t).
struct Ext
    node::String
    J::Float64
    b::Float64
    bias::Float64
    amp::Float64
    w::Float64
end

struct Model
    name::String
    parts::Vector{Part}
    inertia::Dict{String, Float64}
    ext::Vector{Ext}
    thermal::Union{Nothing, ThermalSpec}
end

const TLU = [280.0, 300.0, 320.0, 340.0]
const T_LINK = (Rth=2.0, Tamb=295.0)
ext(rows) = [Ext(r...) for r in rows]

# ---- 블록별 분해 (notes.md 2절 표) ----

# Simple Gear (B, F): ω_B − s g ω_F = 0, 손실 포트 B (절대 속도), 점성 B, F 접지.
simple_gear(B, F; g, s, eta=1.0, pth=0.001, mu=(0.0, 0.0)) =
    Part([B, F], [1.0, -s * g], 1, 0, [2], nothing, eta, eta, pth, [(1, 0, mu[1]), (2, 0, mu[2])])

# Rack & Pinion (P, R): v_R − r ω_P = 0, 손실 포트 P.
rack_pinion(P, R; r, eta=1.0, pth=0.001, muP=0.0, muR=0.0) =
    Part([P, R], [-r, 1.0], 1, 0, [2], nothing, eta, eta, pth, [(1, 0, muP), (2, 0, muR)])

# Worm Gear (W, G): ω_W − σ R ω_G = 0, 손실 포트 G, η_d = η_GW, η_r = η_WG.
worm_gear(W, G; R, sigma, eta_wg=1.0, eta_gw=1.0, pth=0.001, mu=(0.0, 0.0)) =
    Part([W, G], [1.0, -sigma * R], 2, 0, [1], nothing, eta_gw, eta_wg, pth, [(1, 0, mu[1]), (2, 0, mu[2])])

# Leadscrew (S, N): ω_S − σ (2π/lead) v_N = 0, 손실 포트 N, η_d = η_NS, η_r = η_SN. 점성 S만.
leadscrew(S, N; lead, sigma, eta_sn=1.0, eta_ns=1.0, pth=0.001, mu=0.0) =
    Part([S, N], [1.0, -sigma * 2pi / lead], 2, 0, [1], nothing, eta_ns, eta_sn, pth, [(1, 0, mu)])

# Cycloidal 링 고정 (B, F): ω_F + r ω_B = 0, 손실 포트 B, η_d = eff_FB, η_r = eff_BF.
cycloidal(B, F; r, eff_bf=1.0, eff_fb=1.0, pth=0.001) =
    Part([B, F], [r, 1.0], 1, 0, [2], nothing, eff_fb, eff_bf, pth, Tuple{Int, Int, Float64}[])

# Cycloidal 링 회전 (B, R, F): ω_F + r ω_B − (1 + r) ω_R = 0, 손실 포트 B (절대 속도), t_R = −t_B − t_F.
cycloidal_ring(B, R, F; r, eff_bf=1.0, eff_fb=1.0, pth=0.001) =
    Part([B, R, F], [r, -(1 + r), 1.0], 1, 0, [3], (2, [1, 3]), eff_fb, eff_bf, pth, Tuple{Int, Int, Float64}[])

# Sun-Planet Bevel (C, P, S): ω_S − σ g ω_P − ω_C = 0 (σ = +1 Left), 손실 포트 S (기준 C), t_C = −t_S, 점성 S–C.
bevel(C, P, S; g, sigma, eta=1.0, pth=0.001, mu=0.0) =
    Part([C, P, S], [-1.0, -sigma * g, 1.0], 3, 1, [2], (1, [3]), eta, eta, pth, [(3, 1, mu)])

# Sun-Planet Worm (C, W, S): ω_S − σ ω_W/R − ω_C = 0, 손실 포트 S (기준 C), η_d = η_GW, t_C = −t_S.
# 점성: μ_WC ω_W (접지), μ_SC (ω_S − ω_C).
sun_planet_worm(C, W, S; R, sigma, eta_wg=1.0, eta_gw=1.0, pth=0.001, mu=(0.0, 0.0)) =
    Part([C, W, S], [-1.0, -sigma / R, 1.0], 3, 1, [2], (1, [3]), eta_gw, eta_wg, pth, [(2, 0, mu[1]), (3, 1, mu[2])])

# 050 유성 맞물림 (Harmonic Drive 링 회전 = Planetary Gear).
# Sun-Planet (C, P, S): ω_S + g ω_P − (1 + g) ω_C = 0, 손실 S (기준 C), t_C = −t_S − t_P, 점성 S–C.
sun_planet(C, P, S; g, eta=1.0, pth=0.001, mu=0.0) =
    Part([C, P, S], [-(1 + g), g, 1.0], 3, 1, [2], (1, [2, 3]), eta, eta, pth, [(3, 1, mu)])
# Ring-Planet (C, P, R): g ω_R − ω_P − (g − 1) ω_C = 0, 손실 P (기준 C), t_C = −t_P − t_R, 점성 P–C.
ring_planet(C, P, R; g, eta=1.0, pth=0.001, mu=0.0) =
    Part([C, P, R], [-(g - 1), -1.0, g], 2, 1, [3], (1, [2, 3]), eta, eta, pth, [(2, 1, mu)])

# Differential (differential.ssc): D, S1, S2와 안쪽 마디 C (운반대), P (유성).
# base Simple Gear: B = D, F = C, s = −1 (left) / +1 (right), g = cd, η = eff[2], p_th = pth[2]/cd, 점성 [μ2, 0].
# 왼쪽 bevel (Left, g 1, η eff[1], p_th pth[1], 점성 2 μ1), 오른쪽 bevel (Right, g 1, 손실 없음).
function differential_parts(; cd, location, eff=(1.0, 1.0), pth=(0.001, 0.001), mu=(0.0, 0.0))
    s = location == :left ? -1.0 : 1.0
    return [bevel("C", "P", "S1"; g=1.0, sigma=1.0, eta=eff[1], pth=pth[1], mu=2 * mu[1]),
            bevel("C", "P", "S2"; g=1.0, sigma=-1.0),
            simple_gear("D", "C"; g=cd, s, eta=eff[2], pth=pth[2] / cd, mu=(mu[2], 0.0))]
end
differential_inertia(; sun, rS, carrier, planet, mP) = Dict("S1" => sun, "S2" => sun, "C" => carrier + mP * rS^2, "P" => planet)

function build_model(name)
    if name == "SG1"
        return Model(name, [simple_gear("B", "F"; g=3.0, s=-1.0, eta=0.9, pth=0.5, mu=(0.01, 0.02))], Dict{String, Float64}(),
            ext([("B", 0.01, 0, 0, 2, 3), ("F", 0.05, 0.2, -0.5, 0.3, 2)]), nothing)
    elseif name == "RP1"
        return Model(name, [rack_pinion("P", "R"; r=0.05, eta=[0.95, 0.9, 0.85, 0.8], pth=0.5, muP=0.01, muR=0.5)],
            Dict{String, Float64}(),
            ext([("P", 0.01, 0, 0, 4, 3), ("R", 2.0, 5.0, -10, 0, 0)]),
            ThermalSpec(2.0, 299.0, TLU, T_LINK.Rth, T_LINK.Tamb))
    elseif name == "WG1"
        a = deg2rad(17.5); l = deg2rad(20.0); k = 0.08
        wg = (cos(a) - k * tan(l)) / (cos(a) + k / tan(l))
        gw = max((cos(a) - k / tan(l)) / (cos(a) + k * tan(l)), 0.0)
        return Model(name, [worm_gear("W", "G"; R=10.0, sigma=-1.0, eta_wg=wg, eta_gw=gw, pth=0.5, mu=(0.01, 0.05))],
            Dict{String, Float64}(),
            ext([("W", 0.002, 0, 0, 0.5, 4), ("G", 0.1, 0.5, -1, 0, 0)]), nothing)
    elseif name == "WG2"
        return Model(name, [worm_gear("W", "G"; R=8.0, sigma=1.0, eta_wg=0.7, eta_gw=-0.2, pth=0.5)], Dict{String, Float64}(),
            ext([("W", 0.002, 0.01, 0, 0.2, 3), ("G", 0.1, 0.2, 0, 1.5, 2)]), nothing)
    elseif name == "LS1"
        return Model(name, [leadscrew("S", "N"; lead=0.01, sigma=1.0, eta_sn=[0.8, 0.75, 0.7, 0.65], eta_ns=[0.5, 0.45, 0.4, 0.35],
                pth=0.5, mu=0.001)], Dict{String, Float64}(),
            ext([("S", 0.001, 0, 0, 0.5, 3), ("N", 5.0, 50.0, -50, 0, 0)]),
            ThermalSpec(2.0, 299.0, TLU, T_LINK.Rth, T_LINK.Tamb))
    elseif name == "CD1"
        return Model(name, [cycloidal("B", "F"; r=0.2, eff_bf=0.9, eff_fb=0.3, pth=0.5)], Dict{String, Float64}(),
            ext([("B", 0.002, 0, 0, 1, 3), ("F", 0.1, 0.5, -1, 2, 1)]), nothing)
    elseif name == "CD2"
        return Model(name, [cycloidal_ring("B", "R", "F"; r=0.2, eff_bf=[0.95, 0.9, 0.85, 0.8], eff_fb=[0.4, 0.35, 0.3, 0.25], pth=0.5)],
            Dict{String, Float64}(),
            ext([("B", 0.002, 0, 0, 2, 3), ("R", 0.05, 0.3, 0, 0, 0), ("F", 0.1, 0.5, -1, 0, 0)]),
            ThermalSpec(1.0, 299.0, TLU, T_LINK.Rth, T_LINK.Tamb))
    elseif name == "HD1"
        # 링 고정: Simple Gear (g = 50, opposite). 관성은 바깥 관성에 합쳐 둔다 (Simscape 쪽 J = 0.0011, 0.5005).
        return Model(name, [simple_gear("B", "F"; g=50.0, s=-1.0, eta=0.85, pth=0.5, mu=(0.001, 0.01))],
            Dict("B" => 1e-4, "F" => 5e-4),
            ext([("B", 0.001, 0, 0, 0.2, 5), ("F", 0.5, 2.0, -5, 0, 0)]), nothing)
    elseif name == "HD2"
        rs = 50.0
        parts = [sun_planet("C", "P", "B"; g=(rs - 1) / 2, eta=[0.95, 0.9, 0.85, 0.8], pth=0.5, mu=0.001),
                 ring_planet("C", "P", "F"; g=2rs / (rs - 1), eta=[0.97, 0.94, 0.9, 0.85], pth=0.5, mu=0.002)]
        return Model(name, parts, Dict{String, Float64}(),
            ext([("B", 0.001, 0, 0, 0.3, 5), ("F", 0.5, 2.0, -5, 0, 0), ("C", 0.2, 3.0, 0, 0, 0)]),
            ThermalSpec(2.0, 299.0, TLU, T_LINK.Rth, T_LINK.Tamb))
    elseif name == "HD3"
        # 링 고정 + 관성 옵션 (wave generator 0.002 → B, flexspline 0.03 → F, Simscape와 3.1e-10)
        return Model(name, [simple_gear("B", "F"; g=50.0, s=-1.0, eta=0.9, pth=0.5)],
            Dict("B" => 0.002, "F" => 0.03),
            ext([("B", 0.001, 0, 0, 0.3, 5), ("F", 0.2, 1.0, -2, 0, 0)]), nothing)
    elseif name == "HD4"
        # 링 회전 + 관성 옵션 (wave generator → B, flexspline → F, circular spline → C, Simscape와 4.2e-10)
        rs = 50.0
        parts = [sun_planet("C", "P", "B"; g=(rs - 1) / 2, eta=0.95, pth=0.5),
                 ring_planet("C", "P", "F"; g=2rs / (rs - 1), eta=0.97, pth=0.5)]
        return Model(name, parts, Dict("B" => 0.002, "F" => 0.03, "C" => 0.05),
            ext([("B", 0.001, 0, 0, 0.3, 5), ("F", 0.5, 2.0, -5, 0, 0), ("C", 0.2, 3.0, 0, 0, 0)]), nothing)
    elseif name == "RP2"
        # Rack & Pinion: 이 수 매개변수 (20, 0.005 m → r = 0.1/(2π)), 음의 방향, 일정 효율
        return Model(name, [rack_pinion("P", "R"; r=-20 * 0.005 / (2pi), eta=0.85, pth=0.3, muP=0.01, muR=0.5)],
            Dict{String, Float64}(),
            ext([("P", 0.01, 0, 0, 2, 3), ("R", 1.0, 2.0, -5, 0, 0)]), nothing)
    elseif name == "BV1"
        return Model(name, [bevel("C", "P", "S"; g=1.5, sigma=-1.0, eta=0.9, pth=0.5, mu=0.01)], Dict{String, Float64}(),
            ext([("C", 0.05, 0.2, 0, 0, 0), ("P", 0.002, 0.01, 0, 0, 0), ("S", 0.01, 0, 0, 2, 3)]), nothing)
    elseif name == "SW1"
        return Model(name, [sun_planet_worm("C", "W", "S"; R=10.0, sigma=1.0, eta_wg=0.8, eta_gw=0.5, pth=0.5, mu=(0.01, 0.005))],
            Dict{String, Float64}(),
            ext([("C", 0.05, 0.2, 0, 0, 0), ("W", 0.001, 0, 0, 0.3, 3), ("S", 0.02, 0.1, -0.5, 0, 0)]), nothing)
    elseif name == "DF1"
        return Model(name, differential_parts(; cd=4.0, location=:right, eff=(0.85, 0.92), pth=(0.5, 0.5), mu=(0.01, 0.02)),
            differential_inertia(sun=0.001, rS=0.05, carrier=0.002, planet=1e-4, mP=0.2),
            ext([("D", 0.01, 0, 0, 5, 2), ("S1", 0.5, 1.0, 0, 0, 0), ("S2", 0.5, 2.0, -1, 0, 0)]), nothing)
    elseif name == "DF2"
        return Model(name, differential_parts(; cd=4.0, location=:left, eff=([0.95, 0.9, 0.85, 0.8], [0.97, 0.94, 0.9, 0.85]),
                pth=(0.5, 0.5), mu=(0.01, 0.02)),
            Dict{String, Float64}(),
            ext([("D", 0.01, 0, 0, 5, 2), ("S1", 0.5, 1.0, 0, 0, 0), ("S2", 0.5, 2.0, -1, 0, 0)]),
            ThermalSpec(4.0, 299.0, TLU, T_LINK.Rth, T_LINK.Tamb))
    end
    error("unknown model $name")
end

const MODEL_NAMES = ["SG1", "RP1", "RP2", "WG1", "WG2", "LS1", "CD1", "CD2", "HD1", "HD2", "HD3", "HD4", "BV1", "SW1", "DF1", "DF2"]
