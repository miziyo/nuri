# 050 시험 모델 정의 (benchmarks/matlab/simscape_planetary.m과 같은 값).
# 조합 기어는 Simscape 소스 (planetary_gear.ssc, compound_planetary_gear.ssc, ravigneaux_gear.ssc)와
# Double-Pinion 시험 (dp_probe.m, dp_inertia.m)으로 정한 부품 분해를 그대로 쓴다.
# 시제품 코드라서 코드 규칙을 따르지 않는다.

# 부품 하나: kind는 :SP (C, P, S), :RP (C, P, R), :PP (C, Po, Pi). nodes는 마디 이름 3개 (위 순서).
# eff는 일정 효율 (Float64) 또는 온도표의 효율 벡터. 마찰 없음은 eff = 1.0.
struct Part
    kind::Symbol
    nodes::NTuple{3, String}
    ratio::Float64
    eff::Union{Float64, Vector{Float64}}
    pth::Float64
    mu::Float64
end

struct ThermalSpec
    mass::Float64        # 열 질량 합 [J/K]
    T0::Float64          # 처음 온도 [K]
    tlu::Vector{Float64} # 온도표 [K]
    Rth::Float64         # H에서 원천까지 열저항 [K/W]
    Tamb::Float64        # 원천 온도 [K]
end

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
    inertia::Dict{String, Float64}   # 기어 안의 관성 (관성 옵션), 마디 이름별
    ext::Vector{Ext}
    thermal::Union{Nothing, ThermalSpec}
end

const TLU = [280.0, 300.0, 320.0, 340.0]
const T_LINK = (Rth=2.0, Tamb=295.0)

effs(e, k) = e isa AbstractVector{<:AbstractVector} ? e[k] : e[k]

# Planetary Gear: Sun-Planet (g = (rs − 1)/2) + Ring-Planet (g = 2 rs/(rs − 1)), 유성 마디 P.
function planetary_parts(rs, eff, pth, mu)
    [Part(:SP, ("C", "P", "S"), (rs - 1) / 2, eff[1], pth[1], mu[1]),
     Part(:RP, ("C", "P", "R"), 2rs / (rs - 1), eff[2], pth[2], mu[2])]
end
compound_parts(ps, rp, eff, pth, mu) = [Part(:SP, ("C", "P", "S"), ps, eff[1], pth[1], mu[1]),
                                        Part(:RP, ("C", "P", "R"), rp, eff[2], pth[2], mu[2])]
planet_inertia(; sun, ring, carrier, rc, Jp, mp) = Dict("S" => sun, "R" => ring, "C" => carrier + mp * rc^2, "P" => Jp)

# Double-Pinion: 효율, 문턱, 점성 순서 [Sun-Planet, Ring-Planet, Planet-Planet].
function double_pinion_parts(rs, popi, eff, pth, mu)
    gsp = (rs - 1) / (2 * (1 + popi))
    grp = rs / (popi * gsp)
    [Part(:SP, ("C", "Pi", "S"), gsp, eff[1], pth[1], mu[1]),
     Part(:RP, ("C", "Po", "R"), grp, eff[2], pth[2], mu[2]),
     Part(:PP, ("C", "Po", "Pi"), popi, eff[3], pth[3], mu[3])]
end
dp_inertia(; sun, rS, ring, carrier, Ji, mi, ri, Jo, mo, ro) =
    Dict("S" => sun, "R" => ring, "C" => carrier + mi * (rS + ri)^2 + mo * (rS + 2ri + ro)^2, "Pi" => Ji, "Po" => Jo)

# Ravigneaux: 순서 [큰 해-유성, 작은 해-유성, 링-유성, 유성-유성].
function ravigneaux_parts(rsl, rss, eff, pth, mu)
    [Part(:SP, ("C", "Po", "SL"), (rsl - 1) / 2, eff[1], pth[1], mu[1]),
     Part(:SP, ("C", "Pi", "SS"), (rss / rsl - 1) / 2, eff[2], pth[2], mu[2]),
     Part(:RP, ("C", "Po", "R"), 2rsl / (rsl - 1), eff[3], pth[3], mu[3]),
     Part(:PP, ("C", "Po", "Pi"), rss * (rsl - 1) / (rss - rsl), eff[4], pth[4], mu[4])]
end
rv_inertia(; ss, sl, ring, carrier, ric, roc, Ji, mi, Jo, mo) =
    Dict("SS" => ss, "SL" => sl, "R" => ring, "C" => carrier + mi * ric^2 + mo * roc^2, "Pi" => Ji, "Po" => Jo)

ext(rows) = [Ext(r...) for r in rows]

function build_model(name)
    if name == "PG1"
        return Model(name, planetary_parts(2.5, (1.0, 1.0), (1.0, 1.0), (0.01, 0.005)),
            planet_inertia(sun=0.002, ring=0.01, carrier=0.005, rc=0.03, Jp=1e-4, mp=0.2),
            ext([("S", 0.01, 0, 0, 2, 3), ("C", 0.05, 0.2, 0, 0, 0), ("R", 0.02, 0.1, -0.5, 0, 0)]), nothing)
    elseif name == "PG2"
        return Model(name, planetary_parts(2.5, (0.9, 0.95), (0.001, 0.001), (0.0, 0.0)), Dict{String, Float64}(),
            ext([("S", 0.01, 0, 0, 2, 3), ("C", 0.05, 0.2, 0, 0, 0), ("R", 0.02, 0.1, -0.5, 0.3, 2)]), nothing)
    elseif name == "PG3"
        return Model(name, planetary_parts(2.5, ([0.95, 0.9, 0.85, 0.8], [0.97, 0.94, 0.9, 0.85]), (0.5, 0.5), (0.01, 0.005)),
            Dict{String, Float64}(),
            ext([("S", 0.01, 0, 0, 5, 3), ("C", 0.05, 0.5, 0, 0, 0), ("R", 0.02, 0.3, -1, 0, 0)]),
            ThermalSpec(2.0, 299.0, TLU, T_LINK.Rth, T_LINK.Tamb))
    elseif name == "CP1"
        return Model(name, compound_parts(1.5, 2.5, (0.92, 0.96), (0.5, 0.5), (0.01, 0.02)),
            planet_inertia(sun=0.002, ring=0.01, carrier=0.005, rc=0.04, Jp=2e-4, mp=0.3),
            ext([("S", 0.01, 0, 0, 2, 2.5), ("C", 0.05, 0.2, 0, 0, 0), ("R", 0.02, 0.1, -0.5, 0.3, 4)]), nothing)
    elseif name == "DP1"
        return Model(name, double_pinion_parts(3.0, 1.2, (0.95, 0.93, 0.97), (0.5, 0.5, 0.5), (0.01, 0.02, 0.005)),
            dp_inertia(sun=0.002, rS=0.03, ring=0.01, carrier=0.005, Ji=1e-4, mi=0.1, ri=0.015, Jo=2e-4, mo=0.15, ro=0.02),
            ext([("C", 0.05, 0.2, 0, 0, 0), ("S", 0.01, 0, 0, 2, 3), ("R", 0.02, 0.1, -0.5, 0, 0)]), nothing)
    elseif name == "RV1"
        return Model(name, ravigneaux_parts(2.2, 2.8, (0.95, 0.96, 0.93, 0.97), (0.5, 0.5, 0.5, 0.5), (0.01, 0.005, 0.008, 0.003)),
            rv_inertia(ss=0.002, sl=0.003, ring=0.01, carrier=0.005, ric=0.03, roc=0.045, Ji=1e-4, mi=0.1, Jo=2e-4, mo=0.15),
            ext([("SL", 0.01, 0, 0, 2, 3), ("C", 0.05, 0.2, 0, 0, 0), ("SS", 0.01, 0, 0.5, 1, 2), ("R", 0.02, 0.1, -0.5, 0, 0)]), nothing)
    elseif name == "RV2"
        tables = ([0.95, 0.9, 0.85, 0.8], [0.96, 0.92, 0.88, 0.84], [0.97, 0.94, 0.9, 0.85], [0.98, 0.95, 0.92, 0.9])
        return Model(name, ravigneaux_parts(2.2, 2.8, tables, (0.5, 0.5, 0.5, 0.5), (0.01, 0.005, 0.008, 0.003)),
            Dict{String, Float64}(),
            ext([("SL", 0.01, 0, 0, 5, 3), ("C", 0.05, 0.5, 0, 0, 0), ("SS", 0.01, 0, 1, 2.5, 2), ("R", 0.02, 0.3, -1, 0, 0)]),
            ThermalSpec(4.0, 299.0, TLU, T_LINK.Rth, T_LINK.Tamb))
    elseif name == "ST1"
        parts = [Part(:SP, ("C", "Pi", "S"), 0.6, [0.95, 0.9, 0.85, 0.8], 0.5, 0.01),
                 Part(:PP, ("C", "Po", "Pi"), 1.3, [0.98, 0.95, 0.92, 0.9], 0.5, 0.02),
                 Part(:RP, ("C", "Po", "R"), 4.0, [0.97, 0.94, 0.9, 0.85], 0.5, 0.005)]
        return Model(name, parts, Dict("Pi" => 1e-4, "Po" => 2e-4),
            ext([("S", 0.01, 0, 0, 4, 3), ("C", 0.05, 0.5, 0, 0, 0), ("R", 0.02, 0.3, -1, 0, 0)]),
            ThermalSpec(4.5, 299.0, TLU, T_LINK.Rth, T_LINK.Tamb))
    end
    error("unknown model $name")
end

const MODEL_NAMES = ["PG1", "PG2", "PG3", "CP1", "DP1", "RV1", "RV2", "ST1"]
