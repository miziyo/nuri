# 051a 시험 모델 정의 (benchmarks/matlab/simscape_gears_load.m과 같은 값).
# 모든 모델은 두 포트 기어 하나 (B, F)와 바깥 마디 둘이다. ω_B = s g ω_F.
# 시제품 코드라서 코드 규칙을 따르지 않는다.

struct Ext
    node::String
    J::Float64
    b::Float64
    bias::Float64
    amp::Float64
    w::Float64
end

struct ThermalSpec
    mass::Float64
    T0::Float64
    Rth::Float64
    Tamb::Float64
end

# kind: :load (부하 의존), :table (온도·부하 표), :variable (가변 효율)
Base.@kwdef struct GearModel
    name::String
    kind::Symbol
    g::Float64
    s::Float64                       # opposite −1, same +1
    muB::Float64 = 0.0
    muF::Float64 = 0.0
    # :load
    Ti::Float64 = 0.0                # 무부하 입력 토크 τ_i [N m]
    Tn::Float64 = 1.0                # 정격 출력 토크 [N m]
    eta::Float64 = 1.0               # 정격 효율
    wthr::Float64 = 0.01             # 속도 문턱 [rad/s]
    # :table
    temps::Vector{Float64} = Float64[]
    loads::Vector{Float64} = Float64[]
    matrix::Matrix{Float64} = zeros(0, 0)   # 행 온도, 열 부하
    # :variable
    emin::Float64 = 0.0
    pth::Float64 = 0.001
    signal::NTuple{3, Float64} = (1.0, 0.0, 0.0)   # E = bias + amp sin(w t)
    thermal::Union{Nothing, ThermalSpec} = nothing
    ext::Vector{Ext}
end

const TLU = [280.0, 300.0, 320.0, 340.0]
const MATRIX = [0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]
const LINK = ThermalSpec(2.0, 299.0, 2.0, 295.0)
ext(rows) = [Ext(r...) for r in rows]

const MODEL_NAMES = ["SL1", "SL2", "ST1", "HL1", "HT1", "VE1", "VE2"]

function build_model(name)
    if name == "SL1"
        return GearModel(; name, kind=:load, g=3.0, s=-1.0, muB=0.01, muF=0.02, Ti=0.05, Tn=5.0, eta=0.85, wthr=0.05,
            ext=ext([("B", 0.01, 0, 0, 2, 3), ("F", 0.05, 0.2, -0.5, 0.3, 2)]))
    elseif name == "SL2"
        return GearModel(; name, kind=:load, g=2.0, s=1.0, Ti=0.1, Tn=3.0, eta=0.8, wthr=0.1,
            ext=ext([("B", 0.02, 0, 0, 1.5, 2.5), ("F", 0.1, 0.1, 0, 2, 1.7)]))
    elseif name == "ST1"
        return GearModel(; name, kind=:table, g=2.0, s=-1.0, muB=0.01, muF=0.02, wthr=0.1,
            temps=TLU, loads=[0.5, 2.0, 5.0], matrix=MATRIX, thermal=LINK,
            ext=ext([("B", 0.01, 0, 0, 4, 3), ("F", 0.05, 0.2, -1, 0.5, 2)]))
    elseif name == "HL1"
        # Harmonic Drive 링 고정: g = n_E/(n_C − n_E) = 50, opposite.
        return GearModel(; name, kind=:load, g=50.0, s=-1.0, muB=0.001, muF=0.01, Ti=0.002, Tn=5.0, eta=0.85, wthr=0.05,
            ext=ext([("B", 0.0011, 0, 0, 0.2, 5), ("F", 0.5005, 2, -5, 0, 0)]))
    elseif name == "HT1"
        return GearModel(; name, kind=:table, g=50.0, s=-1.0, muB=0.001, muF=0.01, wthr=0.05,
            temps=TLU, loads=[0.02, 0.1, 0.2], matrix=MATRIX, thermal=ThermalSpec(1.0, 299.0, 2.0, 295.0),
            ext=ext([("B", 0.001, 0, 0, 0.3, 5), ("F", 0.5, 2, -5, 0, 0)]))
    elseif name == "VE1"
        return GearModel(; name, kind=:variable, g=2.0, s=-1.0, muB=0.01, muF=0.02, emin=0.15, pth=0.5,
            signal=(0.6, 0.5, 2.0), ext=ext([("B", 0.01, 0, 0, 2, 3), ("F", 0.05, 0.2, -0.5, 0.3, 2)]))
    elseif name == "VE2"
        return GearModel(; name, kind=:variable, g=3.0, s=1.0, muB=0.01, muF=0.02, emin=0.3, pth=0.5,
            signal=(0.55, 0.35, 1.5), thermal=LINK,
            ext=ext([("B", 0.01, 0, 0, 3, 3), ("F", 0.05, 0.2, -0.5, 0.5, 2)]))
    end
    error("unknown model $name")
end

efficiency_signal(m::GearModel, t) = m.signal[1] + m.signal[2] * sin(m.signal[3] * t)
