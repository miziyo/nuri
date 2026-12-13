# 051b 시험 모델 정의 (benchmarks/matlab/simscape_gears_backlash.m과 같은 값).
# 모든 모델은 백래시를 켠 Simple Gear 하나 (B, F)와 바깥 마디 둘이다.
# 시제품 코드라서 코드 규칙을 따르지 않는다.

struct Ext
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

# loss: :none, :constant (η, p_th), :temperature (temps, etas, p_th), :load (Ti, Tn, η, wthr), :table (temps, loads, matrix, wthr)
# stop: :smooth, :full_undamped, :full_damped, :impact
Base.@kwdef struct BacklashModel
    name::String
    g::Float64
    s::Float64                       # opposite −1, same +1
    muB::Float64 = 0.0
    muF::Float64 = 0.0
    loss::Symbol
    eta::Float64 = 1.0
    pth::Float64 = 0.001
    temps::Vector{Float64} = Float64[]
    etas::Vector{Float64} = Float64[]
    Ti::Float64 = 0.0
    Tn::Float64 = 1.0
    wthr::Float64 = 0.01
    loads::Vector{Float64} = Float64[]
    matrix::Matrix{Float64} = zeros(0, 0)
    stop::Symbol
    d::Float64                       # 선형 백래시 [m] (경계 ±d/2)
    r::Float64                       # B 기어 반지름 [m]
    k::Float64 = 0.0                 # [N/m]
    c::Float64 = 0.0                 # [N s/m]
    delta::Float64 = 0.0             # 전이 폭 [m]
    e::Float64 = 0.0                 # 반발 계수
    vtol::Float64 = 1e-3             # [m/s]
    ftol::Float64 = 1e-3             # [N]
    tau::Float64 = 0.1               # 충돌 열 시간 상수 [s]
    thermal::Union{Nothing, ThermalSpec} = nothing
    B::Ext
    F::Ext
end

const TLU = [280.0, 300.0, 320.0, 340.0]
const ETAS = [0.95, 0.9, 0.85, 0.8]
const MATRIX = [0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]
const LINK = ThermalSpec(2.0, 299.0, 2.0, 295.0)

const MODEL_NAMES = ["BL1", "BL2", "BL3", "BL4", "BL5", "BL6", "BL7", "BL8", "BL9", "BL10"]

function build_model(name)
    if name == "BL1"
        return BacklashModel(; name, g=2.0, s=-1.0, muB=0.01, muF=0.02, loss=:constant, eta=0.85, pth=0.5,
            stop=:smooth, d=0.5e-3, r=0.05, k=1e5, c=100.0, delta=0.05e-3,
            B=Ext(0.01, 0, 0, 1, 3), F=Ext(0.05, 0.2, -0.3, 0.3, 2))
    elseif name == "BL2"
        return BacklashModel(; name, g=3.0, s=1.0, loss=:none, stop=:full_damped, d=1e-3, r=0.04, k=2e5, c=200.0,
            B=Ext(0.02, 0, 0, 1.5, 2.5), F=Ext(0.1, 0.1, 0, 2, 1.7))
    elseif name == "BL3"
        return BacklashModel(; name, g=2.0, s=-1.0, muB=0.01, muF=0.02, loss=:temperature, temps=TLU, etas=ETAS, pth=0.5,
            stop=:full_undamped, d=0.5e-3, r=0.05, k=1e5, c=100.0, thermal=LINK,
            B=Ext(0.01, 0, 0, 2, 3), F=Ext(0.05, 0.2, -0.5, 0.5, 2))
    elseif name == "BL4"
        return BacklashModel(; name, g=2.0, s=1.0, muB=0.01, muF=0.02, loss=:constant, eta=0.8, pth=0.5,
            stop=:impact, d=0.5e-3, r=0.05, e=0.6,
            B=Ext(0.01, 0, 0, 1, 3), F=Ext(0.05, 0.2, -0.3, 0.3, 2))
    elseif name == "BL5"
        return BacklashModel(; name, g=3.0, s=-1.0, muB=0.01, muF=0.02, loss=:temperature, temps=TLU, etas=ETAS, pth=0.5,
            stop=:impact, d=1e-3, r=0.04, e=0.5, tau=0.2, thermal=LINK,
            B=Ext(0.01, 0, 0, 2, 3), F=Ext(0.05, 0.2, -0.5, 0.5, 2))
    elseif name == "BL6"
        return BacklashModel(; name, g=3.0, s=-1.0, muB=0.01, muF=0.02, loss=:load, Ti=0.05, Tn=5.0, eta=0.85, wthr=0.05,
            stop=:full_damped, d=0.5e-3, r=0.05, k=1e5, c=100.0,
            B=Ext(0.01, 0, 0, 2, 3), F=Ext(0.05, 0.2, -0.5, 0.3, 2))
    elseif name == "BL7"
        return BacklashModel(; name, g=2.0, s=1.0, loss=:load, Ti=0.1, Tn=3.0, eta=0.8, wthr=0.1,
            stop=:smooth, d=1e-3, r=0.04, k=2e5, c=200.0, delta=0.1e-3,
            B=Ext(0.02, 0, 0, 1.5, 2.5), F=Ext(0.1, 0.1, 0, 2, 1.7))
    elseif name == "BL8"
        return BacklashModel(; name, g=2.0, s=-1.0, muB=0.01, muF=0.02, loss=:load, Ti=0.05, Tn=5.0, eta=0.85, wthr=0.05,
            stop=:impact, d=0.5e-3, r=0.05, e=0.55,
            B=Ext(0.01, 0, 0, 1, 3), F=Ext(0.05, 0.2, -0.3, 0.3, 2))
    elseif name == "BL9"
        return BacklashModel(; name, g=2.0, s=-1.0, muB=0.01, muF=0.02, loss=:table, temps=TLU, loads=[0.5, 2.0, 5.0],
            matrix=MATRIX, wthr=0.1, stop=:full_damped, d=0.5e-3, r=0.05, k=1e5, c=100.0, thermal=LINK,
            B=Ext(0.01, 0, 0, 3, 3), F=Ext(0.05, 0.2, -1, 0.5, 2))
    elseif name == "BL10"
        return BacklashModel(; name, g=2.0, s=1.0, muB=0.01, muF=0.02, loss=:temperature, temps=TLU, etas=ETAS, pth=0.5,
            stop=:smooth, d=0.8e-3, r=0.05, k=1e5, c=100.0, delta=0.1e-3, thermal=LINK,
            B=Ext(0.01, 0, 0, 2, 3), F=Ext(0.05, 0.2, -0.4, 0.4, 2))
    end
    error("unknown model $name")
end

source(e::Ext, t) = e.bias + e.amp * sin(e.w * t)
