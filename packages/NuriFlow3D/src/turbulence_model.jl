# Realizable k-ε 난류 모형 (Shih 외 1995)의 상수와 벽 법칙, 칸마다의 값.
# 흐름 풀이에 넣는 부분은 `internal_turbulence.jl`에 있다.

const KARMAN = 0.41
const WALL_LAW_OFFSET = 5.2
# 로그 층에서 k = u_τ²/√C_μ
const LOG_LAYER_CMU = 0.09
const REALIZABLE_A0 = 4.04
const REALIZABLE_C2 = 1.9
const REALIZABLE_SIGMA_K = 1.0
const REALIZABLE_SIGMA_EPSILON = 1.2
# 마찰 속도를 재는 점과 벽 사이의 거리 (칸)
const WALL_SAMPLE_CELLS = 1.5
# 벽에서 이보다 가까운 칸 (칸 크기의 배수)의 k와 ε, 그 안의 점성은 벽 법칙으로 정한다.
const WALL_LAYER_CELLS = 1.0
# 벽 법칙을 쓰는 면의 옆 칸까지 마찰 속도를 구해 둔다.
const FRICTION_VELOCITY_CELLS = 2.7

"""
    wall_law(y_plus) -> Float64

벽에서 y⁺ = y u_τ/ν만큼 떨어진 곳의 속도 u⁺ = u/u_τ (Reichardt 1951). 층류층 (u⁺ = y⁺)과 로그 층 (ln y⁺/κ + B)을 잇는다.
"""
function wall_law(y_plus::Real)
    return log1p(KARMAN * y_plus) / KARMAN + WALL_LAW_BUFFER * (1 - exp(-y_plus / 11) - y_plus / 11 * exp(-y_plus / 3))
end

const WALL_LAW_BUFFER = WALL_LAW_OFFSET - log(KARMAN) / KARMAN

# d(u⁺)/d(y⁺)
function wall_law_slope(y_plus::Real)
    return 1 / (1 + KARMAN * y_plus) + WALL_LAW_BUFFER / 11 * (exp(-y_plus / 11) - (1 - y_plus / 3) * exp(-y_plus / 3))
end

"""
    friction_velocity(speed, distance_m, nu; start=0.0) -> Float64

벽에서 `distance_m`만큼 떨어진 곳의 (벽에 나란한) 속도 `speed`에 벽 법칙이 맞는 마찰 속도 u_τ (m/s). 뉴턴법으로 푼다.
"""
function friction_velocity(speed::Real, distance_m::Real, nu::Real; start::Real=0.0)
    if speed <= 0
        return 0.0
    end
    laminar = sqrt(speed * nu / distance_m)
    guess = start > 0 ? Float64(start) : max(laminar, speed / 20)
    for _ in 1:30
        y_plus = distance_m * guess / nu
        law = wall_law(y_plus)
        change = (guess * law - speed) / (law + y_plus * wall_law_slope(y_plus))
        guess = max(guess - change, guess / 4)
        if abs(change) < 1e-8 * guess
            break
        end
    end
    return guess
end

"""
    smooth_pipe_friction(reynolds) -> Float64

매끈한 둥근 관의 난류 Darcy 마찰 계수 (Prandtl): 1/√f = 2 log₁₀(Re √f) − 0.8.
"""
function smooth_pipe_friction(reynolds::Real)
    factor = 0.02
    for _ in 1:50
        factor = 1 / (2 * log10(reynolds * sqrt(factor)) - 0.8)^2
    end
    return factor
end

# 난류 세기의 기본값 (완전히 발달한 관의 가운데)
pipe_turbulence_intensity(reynolds::Real) = 0.16 * reynolds^(-1 / 8)

"""
    TurbulenceModel(grid; intensity=nothing)

Realizable k-ε의 칸마다의 값. `intensity`는 고른 속도로 들어오는 포트의 난류 세기 (√(⅔ k)/U)이고, 없으면 0.16 Re^(−1/8)이다.

- `k` (m²/s²), `epsilon` (m²/s³), `eddy_viscosity` (m²/s): 칸 중심 값.
- `friction_velocity`: 벽 근처 칸의 u_τ (m/s). 다른 칸은 0이다.
- `wall_distance`: 칸 중심에서 벽까지의 거리 (m). 유체가 없는 칸은 음수다.
- `free_cells`: k와 ε의 식을 푸는 칸. `wall_cells`: 마찰 속도를 구하는 칸과 그 자리의 벽 법선 (유체 쪽).
- `side_area[칸, d, e]`: 속도 면 (칸, d)의 운동량 칸과 e 방향 아래 이웃 칸 사이가 열린 넓이 비율.
- `side_viscosity[칸, d, e]`: 속도 면 (칸, d)와 e 방향 아래 이웃 면 사이의 점성 (ν + ν_t)에 두 면의 칸 사이가 열린 넓이 비율을 곱한 값.
- `wall_viscosity[칸, d]`: 속도 면과 벽 사이의 점성. 벽 응력이 u_τ²이 되게 정한다.
- `inlets`: 포트마다 바깥 칸에 줄 k와 ε (`inlet_turbulence`). `flux`: 칸 면마다 유량 A ū (m/s). 대류가 읽는다. `is_fluid`: 속도 면에 유체가 있는가. `is_blocked`: 면의 중심이 벽 속인가.
- `is_near_edge`: 유체 쪽으로 튀어나온 날카로운 모서리의 둘레인가 (`near_sharp_edges`).
- `pockets`: 막힌 속도 면 가운데 옆으로 유체가 지나갈 수 있는 것. `pocket_velocity`: 그곳을 지나는 유체의 속도 (`mix_pockets!`), 다른 면은 NaN이다.
"""
mutable struct TurbulenceModel
    intensity::Union{Nothing, Float64}
    k::Array{Float64, 3}
    epsilon::Array{Float64, 3}
    k_next::Array{Float64, 3}
    epsilon_next::Array{Float64, 3}
    eddy_viscosity::Array{Float64, 3}
    friction_velocity::Array{Float64, 3}
    wall_distance::Array{Float64, 3}
    free_cells::Vector{CartesianIndex{3}}
    wall_cells::Vector{Tuple{CartesianIndex{3}, NTuple{3, Float64}, NTuple{3, Float64}}}
    side_area::Array{Float32, 5}
    side_viscosity::Array{Float64, 5}
    wall_viscosity::Array{Float64, 4}
    inlets::Vector{Vector{Tuple{CartesianIndex{3}, CartesianIndex{3}, Float64, Float64}}}
    flux::Array{Float64, 4}
    is_fluid::BitArray{4}
    is_blocked::BitArray{4}
    is_near_edge::BitArray{4}
    pockets::Vector{CartesianIndex{4}}
    pocket_velocity::Array{Float64, 4}
end

# 층류에서는 어디서나 같은 점성 (수)이고, 난류에서는 `TurbulenceModel`이다.
@inline side_viscosity(nu::Float64, cell, d, e) = nu
@inline side_viscosity(model::TurbulenceModel, cell, d, e) = @inbounds model.side_viscosity[cell, d, e]
@inline wall_viscosity(nu::Float64, cell, d) = nu
@inline wall_viscosity(model::TurbulenceModel, cell, d) = @inbounds model.wall_viscosity[cell, d]

measure_flux!(nu::Float64, simulation) = nothing

# 벽에 많이 잘린 운동량 칸은 작아서 이웃과의 마찰과 대류가 빠르게 변한다. 그런 칸은 이 항을 음해법으로 더해 시간 단계를 줄이지 않는다.
# 정상 해는 바뀌지 않는다. 값은 마찰 계수와 지나가는 유량의 합 (1/s)이다.
@inline side_damping(nu::Float64, cell, d, scale, h) = 0.0
@inline function side_damping(model::TurbulenceModel, cell, d, scale, h)
    if scale[1] <= 1
        return 0.0
    end
    back = unit_offset(d)
    return @inbounds sum(1:3) do e
        ahead = unit_offset(e)
        viscous = model.side_viscosity[cell, d, e] + model.side_viscosity[cell + ahead, d, e]
        passing = abs(model.flux[cell, e] + model.flux[cell - back, e]) + abs(model.flux[cell + ahead, e] + model.flux[cell + ahead - back, e])
        viscous / h^2 + passing / (4 * h)
    end * scale[1]
end

# 점성이 자리마다 다를 때만 있는 힘 ∂_e(ν ∂_d u_e). 벽 법칙을 쓰는 벽 옆에서는 뺀다.
@inline transposed_stress(nu::Float64, u, cell, d, h, neighbors) = 0.0
@inline function transposed_stress(model::TurbulenceModel, u, cell, d, h, neighbors)
    if neighbors != 0x3f
        return 0.0
    end
    total = 0.0
    @inbounds for e in 1:3
        offset = unit_offset(e)
        across = unit_offset(d)
        upper = model.side_viscosity[cell + offset, d, e] * (u[cell + offset, e] - u[cell + offset - across, e])
        lower = model.side_viscosity[cell, d, e] * (u[cell, e] - u[cell - across, e])
        total += (upper - lower) / h^2
    end
    return total
end

# 난류의 e 방향 대류. 속도 면을 둘러싼 칸의 옆면을 지나는 유량은 압력 식이 맞춘 칸 면의 유량 (`flux`) 두 개의 평균이다.
# 그래서 옆 칸이 받은 운동량은 이 칸이 준 것과 같다. 이웃 면이 막혀 있으면 그곳을 지나는 유체의 섞인 속도 (`pocket_velocity`)를 쓴다.
# 벽 속의 속도 0이나 자기 속도를 쓰면 비스듬한 관에서 운동량이 저절로 생기거나 사라진다.
@inline function side_convection(model::TurbulenceModel, scheme, u, cell, d, e, h, upper, neighbors::UInt8, scale::NTuple{3, Float64})
    @inbounds begin
        offset, back = unit_offset(e), unit_offset(d)
        flux = model.flux
        lower_flux = 0.5 * (flux[cell, e] + flux[cell - back, e])
        upper_flux = 0.5 * (flux[cell + offset, e] + flux[cell + offset - back, e])
        lower_open = neighbors & (0x01 << (2 * (e - 1))) != 0
        upper_open = neighbors & (0x01 << (2 * (e - 1) + 1)) != 0
        lower_value = lower_open ? fluid_face_value(model, scheme, u, cell, d, e, lower_flux, upper[e]) :
                      closed_value(model, u, cell - offset, cell, d, lower_flux > 0)
        upper_value = upper_open ? fluid_face_value(model, scheme, u, cell + offset, d, e, upper_flux, upper[e]) :
                      closed_value(model, u, cell + offset, cell, d, upper_flux < 0)
        return (lower_flux * lower_value - upper_flux * upper_value) * scale[e] / h
    end
end

# 막힌 옆면을 지나는 유체의 속도. 나갈 때는 자기 속도이고, 막힌 이웃 `pocket`에서 들어올 때는 그곳의 섞인 속도다.
# 비스듬한 포트의 바깥처럼 섞인 속도가 없는 곳에서는 자기 속도를 쓴다.
@inline function closed_value(model::TurbulenceModel, u, pocket, cell, d, entering)
    own = @inbounds u[cell, d]
    mixed = @inbounds model.pocket_velocity[pocket, d]
    return entering && !isnan(mixed) ? mixed : own
end

# `face_value`와 같다. 바람 위쪽의 먼 점이 벽 속에 있으면 가까운 두 점의 평균을 쓴다. 날카로운 모서리의 둘레에서는
# 두 점 가운데 하나라도 중심이 벽 속이면 바람 위쪽 값을 쓴다. 평균을 쓰면 작은 칸의 속도가 끝없이 커진다. 매끈한 벽에서도 바람 위쪽 값을
# 쓰면 비스듬한 관의 압력 강하가 40 % 커진다.
@inline function fluid_face_value(model::TurbulenceModel, scheme, u, cell, d, e, advecting, upper_index)
    offset = unit_offset(e)
    if model.is_near_edge[cell, d] && (model.is_blocked[cell, d] || model.is_blocked[cell - offset, d])
        return advecting > 0 ? u[cell - offset, d] : u[cell, d]
    end
    far = advecting > 0 ? cell - 2 * offset : cell + offset
    if far[e] < 1 || far[e] > upper_index || !model.is_fluid[far, d]
        return 0.5 * (u[cell - offset, d] + u[cell, d])
    end
    return face_value(scheme, u, cell, d, e, advecting, upper_index)
end
