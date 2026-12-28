# k-ε 난류 모형 (Realizable: Shih 외 1995, 표준: Launder와 Spalding 1974)의 상수와 벽 법칙, 칸마다의 값.
# 흐름 풀이에 넣는 부분은 `internal_turbulence.jl`에 있다.

const KARMAN = 0.41
const WALL_LAW_OFFSET = 5.2
# 로그 층에서 k = u_τ²/√C_μ
const LOG_LAYER_CMU = 0.09
const REALIZABLE_A0 = 4.04
const REALIZABLE_C2 = 1.9
const REALIZABLE_SIGMA_EPSILON = 1.2
const STANDARD_C1 = 1.44
const STANDARD_C2 = 1.92
const STANDARD_SIGMA_EPSILON = 1.3
# 두 모형이 함께 쓰는 값
const SIGMA_K = 1.0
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
    wall_scales(speed, distance_m, energy, nu) -> (u*, 응력)

벽에서 `distance_m`만큼 떨어진 곳의 (벽에 나란한) 속도가 `speed`이고 벽 옆의 난류 에너지가 `energy`일 때, 벽 법칙의 속도 크기 u* (m/s)와
벽 응력을 밀도로 나눈 값 (m²/s²): u* = 0.09^¼ √k, 응력 = u* U/u⁺(y u*/ν) (Launder와 Spalding 1974). 흐름이 벽을 따라 고르게 흐르면 u* = u_τ이고 응력은 u_τ²이다.
흐름이 벽에서 떨어지거나 다시 붙는 자리에서는 벽 응력은 작아도 난류가 세므로 u*와 u_τ가 다르다. 거기서 u_τ를 쓰면 벽 옆의 난류가
사라져서, 급히 꺾인 관의 흐름이 정상에 닿지 않고 흔들린다.
"""
function wall_scales(speed::Real, distance_m::Real, energy::Real, nu::Real)
    scale = LOG_LAYER_CMU^0.25 * sqrt(energy)
    if scale == 0
        return 0.0, nu * speed / distance_m
    end
    return scale, scale * speed / wall_law(distance_m * scale / nu)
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
    ImplicitSweeps(size)

시간에 따라 변하는 난류에서 확산을 되풀이해 풀 때 쓰는 배열 (`sweep_velocity!`). `explicit`: 단계의 처음 값으로 센 힘 (대류와 압력).
`guess`: 앞 되풀이의 값.
"""
struct ImplicitSweeps
    explicit::Array{Float64, 4}
    guess::Array{Float64, 4}
end

ImplicitSweeps(size::NTuple{3, Int}) = ImplicitSweeps(zeros(size..., 3), zeros(size..., 3))

"""
    LinearSweep(places)

칸 또는 속도 면마다의 변화 하나를 이웃 여섯과 함께 푸는 식 (`solve_changes!`). `couplings[2e − 1, 번호]`와 `couplings[2e, 번호]`는 e 방향 아래와 위 이웃의
계수이고, `colors`는 이웃이 서로 다른 쪽에 들게 나눈 번호다.
"""
struct LinearSweep
    places::Vector{CartesianIndex{3}}
    couplings::Matrix{Float64}
    diagonal::Vector{Float64}
    force::Vector{Float64}
    colors::NTuple{2, Vector{Int}}
end

"""
    HeatSweep(mesh)

온도의 변화를 이웃 칸과 함께 푸는 식 (`solve_heat_changes!`). 온도 번호 n의 이웃은 `neighbors[k]`, k = `start[n]`:`start[n + 1] − 1`이고, `couplings[k]`는 그 이웃에서
오는 열의 계수 (W/K)이다. `slots[면]`은 면이 아래 칸과 위 칸의 식에서 차지하는 k다. 같은 칸에 합친 두 칸 사이의 면은 0이다.
"""
struct HeatSweep
    start::Vector{Int}
    neighbors::Vector{Int}
    couplings::Vector{Float64}
    slots::Vector{NTuple{2, Int}}
    diagonal::Vector{Float64}
    force::Vector{Float64}
    change::Vector{Float64}
end

"""
    ImplicitMarch(simulation, model)

난류의 정상 해를 큰 시간 단계로 찾을 때 쓰는 식과 배열 (`march_step!`). `energy`는 k의 식이고 벽 옆의 칸도 든다. `dissipation`은 ε 또는 ω의 식이다.
`heat`는 부력이 있을 때 온도의 식이다. `cfl`은 지금의 시간 단계이고, 변화율이 `stalled_checks`번 이어서 `lowest_residual`보다 줄지 않으면 줄인다 (`slow_march!`).
`best_residual`은 지금까지의 가장 작은 변화율이다. 풀이가 발산하기 시작하면 (`is_blowing_up`) 처음 상태 `start_fields`로 돌아간다.
"""
mutable struct ImplicitMarch
    const velocity::NTuple{3, LinearSweep}
    const energy::LinearSweep
    const dissipation::LinearSweep
    const heat::Union{Nothing, HeatSweep}
    const change::Array{Float64, 3}
    const sinks::Array{Float64, 3}
    cfl::Float64
    lowest_residual::Float64
    stalled_checks::Int
    best_residual::Float64
    start_fields::Vector{Array{Float64}}
end

"""
    FrequencyModel(size)

k-ω SST에만 있는 칸마다의 값. `omega`: 난류의 진동수 ω (1/s). `omega_next`: 다음 단계의 값. `near_wall`: 벽 옆의 k-ω를 쓰는 몫 F₁ (0에서 1).
"""
struct FrequencyModel
    omega::Array{Float64, 3}
    omega_next::Array{Float64, 3}
    near_wall::Array{Float64, 3}
end

FrequencyModel(size::NTuple{3, Int}) = FrequencyModel(zeros(size), zeros(size), ones(size))

"""
    TurbulenceModel

k-ε의 칸마다의 값. `is_standard`이면 표준 k-ε, 아니면 Realizable k-ε이다. `intensity`는 고른 속도로 들어오는 포트의 난류 세기 (√(⅔ k)/U)이고, 없으면 0.16 Re^(−1/8)이다.
`mixing_length`는 그 포트의 섞임 길이 (m)이고, 없으면 수력 지름의 0.07배다.

- `k` (m²/s²), `epsilon` (m²/s³), `eddy_viscosity` (m²/s): 칸 중심 값.
- `friction_velocity`: 벽 근처 칸에서 벽 법칙의 속도 크기 u* (m/s, `wall_scales`). 다른 칸은 0이다. `wall_stress`: 그 칸의 벽 응력을 밀도로 나눈 값 (m²/s²).
- `wall_distance`: 칸 중심에서 벽까지의 거리 (m). 유체가 없는 칸은 음수다.
- `free_cells`: k와 ε의 식을 푸는 칸. `wall_cells`: 마찰 속도를 구하는 칸과 그 자리의 벽 법선 (유체 쪽).
- `halo_wall_cells`: 벽 옆을 가늘게 나눈 격자에서, 다른 단계가 풀지만 이 단계의 면이 마찰 속도를 읽는 칸.
- `near_cells`: 유체가 있거나 유체에 닿은 칸 (`cells_near_fluid`). 옆면의 유량과 점성을 여기서만 구한다.
- `side_area[칸, d, e]`: 속도 면 (칸, d)의 운동량 칸과 e 방향 아래 이웃 칸 사이가 열린 넓이 비율.
- `side_viscosity[칸, d, e]`: 속도 면 (칸, d)와 e 방향 아래 이웃 면 사이의 점성 (ν + ν_t)에 두 면의 칸 사이가 열린 넓이 비율을 곱한 값.
- `wall_viscosity[칸, d]`: 속도 면과 벽 사이의 점성. 벽 응력이 u_τ²이 되게 정한다.
- `inlets`: 포트마다 바깥 칸에 줄 k와 ε (`inlet_turbulence`). `flux`: 칸 면마다 유량 A ū (m/s). `is_fluid`: 속도 면에 유체가 있는가.
- `side_flux[칸, d, e]`: 속도 면 (칸, d)의 운동량 칸이 e 방향 아래 옆면으로 받는 유량. 대류가 읽는다. `lower_share[칸, d, e]`는 그 유량을 나누는 비율이다 (`flux_shares`).
- `is_area_jump`: 속도 면과 d 방향 앞 면 사이에서 열린 넓이가 갑자기 바뀌는가 (`area_jumps`).
- `pockets`: 막힌 속도 면 가운데 옆으로 유체가 지나갈 수 있는 것. `pocket_velocity`: 그곳을 지나는 유체의 속도 (`mix_pockets!`), 다른 면은 NaN이다.
- `frequency`: k-ω SST일 때만 있는 ω (`FrequencyModel`). 그때 `epsilon`은 0.09 k ω이다.
- `sweeps`: 시간에 따라 변하는 흐름에서 확산을 되풀이해 푸는 배열. 정상 해만 구하면 없다.
- `march`: 정상 해를 큰 시간 단계로 찾는 동안에만 있는 식 (`ImplicitMarch`).
"""
mutable struct TurbulenceModel
    intensity::Union{Nothing, Float64}
    mixing_length::Union{Nothing, Float64}
    k::Array{Float64, 3}
    epsilon::Array{Float64, 3}
    k_next::Array{Float64, 3}
    epsilon_next::Array{Float64, 3}
    eddy_viscosity::Array{Float64, 3}
    friction_velocity::Array{Float64, 3}
    wall_stress::Array{Float64, 3}
    wall_distance::Array{Float64, 3}
    free_cells::Vector{CartesianIndex{3}}
    near_cells::Vector{CartesianIndex{3}}
    wall_cells::Vector{Tuple{CartesianIndex{3}, NTuple{3, Float64}, NTuple{3, Float64}}}
    halo_wall_cells::Vector{Tuple{CartesianIndex{3}, NTuple{3, Float64}, NTuple{3, Float64}}}
    side_area::Array{Float32, 5}
    side_viscosity::Array{Float64, 5}
    wall_viscosity::Array{Float64, 4}
    inlets::Vector{Vector{Tuple{CartesianIndex{3}, CartesianIndex{3}, Float64, Float64}}}
    flux::Array{Float64, 4}
    is_fluid::BitArray{4}
    is_area_jump::BitArray{4}
    lower_share::Array{Float64, 5}
    side_flux::Array{Float64, 5}
    pockets::Vector{CartesianIndex{4}}
    pocket_velocity::Array{Float64, 4}
    is_standard::Bool
    frequency::Union{Nothing, FrequencyModel}
    sweeps::Union{Nothing, ImplicitSweeps}
    march::Union{Nothing, ImplicitMarch}
end

# 층류에서는 어디서나 같은 점성 (수)이고, 난류에서는 `TurbulenceModel`이다.
@inline side_viscosity(nu::Float64, cell, d, e) = nu
@inline side_viscosity(model::TurbulenceModel, cell, d, e) = @inbounds model.side_viscosity[cell, d, e]
@inline wall_viscosity(nu::Float64, cell, d) = nu
@inline wall_viscosity(model::TurbulenceModel, cell, d) = @inbounds model.wall_viscosity[cell, d]

measure_flux!(nu::Float64, simulation) = nothing

# 이웃과의 마찰은 음해법으로 더해 시간 단계를 줄이지 않는다. 벽에 많이 잘린 운동량 칸은 작아서 대류도 빠르게 변하므로 대류도 그렇게 더한다. 큰 시간 단계로 전진할 때 (`ImplicitMarch`)는 모든 칸에서 대류도 더한다.
# 정상 해는 바뀌지 않지만 정상에 닿는 길은 실제 시간의 흐름이 아니다. 값은 마찰 계수와 지나가는 유량의 합 (1/s)이다.
@inline side_damping(nu::Float64, cell, d, scale, h) = 0.0
@inline function side_damping(model::TurbulenceModel, cell, d, scale, h)
    needs_convection = scale[1] > 1 || model.march !== nothing
    return @inbounds sum(1:3) do e
        ahead = unit_offset(e)
        viscous = model.side_viscosity[cell, d, e] + model.side_viscosity[cell + ahead, d, e]
        if !needs_convection
            return viscous / h^2
        end
        passing = abs(model.side_flux[cell, d, e]) + abs(model.side_flux[cell + ahead, d, e])
        viscous / h^2 + passing / (2 * h)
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

# 난류의 e 방향 대류. 속도 면을 둘러싼 칸의 옆면을 지나는 유량은 압력 식이 맞춘 칸 면의 유량을 나눈 값 (`side_flux`)이다.
# 그래서 옆 칸이 받은 운동량은 이 칸이 준 것과 같다. 이웃 면이 막혀 있으면 그곳을 지나는 유체의 섞인 속도 (`pocket_velocity`)를 쓴다.
# 벽 속의 속도 0이나 자기 속도를 쓰면 비스듬한 관에서 운동량이 저절로 생기거나 사라진다.
@inline function side_convection(model::TurbulenceModel, scheme, u, cell, d, e, h, upper, neighbors::UInt8, scale::NTuple{3, Float64})
    @inbounds begin
        # 상한 하나를 주면 세 축에 공통으로 쓴다. 먼 점이 실제 배열 밖이면 두 점의 평균을 쓴다.
        upper_index = upper isa Integer ? min(upper, size(model.is_fluid, e)) : upper[e]
        offset = unit_offset(e)
        lower_flux, upper_flux = model.side_flux[cell, d, e], model.side_flux[cell + offset, d, e]
        lower_open = neighbors & (0x01 << (2 * (e - 1))) != 0
        upper_open = neighbors & (0x01 << (2 * (e - 1) + 1)) != 0
        lower_value = lower_open ? fluid_face_value(model, scheme, u, cell, d, e, lower_flux, upper_index) :
                      closed_value(model, u, cell - offset, cell, d, lower_flux > 0)
        upper_value = upper_open ? fluid_face_value(model, scheme, u, cell + offset, d, e, upper_flux, upper_index) :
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

# `face_value`와 같다. 바람 위쪽의 먼 점이 벽 속에 있으면 가까운 두 점의 평균을 쓴다.
# 관이 넓은 통으로 나오는 자리처럼 열린 넓이가 갑자기 바뀌면 (`is_area_jump`) 바람 위쪽 값을 쓴다. 좁은 면의 빠른 속도와
# 넓은 면의 느린 속도를 평균하면 좁은 면을 나온 운동량이 절반쯤 사라져서, 제트의 가운데가 빨라지고 압력이 떨어진다.
@inline function fluid_face_value(model::TurbulenceModel, scheme, u, cell, d, e, advecting, upper_index)
    offset = unit_offset(e)
    if d == e && model.is_area_jump[cell, d]
        return advecting > 0 ? u[cell - offset, d] : u[cell, d]
    end
    far = advecting > 0 ? cell - 2 * offset : cell + offset
    if far[e] < 1 || far[e] > upper_index || !model.is_fluid[far, d]
        return 0.5 * (u[cell - offset, d] + u[cell, d])
    end
    return face_value(scheme, u, cell, d, e, advecting, upper_index)
end
