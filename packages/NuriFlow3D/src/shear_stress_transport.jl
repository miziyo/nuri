# k-ω SST 난류 모형 (Menter, Kuntz, Langtry 2003). 벽 옆에서는 k-ω, 먼 곳에서는 k-ε이다. 벽의 점성층까지 칸이 들어가도 맞는다.
#   ∂k/∂t + u·∇k = ∇·((ν + σ_k ν_t) ∇k) + min(ν_t S², 10 β* k ω) − β* k ω
#   ∂ω/∂t + u·∇ω = ∇·((ν + σ_ω ν_t) ∇ω) + γ S² − β ω² + 2 (1 − F₁) σ_ω2 ∇k·∇ω/ω
#   ν_t = a₁ k / max(a₁ ω, S F₂)
# β* = `LOG_LAYER_CMU`이고 ε = β* k ω이다. 유입, 처음 값, k의 식은 k-ε과 함께 쓴다 (`internal_turbulence.jl`).

const SST_A1 = 0.31
const SST_PRODUCTION_LIMIT = 10.0
# (벽 옆, 먼 곳)의 상수
const SST_SIGMA_K = (0.85, 1.0)
const SST_SIGMA_OMEGA = (0.5, 0.856)
const SST_BETA = (0.075, 0.0828)
const SST_GAMMA = (5 / 9, 0.44)

"""
    BlendedMixing(share, inside, outside)

칸마다 다른 확산의 비율 σ = F₁ σ_벽 옆 + (1 − F₁) σ_먼 곳. `share`가 F₁이다.
"""
struct BlendedMixing
    share::Array{Float64, 3}
    inside::Float64
    outside::Float64
end

# 칸의 ν_t가 k나 ε (ω)을 섞는 확산 계수 (m²/s). `sigma`는 k-ε의 나누는 수이거나 `BlendedMixing`이다.
@inline scalar_mixing(model::TurbulenceModel, sigma::Float64, cell) = @inbounds model.eddy_viscosity[cell] / sigma
@inline scalar_mixing(model::TurbulenceModel, mixing::BlendedMixing, cell) =
    @inbounds model.eddy_viscosity[cell] * blend(mixing.share[cell], (mixing.inside, mixing.outside))

@inline blend(share::Float64, values::NTuple{2, Float64}) = share * values[1] + (1 - share) * values[2]

energy_mixing(model::TurbulenceModel) = model.frequency === nothing ? SIGMA_K : BlendedMixing(model.frequency.near_wall, SST_SIGMA_K...)
frequency_mixing(frequency::FrequencyModel) = BlendedMixing(frequency.near_wall, SST_SIGMA_OMEGA...)

# 벽에서 `distance`만큼 떨어진 칸의 ω. 점성층의 값 6ν/(β₁ d²)과 로그 층의 값 u*/(√β* κ d)를 잇는다 (Menter와 Esch 2001).
wall_frequency(friction::Real, distance::Real, nu::Real) =
    hypot(6 * nu / (SST_BETA[1] * distance^2), friction / (sqrt(LOG_LAYER_CMU) * KARMAN * distance))

# k와 ε에서 ω를 정한다. 처음 값과 다른 풀이에서 옮긴 값에 쓴다.
match_frequency!(::TurbulenceModel, ::Nothing) = nothing
function match_frequency!(model::TurbulenceModel, frequency::FrequencyModel)
    for cell in eachindex(frequency.omega)
        frequency.omega[cell] = model.k[cell] > 0 ? model.epsilon[cell] / (LOG_LAYER_CMU * model.k[cell]) : 0.0
    end
    return nothing
end

# 유체가 있는 이웃만으로 잰 기울기. 한쪽이 벽이면 다른 쪽만 쓴다.
@inline function fluid_slope(field, model::TurbulenceModel, cell, d, h::Float64)
    @inbounds begin
        ahead, behind = cell + unit_offset(d), cell - unit_offset(d)
        has_ahead = model.wall_distance[ahead] > 0 || field[ahead] != 0
        has_behind = model.wall_distance[behind] > 0 || field[behind] != 0
        upper, lower = has_ahead ? field[ahead] : field[cell], has_behind ? field[behind] : field[cell]
        count = has_ahead + has_behind
        return count == 0 ? 0.0 : (upper - lower) / (count * h)
    end
end

# 2 σ_ω2 ∇k·∇ω/ω
@inline cross_diffusion(model::TurbulenceModel, frequency::FrequencyModel, cell, h::Float64) =
    2 * SST_SIGMA_OMEGA[2] / @inbounds(frequency.omega[cell]) *
    sum(d -> fluid_slope(model.k, model, cell, d, h) * fluid_slope(frequency.omega, model, cell, d, h), 1:3)

# √k/(β* ω d)와 500 ν/(d² ω). F₁과 F₂가 쓰는 두 길이의 비
@inline function wall_ratios(k::Float64, omega::Float64, distance::Float64, nu::Float64)
    return sqrt(k) / (LOG_LAYER_CMU * omega * distance), 500 * nu / (distance^2 * omega)
end

"""
    limited_strain(strain, k, omega, distance, nu) -> max(a₁ ω, S F₂)

ν_t = a₁ k/이 값. 경계층 안 (F₂ = 1)에서 전단 응력이 a₁ k를 넘지 않게 한다.
"""
@inline function limited_strain(strain::Float64, k::Float64, omega::Float64, distance::Float64, nu::Float64)
    turbulent, viscous = wall_ratios(k, omega, distance, nu)
    return max(SST_A1 * omega, strain * tanh(max(2 * turbulent, viscous)^2))
end

# 벽 옆 칸과 포트 바깥 칸의 ω를 정하고, F₁과 ν_t를 새로 구한다. 벽 옆 칸의 ε과 포트 바깥 칸의 k와 ε은 이미 정해져 있다.
function update_frequency!(simulation, model::TurbulenceModel, frequency::FrequencyModel)
    nu, h = simulation.nu, simulation.grid.h
    omega = frequency.omega
    for (cell, _, _) in model.wall_cells
        if model.wall_distance[cell] < WALL_LAYER_CELLS * h
            omega[cell] = model.epsilon[cell] / (LOG_LAYER_CMU * model.k[cell])
        end
    end
    for (opening, entries) in zip(simulation.openings, model.inlets)
        enters = brings_turbulence(opening.port) && inlet_speed(simulation, opening) != 0
        for (outer, inner, _, _) in entries
            # 나가는 포트의 바깥 칸은 안쪽 칸과 같다. 안쪽 칸의 ε은 아직 전 단계의 값이라서 ω를 그대로 옮긴다.
            omega[outer] = enters ? model.epsilon[outer] / max(LOG_LAYER_CMU * model.k[outer], floatmin()) : omega[inner]
        end
    end
    Threads.@threads for cell in model.free_cells
        k, distance = model.k[cell], model.wall_distance[cell]
        turbulent, viscous = wall_ratios(k, omega[cell], distance, nu)
        crossing = max(cross_diffusion(model, frequency, cell, h), 1e-10)
        frequency.near_wall[cell] = tanh(min(max(turbulent, viscous), 4 * SST_SIGMA_OMEGA[2] * k / (crossing * distance^2))^4)
        strain, _, _ = strain_measures(simulation.u, cell, h)
        model.eddy_viscosity[cell] = SST_A1 * k / limited_strain(strain, k, omega[cell], distance, nu)
        model.epsilon[cell] = LOG_LAYER_CMU * k * omega[cell]
    end
    return model
end

# ω가 사라지는 비율 (1/s)
@inline function frequency_decay(model::TurbulenceModel, frequency::FrequencyModel, cell, h::Float64)
    share, omega = @inbounds frequency.near_wall[cell], @inbounds frequency.omega[cell]
    return blend(share, SST_BETA) * omega + max(-(1 - share) * cross_diffusion(model, frequency, cell, h), 0.0) / omega
end

# k와 ω를 한 단계 전진한 값을 `k_next`와 `omega_next`에 쓴다 (`advance_turbulence!`와 같은 방법).
function advance_frequency!(simulation, model::TurbulenceModel, frequency::FrequencyModel, carrier, dt::Real, k_floor::Real)
    u, nu, h = simulation.u, simulation.nu, simulation.grid.h
    upper = array_size(simulation.grid)
    k_mixing, omega_mixing = energy_mixing(model), frequency_mixing(frequency)
    omega_floor = 1e-6 * simulation.reference_velocity / simulation.reference_length
    Threads.@threads for cell in model.free_cells
        @inbounds begin
            k, omega, share = model.k[cell], frequency.omega[cell], frequency.near_wall[cell]
            strain, _, _ = strain_measures(u, cell, h)
            largest = SST_PRODUCTION_LIMIT * LOG_LAYER_CMU * omega
            production = min(model.eddy_viscosity[cell] * strain^2, largest * k)
            growth = blend(share, SST_GAMMA) * min(strain^2, largest * limited_strain(strain, k, omega, model.wall_distance[cell], nu) / SST_A1) +
                     max((1 - share) * cross_diffusion(model, frequency, cell, h), 0.0)
            k_rate = transport_rate(model.k, model, carrier, cell, h, nu, k_mixing, upper) + production
            omega_rate = transport_rate(frequency.omega, model, carrier, cell, h, nu, omega_mixing, upper) + growth
            k_weight = 1 + dt * transport_damping(model, cell, h, nu, k_mixing)
            omega_weight = 1 + dt * transport_damping(model, cell, h, nu, omega_mixing)
            model.k_next[cell] = max((k_weight * k + dt * k_rate) / (k_weight + dt * LOG_LAYER_CMU * omega), k_floor)
            frequency.omega_next[cell] = max((omega_weight * omega + dt * omega_rate) / (omega_weight + dt * frequency_decay(model, frequency, cell, h)), omega_floor)
        end
    end
    return model
end

# 경계층 바깥쪽의 속도가 벽 법칙보다 큰 정도 (Coles 1956의 Π, 압력이 고른 평판)
const WAKE_STRENGTH = 0.55
# 두께를 재는 둘째 점의 높이 (칸)와, 다른 벽이 이보다 가까우면 (칸) 재지 않는 거리
const WAKE_SAMPLE_CELLS = WALL_SAMPLE_CELLS + 1
const WAKE_CLEARANCE_CELLS = 1.6

# 벽에서의 높이와 경계층 두께의 비 `share`에서 벽 법칙에 더하는 u⁺
@inline wake_law(share::Real) = 2 * WAKE_STRENGTH / KARMAN * sin(pi / 2 * min(share, 1.0))^2

"""
    wall_law_share(speed, outer_speed, distance_m, outer_distance_m, nu) -> 0에서 1까지

벽에서 두 높이의 속도로 경계층의 두께를 함께 구해, 안쪽 속도 가운데 벽 법칙의 몫을 낸다: u⁺ = 벽 법칙(y⁺) + (2Π/κ) sin²(π y/2δ) (Coles 1956).
칸이 경계층에 비해 크면 안쪽 점도 경계층의 바깥쪽에 있다. 그 속도를 그대로 벽 법칙에 넣으면 마찰이 15~25 % 커진다.
두 속도의 차이가 벽 법칙보다 작으면 두께를 알 수 없으므로 1이다. 점성층과 그 옆 (y⁺ < 30)에서도 1이고, y⁺ 60까지 잇는다.
"""
function wall_law_share(speed::Real, outer_speed::Real, distance_m::Real, outer_distance_m::Real, nu::Real)
    friction = friction_velocity(speed, distance_m, nu)
    strength = clamp(distance_m * friction / nu / LOG_LAYER_START - 1, 0.0, 1.0)
    if strength == 0 || outer_speed <= speed
        return 1.0
    end
    ratio, stretch = outer_speed / speed, outer_distance_m / distance_m
    share = 1.0
    for _ in 1:4
        inner_law, outer_law = wall_law(distance_m * friction / nu), wall_law(outer_distance_m * friction / nu)
        excess(place) = outer_law + strength * wake_law(place * stretch) - ratio * (inner_law + strength * wake_law(place))
        if excess(0.0) >= 0
            return 1.0
        end
        lower, upper = 0.0, 1 / stretch
        for _ in 1:30
            middle = (lower + upper) / 2
            lower, upper = excess(middle) < 0 ? (middle, upper) : (lower, middle)
        end
        total = inner_law + strength * wake_law(upper)
        share = inner_law / total
        friction = speed / total
    end
    return share
end

"""
    law_speed(simulation, frequency, normal, sample, sliding) -> m/s

벽 법칙에 넣을 속도. `sliding`은 점 `sample`에서 벽에 나란한 속도다. SST에서는 경계층 바깥쪽이라서 더 빠른 몫을 뺀다 (`wall_law_share`).
"""
law_speed(simulation, ::Nothing, normal, sample, sliding) = norm3(sliding)
function law_speed(simulation, ::FrequencyModel, normal, sample, sliding)
    grid, speed = simulation.grid, norm3(sliding)
    outer = add3(sample, normal .* ((WAKE_SAMPLE_CELLS - WALL_SAMPLE_CELLS) * grid.h))
    home = CartesianIndex(ntuple(a -> floor(Int, (outer[a] - grid.origin[a]) / grid.h) + 2, 3))
    if speed == 0 || !(home in interior_cells(grid)) || simulation.turbulence.wall_distance[home] < WAKE_CLEARANCE_CELLS * grid.h
        return speed
    end
    outer_speed = dot3(sliding_speed(simulation, normal, outer, WAKE_SAMPLE_CELLS), sliding) / speed
    return speed * wall_law_share(speed, outer_speed, WALL_SAMPLE_CELLS * grid.h, WAKE_SAMPLE_CELLS * grid.h, simulation.nu)
end
