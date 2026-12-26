# 부피 비율 f의 기하 수송 (Weymouth·Yue 2010)과 같은 질량 유량을 쓰는 운동량 수송.
#   ∂f/∂t + ∇·(u f) = f ∇·u,   ∂(ρu)/∂t + ∇·(ρu u) = 0   (압력, 점성, 중력은 뒤에서 더한다)
# 방향마다 한 번씩 (x, y, z) 쓸어 간다. 순서는 단계마다 바꾼다.

const PURE_CELL_TOLERANCE = 1e-9
const SIMILAR_DENSITY_RATIO = 0.5
const SWEEP_ORDERS = ((1, 2, 3), (3, 2, 1), (2, 3, 1), (1, 3, 2), (3, 1, 2), (2, 1, 3))

"""
    fill_scalar_ghosts!(field, grid)

칸 중심 값의 유령 칸을 옆 안쪽 칸 값으로 채운다 (∂f/∂n = 0). 경계면은 벽과 90°로 만난다.
"""
fill_scalar_ghosts!(field, grid::StaggeredGrid) = fill_pressure_ghosts!(field, grid)

"""
    FreeSurfaceBoundaries(conditions, vertical, upward, time)

경계 조건, 높이 방향, 시각 (s, 파도 경계의 수면에 쓴다). 높이 z = `upward` × x[`vertical`] (m)이고 `upward`는 1 또는 −1 (중력 반대쪽 부호)이다.
"""
struct FreeSurfaceBoundaries
    conditions::DomainBoundaries
    vertical::Int
    upward::Float64
    time::Float64
end

height_above(boundaries::FreeSurfaceBoundaries, position) = boundaries.upward * position[boundaries.vertical]

"""
    liquid_flux(fraction, donor, axis, courant) -> Float64

한 단계에 면을 지나는 액체 부피 (칸 부피로 나눈 값, 부호는 속도 방향).
`courant` c = u Δt/h (부호 있음), `donor`는 바람 위쪽 칸이다. 칸 안 액체를 평면 n·x = α로 되찾고,
면에 닿은 두께 |c|의 판 안에 든 액체를 잰다. 순수한 칸 (f ≈ 0 또는 1)은 c f이다.
"""
function liquid_flux(fraction, donor::CartesianIndex{3}, axis::Integer, courant::Float64)
    @inbounds value = fraction[donor]
    if value < PURE_CELL_TOLERANCE || value > 1 - PURE_CELL_TOLERANCE
        return courant * value
    end
    # 유령 칸에는 법선을 구할 이웃이 없다. 유입 유량은 뒤에서 set_entering_liquid!가 정한다.
    if donor[axis] == 1 || donor[axis] == size(fraction, axis)
        return courant * value
    end
    normal = interface_normal(fraction, donor)
    if normal == (0.0, 0.0, 0.0)
        return courant * value
    end
    alpha = plane_offset(normal, value)
    width = abs(courant)
    start = courant > 0 ? 1 - width : 0.0
    volume = slab_volume(normal, alpha, axis, start, width)
    return courant > 0 ? volume : -volume
end

"""
    sweep_fraction!(new_fraction, volume_flux, fraction, compression, u, grid, axis, dt, boundaries=nothing)

한 방향의 수송 (Weymouth·Yue 2010 식 (15)):

    f' = f + F(I) − F(I + e) + c (u(I + e) − u(I)) Δt/h

F는 `liquid_flux`, c는 단계 시작의 f > 1/2이면 1, 아니면 0이다 (`compression`, 세 방향에서 같은 값).
세 방향을 더하면 마지막 항이 c Δt ∇·u = 0이므로 액체 부피가 정확히 보존되고,
Σ_d |u_d| Δt/h ≤ 1/2이면 0 ≤ f ≤ 1이다. `volume_flux`에 F를 남긴다.
`boundaries`를 주면 영역 밖에서 들어오는 유체의 액체 비율을 경계 조건이 정한다 (`entering_liquid_share`).
"""
function sweep_fraction!(new_fraction, volume_flux, fraction, compression, u, grid::StaggeredGrid, axis::Integer, dt::Float64,
                         boundaries=nothing)
    offset = unit_offset(axis)
    scale = dt / grid.h
    threaded_slabs(axis_faces(grid, axis)) do cell
        @inbounds courant = u[cell, axis] * scale
        if courant == 0.0
            @inbounds volume_flux[cell] = 0.0
        else
            donor = courant > 0 ? cell - offset : cell
            @inbounds volume_flux[cell] = liquid_flux(fraction, donor, axis, courant)
        end
    end
    if boundaries !== nothing
        set_entering_liquid!(volume_flux, u, grid, boundaries, axis, scale)
    end
    threaded_slabs(interior_cells(grid)) do cell
        @inbounds begin
            dilatation = (u[cell + offset, axis] - u[cell, axis]) * scale
            new_fraction[cell] = fraction[cell] + volume_flux[cell] - volume_flux[cell + offset] + compression[cell] * dilatation
        end
    end
    fill_scalar_ghosts!(new_fraction, grid)
    return new_fraction
end

# 경계 면으로 들어오는 유체의 액체 비율. 유입 창은 모두 액체, 열린 경계와 파도 경계는 바깥 수면 아래만 액체다.
entering_liquid_share(condition::LiquidInflowBC, height::Float64, h::Float64, time::Float64) = 1.0
entering_liquid_share(condition::OpenBC, height::Float64, h::Float64, time::Float64) = clamp((condition.liquid_level - height) / h + 0.5, 0.0, 1.0)
entering_liquid_share(condition::WaveBC, height::Float64, h::Float64, time::Float64) =
    clamp((surface_level(condition.wave, 0.0, time) - height) / h + 0.5, 0.0, 1.0)
entering_liquid_share(condition::BoundaryCondition, height::Float64, h::Float64, time::Float64) = 0.0

# 영역 밖에서 안으로 흐르는 경계 면의 액체 유량을 경계 조건 값으로 바꾼다. 나가는 면은 그대로 둔다.
function set_entering_liquid!(volume_flux, u, grid::StaggeredGrid, boundaries::FreeSurfaceBoundaries, axis::Integer, scale::Float64)
    for side in (:lower, :upper)
        condition = side == :lower ? boundaries.conditions.lower[axis] : boundaries.conditions.upper[axis]
        if condition isa SlipBC || condition isa VelocityBC || condition isa AbsorbingBC
            continue
        end
        inward = side == :lower ? 1.0 : -1.0
        for cell in boundary_face_cells(grid, axis, boundary_face_index(grid, axis, side))
            courant = u[cell, axis] * scale
            if inward * courant > 0
                height = height_above(boundaries, face_center(grid, cell, axis))
                # 바닥이나 천장의 열린 면은 모두 같은 높이다. 바깥 수면이 그 높이에 닿으면 액체만 들어온다.
                is_submerged = condition isa OpenBC && axis == boundaries.vertical && height <= condition.liquid_level
                volume_flux[cell] = courant * (is_submerged ? 1.0 : entering_liquid_share(condition, height, grid.h, boundaries.time))
            end
        end
    end
    return volume_flux
end

# 축 a에 수직인 모든 면 (경계 면 포함), 다른 두 방향은 안쪽 칸.
function axis_faces(grid::StaggeredGrid, axis::Integer)
    return CartesianIndices(ntuple(d -> 2:grid.dims[d] + (d == axis ? 2 : 1), 3))
end

# 속도 성분 d를 푸는 면: 경계 면 (경계 조건이 정함)을 뺀 안쪽 면.
function free_faces(grid::StaggeredGrid, component::Integer)
    return CartesianIndices(ntuple(d -> (d == component ? 3 : 2):grid.dims[d] + 1, 3))
end

"""
    FluidPair(liquid_density, gas_density, liquid_viscosity, gas_viscosity)

액체와 기체의 밀도 (kg/m³)와 점성 계수 μ (Pa·s).

- 섞인 칸의 밀도: ρ = f ρ_l + (1 − f) ρ_g
- 섞인 칸의 점성: 1/μ = f/μ_l + (1 − f)/μ_g. 경계면을 따라 전단 응력이 이어지는 층의 식이다.
"""
struct FluidPair
    liquid_density::Float64
    gas_density::Float64
    liquid_viscosity::Float64
    gas_viscosity::Float64
end

function mixture_density(fluids::FluidPair, fraction::Float64)
    bounded = clamp(fraction, 0.0, 1.0)
    return bounded * fluids.liquid_density + (1 - bounded) * fluids.gas_density
end

# 면 (cell, d)의 밀도: 두 이웃 칸의 평균. 운동량 검사 체적의 질량이다.
function face_density(fluids::FluidPair, fraction, cell::CartesianIndex{3}, d::Integer)
    @inbounds return 0.5 * (mixture_density(fluids, fraction[cell - unit_offset(d)]) + mixture_density(fluids, fraction[cell]))
end

# van Leer 제한 기울기: 이웃 차의 조화 평균, 부호가 다르면 0.
function limited_slope(backward::Float64, forward::Float64)
    if backward * forward <= 0
        return 0.0
    end
    return 2 * backward * forward / (backward + forward)
end

"""
    transported_velocity(u, fraction, fluids, cell, component, axis, mass, courant) -> Float64

면을 지나는 유체가 나르는 속도 성분. 바람 위쪽 값에 시간 중심 기울기 보정을 더한다 (van Leer 1977):

    φ = u_U + ½ (1 − |c|) Δu

바람 위쪽은 **질량 유량의 부호**로 고른다. 운동량 검사 체적의 면 값은 두 칸 유량의 평균이라, 물과 공기가 반대로
흐르는 두 칸에서는 평균 속도 c와 질량 유량의 부호가 다를 수 있다. 속도의 부호로 고르면 φ가 엉뚱한 쪽 값이 되어
최대 속도가 단계마다 커졌다 (댐 붕괴 물보라에서 발산).
기울기 보정은 바람 위쪽 검사 체적과 그 앞뒤 검사 체적의 밀도가 비슷할 때만 (최소/최대 ≥ 0.5) 쓴다.
수면을 지나는 곳에서는 1차 상류 (φ = u_U)다. 밀도비 약 1000에서 보정을 그대로 쓰면 무거운 물이 빠져나간
가벼운 칸의 속도 오차가 커질 수 있다.
"""
function transported_velocity(u, fraction, fluids::FluidPair, cell, component, axis, mass::Float64, courant::Float64)
    offset = unit_offset(axis)
    donor = mass > 0 ? cell - offset : cell
    @inbounds value = u[donor, component]
    # 검사 체적의 밀도는 자기 칸과 component 방향 아래 칸으로 잰다. 앞뒤 칸까지 배열 안이어야 한다.
    first_index = axis == component ? 3 : 2
    if donor[axis] < first_index || donor[axis] > size(u, axis) - 1
        return value
    end
    @inbounds backward = value - u[donor - offset, component]
    @inbounds forward = u[donor + offset, component] - value
    slope = limited_slope(backward, forward)
    if slope == 0.0 || mass * courant <= 0
        return value
    end
    before = face_density(fluids, fraction, donor - offset, component)
    center = face_density(fluids, fraction, donor, component)
    after = face_density(fluids, fraction, donor + offset, component)
    if min(before, center, after) < SIMILAR_DENSITY_RATIO * max(before, center, after)
        return value
    end
    correction = 0.5 * (1 - abs(courant)) * slope
    return mass > 0 ? value + correction : value - correction
end

"""
    sweep_momentum!(new_u, u, transport_u, volume_flux, old_fraction, new_fraction, fluids, grid, axis, dt)

`sweep_fraction!`과 같은 유량으로 운동량을 나른다 (질량-운동량 일치). 칸 면의 질량 유량 (칸 질량 단위 kg/m³)은

    M = ρ_g c + (ρ_l − ρ_g) F

속도 면의 검사 체적은 이웃 두 칸의 절반씩이므로 그 유량 M̄는 두 칸 유량의 평균이다. 질량 식을 빼면

    u' = u + [M̄(I) (φ(I) − u) − M̄(I + e) (φ(I + e) − u)] / ρ'

균일한 속도는 밀도비와 관계없이 그대로 남는다. 나르는 속도 `transport_u`는 한 단계 동안 고정이다.
"""
function sweep_momentum!(new_u, u, transport_u, volume_flux, old_fraction, new_fraction, fluids::FluidPair,
                         grid::StaggeredGrid, axis::Integer, dt::Float64)
    scale = dt / grid.h
    offset = unit_offset(axis)
    for component in 1:3
        neighbor = unit_offset(component)
        threaded_slabs(free_faces(grid, component)) do cell
            @inbounds current = u[cell, component]
            density = face_density(fluids, new_fraction, cell, component)
            lower_mass, lower_courant = momentum_face_flux(transport_u, volume_flux, fluids, cell, neighbor, axis, scale)
            upper_mass, upper_courant = momentum_face_flux(transport_u, volume_flux, fluids, cell + offset, neighbor, axis, scale)
            change = 0.0
            if lower_mass != 0.0
                value = transported_velocity(u, old_fraction, fluids, cell, component, axis, lower_mass, lower_courant)
                change += lower_mass * (value - current)
            end
            if upper_mass != 0.0
                value = transported_velocity(u, old_fraction, fluids, cell + offset, component, axis, upper_mass, upper_courant)
                change -= upper_mass * (value - current)
            end
            @inbounds new_u[cell, component] = current + change / density
        end
    end
    return new_u
end

# 운동량 검사 체적 (면 (cell, component) 중심)의 axis 방향 아래 면의 질량 유량과 Courant 수.
function momentum_face_flux(transport_u, volume_flux, fluids::FluidPair, cell, neighbor, axis::Integer, scale::Float64)
    @inbounds courant = 0.5 * (transport_u[cell - neighbor, axis] + transport_u[cell, axis]) * scale
    @inbounds liquid = 0.5 * (volume_flux[cell - neighbor] + volume_flux[cell])
    mass = fluids.gas_density * courant + (fluids.liquid_density - fluids.gas_density) * liquid
    return (mass, courant)
end
