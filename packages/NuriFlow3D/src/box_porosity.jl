# 상자 유동의 다공질 구역: Darcy–Forchheimer 저항. 균일 격자의 `FlowSimulation`에서만 쓴다.
#   ∂u_d/∂t = … − (ν D_d + F_d |u| / 2) u_d      (OpenFOAM의 `DarcyForchheimer`와 같은 식)
# u는 구역 전체의 넓이로 나눈 평균 속도다 (구멍 안의 속도가 아니다).

"""
    PorousZone(lower, upper, darcy, forchheimer=(0, 0, 0))

두 모서리 `lower`, `upper` (m) 사이의 다공질 구역. `darcy`는 방향마다의 투과율의 역수 D (1/m²), `forchheimer`는 관성 저항 F (1/m)다.
구역을 곧게 지나는 흐름의 압력 강하는 Δp = ρ (ν D U + F U²/2) L이다.
"""
struct PorousZone
    lower::NTuple{3, Float64}
    upper::NTuple{3, Float64}
    darcy::NTuple{3, Float64}
    forchheimer::NTuple{3, Float64}

    function PorousZone(lower, upper, darcy, forchheimer=(0.0, 0.0, 0.0))
        if any(a -> upper[a] <= lower[a], 1:3)
            throw(ArgumentError("a porous zone needs upper > lower, got $(lower) .. $(upper)"))
        end
        if any(<(0), darcy) || any(<(0), forchheimer)
            throw(ArgumentError("the resistance of a porous zone must not be negative, got darcy $(darcy), forchheimer $(forchheimer)"))
        end
        return new(Tuple(Float64.(lower)), Tuple(Float64.(upper)), Tuple(Float64.(darcy)), Tuple(Float64.(forchheimer)))
    end
end

"""
    BoxPorosity(grid, zones)

구역들의 저항을 속도 면마다 모은 값: `darcy[칸, d]` (1/m²), `forchheimer[칸, d]` (1/m).
속도 면의 검사 체적 (h³)이 구역과 겹치는 부피 비율을 곱하므로, 구역의 끝이 칸 면과 맞지 않아도 저항의 합이 맞는다.
"""
struct BoxPorosity
    zones::Vector{PorousZone}
    darcy::Array{Float64, 4}
    forchheimer::Array{Float64, 4}
end

function BoxPorosity(grid::StaggeredGrid, zones)
    darcy, forchheimer = vector_field(grid), vector_field(grid)
    for zone in zones
        covered = 0.0
        for cell in interior_cells(grid), d in 1:3
            share = zone_share(zone, face_center(grid, cell, d), grid.h)
            darcy[cell, d] += share * zone.darcy[d]
            forchheimer[cell, d] += share * zone.forchheimer[d]
            covered += share
        end
        if covered == 0
            throw(ArgumentError("the porous zone $(zone.lower) .. $(zone.upper) is outside the domain"))
        end
    end
    return BoxPorosity(collect(PorousZone, zones), darcy, forchheimer)
end

# 점을 가운데로 둔 폭 h의 정육면체가 구역과 겹치는 부피 비율.
function zone_share(zone::PorousZone, point, h::Float64)
    share = 1.0
    for a in 1:3
        share *= clamp((min(point[a] + h / 2, zone.upper[a]) - max(point[a] - h / 2, zone.lower[a])) / h, 0.0, 1.0)
    end
    return share
end

# 속도 면 (칸, d)의 점성.
@inline face_nu(nu::Float64, cell, d) = nu
@inline face_nu(viscosity::BoxViscosity, cell, d) = (viscosity.cell[cell] + viscosity.cell[cell - unit_offset(d)]) / 2

# 속도 면 (칸, d)에서 잰 속력 |u| (m/s). 다른 두 성분은 네 면의 평균이다.
@inline function face_speed_squared(u, cell, d)
    total = u[cell, d]^2
    for e in 1:3
        if e != d
            back, up = unit_offset(d), unit_offset(e)
            total += ((u[cell, e] + u[cell + up, e] + u[cell - back, e] + u[cell - back + up, e]) / 4)^2
        end
    end
    return total
end

@inline function drag_rate(porosity::BoxPorosity, viscosity, u, cell, d)
    rate = face_nu(viscosity, cell, d) * porosity.darcy[cell, d]
    inertial = porosity.forchheimer[cell, d]
    return inertial == 0 ? rate : rate + inertial * sqrt(face_speed_squared(u, cell, d)) / 2
end

"""
    add_porous_drag!(rhs, porosity, viscosity, u, grid) -> rhs

다공질 저항 −(ν D + F |u| / 2) u_d (m/s²)를 더한다.
"""
function add_porous_drag!(rhs, porosity::BoxPorosity, viscosity, u, grid::StaggeredGrid)
    threaded_slabs(interior_cells(grid)) do cell
        @inbounds for d in 1:3
            if porosity.darcy[cell, d] != 0 || porosity.forchheimer[cell, d] != 0
                rhs[cell, d] -= drag_rate(porosity, viscosity, u, cell, d) * u[cell, d]
            end
        end
    end
    return rhs
end

add_porous_drag!(rhs, ::Nothing, viscosity, u, grid) = rhs

# 저항이 속도를 줄이는 비율의 상한 (1/s). 시간 간격에 쓴다.
largest_drag_rate(::Nothing, nu, speed) = 0.0
largest_drag_rate(porosity::BoxPorosity, nu, speed) = nu * maximum(porosity.darcy) + maximum(porosity.forchheimer) * speed / 2

"""
    porous_force(simulation, zone_number) -> NTuple{3, Float64}

흐름이 다공질 구역에 주는 힘 (N): F_d = ρ Σ (ν D_d + F_d |u| / 2) u_d h³.
"""
function porous_force(simulation, zone_number::Integer)
    grid = simulation.grid
    zone = simulation.porosity.zones[zone_number]
    alone = BoxPorosity(grid, [zone])
    viscosity = current_viscosity!(simulation, simulation.viscosity)
    force = zeros(3)
    for cell in interior_cells(grid), d in 1:3
        if alone.darcy[cell, d] != 0 || alone.forchheimer[cell, d] != 0
            force[d] += drag_rate(alone, viscosity, simulation.u, cell, d) * simulation.u[cell, d]
        end
    end
    return Tuple(simulation.density * grid.h^3 .* force)
end
