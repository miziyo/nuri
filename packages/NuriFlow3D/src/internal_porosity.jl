# 내부 유동의 다공질 구역: Darcy–Forchheimer 저항. 구역과 저항의 방향이 격자에 비스듬해도 된다. 균일 격자에서만 쓴다.
#   ∂u/∂t = … − R u,   R = Σ_i (ν D_i + F_i |u| / 2) e_i e_iᵀ      (e_1, e_2, e_3은 구역의 축)
# u는 구역 전체의 넓이로 나눈 평균 속도다. 저항이 아주 클 수 있으므로 (벌집처럼 한 방향으로만 흐르는 구역) 음해법으로 더한다.

"""
    TiltedPorousZone(lower, upper, darcy, forchheimer=(0, 0, 0); origin=(0, 0, 0), direction=(1, 0, 0), side=(0, 1, 0))

비스듬한 다공질 상자. `origin` (m)을 원점으로, `direction`과 `side`를 첫째와 둘째 축으로 잡은 좌표에서 `lower`와 `upper`가 두 모서리다 (m).
`darcy` (1/m²)와 `forchheimer` (1/m)도 그 축마다의 값이다. 한 방향으로만 흐르는 구역이면 다른 두 방향의 `darcy`를 1000배쯤 크게 준다.
"""
struct TiltedPorousZone
    lower::NTuple{3, Float64}
    upper::NTuple{3, Float64}
    darcy::NTuple{3, Float64}
    forchheimer::NTuple{3, Float64}
    origin::NTuple{3, Float64}
    axes::NTuple{3, NTuple{3, Float64}}

    function TiltedPorousZone(lower, upper, darcy, forchheimer=(0.0, 0.0, 0.0); origin=(0.0, 0.0, 0.0), direction=(1.0, 0.0, 0.0), side=(0.0, 1.0, 0.0))
        straight = PorousZone(lower, upper, darcy, forchheimer)
        first_axis, second_axis = Tuple(Float64.(direction)), Tuple(Float64.(side))
        if norm3(first_axis) == 0 || norm3(second_axis) == 0
            throw(ArgumentError("the direction and side of a porous zone must not be zero"))
        end
        first_axis, second_axis = scale3(first_axis, 1 / norm3(first_axis)), scale3(second_axis, 1 / norm3(second_axis))
        if abs(dot3(first_axis, second_axis)) > 1e-3
            throw(ArgumentError("the direction $(direction) and side $(side) of a porous zone must be perpendicular"))
        end
        return new(straight.lower, straight.upper, straight.darcy, straight.forchheimer, Tuple(Float64.(origin)),
                   (first_axis, second_axis, cross3(first_axis, second_axis)))
    end
end

"""
    InternalPorosity(zones, faces)

구역의 목록과, 구역에 걸친 속도 면의 목록 (구역 번호, `WallCuts.faces` 안 위치, 축, 면의 검사 체적이 구역과 겹치는 비율, 다른 두 축의 속도를 읽는 열린 면들).
"""
struct InternalPorosity <: PorousResistance
    zones::Vector{TiltedPorousZone}
    faces::Vector{Tuple{Int, Int, Int, Float64, NTuple{3, Vector{CartesianIndex{3}}}}}
    speeds::Vector{Float64}
end

# 속도 면의 검사 체적에서 한 방향으로 고른 점의 수. 구역이 비스듬하므로 겹치는 부피를 점으로 센다.
const POROUS_SAMPLES = 4

function zone_share(zone::TiltedPorousZone, point, h::Float64)
    inside = 0
    for sample in CartesianIndices(ntuple(_ -> POROUS_SAMPLES, 3))
        shifted = sub3(add3(point, ntuple(a -> ((sample[a] - 0.5) / POROUS_SAMPLES - 0.5) * h, 3)), zone.origin)
        inside += all(a -> zone.lower[a] <= dot3(shifted, zone.axes[a]) <= zone.upper[a], 1:3)
    end
    return inside / POROUS_SAMPLES^3
end

"""
    add_porosity!(simulation, zones) -> simulation

다공질 구역을 넣는다. 구역이 유체와 겹치지 않으면 오류다.
"""
function add_porosity!(simulation::InternalFlowSimulation, zones::Vector{TiltedPorousZone})
    if is_refined(simulation)
        throw(ArgumentError("a grid with wall refinement cannot have porous zones"))
    end
    grid, cuts = simulation.grid, simulation.cuts
    faces = InternalPorosity(zones, [], []).faces
    for (number, zone) in enumerate(zones)
        before = length(faces)
        for d in 1:3, (position, cell) in enumerate(cuts.faces[d])
            share = zone_share(zone, face_center(grid, cell, d), grid.h)
            if share > 0
                push!(faces, (number, position, d, share, ntuple(e -> beside_faces(cuts, cell, d, e), 3)))
            end
        end
        if length(faces) == before
            throw(ArgumentError("porous zone $(number) does not touch the fluid"))
        end
    end
    simulation.porosity = InternalPorosity(zones, faces, zeros(length(faces)))
    return simulation
end

# 면 (cell, d)에서 e축의 속도를 읽는 면들. 벽에 막힌 면을 넣으면 벽 옆의 속도가 비스듬한 것처럼 보인다.
function beside_faces(cuts::WallCuts, cell, d::Integer, e::Integer)
    if e == d
        return [cell]
    end
    back, up = unit_offset(d), unit_offset(e)
    return [face for face in (cell, cell + up, cell - back, cell - back + up) if cuts.aperture[face, e] > 0]
end

"""
    apply_porous_drag!(simulation, porosity, result, dt, viscosity) -> result

저항을 뺀 힘으로 전진한 속도 `result`에 저항을 음해법으로 더한다: u ← (1 + dt R)⁻¹ u. R은 구역의 축에서 대각이므로 축마다 나눈다.
면마다 다른 두 축의 속도는 옆 면의 평균이다. dt는 앞의 식이 확산과 벽 마찰로 줄인 만큼 줄인다. 그래야 정상 해가 dt와 관계없다.
관성 저항의 |u|는 단계를 시작할 때의 속도다. `result`는 압력에 밀린 속도라서 저항이 dt에 따라 커진다.
"""
apply_porous_drag!(simulation, porosity::Nothing, result, dt::Real, viscosity) = result
function apply_porous_drag!(simulation, porosity::InternalPorosity, result, dt::Real, viscosity)
    cuts, h = simulation.cuts, simulation.grid.h
    Threads.@threads for number in eachindex(porosity.faces)
        @inbounds begin
            zone_number, position, d, share, beside = porosity.faces[number]
            cell = cuts.faces[d][position]
            damping = dt * side_damping(viscosity, cell, d, cuts.diffusion_scale[d][position], h) + dt * wall_viscosity(viscosity, cell, d) * cuts.friction[d][position] / h^2
            velocity = face_vector(result, beside)
            speed = norm3(face_vector(simulation.u, beside))
            slowed = resisted_velocity(porosity.zones[zone_number], simulation.nu, share * dt / (1 + damping), velocity, speed)
            porosity.speeds[number] = velocity[d] - slowed[d]
        end
    end
    for ((_, position, d), loss) in zip(porosity.faces, porosity.speeds)
        result[cuts.faces[d][position], d] -= loss
    end
    return result
end

# 음해 전진 (`march_velocity!`)의 식에 저항을 더한다. 다른 축의 속도에 걸리는 저항은 앞 단계 값으로 세므로, 그 크기를 대각 성분에 더해 흔들리지 않게 한다.
add_porous_drag!(march, porosity::Nothing, simulation) = march
function add_porous_drag!(march::ImplicitMarch, porosity::InternalPorosity, simulation)
    for (zone_number, position, d, share, beside) in porosity.faces
        zone = porosity.zones[zone_number]
        velocity = face_vector(simulation.u, beside)
        rates = resistance_rates(zone, simulation.nu, norm3(velocity))
        system = march.velocity[d]
        for a in 1:3
            axis = zone.axes[a]
            system.force[position] -= share * rates[a] * axis[d] * dot3(velocity, axis)
            system.diagonal[position] += share * rates[a] * abs(axis[d]) * sum(abs, axis)
        end
    end
    return march
end

face_vector(u, beside) = ntuple(e -> isempty(beside[e]) ? 0.0 : sum(face -> u[face, e], beside[e]) / length(beside[e]), 3)

# 격자에 비스듬한 구역에서 센 방향의 저항을 이 배수까지만 쓴다. 속도 성분이 서로 다른 면에 있어서, 흐름을 한 방향으로 완전히 묶으면
# 어긋난 속도 (칸 크기에 비례)가 저항만큼 큰 가짜 압력이 된다. 가로 흐름은 이 배수에서도 약 2 %까지만 생긴다.
const LARGEST_RESISTANCE_RATIO = 50.0

is_aligned(zone::TiltedPorousZone) = all(axis -> maximum(abs, axis) > 1 - 1e-6, zone.axes)

"""
    resistance_rates(zone, nu, speed) -> NTuple{3, Float64}

구역의 축마다의 저항 (1/s). 비스듬한 구역에서는 가장 약한 저항과 흐름이 구역을 지나는 빠르기 (|u| / 가장 짧은 변)의 합에 `LARGEST_RESISTANCE_RATIO`를 곱한 값을 넘지 않는다.
"""
function resistance_rates(zone::TiltedPorousZone, nu::Float64, speed::Real)
    rates = ntuple(a -> nu * zone.darcy[a] + zone.forchheimer[a] * speed / 2, 3)
    if is_aligned(zone)
        return rates
    end
    limit = LARGEST_RESISTANCE_RATIO * (minimum(rates) + speed / minimum(zone.upper .- zone.lower))
    return min.(rates, limit)
end

function resisted_velocity(zone::TiltedPorousZone, nu::Float64, dt::Real, velocity, speed::Real)
    rates = resistance_rates(zone, nu, speed)
    slowed = (0.0, 0.0, 0.0)
    for a in 1:3
        slowed = add3(slowed, scale3(zone.axes[a], dot3(velocity, zone.axes[a]) / (1 + dt * rates[a])))
    end
    return slowed
end

const INTERNAL_POROUS_KEYS = ["name", "origin", "direction", "side", "lower", "upper", "darcy", "forchheimer"]

"""
    tilted_porous_zones(params) -> Vector{TiltedPorousZone}

내부 유동의 `[[porous]]` 표들. `lower`와 `upper`는 `origin`, `direction`, `side`로 정한 구역의 좌표다. 적지 않으면 전체 좌표와 같다.
"""
function tilted_porous_zones(params::AbstractDict)
    return TiltedPorousZone[tilted_porous_zone(entry, String(get(entry, "name", "porous_$(number)"))) for (number, entry) in enumerate(get(params, "porous", Any[]))]
end

function tilted_porous_zone(entry::AbstractDict, name::String)
    check_known_keys(entry, INTERNAL_POROUS_KEYS, "porous $(name)")
    if !haskey(entry, "lower") || !haskey(entry, "upper")
        throw(ArgumentError("porous $(name) needs lower and upper corners"))
    elseif !haskey(entry, "darcy") && !haskey(entry, "forchheimer")
        throw(ArgumentError("porous $(name) needs darcy (1/m^2) or forchheimer (1/m)"))
    end
    return TiltedPorousZone(entry["lower"], entry["upper"], get(entry, "darcy", zeros(3)), get(entry, "forchheimer", zeros(3));
                            origin=get(entry, "origin", zeros(3)), direction=get(entry, "direction", [1.0, 0.0, 0.0]), side=get(entry, "side", [0.0, 1.0, 0.0]))
end
