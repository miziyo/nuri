# 한 상자 안에 놓인 여러 구역 (유체와 고체)의 흐름과 열전달. 구역의 경계는 균일 격자의 칸 면에 놓인다.
#   유체: ∂u/∂t + u·∇u = (1/ρ) (−∇p + μ ∇²u) + (1 − ρ_ref/ρ) g,   ∇·u = S
#   온도: ρ c (∂T/∂t + u·∇T) = ∇·(k ∇T)   (고체에서는 u = 0)
# 밀도가 일정한 유체는 S = 0이다. 이상 기체는 압력의 흔들림을 무시하고 (낮은 Mach 수) ρ = P M / (R T)로 두므로 S = ∇·(k ∇T) / (ρ c T)이다.
# Boussinesq 근사와 달리 온도 차이가 커도 된다. 점성 응력에서 (μ/3) ∇S는 작아서 뺀다.

const GAS_CONSTANT = 8.31446261815324   # J/(mol K)

"""
    ZoneMaterial(name; density=0, gas_mass=0, pressure=101325, conductivity, specific_heat, viscosity=0)

구역 하나의 물성. `viscosity` (점성 계수 μ, Pa s)가 0이면 고체다.
`gas_mass` (몰 질량, kg/mol)를 주면 이상 기체 ρ = P M / (R T)이고, 아니면 밀도는 `density` (kg/m³)로 일정하다.
`conductivity` k (W/(m K)), `specific_heat` c (J/(kg K), 기체는 정압 비열).
"""
struct ZoneMaterial
    name::String
    density::Float64
    gas_factor::Float64
    conductivity::Float64
    specific_heat::Float64
    viscosity::Float64
end

function ZoneMaterial(name; density::Real=0.0, gas_mass::Real=0.0, pressure::Real=101325.0, conductivity::Real, specific_heat::Real, viscosity::Real=0.0)
    if (density > 0) == (gas_mass > 0)
        throw(ArgumentError("zone $(repr(name)): give either a positive density or a positive gas_mass"))
    end
    if gas_mass > 0 && viscosity <= 0
        throw(ArgumentError("zone $(repr(name)): an ideal gas is a fluid and needs a positive viscosity"))
    end
    if conductivity <= 0 || specific_heat <= 0 || viscosity < 0 || pressure <= 0
        throw(ArgumentError("zone $(repr(name)): conductivity, specific_heat and pressure must be positive and viscosity must not be negative"))
    end
    return ZoneMaterial(String(name), density, gas_mass * pressure / GAS_CONSTANT, conductivity, specific_heat, viscosity)
end

is_fluid(material::ZoneMaterial) = material.viscosity > 0
density_at(material::ZoneMaterial, temperature) = material.gas_factor > 0 ? material.gas_factor / temperature : material.density

"""
    ZoneSide(axis, side, kind; zone=0, value=0.0, temperature=NaN)

상자 면에서 구역 하나 (`zone` 번호, 0이면 모든 구역)가 닿은 부분의 조건.

- `:inflow`: 안쪽으로 `value` (m/s)로 들어온다. 들어오는 온도는 `temperature` (K)
- `:outflow`: 압력을 정한 열린 면. 거꾸로 들어오는 유체의 온도는 `temperature` (K)
- `:temperature`: 점착 벽, 온도 `value` (K)
- `:heat_flux`: 점착 벽, 들어오는 열 `value` (W/m²)
- `:slip`: 미끄럼 벽 (대칭면), 단열

아무 조건도 없는 면은 단열인 점착 벽이다.
"""
struct ZoneSide
    axis::Int
    side::Symbol
    kind::Symbol
    zone::Int
    value::Float64
    temperature::Float64
end

function ZoneSide(axis::Integer, side::Symbol, kind::Symbol; zone::Integer=0, value::Real=0.0, temperature::Real=NaN)
    if kind ∉ (:inflow, :outflow, :temperature, :heat_flux, :slip)
        throw(ArgumentError("unknown zone side kind $(repr(kind)); available: :inflow, :outflow, :temperature, :heat_flux, :slip"))
    end
    if kind in (:inflow, :outflow) && isnan(temperature)
        throw(ArgumentError("a zone side of kind $(repr(kind)) needs the temperature of the entering fluid"))
    end
    if kind == :inflow && value <= 0
        throw(ArgumentError("the inflow speed must be positive, got $(value)"))
    end
    return ZoneSide(axis, side, kind, zone, value, temperature)
end

"""
    ZoneFlow

여러 구역의 흐름과 온도의 상태.

- `zone`: 칸마다의 구역 번호 (유령 칸은 0), `materials`: 구역의 물성
- `open_faces`: 유체가 지나는 면 (같은 유체 구역의 두 칸 사이, 열린 바깥 면)
- `reach`: 속도 면에서 옆 면까지의 관계. 1: 옆 면의 속도를 쓴다, 2: 반 칸 거리의 멈춘 벽, 0: 기울기 0
- `conductance`: 면마다 단위 넓이의 열전도 k/거리 (W/(m² K)), 바깥 면에서는 `outer_temperature`와의 사이
- `outer_flux`: 바깥 면으로 들어오는 열 (W/m²)
- `solid_conduction`: 고체의 전도를 암시적으로 푸는 데 쓰는 값 (`SolidConduction`)
- `u` (m/s), `temperature` (K), `pressure` (Pa, 구역의 기준 밀도로 잰 정수압을 뺀 값)
"""
mutable struct ZoneFlow
    grid::StaggeredGrid
    materials::Vector{ZoneMaterial}
    zone::Array{Int, 3}
    open_faces::Array{Bool, 4}
    reach::Array{Int8, 6}
    conductance::Array{Float64, 4}
    outer_temperature::Array{Float64, 4}
    outer_flux::Array{Float64, 4}
    outflow_faces::Vector{Tuple{CartesianIndex{3}, Int, Int}}
    gravity::NTuple{3, Float64}
    reference_density::Vector{Float64}
    u::Array{Float64, 4}
    u_start::Array{Float64, 4}
    u_rate::Array{Float64, 4}
    temperature::Array{Float64, 3}
    temperature_start::Array{Float64, 3}
    temperature_rate::Array{Float64, 3}
    conduction::Array{Float64, 3}
    pressure::Array{Float64, 3}
    solid_conduction::SolidConduction
    source::Array{Float64, 3}
    coefficient::Array{Float64, 4}
    poisson::MultigridPoisson
    poisson_tolerance::Float64
    cfl::Float64
    time::Float64
    steps::Int
    last_dt::Float64
    last_poisson_iterations::Int
end

"""
    ZoneFlow(grid, zone_at, materials; sides=ZoneSide[], contacts=Dict(), gravity=(0, 0, -9.81),
               initial_temperature, initial_velocity=nothing, cfl=0.7, poisson_tolerance=nothing)

`zone_at(x)`는 점 x의 구역 번호 (1부터)를 돌려준다. 칸 중심에서 읽는다.
`contacts[(a, b)]` (a < b)는 구역 a와 b 사이의 접촉 열저항 (m² K/W)이다. `initial_velocity(zone)`은 유체 구역의 처음 속도다.
"""
function ZoneFlow(grid::StaggeredGrid, zone_at, materials::Vector{ZoneMaterial}; sides=ZoneSide[], contacts=Dict{Tuple{Int, Int}, Float64}(),
                    gravity=(0.0, 0.0, -STANDARD_GRAVITY), initial_temperature, initial_velocity=nothing, cfl::Real=0.7, poisson_tolerance=nothing)
    size3 = array_size(grid)
    zone = zeros(Int, size3)
    for cell in interior_cells(grid)
        number = zone_at(cell_center(grid, cell))
        if number ∉ eachindex(materials)
            throw(ArgumentError("no zone covers the point $(cell_center(grid, cell))"))
        end
        zone[cell] = number
    end
    for number in eachindex(materials)
        if number ∉ zone
            throw(ArgumentError("zone $(repr(materials[number].name)) covers no cell; use smaller cells or check its boxes"))
        end
    end
    temperature = fill(NaN, size3)
    for cell in interior_cells(grid)
        temperature[cell] = initial_temperature isa Real ? initial_temperature : initial_temperature(cell_center(grid, cell))
    end
    reference_density = [density_at(material, first_temperature(zone, temperature, number)) for (number, material) in enumerate(materials)]
    open_faces = fill(false, (size3..., 3))
    u = vector_field(grid)
    for cell in interior_cells(grid), d in 1:3
        below = cell - unit_offset(d)
        if zone[below] == zone[cell] && is_fluid(materials[zone[cell]])
            open_faces[cell, d] = true
            if initial_velocity !== nothing
                u[cell, d] = initial_velocity(zone[cell])[d]
            end
        end
    end
    conductance, outer_temperature, outer_flux = vector_field(grid), vector_field(grid), vector_field(grid)
    for cell in interior_cells(grid), d in 1:3
        below = cell - unit_offset(d)
        if zone[below] > 0
            first, second = materials[zone[below]], materials[zone[cell]]
            contact = get(contacts, minmax(zone[below], zone[cell]), 0.0)
            conductance[cell, d] = 1 / (grid.h / (2 * first.conductivity) + contact + grid.h / (2 * second.conductivity))
        end
    end
    slip, outflow_faces, speed = Set{Tuple{CartesianIndex{3}, Int, Int}}(), Tuple{CartesianIndex{3}, Int, Int}[], 0.0
    pressure_sides = Tuple{Int, Symbol}[]
    for condition in sides
        covered = 0
        for (inner, face) in side_faces(grid, condition.axis, condition.side)
            if condition.zone != 0 && zone[inner] != condition.zone
                continue
            end
            covered += 1
            material, d = materials[zone[inner]], condition.axis
            inward = condition.side == :lower ? 1 : -1
            if condition.kind in (:inflow, :outflow) && !is_fluid(material)
                throw(ArgumentError("zone $(repr(material.name)) is a solid; it cannot have an $(condition.kind) side"))
            end
            if condition.kind == :heat_flux
                outer_flux[face, d] = condition.value
            elseif condition.kind == :slip
                push!(slip, (inner, d, -inward))
            elseif condition.kind == :outflow
                open_faces[face, d] = true
                outer_temperature[face, d] = condition.temperature
                push!(outflow_faces, (face, d, inward))
                push!(slip, (inner, d, -inward))
                u[face, d] = initial_velocity === nothing ? 0.0 : initial_velocity(zone[inner])[d]
            else
                conductance[face, d] = 2 * material.conductivity / grid.h
                outer_temperature[face, d] = condition.kind == :inflow ? condition.temperature : condition.value
                if condition.kind == :inflow
                    u[face, d] = inward * condition.value
                    speed = max(speed, condition.value)
                end
            end
        end
        if covered == 0
            throw(ArgumentError("a zone side condition on axis $(condition.axis), $(condition.side) covers no cell"))
        end
        if condition.kind == :outflow
            push!(pressure_sides, (condition.axis, condition.side))
        end
    end
    coefficient = zeros((size3..., 3))
    anchors = closed_zone_anchors(grid, zone, materials, outflow_faces)
    poisson = MultigridPoisson(grid, Float64.(open_faces); fixed_pressure_sides=unique(pressure_sides), anchors=anchors)
    tolerance = poisson_tolerance === nothing ? 1e-5 * max(speed, 1e-3) : Float64(poisson_tolerance)
    flow = ZoneFlow(grid, materials, zone, open_faces, neighbour_reach(grid, zone, open_faces, slip), conductance, outer_temperature, outer_flux,
                      outflow_faces, Tuple(Float64.(gravity)), reference_density, u, similar(u), vector_field(grid),
                      temperature, similar(temperature), scalar_field(grid), scalar_field(grid), scalar_field(grid),
                      SolidConduction(grid, materials, zone, conductance), scalar_field(grid), coefficient,
                      poisson, tolerance, Float64(cfl), 0.0, 0, 0.0, 0)
    heat_rates!(flow)
    project_zones!(flow, 1.0)
    fill!(flow.pressure, 0.0)
    return flow
end

function first_temperature(zone, temperature, number)
    return temperature[findfirst(==(number), zone)]
end

# 상자 면 하나의 (안쪽 칸, 면의 번호) 목록.
function side_faces(grid::StaggeredGrid, axis::Integer, side::Symbol)
    inner_index = side == :lower ? 2 : grid.dims[axis] + 1
    face_index = side == :lower ? 2 : grid.dims[axis] + 2
    return [(cell, replace_index(cell, axis, face_index)) for cell in interior_cells(grid) if cell[axis] == inner_index]
end

# 열린 면이 없는 유체 구역은 압력의 높이가 정해지지 않으므로 칸 하나에 φ = 0을 묶는다.
function closed_zone_anchors(grid, zone, materials, outflow_faces)
    anchors = Pair{CartesianIndex{3}, Float64}[]
    for (number, material) in enumerate(materials)
        is_fluid(material) || continue
        opened = any(outflow_faces) do (face, d, inward)
            zone[inward == 1 ? face : face - unit_offset(d)] == number
        end
        opened && continue
        if material.gas_factor > 0
            throw(ArgumentError("the ideal gas zone $(repr(material.name)) needs an outflow side: a closed gas would change its pressure, which is not solved"))
        end
        push!(anchors, findfirst(==(number), zone) => 1.0)
    end
    return anchors
end

# 속도 면 (cell, d)에서 e 방향 양쪽 (1: 아래, 2: 위) 옆 면과의 관계. d = e이면 늘 1이다.
function neighbour_reach(grid, zone, open_faces, slip)
    reach = fill(Int8(1), (2, 3, 3, array_size(grid)...))
    for cell in interior_cells(grid), d in 1:3
        open_faces[cell, d] && zone[cell - unit_offset(d)] > 0 || continue
        for e in 1:3, (n, direction) in ((1, -1), (2, 1))
            e == d && continue
            offset = direction * unit_offset(e)
            own = zone[cell]
            first_side, second_side = zone[cell + offset - unit_offset(d)], zone[cell + offset]
            if first_side == own || second_side == own
                continue
            end
            free = (cell, e, direction) in slip || (cell - unit_offset(d), e, direction) in slip
            reach[n, e, d, cell] = free ? 0 : 2
        end
    end
    return reach
end

# van Leer 한계를 둔 면값: 위쪽 값 φ_U, 아래쪽 φ_D, 위쪽의 위쪽 φ_UU.
@inline function limited_value(upwind, downwind, far)
    ahead, behind = downwind - upwind, upwind - far
    return ahead * behind > 0 ? upwind + ahead * behind / (ahead + behind) : upwind
end

# 속도 면 (cell, d)의 e 방향 한쪽 (n = 1 아래, 2 위)을 지나는 운동량: (대류 a φ, 옆 값과의 차이 × 거리 계수, a).
@inline function side_momentum(flow::ZoneFlow, cell, d, e, n)
    u, reach = flow.u, flow.reach
    direction = n == 1 ? -1 : 1
    step = unit_offset(e)
    offset = direction * step
    # 이 쪽 면의 e 방향 속도: d 방향으로 이웃한 두 값의 평균
    edge = n == 1 ? cell : cell + step
    advecting = 0.5 * (u[edge, e] + u[edge - unit_offset(d), e])
    own = u[cell, d]
    relation = reach[n, e, d, cell]
    if relation == 0
        return (advecting * own, 0.0, advecting)
    elseif relation == 2
        return (0.0, -2 * own, advecting)
    end
    other = u[cell + offset, d]
    if advecting * direction > 0
        opposite = reach[3 - n, e, d, cell]
        far = opposite == 1 ? u[cell - offset, d] : (opposite == 2 ? -own : own)
        value = limited_value(own, other, far)
    elseif flow.open_faces[cell + offset, d] && in_box(flow.grid, cell + 2 * offset, d)
        beyond = reach[n, e, d, cell + offset]
        far = beyond == 1 ? u[cell + 2 * offset, d] : (beyond == 2 ? -other : other)
        value = limited_value(other, own, far)
    else
        value = other
    end
    return (advecting * value, other - own, advecting)
end

in_box(grid::StaggeredGrid, cell, d) = all(a -> 2 <= cell[a] <= grid.dims[a] + (a == d ? 2 : 1), 1:3)

"""
    velocity_rates!(flow) -> flow.u_rate

안쪽의 열린 면마다 ∂u_d/∂t = −u·∇u + (μ/ρ) ∇²u + (1 − ρ_ref/ρ) g (m/s²). 압력은 투영에서 넣는다.
"""
function velocity_rates!(flow::ZoneFlow)
    grid, h = flow.grid, flow.grid.h
    threaded_slabs(interior_cells(grid)) do cell
        @inbounds for d in 1:3
            below = cell - unit_offset(d)
            if !flow.open_faces[cell, d] || flow.zone[below] == 0
                flow.u_rate[cell, d] = 0.0
                continue
            end
            number = flow.zone[cell]
            material = flow.materials[number]
            density = 0.5 * (density_at(material, flow.temperature[cell]) + density_at(material, flow.temperature[below]))
            carried, spread, net = 0.0, 0.0, 0.0
            for e in 1:3
                low_flux, low_difference, low_speed = side_momentum(flow, cell, d, e, 1)
                high_flux, high_difference, high_speed = side_momentum(flow, cell, d, e, 2)
                carried += high_flux - low_flux
                spread += low_difference + high_difference
                net += high_speed - low_speed
            end
            flow.u_rate[cell, d] = (flow.u[cell, d] * net - carried) / h + material.viscosity / density * spread / h^2 +
                                   (1 - flow.reference_density[number] / density) * flow.gravity[d]
        end
    end
    return flow.u_rate
end

# 칸의 e 방향 한쪽 면을 지나는 (대류 a T, 들어오는 전도 W/m², 바깥쪽 속도 a).
@inline function side_heat(flow::ZoneFlow, cell, e, n)
    direction = n == 1 ? -1 : 1
    step = unit_offset(e)
    face = n == 1 ? cell : cell + step
    neighbour = cell + direction * step
    T = flow.temperature
    own, advecting = T[cell], flow.u[face, e]
    number = flow.zone[neighbour]
    if number == 0
        outer = flow.outer_temperature[face, e]
        conducted = flow.conductance[face, e] * (outer - own) + flow.outer_flux[face, e]
        value = advecting * direction > 0 ? own : outer
        return (advecting * value, conducted, advecting)
    end
    conducted = flow.conductance[face, e] * (T[neighbour] - own)
    if advecting == 0
        return (0.0, conducted, 0.0)
    end
    if advecting * direction > 0
        opposite = cell - direction * step
        value = flow.zone[opposite] == number ? limited_value(own, T[neighbour], T[opposite]) : own
    else
        beyond = neighbour + direction * step
        value = flow.zone[beyond] == number ? limited_value(T[neighbour], own, T[beyond]) : T[neighbour]
    end
    return (advecting * value, conducted, advecting)
end

"""
    heat_rates!(flow) -> flow.temperature_rate

칸마다 ∂T/∂t (K/s)와 전도만의 몫 `conduction` = ∇·(k ∇T)/(ρ c) (K/s)을 구한다.
"""
function heat_rates!(flow::ZoneFlow)
    h = flow.grid.h
    threaded_slabs(interior_cells(flow.grid)) do cell
        @inbounds begin
            material = flow.materials[flow.zone[cell]]
            temperature = flow.temperature[cell]
            carried, conducted, net = 0.0, 0.0, 0.0
            for e in 1:3
                low_flux, low_heat, low_speed = side_heat(flow, cell, e, 1)
                high_flux, high_heat, high_speed = side_heat(flow, cell, e, 2)
                carried += high_flux - low_flux
                conducted += low_heat + high_heat
                net += high_speed - low_speed
            end
            flow.conduction[cell] = conducted / (h * density_at(material, temperature) * material.specific_heat)
            flow.temperature_rate[cell] = flow.conduction[cell] + (temperature * net - carried) / h
        end
    end
    return flow.temperature_rate
end

"""
    project_zones!(flow, dt)

속도에서 (dt/ρ) ∇p를 빼서 ∇·u = S로 만든다. S는 이상 기체의 `conduction`/T이고 나머지에서는 0이다.
φ = dt p / ρ_ref (구역마다의 기준 밀도)를 푼다. 구역은 서로 막혀 있으므로 기준이 달라도 된다.
"""
function project_zones!(flow::ZoneFlow, dt::Real)
    grid, h, zone = flow.grid, flow.grid.h, flow.zone
    extrapolate_outflow!(flow)
    threaded_slabs(CartesianIndices(ntuple(a -> 2:(grid.dims[a] + 2), 3))) do cell
        for d in 1:3
            flow.coefficient[cell, d] = face_coefficient(flow, cell, d)
        end
    end
    update_coefficients!(flow.poisson, flow.coefficient)
    threaded_slabs(interior_cells(grid)) do cell
        number = zone[cell]
        material = flow.materials[number]
        flow.pressure[cell] *= dt / flow.reference_density[number]
        flow.source[cell] = 0.0
        if is_fluid(material)
            divergence = 0.0
            for d in 1:3
                divergence += flow.u[cell + unit_offset(d), d] - flow.u[cell, d]
            end
            expansion = material.gas_factor > 0 ? flow.conduction[cell] / flow.temperature[cell] : 0.0
            flow.source[cell] = h * divergence - h^2 * expansion
        end
    end
    iterations, _ = solve_poisson!(flow.poisson, flow.pressure, flow.source; tolerance=flow.poisson_tolerance * h)
    flow.last_poisson_iterations = iterations
    threaded_slabs(CartesianIndices(ntuple(a -> 2:(grid.dims[a] + 2), 3))) do cell
        for d in 1:3
            if flow.coefficient[cell, d] != 0
                flow.u[cell, d] -= flow.coefficient[cell, d] * (flow.pressure[cell] - flow.pressure[cell - unit_offset(d)]) / h
            end
        end
    end
    for cell in interior_cells(grid)
        flow.pressure[cell] *= flow.reference_density[zone[cell]] / dt
    end
    return flow
end

# 압력 방정식의 면 계수 ρ_ref/ρ. 열린 바깥 면은 압력 0까지가 반 칸이므로 두 배다 (`MultigridPoisson`).
function face_coefficient(flow::ZoneFlow, cell, d)
    flow.open_faces[cell, d] || return 0.0
    first, second = flow.zone[cell - unit_offset(d)], flow.zone[cell]
    number = max(first, second)
    material, reference = flow.materials[number], flow.reference_density[number]
    if first == 0 || second == 0
        inner = first == 0 ? cell : cell - unit_offset(d)
        return 2 * reference / density_at(material, flow.temperature[inner])
    end
    return 2 * reference / (density_at(material, flow.temperature[cell]) + density_at(material, flow.temperature[cell - unit_offset(d)]))
end

# 열린 면의 속도는 바로 안쪽 면의 값에서 시작한다 (기울기 0). 투영이 고친다.
function extrapolate_outflow!(flow::ZoneFlow)
    for (face, d, inward) in flow.outflow_faces
        flow.u[face, d] = flow.u[face + inward * unit_offset(d), d]
    end
    return flow
end

"""
    stable_time_step(flow::ZoneFlow) -> Float64

시간 간격 (s): `cfl` / max(Σ|u_d|/h + 전도와 점성의 변화율). 유체는 이 간격을 넘지 못한다.
유체가 함께 있으면 고체의 전도는 간격을 막지 않는다. 고체에 긴 간격은 암시적으로 풀기 때문이다 (`solve_conduction!`).
"""
function stable_time_step(flow::ZoneFlow)
    grid, h = flow.grid, flow.grid.h
    fastest = 0.0
    for cell in interior_cells(grid)
        material = flow.materials[flow.zone[cell]]
        is_fluid(material) || continue
        density = density_at(material, flow.temperature[cell])
        carried = 0.0
        for d in 1:3
            carried += max(abs(flow.u[cell, d]), abs(flow.u[cell + unit_offset(d), d]))
        end
        heat = exchange_rate(flow.conductance, cell, density * material.specific_heat * h)
        # 벽 옆 면은 반 칸 거리라 6보다 크다: 두 방향에 벽이 하나씩 있으면 8
        drag = 8 * material.viscosity / (density * h^2)
        fastest = max(fastest, carried / h + max(heat, drag))
    end
    solid = flow.solid_conduction
    explicit_step = flow.cfl / solid.fastest_rate
    if fastest == 0
        return explicit_step
    end
    return min(flow.cfl / fastest, explicit_step * solid.stretch)
end

"""
    step!(flow::ZoneFlow; dt=stable_time_step(flow)) -> flow

한 시간 간격 전진 (Heun 예측-보정, 단계마다 투영). 온도와 속도를 함께 전진한다.
간격이 고체의 명시적 한계보다 길면 고체의 전도를 암시적으로 푼다 (`solid_conduction.jl`).
"""
function step!(flow::ZoneFlow; dt::Real=stable_time_step(flow))
    flow.u_start .= flow.u
    flow.temperature_start .= flow.temperature
    solid = flow.solid_conduction
    is_implicit = dt * solid.fastest_rate > flow.cfl * (1 + 1e-9)
    if is_implicit
        prepare_conduction!(solid, flow, dt)
    end
    for stage in 1:2
        heat_rates!(flow)
        velocity_rates!(flow)
        if is_implicit
            solve_conduction!(solid, flow.temperature_rate, stage)
        end
        advance_fields!(flow, dt, stage)
        heat_rates!(flow)
        project_zones!(flow, stage == 1 ? dt : dt / 2)
    end
    solid.stretch = min(STRETCH_GROWTH * solid.stretch, LARGEST_STRETCH)
    flow.time += dt
    flow.steps += 1
    flow.last_dt = dt
    return flow
end

# 1단계: x* = x⁰ + dt r. 2단계: x = (x⁰ + x* + dt r*) / 2.
function advance_fields!(flow::ZoneFlow, dt::Real, stage::Integer)
    threaded_slabs(interior_cells(flow.grid)) do cell
        @inbounds begin
            temperature = flow.temperature[cell] + dt * flow.temperature_rate[cell]
            flow.temperature[cell] = stage == 1 ? temperature : 0.5 * (flow.temperature_start[cell] + temperature)
            for d in 1:3
                if flow.open_faces[cell, d]
                    speed = flow.u[cell, d] + dt * flow.u_rate[cell, d]
                    flow.u[cell, d] = stage == 1 ? speed : 0.5 * (flow.u_start[cell, d] + speed)
                end
            end
        end
    end
    return flow
end

"""
    zone_mean_temperature(flow, number) -> Float64

구역의 부피 평균 온도 (K).
"""
function zone_mean_temperature(flow::ZoneFlow, number::Integer)
    total, count = 0.0, 0
    for cell in interior_cells(flow.grid)
        if flow.zone[cell] == number
            total += flow.temperature[cell]
            count += 1
        end
    end
    return total / count
end

"""
    zone_heat_flow(flow, from, to) -> Float64

구역 `from`에서 `to`로 전도로 흐르는 열 (W). `to`가 0이면 상자 밖으로 나가는 전도와 준 열이다 (흐름이 나르는 열은 빼고).
"""
function zone_heat_flow(flow::ZoneFlow, from::Integer, to::Integer)
    total = 0.0
    for cell in interior_cells(flow.grid)
        flow.zone[cell] == from || continue
        for e in 1:3, (n, direction) in ((1, -1), (2, 1))
            if flow.zone[cell + direction * unit_offset(e)] == to
                total -= side_heat(flow, cell, e, n)[2]
            end
        end
    end
    return total * flow.grid.h^2
end
