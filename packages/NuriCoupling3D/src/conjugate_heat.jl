# 유체와 고체를 이은 정상 열전달. 유체 쪽 벽 조각마다 유체와 고체의 온도가 같고, 유체가 받는 열을 고체가 잃는다.
#
# 모르는 값은 벽 조각의 온도 λ다. 한 번의 계산 F(λ)는 두 단계다.
#   1. 벽 온도가 λ인 유체를 풀어 조각마다 유체가 받는 열 q A를 구한다.
#   2. 고체에 열 −q A + h A (λ − T_고체)를 넣고 풀어 조각의 고체 온도를 구한다.
# F(λ) = λ이면 h 항이 사라지고 두 조건이 모두 맞는다. h는 고체 풀이의 행렬을 양의 정부호로 만드는 값이며 답을 바꾸지 않는다.
# F는 1차식이므로 λ − F(λ) = 0을 GMRES로 푼다. 번갈아 풀기만 하면 고체의 열저항이 클 때 발산할 수 있다.

"""
    ConjugateHeatSolution

- `fluid`: 유체의 온도 (`NuriFlow3D.HeatSolution`). 고체와 닿는 벽의 조건은 `boundaries`의 마지막 (`interface`)이다.
- `solid`: 고체의 온도 (`NuriHeat3D.HeatSolution`).
- `interface_heat_W`: 고체에서 유체로 가는 열.
- `solid_heat_W`: 고체의 경계 조건마다 들어오는 열. `source_W`: 고체의 열원.
- `solid_balance_W`: 고체에 들어오는 열의 합 − 유체로 나가는 열. 0에 가까워야 한다.
- `temperature_gap_K`: 벽 조각에서 유체와 고체의 온도 차이의 최댓값.
- `iterations`: 유체와 고체를 푼 횟수.
"""
struct ConjugateHeatSolution{F <: NuriFlow3D.HeatSolution, S <: NuriHeat3D.HeatSolution}
    fluid::F
    solid::S
    interface_heat_W::Float64
    solid_heat_W::Vector{Float64}
    source_W::Float64
    solid_balance_W::Float64
    temperature_gap_K::Float64
    iterations::Int
end

"""
    touching_faces(simulation, shape) -> Vector{Int}

고체 `shape`의 표면에 닿는 유체 벽 면의 번호. 면의 일부만 닿으면 오류를 낸다.
"""
function touching_faces(simulation::NuriFlow3D.AbstractInternalFlow, shape::Shape)
    chosen = Int[]
    for number in simulation.region.wall_region.numbers
        touching, total = touching_area(simulation, shape, number)
        if touching > 0.99 * total
            push!(chosen, number)
        elseif touching > 0.01 * total
            throw(ArgumentError("only $(round(100 * touching / total; digits=1)) % of flow face $(number) touches the solid; " *
                                "split the face in CAD where the solid ends, or list the faces in [interface]"))
        end
    end
    if isempty(chosen)
        throw(ArgumentError("no wall of the fluid touches the solid; check the position and the unit of the two shapes"))
    end
    return chosen
end

# 유체 벽 면에서 고체 표면에 닿는 넓이와 전체 넓이 (m²)
function touching_area(simulation::NuriFlow3D.AbstractInternalFlow, shape::Shape, number::Integer)
    reach = 0.1 * NuriFlow3D.smallest_cell_size(simulation)
    touching, total = 0.0, 0.0
    for (moment, _, area) in NuriFlow3D.wall_pieces(simulation, [number])
        total += area
        if abs(signed_distance(shape, moment ./ area)) <= reach
            touching += area
        end
    end
    return touching, total
end

"""
    solve_conjugate_heat(simulation, boundaries, interface_faces, problem, space;
                         conductivity, specific_heat, port_temperatures, tolerance=1e-6, max_iterations=100) -> ConjugateHeatSolution

풀어 둔 정상 흐름 `simulation`과 고체 `problem` (`NuriHeat3D.HeatProblem3D`)의 온도를 함께 푼다.

- `boundaries`: 고체와 닿지 않는 유체 벽의 열 조건 (`NuriFlow3D.HeatBoundary` 목록).
- `interface_faces`: 고체와 닿는 유체 벽 면의 번호 (`touching_faces`). 고체 쪽에는 이 자리에 경계 조건을 주지 않는다.
- `space`: 고체의 격자 (`NuriHeat3D.Q1Space`).
- `conductivity`, `specific_heat`: 유체의 값. `port_temperatures`: 포트마다 들어오는 유체의 온도 (K).
- `tolerance`: 처음 어긋남에 대한 벽 온도의 상대 오차.
"""
function solve_conjugate_heat(simulation::NuriFlow3D.AbstractInternalFlow, boundaries::AbstractVector{NuriFlow3D.HeatBoundary},
                              interface_faces::AbstractVector{<:Integer}, problem::NuriHeat3D.HeatProblem3D, space::NuriHeat3D.Q1Space;
                              conductivity::Real, specific_heat::Real, port_temperatures, tolerance::Real=1e-6, max_iterations::Integer=100)
    walls = [boundaries; NuriFlow3D.HeatBoundary("interface", collect(Int, interface_faces), NuriFlow3D.FixedWallTemperature(0.0))]
    interface = length(walls)
    solver = NuriFlow3D.InternalHeatSolver(simulation, walls; conductivity=conductivity, specific_heat=specific_heat)
    patches = NuriFlow3D.wall_patches(solver, interface)
    points, areas = [patch.center for patch in patches], [patch.area_m2 for patch in patches]
    check_free_surface(problem, space, points)
    # 발달한 관 흐름의 열전달 계수쯤이면 GMRES가 빨리 끝난다. 난류에서는 벽 법칙의 열전달 계수를 쓴다.
    coefficient = NuriFlow3D.solves_turbulence(simulation) ? conductivity * sum(patch.area_m2 / patch.film_m for patch in patches) / sum(areas) :
                  4 * conductivity / simulation.reference_length
    exchange = NuriHeat3D.SurfaceExchange(problem, space, spread_points.(patches), areas, coefficient)

    count = 0
    function advance(wall_temperatures)
        count += 1
        fluid = NuriFlow3D.solve_internal_heat(solver, port_temperatures;
                                               conditions=Dict(interface => NuriFlow3D.WallTemperatureField(wall_temperatures)))
        heat = [sample.flux_W_m2 * sample.area_m2 for sample in fluid.wall if sample.boundary == interface]
        return fluid, NuriHeat3D.solve_exchange(exchange, -heat, wall_temperatures), heat
    end
    mismatch(wall_temperatures) = NuriHeat3D.exchange_temperatures(exchange, advance(wall_temperatures)[2]) - wall_temperatures

    first_guess = fill(Float64(first(value for value in port_temperatures if value !== nothing)), length(points))
    first_mismatch = mismatch(first_guess)
    apply!(result, change) = (result .= first_mismatch .- mismatch(first_guess .+ change))
    # 온도가 고르면 처음 어긋남이 반올림 오차뿐이라 상대 오차로는 멈출 수 없다.
    smallest = 1e-9 * max(1.0, maximum(abs, first_guess)) * sqrt(length(points))
    change, _, reached = NuriFlow3D.gmres(apply!, first_mismatch, nothing; tolerance=tolerance, absolute_tolerance=smallest, max_iterations=max_iterations)
    if !reached
        throw(ErrorException("the wall temperature did not converge in $(max_iterations) iterations"))
    end
    wall_temperatures = first_guess .+ change
    fluid, solid, heat = advance(wall_temperatures)
    conditions, source = NuriHeat3D.boundary_heat(solid)
    gap = maximum(abs, NuriHeat3D.exchange_temperatures(exchange, solid) - wall_temperatures)
    return ConjugateHeatSolution(fluid, solid, sum(heat), conditions, source, sum(conditions; init=0.0) + source - sum(heat), gap, count)
end

# 벽 조각을 같은 넓이의 정사각형으로 보고 2×2 가우스 점을 쓴다.
function spread_points(patch)
    reach = sqrt(patch.area_m2 / 12)
    first_axis, second_axis, _ = NuriFlow3D.plane_frame(patch.normal)
    return [patch.center .+ reach .* (a .* first_axis .+ b .* second_axis) for a in (-1, 1) for b in (-1, 1)]
end

# 유체와 닿는 고체 표면에 다른 경계 조건이 있으면 열을 두 번 센다.
function check_free_surface(problem::NuriHeat3D.HeatProblem3D, space::NuriHeat3D.Q1Space, points)
    h = minimum(space.element_sizes)
    covered = findfirst(point -> NuriHeat3D.boundary_condition_at(problem, point, h) !== nothing, points)
    if covered !== nothing
        throw(ArgumentError("a solid boundary condition covers the wall that touches the fluid at $(points[covered]); choose the solid faces with `faces`"))
    end
    return nothing
end
