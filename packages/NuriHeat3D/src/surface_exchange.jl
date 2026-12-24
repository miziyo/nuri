# 다른 계산 (예: 유체)과 표면의 조각에서 열과 온도를 주고받는다.
# 조각마다 넓이와 점의 목록이 있고, 점이 있는 요소의 모양 함수로 열을 넣고 온도를 읽는다. 모양 함수의 합이 1이므로 넣은 열은 그대로 물체에 들어간다.

"""
    SurfaceExchange(problem, space, pieces, areas_m2, coefficient_W_m2K)

표면의 조각 `pieces`에서 열을 주고받는 정상 열전도의 준비. 조각은 점 (m)의 목록이고, 열을 점마다 똑같이 나누고 온도를 점의
평균으로 읽는다. 점을 여러 개 쓰면 조각이 요소보다 클 때도 열이 고르게 들어간다. 조각마다 들어오는 열은 Q + h A (T_준 − T_조각)이다.
h는 `coefficient_W_m2K`이고, T_준과 Q는 풀 때마다 준다 (`solve_exchange`). 조각이 있는 표면에는 다른 경계 조건이 없어야 한다.
"""
struct SurfaceExchange{O <: HeatOperator}
    operator::O
    load::Vector{Float64}
    weights::SparseMatrixCSC{Float64, Int}      # 자유 절점 × 조각
    conductances_W_K::Vector{Float64}
    matrix::SparseMatrixCSC{Float64, Int}
    preconditioner::IncompleteCholesky
end

function SurfaceExchange(problem::HeatProblem3D, space::Q1Space, pieces::AbstractVector, areas_m2::AbstractVector, coefficient_W_m2K::Real)
    if length(pieces) != length(areas_m2) || isempty(pieces)
        throw(ArgumentError("surface exchange needs one area for each piece, got $(length(pieces)) pieces and $(length(areas_m2)) areas"))
    end
    if coefficient_W_m2K <= 0
        throw(ArgumentError("the exchange coefficient must be positive, got $(coefficient_W_m2K)"))
    end
    if has_radiation(problem)
        throw(ArgumentError("radiation is not supported together with surface exchange yet"))
    end
    operator = assemble_operator(problem, space)
    nodes, columns, values = Int[], Int[], Float64[]
    for (column, points) in enumerate(pieces)
        # 물체의 가장자리를 넘어간 점은 뺀다.
        places = [(point, element) for (point, element) in ((point, nearby_element(space, point)) for point in points) if element != 0]
        if isempty(places)
            throw(ArgumentError("the surface piece at $(first(points)) is not on the solid; use a smaller element size"))
        end
        for (point, element) in places
            xi = scale3(sub3(point3(point), space.element_corners[element]), 1 / space.element_sizes[element])
            append!(nodes, view(space.element_nodes, :, element))
            append!(columns, fill(column, 8))
            append!(values, q1_shape_values(xi) ./ length(places))
        end
    end
    weights = space.constraint' * sparse(nodes, columns, values, node_count(space), length(pieces))
    conductances = Float64[coefficient_W_m2K * area for area in areas_m2]
    matrix = symmetrize(operator.stiffness + weights * Diagonal(conductances) * weights')
    return SurfaceExchange(operator, assemble_load(operator, 0.0), weights, conductances, matrix, incomplete_cholesky(matrix))
end

# 점이 있는 활성 요소. 점이 요소 밖으로 조금 벗어났으면 (표면을 삼각형으로 근사했으므로) 가까운 요소를 찾는다. 없으면 0
function nearby_element(space::Q1Space, point)
    element = locate_element(space, point)
    finest_h = space.tree.root_size_m / 2^space.finest_level
    for reach in (1e-6, 0.05, 0.25)
        if element != 0
            return element
        end
        best = Inf
        for shift in Iterators.product((-1, 0, 1), (-1, 0, 1), (-1, 0, 1))
            other = locate_element(space, add3(point3(point), scale3(point3(shift), reach * finest_h)))
            if other != 0 && norm3(point3(shift)) < best
                element, best = other, norm3(point3(shift))
            end
        end
    end
    return element
end

"""
    solve_exchange(exchange, heat_W, given_temperatures_K; tolerance=1e-10) -> HeatSolution

조각마다 들어오는 열 Q (`heat_W`)와 T_준 (`given_temperatures_K`)으로 정상 온도를 푼다.
"""
function solve_exchange(exchange::SurfaceExchange, heat_W::AbstractVector, given_temperatures_K::AbstractVector; tolerance::Real=1e-10)
    load = exchange.load + exchange.weights * (heat_W .+ exchange.conductances_W_K .* given_temperatures_K)
    # 준 온도의 평균에서 벗어난 만큼만 푼다. 큰 절대 온도의 반올림이 작은 온도 차이를 가리지 않는다.
    start = fill(sum(given_temperatures_K) / length(given_temperatures_K), length(load))
    change, stats = solve_spd(exchange.matrix, load - exchange.matrix * start; preconditioner=exchange.preconditioner, tolerance=tolerance)
    free_temperature = start + change
    space = exchange.operator.space
    return HeatSolution(exchange.operator, free_temperature, expand_solution(space, free_temperature), stats)
end

"""
    exchange_temperatures(exchange, solution) -> Vector{Float64}

조각마다 물체의 온도 (K).
"""
exchange_temperatures(exchange::SurfaceExchange, solution::HeatSolution) = exchange.weights' * solution.free_temperature_K

"""
    boundary_heat(solution, t=0) -> (conditions_W, source_W)

시각 `t` (s)에 경계 조건마다 물체로 들어오는 열 (W)과 열원의 열 (W). 온도 경계의 열은 ∫ [k ∂T/∂n + (β k/h)(T_D − T)]이다.
이 식으로 세면 정상 해에서 모든 열의 합이 풀이 오차 안에서 0이다.
"""
function boundary_heat(solution::HeatSolution, t::Real=0.0)
    heat, source = heat_without_cavities(solution, t)
    for ((_, number), cavity_W) in cavity_heat(solution, t)
        heat[number] += cavity_W
    end
    return heat, source
end

function heat_without_cavities(solution::HeatSolution, t::Real)
    operator = solution.operator
    problem, space = operator.problem, operator.space
    heat = zeros(length(problem.boundary_conditions))
    source = 0.0
    for element_number in 1:element_count(space)
        h, corner = space.element_sizes[element_number], space.element_corners[element_number]
        quadrature = space.quadratures[element_number]
        nodal = element_values(space, solution.temperature_K, element_number)
        for (xi, weight) in zip(quadrature.volume_points, quadrature.volume_weights)
            source += weight * evaluate_data(problem.source_W_m3, add3(corner, scale3(xi, h)), t)
        end
        for (point_number, number) in enumerate(operator.surface_conditions[element_number])
            if number != 0
                xi = quadrature.surface_points[point_number]
                temperature = sum(q1_shape_values(xi) .* nodal)
                gradient = reduce(add3, scale3(slope, value) for (slope, value) in zip(q1_shape_gradients(xi, h), nodal))
                slope = dot3(gradient, quadrature.surface_normals[point_number])
                flux = inward_flux(problem.boundary_conditions[number], add3(corner, scale3(xi, h)), temperature, slope, h,
                                   problem.conductivity_W_mK, operator.nitsche_penalty, t)
                heat[number] += quadrature.surface_weights[point_number] * flux
            end
        end
    end
    return heat, source
end

# 조건 (부품, 번호)마다 공동 복사로 들어오는 열 (W)
function cavity_heat(solution::HeatSolution, t::Real)
    if !has_cavity(solution.operator.problem)
        return Dict{Tuple{Int, Int}, Float64}()
    end
    terms = solution.radiation === nothing ? radiation_terms(solution.operator) : solution.radiation
    return cavity_heat(terms, solution.free_temperature_K, t)
end

# 공동 복사는 다른 면의 온도에 따르므로 `cavity_heat`가 따로 센다.
inward_flux(condition::CavityRadiationBC, x, temperature, slope, h, k, penalty, t) = 0.0
inward_flux(condition::HeatFluxBC, x, temperature, slope, h, k, penalty, t) = evaluate_data(condition.flux_in_W_m2, x, t)
inward_flux(condition::ConvectionBC, x, temperature, slope, h, k, penalty, t) =
    evaluate_data(condition.coefficient_W_m2K, x, 0.0) * (evaluate_data(condition.ambient_K, x, t) - temperature)
inward_flux(condition::RadiationBC, x, temperature, slope, h, k, penalty, t) = radiation_flux(condition, evaluate_data(condition.ambient_K, x, t), temperature)
inward_flux(condition::TemperatureBC, x, temperature, slope, h, k, penalty, t) =
    k * slope + penalty * k / h * (evaluate_data(condition.temperature_K, x, t) - temperature)

"""
    write_heat_vtk(path, space, temperature_K) -> path

요소와 절점 온도를 VTK 파일 (legacy ASCII, 육면체 격자)로 쓴다. 형상 밖으로 나간 요소도 통째로 쓴다. `volume_fraction`은 형상 안의 부피 비율이다.
"""
function write_heat_vtk(path::AbstractString, space::Q1Space, temperature_K::AbstractVector)
    # VTK 육면체의 꼭짓점 순서
    order = [findfirst(vertex -> cube_vertex_offset(vertex) == offset, 1:8)
             for offset in ((0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1))]
    count = element_count(space)
    open(path, "w") do io
        println(io, "# vtk DataFile Version 3.0\nsolid temperature\nASCII\nDATASET UNSTRUCTURED_GRID")
        println(io, "POINTS $(node_count(space)) double")
        for position in space.node_positions
            println(io, join(position, " "))
        end
        println(io, "CELLS $(count) $(9 * count)")
        for element_number in 1:count
            println(io, "8 ", join((space.element_nodes[vertex, element_number] - 1 for vertex in order), " "))
        end
        println(io, "CELL_TYPES $(count)")
        foreach(_ -> println(io, "12"), 1:count)
        println(io, "POINT_DATA $(node_count(space))\nSCALARS temperature double 1\nLOOKUP_TABLE default")
        foreach(value -> println(io, value), temperature_K)
        println(io, "CELL_DATA $(count)\nSCALARS volume_fraction double 1\nLOOKUP_TABLE default")
        foreach(value -> println(io, value), space.volume_fractions)
    end
    return path
end
