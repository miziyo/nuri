# 재료가 다른 부품을 이은 열전도. 부품마다 자기 격자를 쓰고, 맞닿은 면에서 열이 넘어간다.
#
# 부품 a에서 b로 가는 단위 법선을 n, 온도의 차이를 [T] = T_a − T_b라 하면, 맞닿은 면에서
#   k_a ∂T_a/∂n = k_b ∂T_b/∂n = g,   [T] = −r g            (r: 접촉 열저항 m² K/W, 빈틈없이 붙었으면 0)
# 이다. 두 부품의 칸이 맞지 않아도 되도록 약하게 준다 (Juntunen과 Stenberg의 니체 방법):
#   S = h_a/k_a + h_b/k_b,   γ = S/β,   {k ∂v/∂n} = (h_a ∂v_a/∂n + h_b ∂v_b/∂n) / S,
#   a_면(T, v) = ∫ [ −γ/(r + γ) ({k ∂T/∂n} [v] + {k ∂v/∂n} [T]) + [T][v]/(r + γ) − r γ/(r + γ) {k ∂T/∂n} {k ∂v/∂n} ].
# r = 0이면 대칭 니체 방법이고, 정확해는 모든 r에서 이 식을 그대로 만족한다.

# 두 표면 사이의 틈이 칸의 이 비율보다 작으면 맞닿은 것으로 본다. 표면의 근사 오차는 두 표면의 거리를 더할 때 지워진다.
const TOUCHING_GAP_CELLS = 1e-3
# 겹친 깊이가 칸의 이 비율보다 크면 모형이 틀린 것으로 본다.
const LARGEST_OVERLAP_CELLS = 0.05

"""
    HeatAssembly(names, problems; resistances=Dict())

부품마다의 열전도 문제. `resistances[(a, b)]` (a < b)는 두 부품이 맞닿은 면의 열저항 r (m² K/W)이다. 적지 않은 쌍은 맞닿으면 빈틈없이 붙은 것 (r = 0)이고,
`Inf`이면 열이 넘어가지 않는다. 맞닿은 자리에는 부품의 경계 조건을 쓰지 않는다.
`condition_numbers`는 부품마다의 경계 조건이 전체 목록의 몇 번째인지다.
"""
struct HeatAssembly
    names::Vector{String}
    problems::Vector{HeatProblem3D}
    resistances::Dict{Tuple{Int, Int}, Float64}
    condition_numbers::Vector{Vector{Int}}
end

function HeatAssembly(names, problems; resistances=Dict{Tuple{Int, Int}, Float64}(), condition_numbers=nothing)
    if length(problems) < 2 || length(names) != length(problems)
        throw(ArgumentError("a heat assembly needs at least two parts, each with a name"))
    end
    if any(entry -> entry.second < 0 || entry.first[1] >= entry.first[2], resistances)
        throw(ArgumentError("contact resistances must be nonnegative and listed as (a, b) with a < b"))
    end
    if condition_numbers === nothing
        last_number = cumsum([length(problem.boundary_conditions) for problem in problems])
        condition_numbers = [collect((last - length(problem.boundary_conditions) + 1):last) for (last, problem) in zip(last_number, problems)]
    end
    return HeatAssembly(collect(String, names), collect(HeatProblem3D, problems), resistances, condition_numbers)
end

"""
    AssemblySpace

부품마다의 Q1 공간을 차례로 이은 공간. 절점 값과 자유 절점 값은 부품 순서대로 이어진다.
"""
struct AssemblySpace
    parts::Vector{Q1Space}
    # 부품 p의 절점은 first_nodes[p] + 1부터, 자유 절점은 first_free[p] + 1부터다.
    first_nodes::Vector{Int}
    first_free::Vector{Int}
end

function AssemblySpace(parts)
    before(counts) = [0; cumsum(counts)[1:(end - 1)]]
    return AssemblySpace(collect(Q1Space, parts), before(node_count.(parts)), before(free_count.(parts)))
end

free_count(space::AssemblySpace) = sum(free_count, space.parts)
node_count(space::AssemblySpace) = sum(node_count, space.parts)
element_count(space::AssemblySpace) = sum(element_count, space.parts)
part_nodes(space::AssemblySpace, part::Integer) = (space.first_nodes[part] + 1):(space.first_nodes[part] + node_count(space.parts[part]))
part_free(space::AssemblySpace, part::Integer) = (space.first_free[part] + 1):(space.first_free[part] + free_count(space.parts[part]))

expand_solution(space::AssemblySpace, free_values::AbstractVector) =
    reduce(vcat, [expand_solution(part, view(free_values, part_free(space, number))) for (number, part) in enumerate(space.parts)])

"""
    AssemblySpace(assembly, trees)

부품마다의 옥트리로 공간을 만든다. 표면의 적분 조각을 맞닿은 부품의 형상으로도 잘라, 맞닿은 넓이가 칸과 상관없이 정확하게 한다.
"""
function AssemblySpace(assembly::HeatAssembly, trees; subdivisions::Integer=1, aggregation_threshold::Real=0.25)
    shapes = [accelerate_shape(problem.shape) for problem in assembly.problems]
    return AssemblySpace(map(enumerate(zip(assembly.problems, trees))) do (number, (problem, tree))
        neighbors = Shape[touching_region(shapes[number], shape, touching_gap_m(problem.shape, assembly.problems[other].shape, tree))
                          for (other, shape) in enumerate(shapes) if other != number && are_near(shapes[number], shape, tree.root_size_m)]
        Q1Space(problem.shape, tree; subdivisions=subdivisions, aggregation_threshold=aggregation_threshold,
                surface_partitions=Shape[boundary_partitions(problem); neighbors])
    end)
end

# 이 거리 (m) 안이면 맞닿은 것으로 본다: 가장 작은 칸의 일부 + 두 표면의 근사 오차.
touching_gap_m(shape::Shape, other::Shape, tree::Octree) =
    TOUCHING_GAP_CELLS * minimum(key -> cell_size(tree, key), leaf_keys(tree)) + surface_tolerance_m(shape) + surface_tolerance_m(other)

function are_near(shape::Shape, other::Shape, reach_m::Real)
    box, other_box = bounding_box(shape), bounding_box(other)
    return all(axis -> box.lo[axis] <= other_box.hi[axis] + reach_m && other_box.lo[axis] <= box.hi[axis] + reach_m, 1:3)
end

"""
    PartLink

맞닿은 두 부품: 번호 `a` < `b`, 맞닿은 넓이 (m²), 열저항 (m² K/W).
"""
struct PartLink
    a::Int
    b::Int
    area_m2::Float64
    resistance_m2K_W::Float64
end

"""
    AssemblyOperator

조립품의 연산자. `parts`는 부품마다의 `HeatOperator` (맞닿은 자리의 조건 번호는 0), `stiffness`와 `mass`는 부품의 행렬을 이어 붙이고 맞닿은 면의 항을 더한 것이다.
"""
struct AssemblyOperator
    problem::HeatAssembly
    space::AssemblySpace
    stiffness::SparseMatrixCSC{Float64, Int}
    mass::SparseMatrixCSC{Float64, Int}
    parts::Vector{HeatOperator}
    links::Vector{PartLink}
end

with_stiffness(operator::AssemblyOperator, stiffness) =
    AssemblyOperator(operator.problem, operator.space, stiffness, operator.mass, operator.parts, operator.links)

# 부품 `part`의 표면 적분점마다 맞닿은 부품의 번호 (없으면 0).
function touching_part_numbers(assembly::HeatAssembly, space::AssemblySpace, part::Integer)
    own = space.parts[part]
    others = [number for number in eachindex(space.parts) if number != part && are_near(own.shape, space.parts[number].shape, own.tree.root_size_m)]
    gaps_m = Dict(number => touching_gap_m(assembly.problems[part].shape, assembly.problems[number].shape, own.tree) for number in others)
    found = [zeros(Int, length(quadrature.surface_points)) for quadrature in own.quadratures]
    Threads.@threads for element_number in 1:element_count(own)
        h, corner = own.element_sizes[element_number], own.element_corners[element_number]
        quadrature = own.quadratures[element_number]
        for (point_number, (xi, normal)) in enumerate(zip(quadrature.surface_points, quadrature.surface_normals))
            x = add3(corner, scale3(xi, h))
            for other in others
                shape = space.parts[other].shape
                distance = signed_distance(shape, x)
                if distance > 0.5 * h
                    continue
                end
                # 근사한 표면이 진짜 표면에서 안으로 들어간 만큼은 두 거리의 합에서 지워진다.
                gap = distance + signed_distance(own.shape, x)
                if gap < -LARGEST_OVERLAP_CELLS * h && signed_distance(shape, add3(x, scale3(normal, -0.1 * h))) < 0
                    throw(ArgumentError("parts $(repr(assembly.names[part])) and $(repr(assembly.names[other])) overlap near $(x) m"))
                end
                if abs(gap) <= gaps_m[other] && signed_distance(shape, add3(x, scale3(normal, 0.1 * h))) < distance
                    found[element_number][point_number] = other
                    break
                end
            end
        end
    end
    return found
end

"""
    assemble_operator(assembly, space; nitsche_penalty=DEFAULT_NITSCHE_PENALTY) -> AssemblyOperator

1. 부품마다 표면 적분점이 맞닿은 부품을 찾고, 그 자리의 경계 조건을 뺀다.
2. 부품마다 K와 M을 조립해 대각 자리에 놓는다.
3. 맞닿은 면의 항을 칸이 작은 쪽의 적분점에서 더한다.
"""
function assemble_operator(assembly::HeatAssembly, space::AssemblySpace; nitsche_penalty::Real=DEFAULT_NITSCHE_PENALTY)
    neighbors = [touching_part_numbers(assembly, space, part) for part in eachindex(space.parts)]
    operators = map(enumerate(zip(assembly.problems, space.parts))) do (part, (problem, own))
        conditions = surface_condition_numbers(problem, own)
        for (numbers, touching) in zip(conditions, neighbors[part])
            numbers[touching .!= 0] .= 0
        end
        assemble_operator(problem, own; nitsche_penalty=nitsche_penalty, surface_conditions=conditions)
    end
    entries = (Int[], Int[], Float64[])
    links = PartLink[]
    for a in eachindex(space.parts), b in (a + 1):length(space.parts)
        resistance = get(assembly.resistances, (a, b), 0.0)
        area_m2 = add_part_link!(entries, assembly, space, neighbors, a, b, resistance, nitsche_penalty)
        if area_m2 > 0
            push!(links, PartLink(a, b, area_m2, resistance))
        elseif haskey(assembly.resistances, (a, b))
            throw(ArgumentError("parts $(repr(assembly.names[a])) and $(repr(assembly.names[b])) do not touch"))
        end
    end
    total = node_count(space)
    constraint = blockdiag((part.constraint for part in space.parts)...)
    stiffness = blockdiag((operator.stiffness for operator in operators)...) + symmetrize(constraint' * sparse(entries..., total, total) * constraint)
    return AssemblyOperator(assembly, space, stiffness, blockdiag((operator.mass for operator in operators)...), operators, links)
end

# 부품 a와 b가 맞닿은 면의 항을 COO 목록에 더하고 맞닿은 넓이를 돌려준다. 열이 넘어가지 않는 면 (r = ∞)은 넓이만 잰다.
function add_part_link!(entries, assembly::HeatAssembly, space::AssemblySpace, neighbors, a, b, resistance, nitsche_penalty)
    near, far = minimum(space.parts[a].element_sizes) <= minimum(space.parts[b].element_sizes) ? (a, b) : (b, a)
    own, other = space.parts[near], space.parts[far]
    own_k, other_k = assembly.problems[near].conductivity_W_mK, assembly.problems[far].conductivity_W_mK
    area_m2 = 0.0
    for element_number in 1:element_count(own)
        if all(!=(far), neighbors[near][element_number])
            continue
        end
        quadrature = own.quadratures[element_number]
        h, corner = own.element_sizes[element_number], own.element_corners[element_number]
        # 마주 본 요소마다 행렬 (16×16) 하나에 모은다.
        matrices = Dict{Int, Matrix{Float64}}()
        for (point_number, number) in enumerate(neighbors[near][element_number])
            if number != far
                continue
            end
            weight = quadrature.surface_weights[point_number]
            area_m2 += weight
            if isinf(resistance)
                continue
            end
            xi, normal = quadrature.surface_points[point_number], quadrature.surface_normals[point_number]
            x = add3(corner, scale3(xi, h))
            other_element = nearby_element(other, add3(x, scale3(normal, 1e-6 * h)))
            if other_element == 0
                throw(ArgumentError("no cell of part $(repr(assembly.names[far])) at the touching point $(x) m; use a larger mesh.surface_level"))
            end
            other_h = other.element_sizes[other_element]
            other_xi = scale3(sub3(x, other.element_corners[other_element]), 1 / other_h)
            across = h / own_k + other_h / other_k
            slip = across / nitsche_penalty
            # [v]와 {k ∂v/∂n}의 계수. 앞의 8개는 가까운 쪽, 뒤의 8개는 먼 쪽 부품의 꼭짓점이다.
            jump = (q1_shape_values(xi)..., (-).(q1_shape_values(other_xi))...)
            flux = ((h / across * dot3(gradient, normal) for gradient in q1_shape_gradients(xi, h))...,
                    (other_h / across * dot3(gradient, normal) for gradient in q1_shape_gradients(other_xi, other_h))...)
            scale = weight / (resistance + slip)
            matrix = get!(() -> zeros(16, 16), matrices, other_element)
            for j in 1:16, i in 1:16
                matrix[i, j] += scale * (jump[i] * jump[j] - slip * (flux[j] * jump[i] + flux[i] * jump[j]) - resistance * slip * flux[i] * flux[j])
            end
        end
        for (other_element, matrix) in matrices
            nodes = [space.first_nodes[near] .+ own.element_nodes[:, element_number]; space.first_nodes[far] .+ other.element_nodes[:, other_element]]
            append!(entries[1], repeat(nodes, 16))
            append!(entries[2], repeat(nodes; inner=16))
            append!(entries[3], matrix)
        end
    end
    return area_m2
end

# ---- 부품마다의 일을 모두 이어 하는 함수 ----

assemble_load(operator::AssemblyOperator, t::Real) = reduce(vcat, [assemble_load(part, t) for part in operator.parts])
load_depends_on_time(assembly::HeatAssembly) = any(load_depends_on_time, assembly.problems)
initial_free_values(operator::AssemblyOperator) = reduce(vcat, initial_free_values.(operator.parts))
has_heat_capacity(assembly::HeatAssembly) = all(has_heat_capacity, assembly.problems)
problem_values(assembly::HeatAssembly) = reduce(vcat, problem_values.(assembly.problems))
given_temperatures(assembly::HeatAssembly) = reduce(vcat, given_temperatures.(assembly.problems))

function load_in_time(operator::AssemblyOperator)
    loads = load_in_time.(operator.parts)
    return t -> reduce(vcat, [load(t) for load in loads])
end

function radiation_terms(operator::AssemblyOperator)
    if !any(has_radiation, operator.problem.problems)
        return nothing
    end
    found = [radiation_points(own; part=part) for (part, own) in enumerate(operator.parts)]
    joined(name) = reduce(vcat, [getfield(terms, name) for (terms, _) in found])
    terms = RadiationTerms(blockdiag((terms.interpolation for (terms, _) in found)...), joined(:strengths_W_K4), joined(:ambient_K), joined(:places_m), RadiationCavity[])
    first_rows = cumsum([0; [length(terms.strengths_W_K4) for (terms, _) in found]])
    points = reduce(vcat, [[CavityPoint(point.row + first_rows[part], point.condition_number, point.condition, point.place, point.normal, point.area_m2, point.cell_m)
                            for point in own] for (part, (_, own)) in enumerate(found)])
    return with_cavities(terms, points, [problem.shape for problem in operator.problem.problems])
end

has_cavity(assembly::HeatAssembly) = any(has_cavity, assembly.problems)

# 부품마다의 정상 해. 조건마다의 열을 잴 때 쓴다.
part_solution(solution::HeatSolution{AssemblyOperator}, part::Integer) =
    HeatSolution(solution.operator.parts[part], solution.free_temperature_K[part_free(solution.operator.space, part)],
                 solution.temperature_K[part_nodes(solution.operator.space, part)], solution.linear_stats)

function boundary_heat(solution::HeatSolution{AssemblyOperator}, t::Real=0.0)
    numbers = solution.operator.problem.condition_numbers
    heat_W = zeros(maximum(own -> maximum(own; init=0), numbers))
    source_W = 0.0
    for part in eachindex(numbers)
        part_heat_W, part_source_W = heat_without_cavities(part_solution(solution, part), t)
        heat_W[numbers[part]] .+= part_heat_W
        source_W += part_source_W
    end
    for ((part, number), cavity_W) in cavity_heat(solution, t)
        heat_W[numbers[part][number]] += cavity_W
    end
    return heat_W, source_W
end

function temperature_extremes(space::AssemblySpace, temperature_K::AbstractVector)
    found = [temperature_extremes(part, view(temperature_K, part_nodes(space, number))) for (number, part) in enumerate(space.parts)]
    return (lowest=argmin(first, [entry.lowest for entry in found]), highest=argmax(first, [entry.highest for entry in found]))
end

# 점에서 가장 가까운 (점을 가장 깊이 담은) 부품부터 온도를 찾는다.
function surface_temperatures(space::AssemblySpace, temperatures_K, point)
    for number in sortperm([signed_distance(part.shape, point3(point)) for part in space.parts])
        found = surface_temperatures(space.parts[number], map(temperature_K -> view(temperature_K, part_nodes(space, number)), temperatures_K), point)
        if found !== nothing
            return found
        end
    end
    return nothing
end

function largest_difference(space::AssemblySpace, temperatures_K, coarse_space::AssemblySpace, coarse_K)
    own(values_K, at_space, number) = [value_K[part_nodes(at_space, number)] for value_K in values_K]
    found = [largest_difference(space.parts[number], own(temperatures_K, space, number), coarse_space.parts[number], own(coarse_K, coarse_space, number))
             for number in eachindex(space.parts)]
    return argmax(first, found)
end

"""
    link_heat(solution) -> Vector{Float64}

맞닿은 쌍 (`operator.links`)마다 부품 a에서 b로 가는 열 (W). 부품 b에서만 1인 함수 v로 면의 식을 시험한 값 −a_면(T, v)다.
이 식으로 세면 부품마다 들어오고 나가는 열의 합이 풀이 오차 안에서 0이다.
"""
function link_heat(solution::HeatSolution{AssemblyOperator})
    operator = solution.operator
    space, assembly = operator.space, operator.problem
    neighbors = [touching_part_numbers(assembly, space, part) for part in eachindex(space.parts)]
    nitsche_penalty = operator.parts[1].nitsche_penalty
    return map(operator.links) do link
        entries = (Int[], Int[], Float64[])
        add_part_link!(entries, assembly, space, neighbors, link.a, link.b, link.resistance_m2K_W, nitsche_penalty)
        nodes = part_nodes(space, link.b)
        return -sum((value * solution.temperature_K[column] for (row, column, value) in zip(entries...) if row in nodes); init=0.0)
    end
end
