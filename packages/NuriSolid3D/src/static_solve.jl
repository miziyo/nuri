# 정적 평형 풀이: 선형 (한 번 풀기)과 큰 변형 (하중 증분 + 뉴턴 반복).

"""
    BoltTightening(axis, position_m, shortening_m)

볼트를 조여서 생긴 어긋남: x · `axis` > `position_m`인 쪽 전체가 축을 따라 −`shortening_m`만큼 옮겨진다 (`bolt.jl`).
"""
struct BoltTightening
    axis::Point3
    position_m::Float64
    shortening_m::Float64
end

"""
    SolidSolution

정적 해. `u`는 절점 변위 (m), `nonlinear`는 큰 변형 해석 여부,
`load_steps`와 `newton_iterations`는 큰 변형 풀이의 하중 증분 수와 전체 뉴턴 반복 수 (선형이면 1, 1).

볼트면 조인 자리마다 `tightenings`가 있고, `u`는 조인 길이가 들지 않은 탄성 변위다. 응력은 `u`로 재고, 눈에 보이는 변위는 `u`에 `tightening_motion`을 더한 것이다.
소성 해석이면 `history`에 단계마다의 변위가 있다 (`PlasticHistory`). 탄성이면 `nothing`이다.
"""
struct SolidSolution
    problem::SolidProblem
    u::Vector{Float64}
    nonlinear::Bool
    load_steps::Int
    newton_iterations::Int
    tightenings::Vector{BoltTightening}
    history::Any
end

SolidSolution(problem, u, nonlinear, load_steps, newton_iterations, tightenings=BoltTightening[]) =
    SolidSolution(problem, u, nonlinear, load_steps, newton_iterations, tightenings, nothing)

# 볼트를 조이면서 점 x의 재료가 통째로 옮겨진 만큼.
function tightening_motion(tightenings::Vector{BoltTightening}, x)
    motion = (0.0, 0.0, 0.0)
    for tightening in tightenings
        if dot3(x, tightening.axis) > tightening.position_m
            motion = motion .- tightening.shortening_m .* tightening.axis
        end
    end
    return motion
end

# 절점의 눈에 보이는 변위. 자른 면이 지나는 요소 안에서는 어긋남이 요소에 걸쳐 퍼져 보이므로 응력을 재는 데 쓰지 않는다.
function visible_displacements(solution::SolidSolution)
    if isempty(solution.tightenings)
        return solution.u
    end
    coordinates = node_coordinates(solution.problem.mesh)
    u = copy(solution.u)
    for node in 1:solution.problem.mesh.node_count
        u[(3 * node - 2):(3 * node)] .+= tightening_motion(solution.tightenings, (coordinates[node, 1], coordinates[node, 2], coordinates[node, 3]))
    end
    return u
end

"""
    solve_linear(problem; solver=MultifrontalLDLT()) -> (solution, factorization)

작은 변형 평형식 K₀ u = f_ext + f_pen을 푼다. 분해는 자동 판단 (`assess_geometric_nonlinearity`)에서 다시 쓴다.
"""
function solve_linear(problem::SolidProblem; solver::AbstractLinearSolver=MultifrontalLDLT())
    factorization, _ = assemble_and_factorize(solver, problem, zeros(dof_count(problem)), false)
    u = solve_factored(factorization, linear_load(problem))
    return SolidSolution(problem, u, false, 1, 1), factorization
end

"""
    solve_large_deformation(problem; solver=MultifrontalLDLT(), initial_steps=1, max_iterations=20,
                    residual_tolerance=1e-8, max_cuts=10) -> SolidSolution

큰 변형 (기하 비선형) 평형 r(u, λ) = f_int(u) − λ f_ext = 0을 λ = 0 → 1로 증분하며 푼다.
증분마다 뉴턴 반복 K_T(uᵏ) Δu = −r(uᵏ), uᵏ⁺¹ = uᵏ + Δu.

수렴: ‖r‖ ≤ tol (‖λ f_ext‖ + ‖f_pen‖). 반복이 `max_iterations`를 넘거나 발산하면
증분을 반으로 줄여 다시 푼다 (최대 `max_cuts`번). 4번 안에 수렴하면 다음 증분을 1.5배로 늘린다.
"""
function solve_large_deformation(problem::SolidProblem; solver::AbstractLinearSolver=MultifrontalLDLT(),
                         initial_steps::Integer=1, max_iterations::Integer=20,
                         residual_tolerance::Real=1e-8, max_cuts::Integer=10)
    free_map = free_dof_map(problem)
    u = zeros(dof_count(problem))
    load_factor = 0.0
    step_size = 1.0 / initial_steps
    load_steps = 0
    total_iterations = 0
    cuts = 0
    plan, matrix = nothing, nothing
    while load_factor < 1.0 - 1e-12
        target_factor = min(1.0, load_factor + step_size)
        trial = copy(u)
        reference_norm = target_factor * (norm(free_residual(problem, problem.external_force)) + norm(free_residual(problem, problem.thermal_force))) +
                         norm(free_residual(problem, problem.penalty_force))
        converged = false
        iterations = 0
        while iterations < max_iterations
            matrix, internal_force = assemble_reduced(problem, trial, true, free_map; load_factor=target_factor, old_matrix=matrix)
            residual = internal_force .- target_factor .* problem.external_force
            residual_norm = norm(free_residual(problem, residual))
            if !isfinite(residual_norm)
                break
            end
            if residual_norm <= residual_tolerance * max(reference_norm, eps())
                converged = true
                break
            end
            iterations += 1
            # 강성 행렬의 자리는 반복마다 같다.
            plan = plan === nothing ? elimination_plan(solver, matrix) : plan
            correction = solve_factored(factorize_reduced(solver, matrix, free_map, plan), -residual)
            trial .+= correction
        end
        total_iterations += iterations
        if converged
            u = trial
            load_factor = target_factor
            load_steps += 1
            if iterations <= 4
                step_size = min(1.0, 1.5 * step_size)
            end
        else
            cuts += 1
            if cuts > max_cuts
                throw(ErrorException("large deformation solve did not converge at load factor $(target_factor) after $(max_cuts) step cuts"))
            end
            step_size /= 2
        end
    end
    return SolidSolution(problem, u, true, load_steps, total_iterations)
end

"""
    nodal_displacements(solution) -> Matrix{Float64}

절점 변위 (node_count × 3, m).
"""
function nodal_displacements(solution::SolidSolution)
    return transpose(reshape(visible_displacements(solution), 3, :)) |> collect
end

"""
    max_displacement(solution) -> (magnitude_m, point)

형상 안에서 |u|가 가장 큰 값과 그 자리 (`largest_physical_displacement`).
"""
max_displacement(solution::SolidSolution) = largest_physical_displacement(solution.problem, solution.u; tightenings=solution.tightenings)

"""
    vector_amplitude(x, y, z)

벡터 a = (x, y, z)의 크기. 복소수면 흔들리는 벡터 Re(a e^{iθ})의 한 주기 최대 크기 √((|a|² + |a·a|) / 2)다.
"""
vector_amplitude(x::Real, y::Real, z::Real) = sqrt(x^2 + y^2 + z^2)
vector_amplitude(x::Complex, y::Complex, z::Complex) = sqrt((abs2(x) + abs2(y) + abs2(z) + abs(x^2 + y^2 + z^2)) / 2)

"""
    largest_physical_displacement(problem, u; tightenings=BoltTightening[]) -> (magnitude_m, point)

형상 안의 절점과 적분점에서 |u|가 가장 큰 값과 그 자리. `u`가 복소수면 한 주기에서 가장 큰 |Re(u e^{iθ})|를 본다 (`vector_amplitude`).
잘린 요소의 형상 밖 절점은 재료가 없는 곳까지 늘린 값이라 세지 않는다. 조인 볼트면 `tightenings`의 어긋남을 더해서 잰다.
"""
function largest_physical_displacement(problem::SolidProblem, u::AbstractVector; tightenings::Vector{BoltTightening}=BoltTightening[])
    mesh = problem.mesh
    coordinates = node_coordinates(mesh)
    best = 0.0
    best_point = (coordinates[1, 1], coordinates[1, 2], coordinates[1, 3])
    for node in 1:mesh.node_count
        point = (coordinates[node, 1], coordinates[node, 2], coordinates[node, 3])
        magnitude = vector_amplitude(((u[3 * node - 2], u[3 * node - 1], u[3 * node]) .+ tightening_motion(tightenings, point))...)
        # 큰 값만 형상 거리를 계산한다.
        if magnitude > best && signed_distance(mesh.shape, point) <= 1e-9 * mesh.element_size_m
            best, best_point = magnitude, point
        end
    end
    for (position, rule) in enumerate(problem.rules)
        element_displacement = element_displacement_matrix(u, problem.element_dofs[position])
        for point in eachindex(rule.weights_m3)
            if !rule.is_physical[point]
                continue
            end
            place = reference_to_physical(mesh, mesh.active_elements[position], rule.reference_points[point])
            moved = Tuple(transpose(element_displacement) * rule.shape_values[point]) .+ tightening_motion(tightenings, place)
            magnitude = vector_amplitude(moved...)
            if magnitude > best
                best, best_point = magnitude, place
            end
        end
    end
    return best, best_point
end

"""
    displacement_at(solution, point) -> Point3

점 x의 변위 u(x) = Σ_a N_a(ξ) u_a (m). 점을 담는 쓰이는 요소에서 계산한다.
"""
function displacement_at(solution::SolidSolution, point)
    mesh = solution.problem.mesh
    x = point3(point)
    # 격자 위쪽 끝의 점은 마지막 요소에 넣는다.
    inner = ntuple(axis -> clamp(x[axis], mesh.origin[axis], mesh.origin[axis] + (mesh.dims[axis] - 1e-9) * mesh.element_size_m), 3)
    element = element_containing(mesh, inner)
    position = findfirst(==(element), mesh.active_elements)
    # 요소 경계에 놓인 표면 점은 형상 쪽의 이웃 요소에서 계산한다.
    nudge_m = 1e-6 * smallest_element_size(mesh)
    for k in (-1, 1), j in (-1, 1), i in (-1, 1)
        if position !== nothing
            break
        end
        element = element_containing(mesh, ntuple(axis -> clamp(inner[axis] + (i, j, k)[axis] * nudge_m, mesh.origin[axis],
                                                                mesh.origin[axis] + (mesh.dims[axis] - 1e-9) * mesh.element_size_m), 3))
        position = findfirst(==(element), mesh.active_elements)
    end
    if position === nothing
        throw(ArgumentError("point $(x) is not in an element that overlaps the shape"))
    end
    reference = physical_to_reference(mesh, element, x)
    values = q2_values(reference)
    dofs = solution.problem.element_dofs[position]
    result = zeros(3)
    for a in 1:Q2_NODE_COUNT
        for i in 1:3
            result[i] += values[a] * solution.u[dofs[3 * (a - 1) + i]]
        end
    end
    return (result[1], result[2], result[3]) .+ tightening_motion(solution.tightenings, x)
end

"""
    cauchy_stress(material, H, nonlinear, thermal_pressure_pa=0) -> Matrix

변위 기울기 H에서 응력. 선형이면 σ = λ tr(ε) I + 2με, 큰 변형이면 σ = F S Fᵀ / det F (F = I + H).
온도가 변했으면 S에서 열 압력 p_T I를 뺀다.
"""
function cauchy_stress(material::LinearElastic, displacement_grad::AbstractMatrix, nonlinear::Bool, thermal_pressure_pa::Real=0.0)
    stress = second_piola_stress(material, strain_measure(displacement_grad, nonlinear), thermal_pressure_pa)
    if !nonlinear
        return stress
    end
    deformation_grad = Matrix{Float64}(I, 3, 3) + displacement_grad
    return deformation_grad * stress * transpose(deformation_grad) / det(deformation_grad)
end

"""
    max_von_mises(solution) -> Float64

형상 안의 최대 von Mises 응력 (Pa). 자리도 필요하면 `largest_von_mises`를 쓴다.
"""
max_von_mises(solution::SolidSolution) = largest_von_mises(solution)[1]

"""
    largest_von_mises(solution, exclusion=nothing) -> (stress_pa, point)

최대 von Mises 응력과 그 자리. 적분점과 함께 형상 표면의 점 (`surface_reference_points`)과 요소 절점에서 잰다.
구멍 가장자리처럼 응력이 표면에서 가장 큰 곳을 적분점만으로 재면 최대값이 작게 나온다.
고정한 면의 모서리나 오목한 모서리에서는 이론 응력이 무한대라서, 요소를 줄일수록 값이 커진다.
`exclusion` (`StressExclusion`)을 주면 그런 자리 둘레를 뺀 최대값이다.
"""
function largest_von_mises(solution::SolidSolution, exclusion::Union{Nothing, StressExclusion}=nothing)
    return argmax(first, element_stress_peaks(solution, exclusion))
end

# 표면 점은 이 비율 × (적분점 최대 응력)보다 큰 응력이 있을 수 있는 요소에서만 찾는다. 형상 거리 계산이 오래 걸리기 때문이다.
const SURFACE_SEARCH_FRACTION = 0.5

"""
    element_stress_peaks(solution, exclusion=nothing) -> Vector{Tuple{Float64, Point3}}

`mesh.active_elements` 순서로 요소마다 최대 von Mises 응력 (Pa)과 그 자리. 재는 점은 `largest_von_mises`와 같다.
재료가 조금만 든 요소의 점은 재료가 많은 이웃 요소의 변위를 늘여서 잰다 (`stress_source_elements`).
요소의 27 절점 (형상 밖도 포함) 응력이 모두 작으면 그 요소에서는 적분점만 본다.
`exclusion`을 주면 뺀 영역 밖의 점만 센다. 이때 나눌 요소가 될 수 없는 요소 (최대값의 `REFINED_STRESS_FRACTION`배보다 작음)는 0으로 둔다.
"""
function element_stress_peaks(solution::SolidSolution, exclusion::Union{Nothing, StressExclusion}=nothing)
    problem = solution.problem
    read_stress = stress_reader(solution)
    stress_at(position, gradients, reference) =
        von_mises_stress(read_stress(position, gradients, reference_to_physical(problem.mesh, problem.mesh.active_elements[position], reference))[1])
    return element_stress_peaks(problem, stress_at, exclusion)
end

# 재료가 이 비율보다 적은 요소의 변위 기울기는 믿지 않는다. 그 요소의 자유도는 대부분 약한 가상 영역이 정하기 때문이다.
const POOR_VOLUME_FRACTION = 0.1
# 형상에 닿기만 한 요소로 보는 비율. 응력을 재지 않는다.
const TOUCHING_VOLUME_FRACTION = 1e-6
is_touching(mesh::SolidMesh, element::Integer) = mesh.volume_fraction[element] < TOUCHING_VOLUME_FRACTION

"""
    stress_source_elements(mesh) -> Dict{Int, Vector{Int}}

재료가 `POOR_VOLUME_FRACTION`보다 적은 요소마다 응력을 대신 잴 이웃 요소들 (둘 다 `mesh.active_elements`의 위치).
이웃이 모두 재료가 적으면 넣지 않는다. 그때는 그 요소에서 그대로 잰다.
"""
function stress_source_elements(mesh::SolidMesh)
    position_of = Dict(element => position for (position, element) in enumerate(mesh.active_elements))
    sources = Dict{Int, Vector{Int}}()
    for (position, element) in enumerate(mesh.active_elements)
        if mesh.volume_fraction[element] >= POOR_VOLUME_FRACTION
            continue
        end
        # 이웃이 반만 한 요소여도 모두 찾도록 요소 둘레의 점 4³ − 2³개를 본다.
        offsets = (-1.25, -0.5, 0.5, 1.25)
        neighbors = Int[]
        for z in offsets, y in offsets, x in offsets
            neighbor = get(position_of, element_containing(mesh, reference_to_physical(mesh, element, (x, y, z))), 0)
            if neighbor > 0 && neighbor != position && mesh.volume_fraction[mesh.active_elements[neighbor]] >= POOR_VOLUME_FRACTION
                push!(neighbors, neighbor)
            end
        end
        if !isempty(neighbors)
            sources[position] = unique!(neighbors)
        end
    end
    return sources
end

# 점에서 가장 가까운 요소. 거리가 같으면 재료가 많은 요소를 고른다.
function nearest_source(mesh::SolidMesh, candidates, point::Point3)
    return argmin(candidates) do position
        element = mesh.active_elements[position]
        outside = maximum(value -> max(abs(value) - 1, 0.0), physical_to_reference(mesh, element, point)) * element_size(mesh, element)
        return (round(outside / smallest_element_size(mesh); digits=6), -mesh.volume_fraction[element])
    end
end

# 요소마다의 표면 점 (`surface_reference_points`). 아직 찾지 않은 요소는 `nothing`이다. 같은 격자에서 여러 번 볼 때 함께 쓴다.
const ElementSurfacePoints = Vector{Union{Nothing, Vector{NTuple{3, Float64}}}}
no_surface_points(mesh::SolidMesh) = ElementSurfacePoints(nothing, length(mesh.active_elements))

# `stress_at(요소 위치, 모양 함수 기울기, 기준 좌표)`가 돌려주는 응력 크기의 요소별 최대값.
# `surface_points`는 앞에서 찾은 표면 점이다. 새로 찾은 점을 여기에 넣는다. `smallest_fraction`: 뺀 영역이 있을 때, 최대값의 이 비율보다 작은 요소는 0으로 둔다.
function element_stress_peaks(problem::SolidProblem, stress_at, exclusion::Union{Nothing, StressExclusion};
                              surface_points::ElementSurfacePoints=no_surface_points(problem.mesh), smallest_fraction::Real=REFINED_STRESS_FRACTION)
    mesh = problem.mesh
    corners = [(x, y, z) for z in (-1.0, 0.0, 1.0) for y in (-1.0, 0.0, 1.0) for x in (-1.0, 0.0, 1.0)]
    sources = stress_source_elements(mesh)
    function reference_stress(position, element, reference)
        if haskey(sources, position)
            point = reference_to_physical(mesh, element, reference)
            position = nearest_source(mesh, sources[position], point)
            element = mesh.active_elements[position]
            reference = physical_to_reference(mesh, element, point)
        end
        return stress_at(position, q2_shape(reference[1], reference[2], reference[3], element_size(mesh, element))[2], reference)
    end
    rule_stress(position, point) = haskey(sources, position) ?
        reference_stress(position, mesh.active_elements[position], problem.rules[position].reference_points[point]) :
        stress_at(position, problem.rules[position].shape_gradients[point], problem.rules[position].reference_points[point])
    # 요소 절점에서의 모양 함수 기울기는 요소 크기로만 정해진다. 단계마다 한 번만 구한다.
    corner_gradients = [[q2_shape(corner..., mesh.element_size_m / 2^level)[2] for corner in corners] for level in 0:mesh.max_level]
    function corner_peak(position, element)
        if is_touching(mesh, element)
            return 0.0
        elseif haskey(sources, position)
            return maximum(reference -> reference_stress(position, element, reference), corners)
        end
        gradients = corner_gradients[mesh.elements[element].level + 1]
        return maximum(corner -> stress_at(position, gradients[corner], corners[corner]), eachindex(corners))
    end

    peaks = Vector{Tuple{Float64, Point3}}(undef, length(mesh.active_elements))
    Threads.@threads :greedy for position in eachindex(peaks)
        element = mesh.active_elements[position]
        rule = problem.rules[position]
        best = 0.0
        best_reference = (0.0, 0.0, 0.0)
        for point in eachindex(rule.weights_m3)
            value = rule.is_physical[point] && !is_touching(mesh, element) ? rule_stress(position, point) : 0.0
            if value > best
                best, best_reference = value, rule.reference_points[point]
            end
        end
        peaks[position] = (best, reference_to_physical(mesh, element, best_reference))
    end
    if exclusion !== nothing
        bounds = zeros(length(peaks))
        Threads.@threads :greedy for position in eachindex(peaks)
            bounds[position] = max(peaks[position][1], corner_peak(position, mesh.active_elements[position]))
        end
        return peaks_outside(problem, exclusion, bounds, rule_stress, reference_stress, surface_points, smallest_fraction)
    end
    threshold = SURFACE_SEARCH_FRACTION * maximum(first, peaks)
    Threads.@threads :greedy for position in eachindex(peaks)
        element = mesh.active_elements[position]
        if is_touching(mesh, element) || corner_peak(position, element) < threshold
            continue
        end
        for reference in find_surface_points!(surface_points, mesh, position)
            value = reference_stress(position, element, reference)
            if value > peaks[position][1]
                peaks[position] = (value, reference_to_physical(mesh, element, reference))
            end
        end
    end
    return peaks
end

function find_surface_points!(surface_points::ElementSurfacePoints, mesh, position)
    found = surface_points[position]
    if found === nothing
        found = surface_reference_points(mesh, mesh.active_elements[position])
        surface_points[position] = found
    end
    return found
end

# 뺀 영역 밖의 요소별 최대 응력. 뺀 영역 검사가 오래 걸리므로 응력이 큰 요소부터, 큰 점부터 본다.
function peaks_outside(problem, exclusion, bounds, rule_stress, reference_stress, surface_points, smallest_fraction)
    mesh = problem.mesh
    peaks = [(0.0, reference_to_physical(mesh, element, (0.0, 0.0, 0.0))) for element in mesh.active_elements]
    largest = 0.0
    order = sortperm(bounds; rev=true)
    # 표면 점 찾기가 가장 오래 걸리므로 다음 요소 몇 개를 스레드로 미리 찾는다. 스레드가 하나면 필요한 요소만 본다.
    batch_size = Threads.nthreads() == 1 ? 1 : 4 * Threads.nthreads()
    for (index, position) in enumerate(order)
        if bounds[position] < smallest_fraction * largest
            break
        end
        if (index - 1) % batch_size == 0
            Threads.@threads :greedy for next in order[index:min(index + batch_size - 1, length(order))]
                find_surface_points!(surface_points, mesh, next)
            end
        end
        element = mesh.active_elements[position]
        if is_touching(mesh, element)
            continue
        end
        rule = problem.rules[position]
        samples = [(rule_stress(position, point), rule.reference_points[point])
                   for point in eachindex(rule.weights_m3) if rule.is_physical[point]]
        for reference in surface_points[position]
            push!(samples, (reference_stress(position, element, reference), reference))
        end
        for (value, reference) in sort!(samples; by=first, rev=true)
            point = reference_to_physical(mesh, element, reference)
            if !is_excluded(exclusion, point)
                peaks[position] = (value, point)
                largest = max(largest, value)
                break
            end
        end
    end
    return peaks
end

# 표면 점을 찾는 선: 요소마다 축 방향으로 SURFACE_LINE_COUNT² 개, 선마다 구간 SURFACE_SEGMENT_COUNT 개
const SURFACE_LINE_COUNT = 5
const SURFACE_SEGMENT_COUNT = 4

"""
    surface_reference_points(mesh, element) -> Vector{NTuple{3, Float64}}

요소 안의 표면 점과 형상 안 절점의 기준 좌표. 표면 점은 좌표축에 나란한 선이 φ = 0을 지나는 자리다
(구간마다 할선법). 표면이 요소 면에 놓이면 절점이 표면 점이 된다.
"""
function surface_reference_points(mesh::SolidMesh, element::Integer)
    points = NTuple{3, Float64}[]
    is_cut = mesh.state[element] != :inside
    tolerance_m = 1e-6 * element_size(mesh, element)
    distance(reference) = signed_distance(mesh.shape, reference_to_physical(mesh, element, reference))
    for z in (-1.0, 0.0, 1.0), y in (-1.0, 0.0, 1.0), x in (-1.0, 0.0, 1.0)
        if !is_cut || distance((x, y, z)) <= tolerance_m && has_own_material(mesh, element, (x, y, z), distance, tolerance_m)
            push!(points, (x, y, z))
        end
    end
    if !is_cut
        return points
    end
    lines = range(-1.0, 1.0; length=SURFACE_LINE_COUNT)
    steps = range(-1.0, 1.0; length=SURFACE_SEGMENT_COUNT + 1)
    for axis in 1:3, second in lines, first in lines
        along(t) = axis == 1 ? (t, first, second) : (axis == 2 ? (first, t, second) : (first, second, t))
        lower_distance = distance(along(steps[1]))
        for index in 2:length(steps)
            upper_distance = distance(along(steps[index]))
            # 표면이 요소 면에 놓이면 거리가 반올림 오차만큼만 0에서 벗어난다. 지나는 자리가 아니다.
            is_crossing = (lower_distance < 0) != (upper_distance < 0) && max(abs(lower_distance), abs(upper_distance)) > tolerance_m
            if is_crossing
                root = surface_crossing(t -> distance(along(t)), steps[index - 1], steps[index], lower_distance, upper_distance, tolerance_m)
                # 선이 요소의 면 위를 지나면 자리도 그 면 위에 있다. 이때도 이 요소에 제 재료가 있어야 한다.
                if maximum(abs, along(root)) < 1 - 1e-6 || has_own_material(mesh, element, along(root), distance, tolerance_m)
                    push!(points, along(root))
                end
            end
            lower_distance = upper_distance
        end
    end
    return points
end

# 요소의 경계에 있는 표면 점의 재료가 이 요소 안에도 있는지. 이웃 요소의 재료가 이 요소의 면에 닿기만 하면 거짓이다.
# 그런 점에서는 이 요소의 변위가 아무 재료에도 맞춰지지 않아서 응력이 튄다 (볼트 머리 밑면이 요소 면에 놓일 때).
function has_own_material(mesh, element, reference, distance, tolerance_m)
    if distance(reference) < -tolerance_m
        return true
    end
    step = 1e-3
    point = reference_to_physical(mesh, element, reference)
    normal = surface_normal(mesh.shape, point, step * element_size(mesh, element))
    # 안쪽으로 조금 간 뒤 요소 밖으로 나간 만큼은 되돌린다.
    return distance(clamp.(reference .- step .* normal, -1 + step / 10, 1 - step / 10)) < 0
end

# 부호가 바뀌는 구간 [a, b]에서 φ = 0인 자리. 할선법에 이분법을 섞고 (Illinois), 형상 안쪽 끝을 돌려준다.
function surface_crossing(distance, a, b, distance_a, distance_b, tolerance_m)
    for _ in 1:40
        middle = (a * distance_b - b * distance_a) / (distance_b - distance_a)
        distance_middle = distance(middle)
        if abs(distance_middle) <= tolerance_m
            return middle
        end
        if (distance_middle < 0) == (distance_b < 0)
            distance_a /= 2
        else
            a, distance_a = b, distance_b
        end
        b, distance_b = middle, distance_middle
    end
    return b
end
