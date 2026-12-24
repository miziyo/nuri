# 주위로 나가는 복사열: k ∂T/∂n = −εσ (T⁴ − T_∞⁴) − h_c (T − T_∞).
#
# 복사는 온도의 4제곱이므로 뉴턴 방법으로 푼다. 지금 온도 T*에서
#   εσ T⁴ ≈ εσ (4 T*³ T − 3 T*⁴)
# 이므로 약형식에 ∫ 4εσ T*³ T v를, 하중에 ∫ εσ (3 T*⁴ + T_∞⁴) v를 더해 풀고, 푼 온도를 새 T*로 쓴다.
# 표면의 적분점 온도는 P T로 구한다 (P: 적분점 × 자유 절점의 모양 함수 값). 그러면 더하는 행렬은 Pᵀ diag(4εσ T*³ w) P다.

"""
    STEFAN_BOLTZMANN

슈테판·볼츠만 상수 σ (W/(m² K⁴)), CODATA 2018.
"""
const STEFAN_BOLTZMANN = 5.670374419e-8

# 뉴턴 반복은 표면 온도가 이 비율보다 적게 바뀌면 멈춘다.
const RADIATION_TOLERANCE = 1e-8
const LARGEST_RADIATION_ITERATIONS = 60

"""
    RadiationTerms

복사 경계의 적분점: P (`interpolation`), 점마다 넓이 × εσ (`strengths_W_K4`), 조건의 번호와 자리 (주위 온도를 읽는 데 쓴다).
"""
struct RadiationTerms
    interpolation::SparseMatrixCSC{Float64, Int}
    strengths_W_K4::Vector{Float64}
    condition_numbers::Vector{Int}
    places_m::Vector{NTuple{3, Float64}}
end

"""
    radiation_terms(operator) -> RadiationTerms 또는 nothing

문제에 복사 조건이 없으면 `nothing`이다.
"""
function radiation_terms(operator::HeatOperator)
    problem, space = operator.problem, operator.space
    if !any(condition -> condition isa RadiationBC, problem.boundary_conditions)
        return nothing
    end
    rows, columns, values = Int[], Int[], Float64[]
    strengths, numbers, places = Float64[], Int[], NTuple{3, Float64}[]
    for element_number in 1:element_count(space)
        quadrature = space.quadratures[element_number]
        h, corner = space.element_sizes[element_number], space.element_corners[element_number]
        for (point_number, number) in enumerate(operator.surface_conditions[element_number])
            if number == 0 || !(problem.boundary_conditions[number] isa RadiationBC)
                continue
            end
            xi = quadrature.surface_points[point_number]
            push!(strengths, quadrature.surface_weights[point_number] * problem.boundary_conditions[number].emissivity * STEFAN_BOLTZMANN)
            push!(numbers, number)
            push!(places, add3(corner, scale3(xi, h)))
            append!(rows, fill(length(strengths), 8))
            append!(columns, view(space.element_nodes, :, element_number))
            append!(values, q1_shape_values(xi))
        end
    end
    interpolation = sparse(rows, columns, values, length(strengths), node_count(space)) * space.constraint
    return RadiationTerms(interpolation, strengths, numbers, places)
end

"""
    solve_with_radiation(operator, terms, matrix, rhs, start, t; preconditioner=nothing, tolerance=1e-10)
        -> (온도, 마지막 행렬, LinearSolveStats)

A T + (복사로 나가는 열) = b를 자유 절점에서 푼다. `matrix`는 A, `start`는 처음 온도다. 마지막 행렬은 A + Pᵀ diag(4εσT³ w) P이므로
쌍대 해에 그대로 쓴다. `terms`가 `nothing`이면 A T = b를 한 번 푼다. `preconditioner`를 주면 반복마다 새로 만들지 않는다.
"""
function solve_with_radiation(operator::HeatOperator, terms::Union{Nothing, RadiationTerms}, matrix::SparseMatrixCSC{Float64, Int}, rhs::Vector{Float64},
                              start::Vector{Float64}, t::Real; preconditioner::Union{Nothing, IncompleteCholesky}=nothing, tolerance::Real=1e-10)
    prepared(total) = preconditioner === nothing ? incomplete_cholesky(total) : preconditioner
    if terms === nothing
        values, stats = solve_spd(matrix, rhs; preconditioner=prepared(matrix), x0=start, tolerance=tolerance)
        return values, matrix, stats
    end
    conditions = operator.problem.boundary_conditions
    ambient_K = [evaluate_data(conditions[number].ambient_K, place, t) for (number, place) in zip(terms.condition_numbers, terms.places_m)]
    to_nodes = transpose(terms.interpolation)
    values = start
    for iteration in 1:LARGEST_RADIATION_ITERATIONS
        # 반복 중에 0 K 아래로 내려간 온도는 0 K로 본다.
        surface_K = max.(terms.interpolation * values, 0.0)
        total = symmetrize(matrix + to_nodes * Diagonal(4 .* terms.strengths_W_K4 .* surface_K .^ 3) * terms.interpolation)
        load = rhs + to_nodes * (terms.strengths_W_K4 .* (3 .* surface_K .^ 4 .+ ambient_K .^ 4))
        next, stats = solve_spd(total, load; preconditioner=prepared(total), x0=values, tolerance=tolerance)
        change_K = maximum(abs, terms.interpolation * (next - values); init=0.0)
        values = next
        if change_K <= RADIATION_TOLERANCE * maximum(abs, values)
            return values, total, stats
        end
    end
    throw(ErrorException("radiation did not converge in $(LARGEST_RADIATION_ITERATIONS) iterations; check that temperatures are in kelvin"))
end

# 뉴턴 반복을 시작할 온도: 준 온도 가운데 가장 높은 값. 위에서 시작하면 온도가 한쪽으로만 내려가며 수렴한다.
function radiation_start(problem::HeatProblem3D)
    given = given_temperatures(problem)
    return isempty(given) ? 300.0 : max(maximum(given), 1.0)
end

"""
    with_linear_radiation(problem, space, temperature_K, step_m) -> HeatProblem3D

복사 조건을, 온도 `temperature_K` 근처에서 같은 열을 주는 대류 조건으로 바꾼 문제. 특징의 영향을 어림할 때 쓴다.
h = h_c + 4εσT³이고, 주위 온도는 들어오는 열이 같도록 정한다.
"""
function with_linear_radiation(problem::HeatProblem3D, space::Q1Space, temperature_K::AbstractVector, step_m::Real)
    function linear(condition)
        if !isa(condition, RadiationBC)
            return condition
        end
        function surface_K(x)
            field = evaluate_field_near(space, temperature_K, x, step_m)
            return field === nothing ? evaluate_data(condition.ambient_K, x, 0.0) : max(field[1], 0.0)
        end
        coefficient(value_K) = condition.coefficient_W_m2K + 4 * condition.emissivity * STEFAN_BOLTZMANN * value_K^3
        h_of(x, t) = coefficient(surface_K(x))
        function ambient_of(x, t)
            value_K = surface_K(x)
            h = coefficient(value_K)
            return h > 0 ? value_K + radiation_flux(condition, evaluate_data(condition.ambient_K, x, 0.0), value_K) / h : value_K
        end
        return ConvectionBC(condition.selector, h_of, ambient_of)
    end
    conditions = ThermalBoundaryCondition[linear(condition) for condition in problem.boundary_conditions]
    return HeatProblem3D(problem.shape, problem.conductivity_W_mK, problem.source_W_m3, conditions, problem.density_heat_capacity_J_m3K,
                         problem.initial_temperature_K)
end

# 표면이 T일 때 들어오는 열유속 εσ (T_∞⁴ − T⁴) + h_c (T_∞ − T) (W/m²)
radiation_flux(condition::RadiationBC, ambient_K::Real, value_K::Real) =
    condition.emissivity * STEFAN_BOLTZMANN * (ambient_K^4 - max(value_K, 0.0)^4) + condition.coefficient_W_m2K * (ambient_K - value_K)
