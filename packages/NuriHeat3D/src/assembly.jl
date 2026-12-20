# 약형식의 행렬과 하중 벡터를 조립한다 (잘린 칸 위 Q1, 니체 온도 경계).
#
# 약형식: 모든 시험 함수 v에 대해
#   ∫_Ω ρc (∂T/∂t) v + a(T, v) = l(v)
#   a(T, v) = ∫_Ω k ∇T·∇v + ∫_{Γ_c} h_c T v
#             + ∫_{Γ_D} [ −k (∂T/∂n) v − k (∂v/∂n) T + (β k / h) T v ]
#   l(v)    = ∫_Ω f v + ∫_{Γ_q} q_in v + ∫_{Γ_c} h_c T_∞ v
#             + ∫_{Γ_D} [ −k (∂v/∂n) T_D + (β k / h) T_D v ]
# Γ_D 항은 대칭 니체 방법이다. 해가 T = T_D를 약하게 만족하고, 정확해에 대해 일관된다.

"""
    DEFAULT_NITSCHE_PENALTY

니체 벌칙 계수 β (무차원). 벌칙 항은 β k / h다. 작은 조각 칸은 합쳐져 있으므로 보통의 역부등식 상수로 충분하다.
"""
const DEFAULT_NITSCHE_PENALTY = 20.0

"""
    HeatOperator

조립한 연산자 (자유 절점 공간).

- `stiffness`: K (W/K). a(T, v)의 행렬.
- `mass`: M (J/K). ∫ ρc N_i N_j.
- `space`, `problem`, `nitsche_penalty`.
- `surface_conditions`: 요소마다 경계 적분점의 조건 번호 (`problem.boundary_conditions`의 번호, 0 = 단열).
"""
struct HeatOperator{P, S}
    problem::P
    space::S
    stiffness::SparseMatrixCSC{Float64, Int}
    mass::SparseMatrixCSC{Float64, Int}
    nitsche_penalty::Float64
    surface_conditions::Vector{Vector{Int}}
end

"""
    surface_condition_numbers(problem, space) -> Vector{Vector{Int}}

경계 적분점마다 적용할 조건 번호를 한 번만 찾아 둔다 (`boundary_condition_at`과 같은 규칙).
"""
function surface_condition_numbers(problem::HeatProblem3D, space::Q1Space)
    result = Vector{Vector{Int}}(undef, element_count(space))
    for element_number in 1:element_count(space)
        h = space.element_sizes[element_number]
        corner = space.element_corners[element_number]
        quadrature = space.quadratures[element_number]
        numbers = zeros(Int, length(quadrature.surface_points))
        for (point_number, xi) in enumerate(quadrature.surface_points)
            x = add3(corner, scale3(xi, h))
            for (condition_number, condition) in enumerate(problem.boundary_conditions)
                if selects(condition.selector, x, h)
                    numbers[point_number] = condition_number
                    break
                end
            end
        end
        result[element_number] = numbers
    end
    return result
end

# 요소 행렬 (8×8)을 전체 절점 COO 목록에 더한다.
function scatter_matrix!(rows, columns, values, nodes, element_matrix)
    for b in 1:8
        for a in 1:8
            push!(rows, nodes[a])
            push!(columns, nodes[b])
            push!(values, element_matrix[a, b])
        end
    end
    return nothing
end

"""
    assemble_operator(problem, space; nitsche_penalty=DEFAULT_NITSCHE_PENALTY) -> HeatOperator

K와 M을 조립한다. 대류 계수 h_c는 시각 0의 값을 쓴다 (시간에 따라 바뀌는 h_c는 지원하지 않는다).
전체 절점 행렬 K_all을 만든 뒤 K = Cᵀ K_all C로 자유 절점 공간에 옮긴다.
"""
function assemble_operator(problem::HeatProblem3D, space::Q1Space; nitsche_penalty::Real=DEFAULT_NITSCHE_PENALTY,
                           require_reference::Bool=false)
    if !isfinite(nitsche_penalty) || nitsche_penalty <= 0
        throw(ArgumentError("Nitsche penalty must be positive and finite"))
    end
    referenced = falses(element_count(space))
    k = problem.conductivity_W_mK
    rho_c = problem.density_heat_capacity_J_m3K
    stiffness_rows = Int[]
    stiffness_columns = Int[]
    stiffness_values = Float64[]
    mass_rows = Int[]
    mass_columns = Int[]
    mass_values = Float64[]
    element_stiffness = zeros(8, 8)
    element_mass = zeros(8, 8)
    surface_conditions = surface_condition_numbers(problem, space)
    for element_number in 1:element_count(space)
        fill!(element_stiffness, 0.0)
        fill!(element_mass, 0.0)
        h = space.element_sizes[element_number]
        corner = space.element_corners[element_number]
        quadrature = space.quadratures[element_number]
        # 부피 항: k ∇N_a·∇N_b, ρc N_a N_b
        for (xi, weight) in zip(quadrature.volume_points, quadrature.volume_weights)
            values = q1_shape_values(xi)
            gradients = q1_shape_gradients(xi, h)
            for b in 1:8
                for a in 1:8
                    element_stiffness[a, b] += weight * k * dot3(gradients[a], gradients[b])
                    element_mass[a, b] += weight * rho_c * values[a] * values[b]
                end
            end
        end
        # 경계 항: 대류 h_c N_a N_b, 니체 −k(∂N_b/∂n)N_a − k(∂N_a/∂n)N_b + (βk/h) N_a N_b
        numbers = surface_conditions[element_number]
        for (point_number, xi) in enumerate(quadrature.surface_points)
            if numbers[point_number] == 0
                continue
            end
            condition = problem.boundary_conditions[numbers[point_number]]
            x = add3(corner, scale3(xi, h))
            area = quadrature.surface_weights[point_number]
            contributes = add_boundary_matrix!(element_stiffness, condition, xi, x, h, area,
                                               quadrature.surface_normals[point_number], k, nitsche_penalty)
            if contributes && area > 0
                referenced[element_number] = true
            end
        end
        nodes = view(space.element_nodes, :, element_number)
        scatter_matrix!(stiffness_rows, stiffness_columns, stiffness_values, nodes, element_stiffness)
        if rho_c > 0
            scatter_matrix!(mass_rows, mass_columns, mass_values, nodes, element_mass)
        end
    end
    if require_reference
        check_steady_references(space, referenced)
    end
    total = node_count(space)
    constraint = space.constraint
    stiffness_all = sparse(stiffness_rows, stiffness_columns, stiffness_values, total, total)
    mass_all = sparse(mass_rows, mass_columns, mass_values, total, total)
    stiffness = symmetrize(constraint' * stiffness_all * constraint)
    mass = symmetrize(constraint' * mass_all * constraint)
    return HeatOperator(problem, space, stiffness, mass, Float64(nitsche_penalty), surface_conditions)
end

# 경계 조건별 요소 행렬 기여. 함수 경계 (dispatch)로 나눠 타입이 정해진 반복문이 되게 한다.
add_boundary_matrix!(element_matrix, condition::HeatFluxBC, xi, x, h, weight, normal, k, penalty_factor) = false

function add_boundary_matrix!(element_matrix, condition::ConvectionBC, xi, x, h, weight, normal, k, penalty_factor)
    coefficient = evaluate_data(condition.coefficient_W_m2K, x, 0.0)
    if !isfinite(coefficient) || coefficient < 0
        throw(ArgumentError("convection coefficient must be nonnegative and finite"))
    end
    values = q1_shape_values(xi)
    for b in 1:8
        for a in 1:8
            element_matrix[a, b] += weight * coefficient * values[a] * values[b]
        end
    end
    return coefficient > 0
end

function add_boundary_matrix!(element_matrix, condition::TemperatureBC, xi, x, h, weight, normal, k, penalty_factor)
    values = q1_shape_values(xi)
    gradients = q1_shape_gradients(xi, h)
    penalty = penalty_factor * k / h
    for b in 1:8
        normal_derivative_b = dot3(gradients[b], normal)
        for a in 1:8
            normal_derivative_a = dot3(gradients[a], normal)
            consistency = -k * normal_derivative_b * values[a]
            symmetry = -k * normal_derivative_a * values[b]
            element_matrix[a, b] += weight * (consistency + symmetry + penalty * values[a] * values[b])
        end
    end
    return true
end

# 같은 요소에 영향을 주는 자유 절점을 묶는다. 걸린 절점은 제약 행렬로 추적한다.
# 정상 문제에서 연결 성분마다 온도 또는 양의 대류 면이 하나 이상 있어야 상수 모드가 사라진다.
function check_steady_references(space, referenced)
    parents = collect(1:free_count(space))
    function root(node)
        while parents[node] != node
            parents[node] = parents[parents[node]]
            node = parents[node]
        end
        return node
    end
    masters = copy(transpose(space.constraint))
    anchors = Int[]
    for element in eachindex(referenced)
        representative = 0
        for node in view(space.element_nodes, :, element)
            for position in nzrange(masters, node)
                if iszero(masters.nzval[position])
                    continue
                end
                parent = root(masters.rowval[position])
                if representative == 0
                    representative = parent
                else
                    parents[parent] = representative
                end
            end
        end
        if referenced[element] && representative != 0
            push!(anchors, representative)
        end
    end
    anchored = Set(root(node) for node in anchors)
    if isempty(anchored) || any(node -> root(node) ∉ anchored, eachindex(parents))
        throw(ArgumentError("each connected thermal component needs a temperature or positive convection boundary for steady analysis"))
    end
    return nothing
end

# 반올림으로 생긴 비대칭을 없앤다: (A + Aᵀ) / 2.
symmetrize(matrix) = (matrix + transpose(matrix)) / 2

"""
    assemble_load(operator, t) -> Vector{Float64}

시각 t의 하중 벡터 l(N_i) (W, 자유 절점 공간). F = Cᵀ F_all.
"""
function assemble_load(operator::HeatOperator, t::Real)
    problem = operator.problem
    space = operator.space
    k = problem.conductivity_W_mK
    load_all = zeros(node_count(space))
    for element_number in 1:element_count(space)
        h = space.element_sizes[element_number]
        corner = space.element_corners[element_number]
        quadrature = space.quadratures[element_number]
        nodes = view(space.element_nodes, :, element_number)
        # 열원 ∫ f N_a
        add_source_load!(load_all, nodes, problem.source_W_m3, quadrature, corner, h, t)
        numbers = operator.surface_conditions[element_number]
        for (point_number, xi) in enumerate(quadrature.surface_points)
            if numbers[point_number] == 0
                continue
            end
            condition = problem.boundary_conditions[numbers[point_number]]
            x = add3(corner, scale3(xi, h))
            add_boundary_load!(load_all, nodes, condition, xi, x, t, h, quadrature.surface_weights[point_number],
                               quadrature.surface_normals[point_number], k, operator.nitsche_penalty)
        end
    end
    return Vector(space.constraint' * load_all)
end

# 열원 하중 ∫ f N_a. 열원이 0이면 건너뛴다.
function add_source_load!(load_all, nodes, source, quadrature, corner, h, t)
    if source isa Real && source == 0
        return nothing
    end
    for (xi, weight) in zip(quadrature.volume_points, quadrature.volume_weights)
        x = add3(corner, scale3(xi, h))
        value = evaluate_data(source, x, t)
        values = q1_shape_values(xi)
        for a in 1:8
            load_all[nodes[a]] += weight * value * values[a]
        end
    end
    return nothing
end

# 경계 조건별 하중 기여 l(N_a).
function add_boundary_load!(load_all, nodes, condition::HeatFluxBC, xi, x, t, h, weight, normal, k, penalty_factor)
    flux = evaluate_data(condition.flux_in_W_m2, x, t)
    values = q1_shape_values(xi)
    for a in 1:8
        load_all[nodes[a]] += weight * flux * values[a]
    end
    return nothing
end

function add_boundary_load!(load_all, nodes, condition::ConvectionBC, xi, x, t, h, weight, normal, k, penalty_factor)
    coefficient = evaluate_data(condition.coefficient_W_m2K, x, 0.0)
    ambient = evaluate_data(condition.ambient_K, x, t)
    values = q1_shape_values(xi)
    for a in 1:8
        load_all[nodes[a]] += weight * coefficient * ambient * values[a]
    end
    return nothing
end

function add_boundary_load!(load_all, nodes, condition::TemperatureBC, xi, x, t, h, weight, normal, k, penalty_factor)
    temperature = evaluate_data(condition.temperature_K, x, t)
    values = q1_shape_values(xi)
    gradients = q1_shape_gradients(xi, h)
    penalty = penalty_factor * k / h
    for a in 1:8
        normal_derivative = dot3(gradients[a], normal)
        load_all[nodes[a]] += weight * (-k * normal_derivative + penalty * values[a]) * temperature
    end
    return nothing
end

"""
    load_depends_on_time(problem) -> Bool

열원이나 경계 값 가운데 함수 (시간에 따라 바뀔 수 있음)가 있으면 참. 거짓이면 하중을 한 번만 조립한다.
"""
function load_depends_on_time(problem::HeatProblem3D)
    source_is_constant = problem.source_W_m3 isa Real
    if !source_is_constant
        return true
    end
    for condition in problem.boundary_conditions
        if condition isa TemperatureBC && !(condition.temperature_K isa Real)
            return true
        elseif condition isa HeatFluxBC && !(condition.flux_in_W_m2 isa Real)
            return true
        elseif condition isa ConvectionBC && !(condition.ambient_K isa Real)
            return true
        end
    end
    return false
end

"""
    expand_solution(space, free_values) -> Vector{Float64}

자유 절점 값에서 전체 절점 값 u_all = C u_free.
"""
expand_solution(space::Q1Space, free_values::AbstractVector) = space.constraint * free_values
