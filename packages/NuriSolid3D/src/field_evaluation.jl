# 해 벡터 (변위 또는 쌍대 해)를 임의의 점에서 계산한다: 값 u(x)와 기울기 ∇u(x).
# defeaturing 영향 추정이 특징 근처의 점에서 응력을 잴 때 쓴다.

"""
    FieldLocator(problem)

점 x를 담는 쓰이는 요소를 찾는 도구. 요소 번호 → `mesh.active_elements`의 위치 사전을 한 번 만든다.
"""
struct FieldLocator
    problem::SolidProblem
    position_of::Dict{Int, Int}
end

function FieldLocator(problem::SolidProblem)
    position_of = Dict{Int, Int}()
    for (position, element) in enumerate(problem.mesh.active_elements)
        position_of[element] = position
    end
    return FieldLocator(problem, position_of)
end

# 점이 들어 있는 요소 (축마다 바닥 번호)의 위치. 쓰이지 않는 요소면 0.
function locate_position(locator::FieldLocator, x)
    mesh = locator.problem.mesh
    h = mesh.element_size_m
    indices = ntuple(axis -> floor(Int, (x[axis] - mesh.origin[axis]) / h), 3)
    for axis in 1:3
        if indices[axis] < 0 || indices[axis] >= mesh.dims[axis]
            return 0
        end
    end
    element = element_number(mesh.dims, indices[1], indices[2], indices[3])
    return get(locator.position_of, element, 0)
end

"""
    field_at(locator, values, x; step_m=0) -> Union{Nothing, Tuple{Vector, Matrix}}

점 x의 값 v(x) = Σ_a N_a v_a (3)와 기울기 H_ij = ∂vᵢ/∂x_j = Σ_a v_ai ∂N_a/∂x_j (3×3).
x가 쓰이는 요소 밖이면 축 방향으로 `step_m`만큼 옮긴 점을 차례로 본다. 끝내 없으면 `nothing`.
"""
function field_at(locator::FieldLocator, values::AbstractVector, x; step_m::Real=0.0)
    position = locate_position(locator, x)
    point = x
    if position == 0 && step_m > 0
        for axis in 1:3
            for side in (-1.0, 1.0)
                shifted = ntuple(index -> index == axis ? x[index] + side * step_m : x[index], 3)
                position = locate_position(locator, shifted)
                if position != 0
                    point = shifted
                    break
                end
            end
            if position != 0
                break
            end
        end
    end
    if position == 0
        return nothing
    end
    problem = locator.problem
    mesh = problem.mesh
    element = mesh.active_elements[position]
    corner = element_lower_corner(mesh, element)
    h = mesh.element_size_m
    reference = ntuple(axis -> clamp(2 * (point[axis] - corner[axis]) / h - 1, -1.0, 1.0), 3)
    shape_values, gradients = q2_shape(reference[1], reference[2], reference[3], h)
    element_values = element_displacement_matrix(values, problem.element_dofs[position])
    value = transpose(element_values) * shape_values
    gradient = displacement_gradient(element_values, gradients)
    return value, gradient
end

"""
    linear_stress(material, gradient) -> Matrix

선형 탄성 응력 σ = λ tr(ε) I + 2με, ε = (H + Hᵀ)/2.
"""
function linear_stress(material::LinearElastic, gradient::AbstractMatrix)
    return second_piola_stress(material, strain_measure(gradient, false))
end
