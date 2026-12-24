# 표면의 점에서 변위와 응력을 잰다. 화면이 결과를 색으로 그릴 때 쓴다.

"""
    SurfaceSampler(solution)

표면의 점에서 변위와 von Mises 응력을 재는 도구. 응력은 `largest_von_mises`와 같은 방법으로 잰다: 재료가 조금만 든 요소의 점은 재료가 많은 이웃 요소의 변위를 늘여서 잰다.
"""
struct SurfaceSampler
    solution::SolidSolution
    position_of::Dict{Int, Int}
    sources::Dict{Int, Vector{Int}}
end

function SurfaceSampler(solution::SolidSolution)
    mesh = solution.problem.mesh
    return SurfaceSampler(solution, Dict(element => position for (position, element) in enumerate(mesh.active_elements)), stress_source_elements(mesh))
end

# 점의 둘레를 보는 방향: 꼭짓점, 모서리, 면 쪽의 26가지.
const AROUND = Tuple(Point3((x, y, z)) for z in -1:1 for y in -1:1 for x in -1:1 if (x, y, z) != (0, 0, 0))

# 점을 담는 요소를 형상 안쪽으로 조금씩 들어가며 찾는다. 닿기만 한 요소와, 점의 자리에 재료가 없는 요소는 건너뛴다. 없으면 0.
function surface_position(sampler::SurfaceSampler, point::Point3, normal::Point3)
    position = surface_position(sampler, point, normal, holds_material)
    return position > 0 ? position : surface_position(sampler, point, normal, Returns(true))
end

function surface_position(sampler::SurfaceSampler, point::Point3, normal::Point3, is_usable)
    for depth in (1e-4, 1e-2, 0.1, 0.5)
        position = position_near(sampler, point, normal, -depth, is_usable)
        if position > 0
            return position
        end
    end
    # 형상의 모서리가 요소의 경계와 겹치면 이 면의 안쪽은 재료가 없는 요소다. 이웃 면의 안쪽을 찾는다.
    mesh = sampler.solution.problem.mesh
    fraction(position) = position == 0 ? 0.0 : mesh.volume_fraction[mesh.active_elements[position]]
    for depth in (1e-4, 1e-2)
        position = argmax(fraction, (position_near(sampler, point, direction, depth, is_usable) for direction in AROUND))
        if position > 0
            return position
        end
    end
    return 0
end

# 요소의 면에 놓인 점이면, 그 점의 재료가 이 요소 안에도 있는지 본다. 이웃 요소의 재료가 닿기만 하면 거짓이다.
function holds_material(mesh, element, point)
    reference = physical_to_reference(mesh, element, point)
    if mesh.volume_fraction[element] >= 1 || abs(maximum(abs, reference) - 1) > 1e-6
        return true
    end
    distance(place) = signed_distance(mesh.shape, reference_to_physical(mesh, element, place))
    return has_own_material(mesh, element, reference, distance, 1e-6 * element_size(mesh, element))
end

# 점에서 `direction`으로 가장 작은 요소의 `depth`배만큼 간 자리의 요소. 재료가 없거나 `is_usable(격자, 요소, 점)`이 거짓이면 0.
function position_near(sampler::SurfaceSampler, point::Point3, direction::Point3, depth::Real, is_usable)
    mesh = sampler.solution.problem.mesh
    moved = ntuple(axis -> clamp(point[axis] + depth * smallest_element_size(mesh) * direction[axis], mesh.origin[axis],
                                 mesh.origin[axis] + (mesh.dims[axis] - 1e-9) * mesh.element_size_m), 3)
    position = get(sampler.position_of, element_containing(mesh, moved), 0)
    if position == 0 || is_touching(mesh, mesh.active_elements[position])
        return 0
    end
    return is_usable(mesh, mesh.active_elements[position], point) ? position : 0
end

"""
    sample_surface(sampler, point, normal) -> (displacement_m, von_mises_pa) 또는 nothing

표면의 점 (m)과 그 자리의 바깥 방향 (단위 벡터)을 받는다. 둘레에 재료가 든 요소가 없으면 (지운 특징의 면 등) `nothing`이다.
"""
function sample_surface(sampler::SurfaceSampler, point::Point3, normal::Point3)
    sample = sample_yielding(sampler, point, normal)
    return sample === nothing ? nothing : sample[1:2]
end

"""
    sample_yielding(sampler, point, normal) -> (displacement_m, von_mises_pa, plastic_strain) 또는 nothing

`sample_surface`의 값과 누적 소성 변형률. 탄성 해석이면 소성 변형률은 0이다.
"""
function sample_yielding(sampler::SurfaceSampler, point::Point3, normal::Point3)
    solution = sampler.solution
    material = solution.problem.material
    sample = sample_with(sampler, solution.u, point, normal) do gradient, gradient_of
        if solution.history !== nothing
            stress, state = replayed_state(solution.problem, solution.history, map(gradient_of, solution.history.displacements), solution.nonlinear, point)
            return von_mises_stress(stress), state.accumulated
        end
        return von_mises_stress(cauchy_stress(material, gradient, solution.nonlinear, thermal_pressure_at(solution.problem, point))), 0.0
    end
    if sample === nothing
        return nothing
    end
    displacement, (stress_pa, plastic_strain) = sample
    return displacement .+ tightening_motion(solution.tightenings, point), stress_pa, plastic_strain
end

# 절점 변위 `u` (진동이면 복소수)의 변위와 응력. 응력은 `stress_of(변위 기울기, 기울기를 읽는 함수)`로 잰다. 그 함수는 다른 절점 변위의 기울기를 같은 자리에서 읽는다.
function sample_with(stress_of, sampler::SurfaceSampler, u::AbstractVector, point::Point3, normal::Point3)
    problem = sampler.solution.problem
    mesh = problem.mesh
    position = surface_position(sampler, point, normal)
    if position == 0
        return nothing
    end
    displacement = transpose(element_displacement_matrix(u, problem.element_dofs[position])) * shape_at(mesh, position, point)[1]
    source = haskey(sampler.sources, position) ? nearest_source(mesh, sampler.sources[position], point) : position
    gradients = shape_at(mesh, source, point)[2]
    gradient_of(values) = displacement_gradient(element_displacement_matrix(values, problem.element_dofs[source]), gradients)
    return (displacement[1], displacement[2], displacement[3]), stress_of(gradient_of(u), gradient_of)
end

function shape_at(mesh::SolidMesh, position::Integer, point::Point3)
    element = mesh.active_elements[position]
    reference = physical_to_reference(mesh, element, point)
    return q2_shape(reference[1], reference[2], reference[3], element_size(mesh, element))
end
