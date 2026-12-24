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

# 점을 담는 요소를 형상 안쪽으로 조금씩 들어가며 찾는다. 닿기만 한 요소는 건너뛴다. 없으면 0.
function surface_position(sampler::SurfaceSampler, point::Point3, normal::Point3)
    for depth in (1e-4, 1e-2, 0.1, 0.5)
        position = position_near(sampler, point, normal, -depth)
        if position > 0
            return position
        end
    end
    # 형상의 모서리가 요소의 경계와 겹치면 이 면의 안쪽은 재료가 없는 요소다. 이웃 면의 안쪽을 찾는다.
    mesh = sampler.solution.problem.mesh
    fraction(position) = position == 0 ? 0.0 : mesh.volume_fraction[mesh.active_elements[position]]
    for depth in (1e-4, 1e-2)
        position = argmax(fraction, (position_near(sampler, point, direction, depth) for direction in AROUND))
        if position > 0
            return position
        end
    end
    return 0
end

# 점에서 `direction`으로 가장 작은 요소의 `depth`배만큼 간 자리의 요소. 재료가 없으면 0.
function position_near(sampler::SurfaceSampler, point::Point3, direction::Point3, depth::Real)
    mesh = sampler.solution.problem.mesh
    moved = ntuple(axis -> clamp(point[axis] + depth * smallest_element_size(mesh) * direction[axis], mesh.origin[axis],
                                 mesh.origin[axis] + (mesh.dims[axis] - 1e-9) * mesh.element_size_m), 3)
    position = get(sampler.position_of, element_containing(mesh, moved), 0)
    return position > 0 && !is_touching(mesh, mesh.active_elements[position]) ? position : 0
end

"""
    sample_surface(sampler, point, normal) -> (displacement_m, von_mises_pa) 또는 nothing

표면의 점 (m)과 그 자리의 바깥 방향 (단위 벡터)을 받는다. 둘레에 재료가 든 요소가 없으면 (지운 특징의 면 등) `nothing`이다.
"""
function sample_surface(sampler::SurfaceSampler, point::Point3, normal::Point3)
    solution = sampler.solution
    material = solution.problem.material
    sample = sample_with(sampler, solution.u, point, normal) do gradient, _
        von_mises_stress(cauchy_stress(material, gradient, solution.nonlinear))
    end
    if sample === nothing
        return nothing
    end
    displacement, stress_pa = sample
    return displacement .+ tightening_motion(solution.tightenings, point), stress_pa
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
