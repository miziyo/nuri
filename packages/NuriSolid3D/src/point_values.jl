# 정한 점의 변위와 응력 텐서를 잰다. 다른 툴이나 이론의 값은 보통 정한 점의 응력 성분이다.

"""
    PointValues

점 하나의 결과: `name`, `position_m`, `displacement_m`, `stress_pa` (3×3 코시 응력, Pa), `von_mises_pa`.
"""
struct PointValues
    name::String
    position_m::Point3
    displacement_m::Point3
    stress_pa::Matrix{Float64}
    von_mises_pa::Float64
end

# 요소의 재료 비율이 가장 많은 이웃의 이 비율보다 작으면 그 요소의 응력은 평균에 넣지 않는다.
const POINT_VOLUME_SHARE = 0.3

"""
    point_values(solution, point; name="") -> PointValues

점 x의 변위와 응력. 요소의 변위 기울기는 요소 경계에서 이어지지 않으므로, 점에 닿은 요소들의 응력을 평균한다.
재료가 조금만 든 요소는 재료가 많은 이웃이 있으면 넣지 않는다.
"""
function point_values(solution::SolidSolution, point; name::AbstractString="")
    problem = solution.problem
    mesh = problem.mesh
    x = point3(point)
    if signed_distance(mesh.shape, x) > EDGE_SURFACE_TOLERANCE * smallest_element_size(mesh)
        throw(ArgumentError("point $(x) is outside the shape"))
    end
    position_of = Dict(element => position for (position, element) in enumerate(mesh.active_elements))
    positions = touching_positions(mesh, position_of, x, 1e-6)
    fraction(position) = mesh.volume_fraction[mesh.active_elements[position]]
    if isempty(positions) || maximum(fraction, positions) < TOUCHING_VOLUME_FRACTION
        throw(ArgumentError("point $(x) is not in an element that overlaps the shape"))
    end
    largest = maximum(fraction, positions)
    filter!(position -> fraction(position) >= POINT_VOLUME_SHARE * largest, positions)
    thermal_pressure_pa = thermal_pressure_at(problem, x)
    stress = zeros(3, 3)
    for position in positions
        element_displacement = element_displacement_matrix(solution.u, problem.element_dofs[position])
        gradients = shape_at(mesh, position, x)[2]
        stress .+= cauchy_stress(problem.material, displacement_gradient(element_displacement, gradients), solution.nonlinear, thermal_pressure_pa)
    end
    stress ./= length(positions)
    return PointValues(name, x, displacement_at(solution, x), stress, von_mises_stress(stress))
end

# `[[point]]` 표의 점들. `name`과 `position`을 읽는다.
function case_points(solution::SolidSolution, entries)
    return map(enumerate(entries)) do (index, entry)
        if !haskey(entry, "position")
            throw(ArgumentError("point $(index) needs a position"))
        end
        return point_values(solution, entry["position"]; name=get(entry, "name", "point $(index)"))
    end
end

function point_values_text(point::PointValues)
    number(value) = string(round(value; sigdigits=6))
    stress = point.stress_pa
    return "Point $(point.name) $(point_text_m(point.position_m)) m: displacement ($(join(number.(point.displacement_m), ", "))) m, " *
           "von Mises $(number(point.von_mises_pa)) Pa, stress xx $(number(stress[1, 1])), yy $(number(stress[2, 2])), zz $(number(stress[3, 3])), " *
           "yz $(number(stress[2, 3])), xz $(number(stress[1, 3])), xy $(number(stress[1, 2])) Pa"
end
