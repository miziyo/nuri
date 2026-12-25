# 껍질끼리의 접촉: 한 껍질의 적분점이 다른 껍질의 면을 뚫지 못하게 벌칙으로 민다 (마찰 없음, 작은 변위).

# 접촉 압력 p = c E / (t₁ + t₂) × (뚫고 들어간 깊이)의 c. 두 껍질의 두께가 눌리는 강성의 이만큼 배다.
const CONTACT_STIFFNESS_FACTOR = 10.0
# 벌칙을 이 비율로 줄인 문제부터 차례로 푼다. 무른 접촉은 닿는 자리가 넓게 퍼져서 닿은 자리의 목록이 덜 튄다.
const CONTACT_SOFTENING = (1e-4, 1e-3, 1e-2, 1e-1, 1.0)

"""
    ContactPoint

접촉을 보는 자리 하나. 틈은 g = `gap_m` + `row`·u[`dofs`]이고, 뚫으면 (g < 0) 힘 `stiffness_n_m` × (−g)로 밀어 낸다.
`contact`는 `ThinModel`의 접촉 번호다.
"""
struct ContactPoint
    contact::Int
    place_m::Point3
    normal::Point3
    gap_m::Float64
    stiffness_n_m::Float64
    area_m2::Float64
    dofs::Vector{Int}
    row::Vector{Float64}
end

"""
    contact_points(model, mesh) -> Vector{ContactPoint}

`second`의 적분점마다 `first`의 가장 가까운 자리를 찾는다. 두 자리의 방향이 `first`의 법선과 크게 어긋나면 (변에 걸린 자리) 뺀다.
"""
function contact_points(model::ThinModel, mesh::ThinMesh)
    points = ContactPoint[]
    if isempty(model.contacts)
        return points
    end
    places = [shell_places(mesh, shell) for shell in mesh.shells]
    for (index, contact) in enumerate(model.contacts)
        first_part, second_part = (findfirst(part -> part.name == name, model.shells) for name in (contact.first, contact.second))
        found = Vector{Vector{ContactPoint}}(undef, length(mesh.shells))
        Threads.@threads for number in eachindex(mesh.shells)
            shell = mesh.shells[number]
            found[number] = shell.part == second_part ? element_contacts(model, mesh, places, index, number, first_part) : ContactPoint[]
        end
        append!(points, reduce(vcat, found))
    end
    return points
end

function element_contacts(model::ThinModel, mesh::ThinMesh, places, index::Integer, number::Integer, first_part::Integer)
    shell = mesh.shells[number]
    first_layers, second_layers = model.shells[first_part].layers, model.shells[shell.part].layers
    thicknesses = (total_thickness(first_layers), total_thickness(second_layers))
    modulus_pa = min(largest_modulus(first_layers), largest_modulus(second_layers))
    pressure_per_m = CONTACT_STIFFNESS_FACTOR * modulus_pa / sum(thicknesses)
    points = ContactPoint[]
    for point in SHELL_POINTS
        g_r, g_s, _ = covariant_base(places[number], shell, 1.0, point.shape, 0.0)
        area_m2 = norm3(cross3(g_r, g_s)) * point.weight
        place = shell_place(places[number], point.shape)
        other_number, r, s, distance_m = locate_on_shell(mesh, places, place, (first_part,))
        other = mesh.shells[other_number]
        shape = shell_shape(r, s)
        g_r, g_s, _ = covariant_base(places[other_number], other, 1.0, shape, 0.0)
        normal = cross3(g_r, g_s)
        normal = scale3(normal, 1 / norm3(normal))
        height_m = dot3(sub3(place, shell_place(places[other_number], shape)), normal)
        if distance_m <= 1e-12 || abs(height_m) < 0.9 * distance_m
            continue
        end
        side = height_m > 0 ? 1.0 : -1.0
        normal = scale3(normal, side)
        row = [[side_sign * value * normal[k] for (side_sign, values) in ((1.0, point.shape.values), (-1.0, shape.values)) for value in values for k in 1:3];]
        dofs = [NODE_DOFS * (node - 1) + k for nodes in (shell.nodes, other.nodes) for node in nodes for k in 1:3]
        push!(points, ContactPoint(index, place, normal, abs(height_m) - sum(thicknesses) / 2, pressure_per_m * area_m2, area_m2, dofs, row))
    end
    return points
end

largest_modulus(layers::Vector{ShellLayer}) = maximum(layer -> layer.material.youngs_modulus_pa, layers)
contact_gap(point::ContactPoint, u::Vector{Float64}) = point.gap_m + dot(point.row, view(u, point.dofs))
# 닿은 자리가 두 껍질을 서로 미는 힘의 크기 (N)
contact_force(point::ContactPoint, u::Vector{Float64}) = point.stiffness_n_m * max(0.0, -contact_gap(point, u))

soften(point::ContactPoint, ratio::Real) = ContactPoint(point.contact, point.place_m, point.normal, point.gap_m, ratio * point.stiffness_n_m, point.area_m2, point.dofs, point.row)
