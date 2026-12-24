# 껍질의 응력: 절점마다 이웃한 요소의 값을 평균하고, 층마다 두 겉면에서 잰다. 정한 자리의 값도 여기서 구한다.

"""
    ShellNodeStress

절점 `node`에서 층마다 (법선 쪽 면, 반대쪽 면)의 응력 텐서 (전체 좌표, Pa). `part`는 `ShellPart`의 번호, `normal`은 단위 법선이다.
접힌 자리의 절점에는 면마다 하나씩 있다.
"""
struct ShellNodeStress
    node::Int
    part::Int
    normal::Point3
    layers::Vector{NTuple{2, Matrix{Float64}}}
end

"""
    tensor_von_mises(stress) -> Float64

등가 응력 σ_v = √(3/2 s:s), s = σ − tr(σ)/3 I.
"""
function tensor_von_mises(stress::AbstractMatrix)
    mean = tr(stress) / 3
    return sqrt(1.5 * sum(abs2(stress[i, j] - (i == j ? mean : 0.0)) for i in 1:3, j in 1:3))
end

# 같은 껍질의 같은 절점에서 법선이 같은 요소끼리만 평균한다.
stress_key(shell::ShellElement, k::Integer) = (shell.part, shell.nodes[k], round.(shell.normals[k]; digits=6) .+ 0.0)

"""
    shell_node_stresses(solution) -> Vector{ShellNodeStress}

요소마다 아홉 절점에서 응력을 재고 (`shell_stress`), 매끄럽게 이어진 이웃 요소의 값과 평균한다.
"""
shell_node_stresses(solution::ThinSolution) = first(indexed_shell_stresses(solution))

# 결과와, 요소의 절점 (`stress_key`)에서 결과의 번호를 찾는 표
function indexed_shell_stresses(solution::ThinSolution)
    (; model, mesh) = solution
    corners = [ShellPoint(r, s) for (r, s) in SHELL_NODE_PLACES]
    found = Vector{Vector{Vector{NTuple{2, Matrix{Float64}}}}}(undef, length(mesh.shells))
    Threads.@threads for number in eachindex(mesh.shells)
        shell = mesh.shells[number]
        layers = model.shells[shell.part].layers
        places, u = shell_places(mesh, shell), solution.u[shell_dofs(shell)]
        found[number] = [[(shell_stress(places, shell, layers, index, upper, point, u), shell_stress(places, shell, layers, index, lower, point, u))
                          for (index, (lower, upper)) in enumerate(layer_bounds(layers))] for point in corners]
    end
    numbers = Dict{Tuple{Int, Int, Point3}, Int}()
    results, counts = ShellNodeStress[], Int[]
    for (shell, own) in zip(mesh.shells, found), k in 1:SHELL_NODES
        key = stress_key(shell, k)
        if !haskey(numbers, key)
            push!(results, ShellNodeStress(shell.nodes[k], shell.part, shell.normals[k], own[k]))
            push!(counts, 1)
            numbers[key] = length(results)
            continue
        end
        index = numbers[key]
        for (total, value) in zip(results[index].layers, own[k])
            total[1] .+= value[1]
            total[2] .+= value[2]
        end
        counts[index] += 1
    end
    for (result, count) in zip(results, counts), pair in result.layers
        pair[1] ./= count
        pair[2] ./= count
    end
    return results, numbers
end

"""
    ShellPartResult

껍질 하나의 결과: 가장 큰 von Mises 응력 (Pa)과 그 자리, 층 번호, 면 (`"top"`은 법선 쪽), 법선 방향의 가장 큰 처짐 (m).
`layer_stresses_pa`는 층마다의 가장 큰 응력이다.
"""
struct ShellPartResult
    name::String
    stress_pa::Float64
    stress_at_m::Point3
    layer::Int
    side::String
    deflection_m::Float64
    layer_stresses_pa::Vector{Float64}
end

function shell_part_results(solution::ThinSolution, stresses::Vector{ShellNodeStress})
    return map(enumerate(solution.model.shells)) do (part, shell)
        largest = (-1.0, (0.0, 0.0, 0.0), 0, "top")
        deflection_m = 0.0
        layer_stresses_pa = zeros(length(shell.layers))
        for result in stresses
            if result.part != part
                continue
            end
            deflection_m = max(deflection_m, abs(dot3(node_displacement(solution, result.node), result.normal)))
            for (layer, pair) in enumerate(result.layers), (side, stress) in zip(("top", "bottom"), pair)
                value_pa = tensor_von_mises(stress)
                layer_stresses_pa[layer] = max(layer_stresses_pa[layer], value_pa)
                if value_pa > largest[1]
                    largest = (value_pa, solution.mesh.coordinates_m[result.node], layer, side)
                end
            end
        end
        return ShellPartResult(shell.name, largest..., deflection_m, layer_stresses_pa)
    end
end

"""
    ContactResult

접촉 하나의 결과: `first`가 `second`를 미는 힘의 합 (N)과 닿은 넓이 (m²), 힘이 놓인 자리의 평균.
"""
struct ContactResult
    first::String
    second::String
    force_n::Point3
    area_m2::Float64
    center_m::Point3
end

function contact_results(solution::ThinSolution)
    return map(enumerate(solution.model.contacts)) do (index, contact)
        force = center = (0.0, 0.0, 0.0)
        total_n = area_m2 = 0.0
        for point in solution.contact_points
            push_n = contact_force(point, solution.u)
            if point.contact == index && push_n > 0
                force = add3(force, scale3(point.normal, push_n))
                center = add3(center, scale3(point.place_m, push_n))
                total_n += push_n
                area_m2 += point.area_m2
            end
        end
        return ContactResult(contact.first, contact.second, force, area_m2, total_n > 0 ? scale3(center, 1 / total_n) : center)
    end
end

"""
    locate_on_shell(mesh, places, place, parts) -> (element, r, s, distance_m)

`place`에서 가장 가까운 껍질의 자리. 요소마다 |x(r, s) − place|²를 Gauss-Newton으로 줄인다. `places`는 요소마다의 절점 자리, `parts`는 볼 껍질의 번호다.
"""
function locate_on_shell(mesh::ThinMesh, places, place::Point3, parts)
    best = (0, 0.0, 0.0, Inf)
    for (number, shell) in enumerate(mesh.shells)
        if shell.part ∉ parts
            continue
        end
        own = places[number]
        reach_m = maximum(corner -> norm3(sub3(corner, own[9])), own)
        if norm3(sub3(own[9], place)) - 1.5 * reach_m > best[4]
            continue
        end
        r, s, distance_m = nearest_place(own, place)
        if distance_m < best[4]
            best = (number, r, s, distance_m)
        end
    end
    return best
end

shell_place(places, shape) = reduce(add3, scale3.(places, Tuple(shape.values)))

# 요소 하나에서 가장 가까운 자리. 밖으로 나가면 변으로 되돌린다.
function nearest_place(places, target::Point3)
    r = s = 0.0
    for _ in 1:30
        shape = shell_shape(r, s)
        g_r, g_s = reduce(add3, scale3.(places, Tuple(shape.slopes_r))), reduce(add3, scale3.(places, Tuple(shape.slopes_s)))
        offset = sub3(target, shell_place(places, shape))
        a, b, c = dot3(g_r, g_r), dot3(g_r, g_s), dot3(g_s, g_s)
        x, y = dot3(g_r, offset), dot3(g_s, offset)
        # 이미 변에 있고 밖으로만 나가려 하면 그 방향은 묶는다.
        held_r = abs(r) >= 1 && r * x > 0
        held_s = abs(s) >= 1 && s * y > 0
        if held_r && held_s
            break
        elseif held_r
            step_r, step_s = 0.0, y / c
        elseif held_s
            step_r, step_s = x / a, 0.0
        else
            step_r, step_s = (c * x - b * y) / (a * c - b^2), (a * y - b * x) / (a * c - b^2)
        end
        next_r, next_s = clamp(r + step_r, -1.0, 1.0), clamp(s + step_s, -1.0, 1.0)
        moved = abs(next_r - r) + abs(next_s - s)
        r, s = next_r, next_s
        if moved < 1e-13
            break
        end
    end
    return r, s, norm3(sub3(target, shell_place(places, shell_shape(r, s))))
end
