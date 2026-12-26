# 접촉 시험: 쌓은 블록, 틈이 닫히는 막대, 붙인 보, STEP 조립품, 케이스 파일의 자동 판단과 경고.
module ContactTest

using Test
using NuriCore
using NuriGeometry
using NuriSolid3D
using LinearAlgebra
using SparseArrays

const E = 200e9

roller(mesh, shape, name) = FixedSupport(face_quadrature(mesh, bounding_face(shape, name)), [findfirst(==(name[1]), "xyz")], (0.0, 0.0, 0.0))

function part(name, shape, h; origin=bounding_box(shape).lo, material=LinearElastic(E, 0.3), supports=mesh -> FixedSupport[],
              loads=mesh -> SurfaceLoad[])
    mesh = solid_mesh(shape, h; origin=origin)
    return SolidPart(name, SolidProblem(mesh, material; supports=supports(mesh), loads=loads(mesh), allow_free=true))
end

@testset "상자 접촉면의 공통 적분" begin
    # 한 변이 0.125 m인 두 상자. 두 접선 방향의 겹침 길이는 각각 L − 이동량, L이다.
    length_m = 0.125
    coarse_m = length_m / 2
    function box_pair(axis, direction, shift_m; swap=false, fine_m=0.05, offset_m=0.004, kind=:frictionless)
        tangent = mod1(axis + 1, 3)
        span = ntuple(i -> length_m, 3)
        center = span ./ 2
        separation = ntuple(i -> i == axis ? direction * length_m : i == tangent ? shift_m : 0.0, 3)
        fixed = part("fixed", Box(center, span), coarse_m)
        other = Box(center .+ separation, span)
        origin = bounding_box(other).lo .- ntuple(i -> i == axis ? 0.0 : offset_m, 3)
        moved = part("moved", other, fine_m; origin)
        parts = swap ? [moved, fixed] : [fixed, moved]
        pair = find_contact(parts, 1, 2; kind, search_distance_m=0.001, allow_empty=true)
        return pair, parts
    end

    # 양쪽 Q2 절점에서 (x/L)²을 보간한다. 곱의 적분은 L² [1 − (이동량/L)⁵] / 5이다.
    function integral_m2(pair, parts, tangent)
        coordinates = [node_coordinates(body.problem.mesh)[:, tangent] for body in parts]
        function nodal_values(id, position)
            mesh = parts[id].problem.mesh
            nodes = element_nodes(mesh, mesh.active_elements[position])
            return (coordinates[id][nodes] ./ length_m) .^ 2
        end
        total_m2 = 0.0
        first_m2 = 0.0
        for patch in pair.patches
            left = patch.values_a' * nodal_values(pair.part_a, patch.position_a)
            right = patch.values_b' * nodal_values(pair.part_b, patch.position_b)
            contribution_m2 = dot(patch.weights_m2, left .* right)
            total_m2 += contribution_m2
            # 큰 요소의 경계 x = L/2에서 적분을 끊어 양쪽 하중 분배도 확인한다.
            mesh = parts[pair.part_b].problem.mesh
            nodes = element_nodes(mesh, mesh.active_elements[patch.position_b])
            if maximum(coordinates[pair.part_b][nodes]) <= coarse_m
                first_m2 += contribution_m2
            end
        end
        return total_m2, first_m2
    end

    # 무차원 좌표에서 합산하는 항 수에 비례해 반올림 오차를 허용한다.
    for axis in 1:3, direction in (-1, 1), swap in (false, true)
        shift_m = direction > 0 ? length_m / 4 : 0.0
        kind = direction > 0 ? :bonded : :frictionless
        pair, parts = box_pair(axis, direction, shift_m; swap, kind)
        count = sum(patch -> length(patch.points), pair.patches; init=0)
        tolerance_m2 = (count + 2 * Q2_NODE_COUNT) * eps(length_m^2)
        @test contact_area(pair) ≈ length_m * (length_m - shift_m) atol=tolerance_m2 rtol=0
        exact_m2 = length_m^2 * (1 - (shift_m / length_m)^5) / 5
        total_m2, first_m2 = integral_m2(pair, parts, mod1(axis + 1, 3))
        @test total_m2 ≈ exact_m2 atol=tolerance_m2 rtol=0
        exact_first_m2 = length_m^2 * (0.5^5 - (shift_m / length_m)^5) / 5
        @test first_m2 ≈ exact_first_m2 atol=tolerance_m2 rtol=0
        @test all(patch -> all(normal -> normal[axis] == -direction, patch.normals), pair.patches)
    end
    separated, _ = box_pair(3, 1, length_m + 0.01)
    @test isempty(separated.patches)
    # 접선 방향 원점이 한 칸 이동해도 정합 격자의 적분 규칙은 그대로다.
    aligned, _ = box_pair(3, 1, 0.0; fine_m=coarse_m, offset_m=0.0)
    shifted, _ = box_pair(3, 1, 0.0; fine_m=coarse_m, offset_m=coarse_m)
    weights(pair) = sort(reduce(vcat, [patch.weights_m2 for patch in pair.patches]))
    @test weights(shifted) == weights(aligned)
    # 같은 간격이라도 반 칸씩 어긋나면 두 격자의 경계에서 나눈다.
    staggered, parts = box_pair(3, 1, 0.0; fine_m=coarse_m, offset_m=coarse_m / 2)
    total_m2, _ = integral_m2(staggered, parts, 1)
    count = sum(patch -> length(patch.points), staggered.patches)
    @test total_m2 ≈ length_m^2 / 5 atol=(count + 2 * Q2_NODE_COUNT) * eps(length_m^2) rtol=0
end

@testset "상자 접촉의 원점과 격자 간격" begin
    # 10 m에서 1 cm를 빼면 원점을 빼서 얻는 한 칸의 길이는 0.01과 끝자리가 다르다.
    step_m = 0.01
    origin = (10.0, 0.0, 0.0)
    shape = Box(origin, (0.1, 0.1, 0.1))
    extent = bounding_box(shape)
    base = (; origin, element_size_m=step_m)
    moved = (; origin=(origin[1] - step_m, 0.0, 0.0), element_size_m=step_m)
    offset = (; origin=(origin[1] - step_m + 1e-9, 0.0, 0.0), element_size_m=step_m)
    @test NuriSolid3D.matching_box_grid(base, moved, extent, extent, (1, 2))
    @test !NuriSolid3D.matching_box_grid(base, offset, extent, extent, (1, 2))
    @test NuriSolid3D.box_roundoff_m(10.1, 10.1 + 1e-9, step_m) < 1e-9

    # 높이 0.1 m인 두 상자의 접촉면에서 B의 첫 요소 열에 가해지는 단위 압력의 합.
    # 법선 방향으로 10 m를 옮기거나 h를 절반으로 줄여도 A와 B는 같은 면에서 만난다.
    for origin_m in (0.0, 10.0), size_m in (0.01, 0.005)
        width_m = 0.04
        span = (width_m, width_m, 0.1)
        center = (width_m / 2, width_m / 2, origin_m + span[3] / 2)
        lower = part("lower", Box(center, span), size_m)
        upper = part("upper", Box(center .+ (0.0, 0.0, span[3]), span), 1.25 * size_m)
        pair = find_contact([lower, upper], 1, 2; search_distance_m=0.001)
        first_m2 = 0.0
        count = 0
        for patch in pair.patches
            for i in eachindex(patch.points)
                if patch.points[i][1] < 1.25 * size_m
                    first_m2 += patch.weights_m2[i]
                end
                count += 1
            end
        end
        tolerance_m2 = (count + 2 * Q2_NODE_COUNT) * eps(width_m^2)
        @test first_m2 ≈ width_m * 1.25 * size_m atol=tolerance_m2 rtol=0
        @test contact_area(pair) ≈ width_m^2 atol=tolerance_m2 rtol=0
    end
end

@testset "한 면을 나눠 쓰는 상자 세 개" begin
    base = part("base", Box((0.0, 0.0, -0.0625), (0.125, 0.125, 0.125)), 0.0625)
    left = part("left", Box((-0.03125, 0.0, 0.0625), (0.0625, 0.125, 0.125)), 0.05)
    right = part("right", Box((0.03125, 0.0, 0.0625), (0.0625, 0.125, 0.125)), 0.05)
    parts = [base, left, right]
    for index in (2, 3)
        pair = find_contact(parts, 1, index; search_distance_m=0.001)
        count = sum(patch -> length(patch.points), pair.patches)
        @test contact_area(pair) ≈ 0.125^2 / 2 atol=count * eps(0.125^2) rtol=0
        sign_x = index == 2 ? -1 : 1
        @test all(patch -> all(point -> sign_x * point[1] > 0, patch.points), pair.patches)
    end
end

@testset "접촉" begin
    # 위 블록을 고르게 누른다. 두 격자가 서로 어긋나고 위 블록은 잘린 요소를 쓴다. 옆면은 미끄러지므로 응력이 고르다.
    @testset "쌓은 블록" begin
        lower = Box((0.05, 0.05, 0.05), (0.1, 0.1, 0.1))
        upper = Box((0.05, 0.05, 0.15), (0.1, 0.1, 0.1))
        pressure_pa = 1e8
        parts = [part("lower", lower, 0.025; supports=m -> [roller(m, lower, face) for face in ("x_min", "y_min", "z_min")]),
                 part("upper", upper, 0.02; origin=(-0.005, -0.0065, 0.095), material=LinearElastic(E / 2, 0.3),
                      supports=m -> [roller(m, upper, face) for face in ("x_min", "y_min")],
                      loads=m -> [surface_load_from_pressure(face_quadrature(m, bounding_face(upper, "z_max")), pressure_pa)])]
        pair = find_contact(parts, 1, 2; search_distance_m=0.01)
        # 요소가 작은 위 블록이 A다. A에서 B로 향하는 법선은 아래쪽이다.
        @test pair.part_a == 2
        @test contact_area(pair) ≈ 0.01 rtol = 1e-6
        solution = solve_contact(parts, [pair])
        summary = solution.contacts[1]
        @test summary.force_n[3] ≈ -pressure_pa * 0.01 rtol = 1e-5
        # 서로 어긋난 격자라서 압력이 조금 흔들린다 (넓이 평균 제곱근 3% 안, 모서리에서는 12%까지).
        weights = reduce(vcat, [patch.weights_m2 for patch in pair.patches])
        pressures = reduce(vcat, summary.pressures_pa)
        @test sqrt(sum(weights .* (pressures .- pressure_pa) .^ 2) / sum(weights)) < 0.03 * pressure_pa
        # u_z = −p L (1/E + 2/E) − p / ε. 마지막 항은 벌칙 강성 때문에 파고든 만큼이다.
        exact_m = -pressure_pa * 0.1 * 3 / E
        @test displacement_at(solution.solutions[2], (0.1, 0.1, 0.2))[3] ≈ exact_m - pressure_pa / pair.stiffness_pa_m rtol = 5e-3
        @test displacement_at(solution.solutions[2], (0.1, 0.05, 0.15))[1] ≈ 0.3 * pressure_pa / (E / 2) * 0.1 rtol = 5e-3
        @test maximum(solution.spring_force_ratio) < 1e-6
    end

    # 막대 A의 왼쪽 끝을 d만큼 민다. 틈 g가 닫힌 뒤에는 σ = E (d − g) / (2L)이다 (ν = 0).
    @testset "틈이 닫히는 막대" begin
        left = Box((0.05, 0.01, 0.01), (0.1, 0.02, 0.02))
        gap_m = 1e-4
        right = Box((0.15 + gap_m, 0.01, 0.01), (0.1, 0.02, 0.02))
        function push_by(d)
            clamp(shape, name, x) = m -> [FixedSupport(face_quadrature(m, bounding_face(shape, name)), [1, 2, 3], (x, 0.0, 0.0))]
            parts = [part("left", left, 0.01; material=LinearElastic(E, 0.0), supports=clamp(left, "x_min", d)),
                     part("right", right, 0.01; material=LinearElastic(E, 0.0), supports=clamp(right, "x_max", 0.0))]
            return solve_contact(parts, [find_contact(parts, 1, 2; search_distance_m=0.005, penalty_factor=1000)])
        end
        open = push_by(0.5e-4)
        @test open.contacts[1].area_m2 == 0
        @test open.contacts[1].max_pressure_pa == 0
        # 고정한 채 옮긴 부품은 빠져나간 것이 아니다.
        @test maximum(open.spring_force_ratio) < 1e-3
        closed = push_by(2e-4)
        @test closed.contacts[1].force_n[1] ≈ E * (2e-4 - gap_m) / 0.2 * 4e-4 rtol = 2e-3
        # 당기면 떨어진 채로 있다.
        @test push_by(-1e-4).contacts[1].force_n == (0.0, 0.0, 0.0)
    end

    @testset "붙인 외팔보는 한 덩어리와 같다" begin
        whole = Box((0.2, 0.02, 0.02), (0.4, 0.04, 0.04))
        root = Box((0.08, 0.02, 0.02), (0.16, 0.04, 0.04))
        tip = Box((0.28, 0.02, 0.02), (0.24, 0.04, 0.04))
        clamp(shape) = m -> [FixedSupport(face_quadrature(m, bounding_face(shape, "x_min")), [1, 2, 3], (0.0, 0.0, 0.0))]
        pull(shape) = m -> [surface_load_from_force(face_quadrature(m, bounding_face(shape, "x_max")), (0.0, 0.0, -100.0))]
        reference, _ = solve_linear(part("whole", whole, 0.02; supports=clamp(whole), loads=pull(whole)).problem)
        parts = [part("root", root, 0.02; supports=clamp(root)), part("tip", tip, 0.018; origin=(0.155, -0.006, -0.004), loads=pull(tip))]
        solution = solve_contact(parts, [find_contact(parts, 1, 2; kind=:bonded, search_distance_m=1e-3)])
        end_point = (0.4, 0.02, 0.04)
        @test displacement_at(solution.solutions[2], end_point)[3] ≈ displacement_at(reference, end_point)[3] rtol = 2e-3
        # 굽힘으로 이음매의 위는 당겨지고 아래는 눌린다.
        @test solution.contacts[1].max_tension_pa > 0
        @test solution.contacts[1].max_pressure_pa > 0
    end

    # 마찰 없는 판 위의 블록을 누르면서 비튼다. 합력은 균형이 맞지만 비트는 힘을 막는 것이 없다.
    @testset "제자리에서 도는 부품을 알아낸다" begin
        plate = Box((0.05, 0.05, 0.05), (0.1, 0.1, 0.1))
        block = Box((0.05, 0.05, 0.15), (0.1, 0.1, 0.1))
        function largest_ratio(twist_pa)
            side(m, face, sign) = SurfaceLoad(face_quadrature(m, bounding_face(block, face)), (0.0, sign * twist_pa, 0.0))
            parts = [part("plate", plate, 0.05; supports=m -> [FixedSupport(face_quadrature(m, bounding_face(plate, "z_min")), [1, 2, 3], (0.0, 0.0, 0.0))]),
                     part("block", block, 0.05; loads=m -> [surface_load_from_pressure(face_quadrature(m, bounding_face(block, "z_max")), 1e6),
                                                            side(m, "x_max", 1.0), side(m, "x_min", -1.0)])]
            return maximum(solve_contact(parts, [find_contact(parts, 1, 2; search_distance_m=0.01)]).spring_force_ratio)
        end
        @test largest_ratio(0.0) < 1e-6
        @test largest_ratio(1e4) > 1e-3
    end

    # 1000 N으로 누른 블록을 옆으로 민다 (μ = 0.3). 300 N까지 버티고, 넘으면 미끄러진다.
    @testset "마찰로 버티는 블록" begin
        plate = Box((0.1, 0.05, 0.025), (0.2, 0.1, 0.05))
        block = Box((0.1, 0.05, 0.07), (0.1, 0.06, 0.04))
        coefficient = 0.3
        function push_block(force_n; moved_m=nothing)
            top(m) = face_quadrature(m, bounding_face(block, "z_max"))
            parts = [part("plate", plate, 0.04; supports=m -> [FixedSupport(face_quadrature(m, bounding_face(plate, "z_min")), [1, 2, 3], (0.0, 0.0, 0.0))]),
                     part("block", block, 0.03; origin=(0.047, 0.017, 0.05), loads=m -> [surface_load_from_force(top(m), (force_n, 0.0, -1000.0))],
                          supports=m -> moved_m === nothing ? FixedSupport[] : [FixedSupport(top(m), [1], (moved_m, 0.0, 0.0))])]
            pair = find_contact(parts, 1, 2; kind=:friction, friction_coefficient=coefficient, search_distance_m=0.01, gap_tolerance_m=1e-9)
            return solve_contact(parts, [pair])
        end
        # A에서 B로 가는 힘의 방향은 요소가 작은 블록이 A라서 블록이 판을 미는 힘이다.
        holding = push_block(0.99 * coefficient * 1000)
        @test holding.contacts[1].pair.part_a == 2
        @test holding.contacts[1].force_n[1] ≈ 297.0 rtol = 1e-4
        @test holding.contacts[1].force_n[3] ≈ -1000.0 rtol = 1e-4
        @test maximum(holding.spring_force_ratio) < 1e-5
        slipping = push_block(1.01 * coefficient * 1000)
        @test slipping.contacts[1].force_n[1] ≈ 300.0 rtol = 1e-4
        @test maximum(slipping.spring_force_ratio) > 1e-3
        @test slipping.contacts[1].slipping_area_m2 ≈ slipping.contacts[1].area_m2
        # 정한 만큼 끌면 마찰력은 μN이고, 끈 방향과 반대 방향으로 끌면 부호만 바뀐다.
        dragged = push_block(0.0; moved_m=1e-4).contacts[1]
        @test dragged.force_n[1] ≈ 300.0 rtol = 1e-3
        @test dragged.max_slip_m ≈ 1e-4 rtol = 0.01
        @test push_block(0.0; moved_m=-1e-4).contacts[1].force_n[1] ≈ -300.0 rtol = 1e-3
        # 모든 점에서 접선 응력은 μp를 넘지 않는다.
        for (pressures, shears) in zip(dragged.pressures_pa, dragged.shear_pa), (pressure_pa, shear_pa) in zip(pressures, shears)
            @test hypot(shear_pa...) <= coefficient * pressure_pa * (1 + 1e-9)
        end
    end

    @testset "앞의 분해를 다시 쓰는 풀이" begin
        # 볼트의 조인 길이 하나가 붙은 대칭 행렬. 강성을 조금 바꾸면 앞의 분해로, 많이 바꾸면 새로 분해해서 푼다.
        count = 200
        line = spdiagm(0 => fill(2.1, count), 1 => fill(-1.0, count - 1), -1 => fill(-1.0, count - 1))
        base = kron(line, sparse([2.0 0.5 0.0; 0.5 1.0 0.0; 0.0 0.0 1.0]))
        size_u = size(base, 1)
        couplings = reshape([k <= 6 ? -0.1 : 0.0 for k in 1:size_u], :, 1)
        tangent_with(added) = NuriSolid3D.ContactTangent(base + spdiagm(0 => added), couplings, fill(3.0, 1, 1))
        full(tangent) = [Matrix(tangent.stiffness) tangent.couplings; transpose(tangent.couplings) tangent.bolt_stiffness]
        solver = NuriSolid3D.TangentSolver(MultifrontalLDLT(), NuriSolid3D.elimination_plan(MultifrontalLDLT(), base), nothing)
        rhs = sin.(1:(size_u + 1))
        is_near = 1:size_u .<= 9
        for (added, is_new) in ((zeros(size_u), true), (0.5 .* is_near, false), (1e3 .* rand(size_u), true))
            tangent = tangent_with(added)
            before = solver.last_factored
            solution = NuriSolid3D.solve_tangent!(solver, tangent, rhs, true, NuriSolid3D.EXACT_DIRECTION_TOLERANCE)
            @test (solver.last_factored !== before) == is_new
            @test solution ≈ full(tangent) \ rhs rtol = 1e-9
            @test NuriSolid3D.tangent_product(tangent, solution, true) ≈ rhs rtol = 1e-9
            fixed = NuriSolid3D.solve_tangent!(solver, tangent, rhs, false, NuriSolid3D.EXACT_DIRECTION_TOLERANCE)
            @test fixed[1:size_u] ≈ Matrix(tangent.stiffness) \ rhs[1:size_u] rtol = 1e-9
            @test fixed[end] == 0
        end
    end

    @testset "접촉 찾기의 오류" begin
        near = part("near", Box((0.0, 0.0, 0.0), (0.1, 0.1, 0.1)), 0.05)
        far = part("far", Box((0.3, 0.0, 0.0), (0.1, 0.1, 0.1)), 0.05)
        @test_throws ArgumentError find_contact([near, far], 1, 2; search_distance_m=0.01)
        empty_pair = find_contact([near, far], 1, 2; search_distance_m=0.01, allow_empty=true)
        @test isempty(empty_pair.patches)
        summary = solve_contact([near, far], [empty_pair]).contacts[1]
        @test summary.area_m2 == 0 && summary.max_pressure_pa == 0 && summary.max_tension_pa == 0
        @test_throws ArgumentError find_contact([near, far], 1, 1; search_distance_m=0.01)
        @test_throws ArgumentError find_contact([near, far], 1, 2; kind=:glued, search_distance_m=0.01)
        @test_throws ArgumentError find_contact([near, far], 1, 2; kind=:friction, search_distance_m=0.01)
        @test_throws ArgumentError find_contact([near, far], 1, 2; kind=:bonded, friction_coefficient=0.2, search_distance_m=0.01)
    end
end

const PRESS_FIT = joinpath(@__DIR__, "..", "..", "..", "examples", "step", "press_fit.step")

press_fit_case(; changes...) = NuriCore.Case("press_fit", "solid3d_contact", merge(Dict{String, Any}(
    "geometry" => Dict{String, Any}("step" => PRESS_FIT),
    "material" => Dict{String, Any}("youngs_modulus" => E, "poisson_ratio" => 0.3),
    "mesh" => Dict{String, Any}("element_size" => 0.005),
    "part" => Any[Dict{String, Any}("solid" => 1, "name" => "inner"), Dict{String, Any}("solid" => 2, "name" => "outer")],
    "fixed" => Any[Dict{String, Any}("faces" => Any[3, 9], "components" => Any["x"]),
                   Dict{String, Any}("faces" => Any[5, 11], "components" => Any["y"]),
                   Dict{String, Any}("faces" => Any[4, 10], "components" => Any["z"])],
    "contact" => Any[Dict{String, Any}("parts" => Any["inner", "outer"], "type" => "frictionless")]),
    Dict{String, Any}(string(key) => value for (key, value) in changes)))

block(name, center; extra...) = merge(Dict{String, Any}("name" => name, "geometry" => Dict{String, Any}("shapes" =>
    Any[Dict{String, Any}("type" => "box", "center" => center, "size" => [0.1, 0.1, 0.1])])),
    Dict{String, Any}(string(key) => value for (key, value) in extra))

blocks_case(; changes...) = NuriCore.Case("blocks", "solid3d_contact", merge(Dict{String, Any}(
    "material" => Dict{String, Any}("youngs_modulus" => E, "poisson_ratio" => 0.3),
    "mesh" => Dict{String, Any}("element_size" => 0.05),
    "part" => Any[block("lower", [0.05, 0.05, 0.05]), block("upper", [0.05, 0.05, 0.15])],
    "fixed" => Any[Dict{String, Any}("part" => "lower", "face" => "z_min")],
    "load" => Any[Dict{String, Any}("part" => "upper", "face" => "z_max", "force" => [0.0, 0.0, 1e5])]),
    Dict{String, Any}(string(key) => value for (key, value) in changes)))

reasons(result, name) = [decision.reason for decision in result.decisions.decisions if startswith(decision.name, name)]

@testset "접촉 케이스 파일" begin
    @testset "STEP 조립품: 억지 끼움" begin
        result = run_solid3d_contact_case(press_fit_case())
        contact = result.solution.contacts[1]
        # 라메 식의 압력 38.46 MPa. 요소 5 mm에서 벌칙 강성의 무름 때문에 조금 작다.
        weights = reduce(vcat, [patch.weights_m2 for patch in contact.pair.patches])
        mean_pa = sum(weights .* reduce(vcat, contact.pressures_pa)) / sum(weights)
        @test mean_pa ≈ 38.46e6 rtol = 5e-3
        @test contact.max_pressure_pa ≈ mean_pa rtol = 0.1
        @test [part.name for part in result.solution.parts] == ["inner", "outer"]
        @test result.displacement_change < 0.02
        text = solid3d_contact_summary(result)
        @test occursin("inner", text) && occursin("frictionless", text)
        @test NuriSolid3D.mean_pressure_pa(contact) ≈ mean_pa rtol = 1e-10
        changes = NuriSolid3D.part_stress_changes(result.stresses)
        @test length(changes) == 2 && all(change -> 0 <= change < 0.2, changes)
        # 두 고리의 끝 모서리가 접촉이 끝나는 자리다. 길이가 같으므로 맞닿은 면의 둘레 (반지름 30 mm)에만 있다.
        edges = [NuriSolid3D.sharp_edges(part.problem.mesh.shape) for part in result.solution.parts]
        segments = NuriSolid3D.touching_segments(result.solution.parts, edges, 1, 2, 0.004)
        @test !isempty(segments)
        @test all(segment -> all(point -> abs(hypot(point[1], point[2]) - 0.03) <= 0.0015, segment), segments)
        @test all(segment -> NuriSolid3D.norm3(NuriSolid3D.sub3(segment[2], segment[1])) <= 0.001 + 1e-12, segments)
        # 표면의 한 점에서 읽은 압력: 두 부품에서 같고, 맞닿지 않은 바깥 면에는 값이 없다.
        direction = (cosd(45), sind(45), 0.0)
        on_circle(radius_m) = (radius_m * direction[1], radius_m * direction[2], 0.005)
        inner, outer = [NuriSolid3D.ContactPressureSampler(result.solution, part) for part in 1:2]
        @test NuriSolid3D.contact_pressure_at(inner, on_circle(0.03), direction) ≈ mean_pa rtol = 0.05
        @test NuriSolid3D.contact_pressure_at(outer, on_circle(0.03), .-direction) ≈ mean_pa rtol = 0.05
        @test NuriSolid3D.contact_pressure_at(outer, on_circle(0.03), direction) === nothing
        @test NuriSolid3D.contact_pressure_at(outer, on_circle(0.045), direction) === nothing
    end

    @testset "응력이 무한대인 자리를 빼고 재기" begin
        result = run_solid3d_contact_case(press_fit_case())
        fine, solid = result.solution.solutions[1], result.solution.parts[1].problem.mesh.shape
        stress_pa, point = largest_von_mises(fine)
        exclusion() = StressExclusion(solid, 0.002, SurfaceSelector[], false, NuriSolid3D.ExcludedStress[], NTuple{2, NuriSolid3D.Point3}[],
                                      Dict{NTuple{3, Int}, Vector{NuriSolid3D.Point3}}())
        around(point) = [(point, point .+ (0.0, 0.0, 1e-5))]
        place(point, is_always) = NuriSolid3D.SingularPlace("자리", around(point), nothing, is_always)
        measured(places) = NuriSolid3D.part_stress(fine, fine, places, exclusion())
        # 언제나 무한대인 자리는 빼고 다시 잰다. 멀리 있는 자리는 그대로 둔다.
        excluded = measured([place((1.0, 1.0, 1.0), true), place(point, true)])
        @test excluded.stress_pa < stress_pa && excluded.stress_pa == excluded.coarse_pa
        @test NuriSolid3D.norm3(NuriSolid3D.sub3(excluded.point, point)) > 0.002
        spot = only(excluded.exclusion.spots)
        @test (spot.stress_pa, spot.point) == (stress_pa, point)
        # 응력이 정해졌으면 접촉이 끝나는 모서리는 빼지 않는다.
        kept = measured([place(point, false)])
        @test kept.stress_pa == stress_pa && isempty(kept.exclusion.spots)
        # 요소가 큰 해에서만 최대 응력이 그 자리에 있으면, 뺀 값으로 큰 해의 응력을 적는다.
        raised = SolidSolution(fine.problem, 2 .* fine.u, fine.nonlinear, fine.load_steps, fine.newton_iterations)
        only_coarse = NuriSolid3D.part_stress(raised, fine, [place(point, false)], exclusion())
        @test only(only_coarse.exclusion.spots).stress_pa ≈ stress_pa
        # 남는 곳이 없으면 빼지 않는다.
        everywhere = NuriSolid3D.SingularPlace("전체", [((-1.0, 0.0, 0.0), (1.0, 0.0, 0.0))], nothing, true)
        wide = StressExclusion(solid, 1.0, SurfaceSelector[], false, NuriSolid3D.ExcludedStress[], NTuple{2, NuriSolid3D.Point3}[],
                               Dict{NTuple{3, Int}, Vector{NuriSolid3D.Point3}}())
        whole = NuriSolid3D.part_stress(fine, fine, [everywhere], wide)
        @test whole.stress_pa == stress_pa && isempty(whole.exclusion.spots)
    end

    @testset "풀기 전에 맞닿은 부품 찾기" begin
        # 재료가 없어도 찾는다.
        names, face_counts, pairs = NuriSolid3D.touching_parts(Dict{String, Any}("geometry" => Dict{String, Any}("step" => PRESS_FIT)))
        @test length(names) == 2
        @test face_counts == [6, 6]
        pair = only(pairs)
        @test (pair.part_a, pair.part_b, pair.state) == (1, 2, :overlapping)
        @test pair.lowest_gap_m ≈ -3e-5 rtol = 0.02
        @test pair.area_m2 ≈ pi / 2 * 0.03 * 0.01 rtol = 0.02
        @test length(pair.faces_a) == 1 && length(pair.faces_b) == 1
        # 자동 설정은 풀기 전에도 접촉마다 나온다.
        settings = NuriSolid3D.contact_settings(press_fit_case().params)
        @test ["contact.1.search_distance", "mesh.element_size"] ⊆ [decision.name for decision in settings.decisions]
    end

    @testset "자유도의 한도와 자동 요소" begin
        shapes = [Box((0.0, 0.0, 0.0), (0.1, 0.1, 0.02)), Box((0.0, 0.0, 0.02), (0.02, 0.02, 0.02))]
        dofs(sizes_m) = sum(3 * solid_mesh(shape, size_m).node_count for (shape, size_m) in zip(shapes, sizes_m))
        # 작은 부품의 잔 요소부터 키운다. 그것으로 넉넉하면 큰 부품의 요소는 그대로 둔다.
        sizes_m = NuriSolid3D.sizes_within_dofs(shapes, [0.005, 0.001], [true, true], 60_000)
        @test sizes_m[1] == 0.005 && 0.001 < sizes_m[2] <= 0.005
        @test dofs(sizes_m) <= 60_000 < dofs([0.005, 0.001])
        # 마찰과 볼트는 여러 번 풀므로 한도가 더 작다.
        friction = Dict{String, Any}("contact" => Any[Dict{String, Any}("type" => "friction")])
        @test NuriSolid3D.default_contact_dofs(friction) == NuriSolid3D.default_contact_dofs(Dict("bolt" => Any[])) < NuriSolid3D.default_contact_dofs(Dict{String, Any}())
    end

    # 볼트와 너트의 나사처럼 일부러 겹쳐 그린 자리도 붙인다. 찾는 거리를 적으면 그 거리만 본다.
    @testset "겹친 부품 붙이기" begin
        overlapped = Any[block("lower", [0.05, 0.05, 0.05]), block("upper", [0.05, 0.05, 0.145])]
        bonded(; extra...) = Any[merge(Dict{String, Any}("parts" => ["lower", "upper"], "type" => "bonded"),
                                       Dict{String, Any}(string(key) => value for (key, value) in extra))]
        for contact in (Any[], bonded())
            result = run_solid3d_contact_case(blocks_case(; part=overlapped, contact=contact))
            summary = only(result.solution.contacts)
            @test summary.pair.kind == :bonded
            @test contact_area(summary.pair) ≈ 0.01 rtol = 1e-6
            @test abs(summary.force_n[3]) ≈ 1e5 rtol = 1e-3
        end
        @test_throws ArgumentError run_solid3d_contact_case(blocks_case(; part=overlapped, contact=bonded(search_distance=1e-3)))
    end

    @testset "자동으로 붙이기와 VTK" begin
        mktempdir() do directory
            result = run_solid3d_contact_case(blocks_case(; output=Dict{String, Any}("vtk" => joinpath(directory, "blocks.vtk"))))
            @test isfile(joinpath(directory, "blocks_1.vtk")) && isfile(joinpath(directory, "blocks_2.vtk"))
            @test result.solution.contacts[1].pair.kind == :bonded
            # 붙인 면을 당기므로 떨어질 수 있다고 알린다.
            @test any(contains("당겨짐"), reasons(result, "contact."))
            @test sum(abs, result.solution.contacts[1].force_n .- (0.0, 0.0, -1e5)) < 1.0 ||
                  sum(abs, result.solution.contacts[1].force_n .- (0.0, 0.0, 1e5)) < 1.0
        end
    end

    @testset "빠져나간 부품과 닿지 않는 접촉의 경고" begin
        loose = run_solid3d_contact_case(blocks_case(; contact=Any[Dict{String, Any}("parts" => ["lower", "upper"], "type" => "frictionless")]))
        @test !isempty(reasons(loose, "result.loose_part"))
        @test any(contains("서로 밀지 않음"), reasons(loose, "contact."))
        off = run_solid3d_contact_case(blocks_case(; analysis=Dict{String, Any}("find_contacts" => false)))
        @test isempty(off.solution.contacts)
        @test !isempty(reasons(off, "result.loose_part"))
    end

    @testset "마찰" begin
        friction = Any[Dict{String, Any}("parts" => ["lower", "upper"], "type" => "friction", "friction_coefficient" => 0.2)]
        pushed(side_n) = run_solid3d_contact_case(blocks_case(; contact=friction,
            load=Any[Dict{String, Any}("part" => "upper", "face" => "z_max", "force" => [side_n, 0.0, -1e5])]))
        held = pushed(1.5e4)
        @test isempty(reasons(held, "result.loose_part"))
        @test abs(held.solution.contacts[1].force_n[1]) ≈ 1.5e4 rtol = 1e-3
        text = solid3d_contact_summary(held)
        @test occursin("friction coefficient 0.2", text) && occursin("slipping area", text)
        sliding = pushed(2.5e4)
        @test any(contains("마찰의 한도"), reasons(sliding, "result.loose_part"))
        @test any(contains("요소보다 김"), reasons(sliding, "contact."))
    end

    @testset "잘못된 입력" begin
        contact(; entry...) = Any[merge(Dict{String, Any}("parts" => ["lower", "upper"], "type" => "bonded"),
                                        Dict{String, Any}(string(key) => value for (key, value) in entry))]
        for changes in ((contact=contact(type="glued"),), (contact=contact(type="friction"),), (contact=contact(friction_coefficient=0.2),), (contact=contact(parts=["lower", "side"]),), (contact=contact(parts=["lower"]),),
                        (contact=vcat(contact(), contact()),), (part=Any[block("lower", [0.05, 0.05, 0.05])],),
                        (part=Any[block("a", [0.05, 0.05, 0.05]), block("a", [0.05, 0.05, 0.15])],),
                        (load=Any[Dict{String, Any}("face" => "z_max", "force" => [0.0, 0.0, 1.0])],),
                        (analysis=Dict{String, Any}("find_contacts" => "always"),),
                        (mesh=Dict{String, Any}("stress_refinement" => true),))
            @test_throws ArgumentError run_solid3d_contact_case(blocks_case(; changes...))
        end
        # 힘 하나를 두 부품에 나눌 수 없고, 면 번호는 적은 부품의 것이어야 한다.
        @test_throws ArgumentError run_solid3d_contact_case(press_fit_case(; load=Any[Dict{String, Any}("faces" => [2, 8], "force" => [0.0, 0.0, 1.0])]))
        @test_throws ArgumentError run_solid3d_contact_case(press_fit_case(; load=Any[Dict{String, Any}("part" => "inner", "faces" => [8], "pressure" => 1.0)]))
        @test_throws ArgumentError run_solid3d_contact_case(press_fit_case(; part=Any[Dict{String, Any}("solid" => 3)]))
    end
end

end
