# 몸 전체에 주는 하중과 면의 특별한 조건 시험: 원심력, 온도 변화, 법선 방향 고정, 토크, 모서리와 점, 점의 응력, 케이스 파일.
module BodyLoadTest

using Test
using LinearAlgebra
using NuriCore
using NuriGeometry
using NuriSolid3D

const E_PA = 200e9
const BAR = Box((0.1, 0.025, 0.025), (0.2, 0.05, 0.05))
const ALL = [1, 2, 3]
const ZERO = (0.0, 0.0, 0.0)

on(mesh, name) = face_quadrature(mesh, bounding_face(BAR, name))
plane_support(mesh, name, components) = FixedSupport(on(mesh, name), components, ZERO)
# 강체 운동만 막는 고정: x, y, z의 최소 면에서 그 면의 법선 방향.
corner_supports(mesh) = [normal_support(mesh, on(mesh, name)) for name in ("x_min", "y_min", "z_min")]

# 적분점마다의 힘 t dA를 더한 합력과 점 c 둘레의 합 모멘트
function load_sums(mesh, load, center)
    places = NuriSolid3D.quadrature_places(mesh, load.face)
    forces = [collect(traction) .* weight for (traction, weight) in zip(load.traction_pa, load.face.weights_m2)]
    return sum(forces), sum(cross(collect(place) .- collect(center), force) for (place, force) in zip(places, forces))
end

@testset "몸 전체의 하중과 면의 조건" begin
    @testset "도는 막대 (ν = 0): u(L) = ρω²L³ / (3E), σ(0) = ρω²L² / 2" begin
        mesh = solid_mesh(BAR, 0.025)
        steel = LinearElastic(E_PA, 0.0; density_kg_m3=8000.0)
        speed = 500.0
        problem = SolidProblem(mesh, steel; supports=corner_supports(mesh), rotation=Rotation(speed, (0.0, 0.0, 2.0), ZERO))
        solution, _ = solve_linear(problem)
        pull(length_m) = 8000.0 * speed^2 * length_m^3 / (3E_PA)
        tip = displacement_at(solution, (0.2, 0.05, 0.0))
        @test tip[1] ≈ pull(0.2) rtol = 2e-4
        @test tip[2] ≈ pull(0.05) rtol = 1e-2   # 얇은 방향은 벌칙 강성의 몫이 더 크게 보인다
        @test abs(tip[3]) < 1e-3 * pull(0.05)
        root = point_values(solution, (0.0, 0.025, 0.025))
        @test root.stress_pa[1, 1] ≈ 8000.0 * speed^2 * 0.2^2 / 2 rtol = 0.01
        @test_throws ArgumentError SolidProblem(mesh, LinearElastic(E_PA, 0.0); supports=corner_supports(mesh), rotation=Rotation(1.0, (0, 0, 1), ZERO))
        @test_throws ArgumentError Rotation(1.0, ZERO, ZERO)
    end

    @testset "온도 변화" begin
        mesh = solid_mesh(BAR, 0.03; origin=(-0.01, -0.005, -0.005))
        @test any(mesh.state[element] == :cut for element in mesh.active_elements)
        steel = LinearElastic(E_PA, 0.3; thermal_expansion_1_K=1.2e-5)
        solve(field; supports=corner_supports(mesh)) = solve_linear(SolidProblem(mesh, steel; supports=supports, temperature_rise=field))[1]
        # 자유롭게 늘어남: u = α ΔT x, 응력 0
        free = solve(TemperatureRise(; rise_K=100.0))
        @test collect(displacement_at(free, (0.2, 0.05, 0.05))) ≈ 1.2e-3 .* [0.2, 0.05, 0.05] rtol = 1e-6
        @test max_von_mises(free) < 1e-5 * E_PA * 1.2e-3
        @test maximum(abs, point_values(free, (0.1, 0.02, 0.05)).stress_pa) < 1e-5 * E_PA * 1.2e-3
        # 온도가 자리의 1차식이면 자유로운 몸에 응력이 없고 휘기만 한다: 곡률 = α g
        steady = [FixedSupport(face_quadrature(mesh, PointSelector(ZERO)), ALL, ZERO),
                  FixedSupport(face_quadrature(mesh, PointSelector((0.2, 0.0, 0.0))), [2, 3], ZERO),
                  FixedSupport(face_quadrature(mesh, PointSelector((0.0, 0.05, 0.0))), [3], ZERO)]
        bent = solve(TemperatureRise(; gradient_K_m=(0.0, 0.0, 1000.0)); supports=steady)
        @test displacement_at(bent, (0.1, 0.0, 0.0))[3] ≈ 1.2e-5 * 1000.0 * 0.2^2 / 8 rtol = 1e-3
        @test maximum(abs, point_values(bent, (0.1, 0.025, 0.05)).stress_pa) < 1e-3 * E_PA * 1.2e-5 * 50
        # 양 끝을 막으면 σ = −EαΔT
        held = solve(x -> 100.0; supports=[corner_supports(mesh); normal_support(mesh, on(mesh, "x_max"))])
        @test point_values(held, (0.1, 0.025, 0.025)).stress_pa[1, 1] ≈ -E_PA * 1.2e-3 rtol = 1e-3
        # 큰 변형: 응력이 없으면 그린 변형률 E = αΔT I, 늘어난 비율 √(1 + 2αΔT)
        hot = solve_large_deformation(SolidProblem(mesh, steel; supports=corner_supports(mesh), temperature_rise=TemperatureRise(; rise_K=2000.0)))
        @test displacement_at(hot, (0.2, 0.05, 0.05))[1] ≈ 0.2 * (sqrt(1 + 2 * 1.2e-5 * 2000) - 1) rtol = 1e-6
        @test max_von_mises(hot) < 1e-5 * E_PA * 0.024
        # 축에서 멀어지는 온도: 축까지의 거리로 잰다
        radial = TemperatureRise(; rise_K=1.0, radial_gradient_K_m=10.0, axis=(0, 0, 3), center=(1.0, 0.0, 0.0))
        @test radial((1.3, 0.4, 7.0)) ≈ 6.0
    end

    @testset "달군 기둥의 좌굴: λ = 4π²I / (A L² αΔT)" begin
        column = Box((0.5, 0.025, 0.025), (1.0, 0.05, 0.05))
        mesh = solid_mesh(column, 0.05)
        ends = [FixedSupport(face_quadrature(mesh, bounding_face(column, name)), ALL, ZERO) for name in ("x_min", "x_max")]
        problem = SolidProblem(mesh, LinearElastic(E_PA, 0.0; thermal_expansion_1_K=1e-5); supports=ends, temperature_rise=TemperatureRise(; rise_K=100.0))
        factors = linear_buckling(solve_linear(problem)[1]).load_factors
        # 전단 변형을 넣은 (Engesser) 하중: P = P_E / (1 + 1.2 P_E / (G A))
        euler_strain = 4pi^2 * 0.05^2 / 12
        @test factors[1] ≈ euler_strain / (1 + 1.2 * euler_strain * 2) / 1e-3 rtol = 0.01
    end

    @testset "굽은 면의 법선 방향 고정: 갇힌 링을 달구면 σ_r = σ_θ = −EαΔT / (1 − ν)" begin
        tube = read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "quarter_tube.step"))
        catalog = boundary_faces(tube)
        mesh = solid_mesh(tube, 0.005)
        lo = bounding_box(tube).lo
        support(selector) = normal_support(mesh, face_quadrature(mesh, selector))
        sides = [face.number for face in catalog.faces if face.kind != "plane" || abs(face.direction[3]) < 0.5]
        problem = SolidProblem(mesh, LinearElastic(E_PA, 0.3; thermal_expansion_1_K=1e-5); temperature_rise=TemperatureRise(; rise_K=100.0),
                               supports=[support(CadFaceSelector(catalog, sides)), support(FaceSelector(3, lo[3]))])
        solution, _ = solve_linear(problem)
        stress = -E_PA * 1e-3 / 0.7
        middle = point_values(solution, (0.022, 0.022, (lo[3] + bounding_box(tube).hi[3]) / 2))
        @test middle.stress_pa[1, 1] ≈ stress rtol = 5e-3
        @test middle.stress_pa[2, 2] ≈ stress rtol = 5e-3
        @test abs(middle.stress_pa[3, 3]) < 5e-3 * abs(stress)
        @test_throws ArgumentError normal_support(mesh, face_quadrature(mesh, PointSelector(bounding_box(tube).lo .+ (0.02, 0.0, 0.0))))
    end

    @testset "구멍의 핀은 회전을 막지 않는다: 양 끝이 핀인 보의 끝이 위로 돈다" begin
        beam = read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "structural_tutorials", "shapes", "hinged_beam.step"))
        mesh = solid_mesh(beam, 0.005)
        catalog = boundary_faces(beam)
        pin = normal_support(mesh, face_quadrature(mesh, CadFaceSelector(catalog, [7])))
        # 핀 하나로 잡고 구멍의 축 둘레로 돌리면 벌칙 항의 힘이 없다. (cos, sin의 2차 항을 뺀 작은 회전)
        spin = [cross([0.0, 1.0, 0.0], collect(place) .- [0.01, 0.0, 0.01]) for place in NuriSolid3D.quadrature_places(mesh, pin.face)]
        @test maximum(abs(dot(motion, normal)) for (motion, normal) in zip(spin, pin.face.normals)) < 1e-6 * 0.006
    end

    @testset "빈 자리의 가상 강성: 요소보다 아주 얇은 판은 알린다" begin
        thin = Box((0.5, 0.05, 0.005), (1.0, 0.1, 0.01))
        function bent_plate(h)
            mesh = solid_mesh(thin, h)
            problem = SolidProblem(mesh, LinearElastic(E_PA, 0.3); supports=[FixedSupport(face_quadrature(mesh, bounding_face(thin, "x_min")), ALL, ZERO)],
                                   loads=[surface_load_from_force(face_quadrature(mesh, bounding_face(thin, "x_max")), (0.0, 0.0, -1.0))])
            return solve_static(problem; buckling_check="off")
        end
        coarse, fine = bent_plate(0.1), bent_plate(0.02)
        warnings(result) = filter(decision -> decision.name == "mesh.fictitious_stiffness", result.decisions.decisions)
        @test isempty(warnings(fine))
        share = only(warnings(coarse)).estimate
        # 가상 강성이 에너지의 s배이면 처짐은 (1 − s)배쯤으로 준다.
        deflection(result) = displacement_at(result.solution, (1.0, 0.05, 0.005))[3]
        @test deflection(coarse) / deflection(fine) ≈ 1 - share rtol = 0.05
    end

    @testset "토크: 합력 0, 합 모멘트 M, 둥근 막대의 비틀림각 T L / (G J)" begin
        rod = Cylinder((0.1, 0.0, 0.0), (1.0, 0.0, 0.0), 0.02, 0.2)
        mesh = solid_mesh(rod, 0.01)
        tip = face_quadrature(mesh, bounding_face(rod, "x_max"))
        load = surface_load_from_torque(mesh, tip, (100.0, 20.0, -30.0))
        force, moment = load_sums(mesh, load, (0.2, 0.0, 0.0))
        @test norm(force) < 1e-6 * 100 / 0.02
        @test moment ≈ [100.0, 20.0, -30.0] rtol = 1e-6
        support = FixedSupport(face_quadrature(mesh, bounding_face(rod, "x_min")), ALL, ZERO)
        problem = SolidProblem(mesh, LinearElastic(E_PA, 0.3); supports=[support], loads=[surface_load_from_torque(mesh, tip, (100.0, 0.0, 0.0))])
        solution, _ = solve_linear(problem)
        twist = displacement_at(solution, (0.2, 0.02, 0.0))[3] / 0.02
        @test twist ≈ 100.0 * 0.2 / (E_PA / 2.6 * pi * 0.02^4 / 2) rtol = 3e-3
        # 면 밖의 점 둘레로 재면 합력이 생기고 그 점 둘레의 모멘트가 M이다.
        off_center = surface_load_from_torque(mesh, tip, (100.0, 0.0, 0.0); center=(0.2, 0.05, 0.0))
        @test load_sums(mesh, off_center, (0.2, 0.05, 0.0))[2] ≈ [100.0, 0.0, 0.0] rtol = 1e-6
        @test_throws ArgumentError surface_load_from_torque(mesh, face_quadrature(mesh, EdgeSelector((0.0, 0.02, 0.0), (0.2, 0.02, 0.0))), (1.0, 0.0, 0.0))
    end

    @testset "모서리와 점의 힘과 고정: 끝 처짐이 면에 준 힘과 같다" begin
        mesh = solid_mesh(BAR, 0.02)
        tip_shift(selector) = begin
            load = surface_load_from_force(face_quadrature(mesh, selector), (0.0, 0.0, -1000.0))
            @test load_sums(mesh, load, ZERO)[1] ≈ [0.0, 0.0, -1000.0]
            solution, _ = solve_linear(SolidProblem(mesh, LinearElastic(E_PA, 0.3); supports=[plane_support(mesh, "x_min", ALL)], loads=[load]))
            # 하중 자리에서 떨어진 단면의 처짐
            displacement_at(solution, (0.15, 0.025, 0.025))[3]
        end
        by_face = tip_shift(bounding_face(BAR, "x_max"))
        @test tip_shift(EdgeSelector((0.2, 0.0, 0.05), (0.2, 0.05, 0.05))) ≈ by_face rtol = 2e-3
        @test tip_shift(PointSelector((0.2, 0.025, 0.05))) ≈ by_face rtol = 2e-3
        edge = face_quadrature(mesh, EdgeSelector((0.2, 0.0, 0.05), (0.2, 0.05, 0.05)))
        @test sum(edge.weights_m2) ≈ 0.05
        corner = face_quadrature(mesh, EdgeSelector([(0.2, 0.0, 0.05), (0.2, 0.05, 0.05), (0.15, 0.05, 0.05)]))
        @test sum(corner.weights_m2) ≈ 0.1
        # 굽은 면이 요소를 스치기만 하면 그 요소를 쓰지 않는다. 면 위의 점은 옆 요소에 잇는다.
        rod = Cylinder((0.0, 0.0, 0.05), (0.0, 0.0, 1.0), 0.1001, 0.1)
        rod_mesh = solid_mesh(rod, 0.05; origin=(-0.15, -0.15, 0.0))
        positions = Dict(element => position for (position, element) in enumerate(rod_mesh.active_elements))
        @test isempty(NuriSolid3D.touching_positions(rod_mesh, positions, (0.1001, 0.0, 0.05), 1e-6))
        @test only(face_quadrature(rod_mesh, PointSelector((0.1001, 0.0, 0.05))).weights_m2) == 1.0
        # 단순 지지 보: 양 끝의 아래 모서리만 잡고 위를 민다. δ = 5 q L⁴ / (384 E I) + 전단 q L² / (8 κ G A)
        beam = Box((0.5, 0.025, 0.025), (1.0, 0.05, 0.05))
        mesh = solid_mesh(beam, 0.05)
        hinge(x, components) = FixedSupport(face_quadrature(mesh, EdgeSelector((x, 0.0, 0.0), (x, 0.05, 0.0))), components, ZERO)
        load = surface_load_from_pressure(face_quadrature(mesh, bounding_face(beam, "z_max")), 1e5)
        solution, _ = solve_linear(SolidProblem(mesh, LinearElastic(E_PA, 0.0); supports=[hinge(0.0, ALL), hinge(1.0, [2, 3])], loads=[load]))
        line_load = 1e5 * 0.05
        expected = 5 * line_load / (384 * E_PA * 0.05^4 / 12) + line_load / (8 * (5 / 6) * E_PA / 2 * 0.05^2)
        @test displacement_at(solution, (0.5, 0.025, 0.025))[3] ≈ -expected rtol = 0.01
        # 표면이 아닌 자리, 길이가 0인 모서리, 압력은 오류다.
        @test_throws ArgumentError face_quadrature(mesh, PointSelector((0.5, 0.025, 0.025)))
        @test_throws ArgumentError face_quadrature(mesh, EdgeSelector(ZERO, ZERO))
        @test_throws ArgumentError surface_load_from_pressure(face_quadrature(mesh, PointSelector(ZERO)), 1.0)
        @test_throws ArgumentError point_values(solution, (0.5, 0.025, 0.08))
    end

    @testset "케이스 파일" begin
        text(extra) = """
            [case]
            name = "bar"
            solver = "solid3d_static"
            [[geometry.shapes]]
            type = "box"
            center = [0.1, 0.025, 0.025]
            size = [0.2, 0.05, 0.05]
            [material]
            youngs_modulus = 200e9
            poisson_ratio = 0.0
            density = 8000.0
            thermal_expansion = 1e-5
            [mesh]
            element_size = 0.025
            [analysis]
            geometric_nonlinearity = "off"
            buckling_check = "off"
            [[fixed]]
            face = "x_min"
            components = ["normal"]
            [[fixed]]
            face = "y_min"
            components = ["y"]
            [[fixed]]
            edge = [[0.0, 0.0, 0.0], [0.0, 0.05, 0.0]]
            components = ["z"]
            $(extra)
            """
        mktempdir() do directory
            path = joinpath(directory, "bar.toml")
            function solve_text(extra)
                write(path, text(extra))
                case = load_case(path)
                result = run_case(case)
                return result, result_summary(case, result)
            end
            result, summary = solve_text("""
                [body]
                rotation_speed = 500.0
                rotation_axis = [0.0, 0.0, 1.0]
                [temperature]
                rise = 50.0
                [[point]]
                name = "root"
                position = [0.0, 0.025, 0.025]
                """)
            @test only(result.points).name == "root"
            @test only(result.points).stress_pa[1, 1] ≈ 8000.0 * 500.0^2 * 0.2^2 / 2 rtol = 0.02
            @test displacement_at(result.solution, (0.2, 0.0, 0.0))[1] ≈ 8000.0 * 500.0^2 * 0.2^3 / (3E_PA) + 0.2 * 5e-4 rtol = 2e-3
            @test occursin("Point root", summary)
            result, _ = solve_text("[[load]]\npoint = [0.2, 0.0, 0.05]\nforce = [1.0, 0.0, 0.0]\n")
            @test sum(result.solution.problem.external_force) ≈ 1.0
            result, _ = solve_text("[[load]]\nface = \"x_max\"\ntorque = [0.0, 100.0, 0.0]\n")
            # 순수 굽힘: σ = M z / I, 굽힘 모멘트 +y는 아래쪽 (z가 작은 쪽)을 누른다.
            @test point_values(result.solution, (0.1, 0.025, 0.05)).stress_pa[1, 1] ≈ 100 * 0.025 / (0.05^4 / 12) rtol = 0.01
            @test_throws ArgumentError solve_text("[[load]]\nface = \"x_max\"\n")
            write(path, replace(text("[temperature]\nrise = 1.0\n"), "thermal_expansion = 1e-5\n" => ""))
            @test_throws ArgumentError run_case(load_case(path))
        end
    end
end

end
