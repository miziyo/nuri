# 영구 변형 (소성)이 생기는 접촉 시험: 쌓은 블록과 붙인 막대의 이론 해, 하중을 없앤 뒤의 틈, 볼트 조임.
module PlasticContactTest

using LinearAlgebra
using NuriCore
using NuriGeometry
using NuriSolid3D
using NuriSolid3D: PartStress
using Test

const E = 200e9
const HARDENING_PA = 2e9
const CURVE = YieldCurve([(200e6, 0.0), (300e6, 0.05)])

roller(mesh, shape, name) = FixedSupport(face_quadrature(mesh, bounding_face(shape, name)), [findfirst(==(name[1]), "xyz")], (0.0, 0.0, 0.0))

function part(name, shape, h; yield_curve=nothing, rollers=String[], loads=mesh -> SurfaceLoad[])
    mesh = solid_mesh(shape, h; origin=bounding_box(shape).lo)
    return SolidPart(name, SolidProblem(mesh, LinearElastic(E, 0.3); supports=[roller(mesh, shape, face) for face in rollers], loads=loads(mesh),
                                        allow_free=true, yield_curve=yield_curve))
end

@testset "소성이 있는 접촉" begin
    # 아래 블록만 항복한다. 옆면은 미끄러지므로 응력이 고르다: 줄어든 길이 = L σ/E (위) + L (σ/E + (σ − 200 MPa)/H) (아래).
    @testset "쌓은 블록을 누르고 놓기 ($(kind))" for kind in (:frictionless, :friction, :bonded)
        lower = Box((0.05, 0.05, 0.05), (0.1, 0.1, 0.1))
        upper = Box((0.05, 0.05, 0.15), (0.1, 0.1, 0.1))
        pressure_pa = 220e6
        push(mesh) = [surface_load_from_pressure(face_quadrature(mesh, bounding_face(upper, "z_max")), pressure_pa)]
        is_bonded = kind == :bonded
        parts = [part("lower", lower, 0.05; yield_curve=CURVE, rollers=["x_min", "y_min", "z_min"]),
                 part("upper", upper, is_bonded ? 0.05 : 0.04; yield_curve=is_bonded ? CURVE : nothing, rollers=["x_min", "y_min"], loads=push)]
        # 붙인 블록은 둘 다 항복하고 펴지는 양이 같다 (격자도 맞춘다. 어긋난 격자에서는 이음매의 압력이 조금 흔들린다). 마찰이 거의 없으면 (0.001) 펴지는 양이 달라도 응력이 고르다.
        pair = find_contact(parts, 1, 2; kind=kind, friction_coefficient=kind == :friction ? 0.001 : 0.0, search_distance_m=0.01, gap_tolerance_m=1e-9)
        history = solve_plastic_contact(parts, [pair]; load_factors=[1.0, 0.01])
        @test history.load_factors == [1.0, 0.01]
        pushed, released = history.steps
        strain = (pressure_pa - 200e6) / HARDENING_PA
        top(step) = displacement_at(step.solutions[2], (0.05, 0.05, 0.2))[3]
        plastic_length_m = is_bonded ? 0.2 : 0.1
        tolerance = kind == :friction ? 0.02 : 2e-3
        @test top(pushed) ≈ -0.2 * pressure_pa / E - plastic_length_m * strain - pressure_pa / pair.stiffness_pa_m rtol = tolerance
        @test pushed.contacts[1].force_n[3] ≈ (pair.part_a == 2 ? -1 : 1) * pressure_pa * 0.01 rtol = 1e-4
        @test largest_plastic_strain(pushed.solutions[1])[1] ≈ strain rtol = 0.05
        @test point_values(pushed.solutions[1], (0.05, 0.05, 0.05)).von_mises_pa ≈ pressure_pa rtol = 5e-3
        # 거의 다 놓으면 소성 변형률만큼 짧아진 채로 남는다 (다 놓으면 위 블록을 붙드는 것이 없다).
        @test top(released) ≈ -plastic_length_m * strain - 0.01 * (0.2 * pressure_pa / E + pressure_pa / pair.stiffness_pa_m) rtol = tolerance
        @test released.contacts[1].max_pressure_pa < 0.1 * pressure_pa
        @test pushed.solutions[2].history === nothing || is_bonded
    end

    @testset "항복하지 않으면 탄성 접촉과 같다 ($(kind))" for kind in (:bonded, :friction)
        plate = Box((0.1, 0.05, 0.025), (0.2, 0.1, 0.05))
        block = Box((0.1, 0.05, 0.07), (0.1, 0.06, 0.04))
        function push_block(solve, yield_curve)
            top(mesh) = [surface_load_from_force(face_quadrature(mesh, bounding_face(block, "z_max")), (200.0, 0.0, -1000.0))]
            parts = [part("plate", plate, 0.05; yield_curve=yield_curve, rollers=["x_min", "y_min", "z_min"]), part("block", block, 0.04; loads=top)]
            return solve(parts, [find_contact(parts, 1, 2; kind=kind, friction_coefficient=kind == :friction ? 0.3 : 0.0, search_distance_m=0.01, gap_tolerance_m=1e-9)])
        end
        elastic = push_block(solve_contact, nothing)
        plastic = push_block(solve_plastic_contact, CURVE).steps[1]
        @test largest_plastic_strain(plastic.solutions[1])[1] == 0
        # 판의 두께가 요소 하나라서, 요소 안의 평균 응력을 다르게 다루는 소성의 식과 약 2~3% 다르다.
        tolerance = 0.05
        place = (0.08, 0.05, 0.05)
        @test displacement_at(plastic.solutions[1], place)[3] ≈ displacement_at(elastic.solutions[1], place)[3] rtol = tolerance
        @test displacement_at(plastic.solutions[2], (0.1, 0.05, 0.09))[1] ≈ displacement_at(elastic.solutions[2], (0.1, 0.05, 0.09))[1] rtol = tolerance
        @test plastic.contacts[1].force_n[1] ≈ elastic.contacts[1].force_n[1] rtol = 1e-3
    end

    @testset "볼트가 항복할 때까지 조이기" begin
        disc(radius, low, high) = Cylinder((0.0, 0.0, (low + high) / 2000), (0.0, 0.0, 1.0), radius / 1000, (high - low) / 1000)
        bolt = ShapeUnion([disc(5, -6, 26), disc(9, -6, 0), disc(9, 20, 26)])
        tube = ShapeDifference(disc(14, 0, 20), disc(6, -5, 25))
        parts = [part("bolt", bolt, 0.006; yield_curve=CURVE), part("tube", tube, 0.006)]
        pairs = [find_contact(parts, 1, 2; kind=:friction, friction_coefficient=0.2, search_distance_m=1e-4, gap_tolerance_m=1e-6)]
        # 허리의 평균 응력 230 MPa: 고르다면 소성 변형률 0.015.
        force_n = 230e6 * pi * 0.005^2
        history = solve_plastic_contact(parts, pairs; bolts=[bolt_section(parts, pairs, 1; force_n=force_n)])
        @test all(forces -> isapprox(forces[1], force_n; rtol=1e-6), history.bolt_forces_n)
        @test point_values(history.steps[1].solutions[1], (0.0, 0.0, 0.013)).plastic_strain ≈ 0.015 rtol = 0.15
    end

    @testset "케이스 파일: 항복하는 고리" begin
        ring_case(changes...; solver="solid3d_contact") = NuriCore.Case("rings", solver, merge(Dict{String, Any}(
            "geometry" => Dict{String, Any}("step" => joinpath(@__DIR__, "..", "..", "..", "examples", "step", "press_fit.step")),
            "material" => Dict{String, Any}("name" => "soft", "youngs_modulus" => 200e9, "poisson_ratio" => 0.3, "density" => 7850.0, "plastic_stress" => [90e6]),
            "mesh" => Dict{String, Any}("element_size" => 0.006),
            "part" => Any[Dict{String, Any}("solid" => 1, "name" => "inner"),
                          Dict{String, Any}("solid" => 2, "name" => "outer", "material" => Dict{String, Any}("name" => "hard", "youngs_modulus" => 200e9))],
            "fixed" => [Dict{String, Any}("faces" => faces, "components" => [axis]) for (faces, axis) in (([3, 9], "x"), ([5, 11], "y"), ([4, 10], "z"))],
            "contact" => Any[Dict{String, Any}("parts" => ["inner", "outer"], "type" => "frictionless")]), Dict{String, Any}(changes...)))
        result = run_solid3d_contact_case(ring_case())
        inner, outer = result.solution.solutions
        # 다른 재질을 적은 바깥 고리는 항복 곡선을 물려받지 않는다.
        @test inner.history !== nothing && outer.history === nothing
        @test 0 < result.stresses[1].plastic_strain < 0.01 && result.stresses[2].plastic_strain == 0
        @test result.stresses[1].stress_pa ≈ 90e6 rtol = 0.01
        # 안쪽 고리가 다 항복하면 압력이 더 늘지 않는다: 평면 응력에 가까우므로 σ_y ln(b/a)와 그 2/√3배 사이다.
        pressure_pa = NuriSolid3D.mean_pressure_pa(result.solution.contacts[1])
        @test 0.85 * 90e6 * log(1.5) < pressure_pa < 2 / sqrt(3) * 90e6 * log(1.5)
        text = solid3d_contact_summary(result)
        @test occursin("max plastic strain", text) && occursin("소성이 있으면 작은 변형으로만", text)
        @test_throws "geometric_nonlinearity" run_solid3d_contact_case(ring_case("analysis" => Dict{String, Any}("geometric_nonlinearity" => "on")))
        @test_throws "plastic_stress works only" run_case(ring_case(; solver="solid3d_modal"))
        plastic = (stress, coarse) -> PartStress(1e8, (0.0, 0.0, 0.0), 1e8, result.stresses[1].exclusion, stress, (0.0, 0.0, 0.0), coarse)
        warned = NuriSolid3D.record_plastic_warnings!(NuriCore.DecisionLog(), result.solution.parts, [plastic(0.06, 0.05), plastic(0.0, 0.0)])
        @test [decision.name for decision in warned.decisions] == ["part.inner.plastic_change", "part.inner.large_strain"]
        @test isempty(NuriSolid3D.record_plastic_warnings!(NuriCore.DecisionLog(), result.solution.parts, [plastic(0.01, 0.01), plastic(0.0, 0.0)]).decisions)
    end

    # 곡선의 끝 (300 MPa)보다 세게 누르면 평형이 없다.
    @testset "버티지 못하는 하중과 잘못된 입력" begin
        shape = Box((0.05, 0.05, 0.05), (0.1, 0.1, 0.1))
        push(mesh) = [surface_load_from_pressure(face_quadrature(mesh, bounding_face(shape, "z_max")), 320e6)]
        parts = [part("one", shape, 0.1; yield_curve=CURVE, rollers=["x_min", "y_min", "z_min"], loads=push)]
        @test_throws "plastic collapse" solve_plastic_contact(parts, ContactPair[]; max_cuts=3)
        @test_throws ArgumentError solve_plastic_contact(parts, ContactPair[]; load_factors=Float64[])
        @test_throws ArgumentError solve_plastic_contact(parts, ContactPair[]; first_step=0.0)
    end
end

end
