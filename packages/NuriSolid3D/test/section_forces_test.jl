# 단면에 걸리는 힘과 모멘트 시험: 손으로 구한 보의 값, 잘게 나눈 격자, 두 다리, 온도, 큰 변형, 소성, 도는 물체, 접촉, 케이스 파일.
module SectionForcesTest

using Test
using LinearAlgebra
using NuriCore
using NuriGeometry
using NuriSolid3D

const E_PA = 200e9
const ZERO = (0.0, 0.0, 0.0)
const STEEL = LinearElastic(E_PA, 0.3; density_kg_m3=7800.0)
# 길이 0.2 m (x), 너비 0.02 m (y), 높이 0.03 m (z)
const BEAM = Box((0.1, 0.0, 0.0), (0.2, 0.02, 0.03))
const AREA_M2 = 0.02 * 0.03

on(mesh, name; shape=BEAM) = face_quadrature(mesh, bounding_face(shape, name))
clamp(mesh, name; shape=BEAM) = FixedSupport(on(mesh, name; shape=shape), [1, 2, 3], ZERO)
end_force(mesh, force_n) = surface_load_from_force(on(mesh, "x_max"), force_n)
linear(problem) = first(solve_linear(problem))
distance(a, b) = norm(collect(a) .- collect(b))

@testset "단면에 걸리는 힘" begin
    # x에서 자른 단면은 그 뒤에 걸린 모든 하중을 버틴다. 자르는 자리는 고정한 요소, 가운데, 하중이 걸린 요소다.
    @testset "외팔보: 끝 힘, 윗면의 압력, 무게" begin
        force_n = (300.0, 200.0, -100.0)
        pressure_pa, gravity_m_s2 = 1e5, 1000.0
        load_n_m = pressure_pa * 0.02 + 7800.0 * AREA_M2 * gravity_m_s2
        root_force_n = 100.0 + load_n_m * 0.2
        function errors(mesh)
            solution = linear(SolidProblem(mesh, STEEL; supports=[clamp(mesh, "x_min")], gravity_m_s2=(0.0, 0.0, -gravity_m_s2),
                                           loads=[end_force(mesh, force_n), surface_load_from_pressure(on(mesh, "z_max"), pressure_pa)]))
            return map((0.001, 0.0931, 0.199)) do cut_m
                length_m = 0.2 - cut_m
                section = section_forces(solution, (cut_m, 0.0, 0.0), (1, 0, 0))
                @test section.is_whole && section.piece_count == 1
                @test section.area_m2 ≈ AREA_M2 rtol = 1e-3
                @test distance(section.center_m, (cut_m, 0.0, 0.0)) < 1e-5
                exact_force = (300.0, 200.0, -100.0 - load_n_m * length_m)
                exact_moment = (0.0, 100.0 * length_m + load_n_m * length_m^2 / 2, 200.0 * length_m)
                @test section.normal_force_n ≈ 300.0 rtol = 1e-6
                @test section.bending_n_m ≈ norm(exact_moment) rtol = 0.02
                # 반대쪽을 보면 부호만 바뀐다.
                other = section_forces(solution, (cut_m, 0.0, 0.0), (-2, 0, 0))
                @test distance(other.force_n, .-section.force_n) < 1e-6 * root_force_n
                return distance(section.force_n, exact_force) / root_force_n
            end
        end
        coarse = solid_mesh(BEAM, 0.0075)
        ahead = filter(coarse.active_elements) do element
            x, y, _ = NuriSolid3D.reference_to_physical(coarse, element, ZERO)
            return x > 0.09 && y > 0
        end
        @test maximum(errors(coarse)) < 1e-3
        @test maximum(errors(NuriSolid3D.refine_elements(coarse, ahead))) < 1e-3
        @test maximum(errors(solid_mesh(BEAM, 0.004))) < 3e-4
    end

    @testset "비스듬한 평면과 비틀림" begin
        mesh = solid_mesh(BEAM, 0.0075; origin=(-0.002, -0.011, -0.017))
        force_n = (300.0, 200.0, -100.0)
        solution = linear(SolidProblem(mesh, STEEL; supports=[clamp(mesh, "x_min")], loads=[end_force(mesh, force_n)]))
        normal = normalize([1.0, 0.4, 0.2])
        section = section_forces(solution, (0.12, 0.0, 0.0), normal)
        @test distance(section.force_n, force_n) < 1e-3
        @test section.area_m2 ≈ AREA_M2 / normal[1] rtol = 1e-3
        @test section.normal_force_n ≈ dot(normal, force_n) rtol = 1e-5
        @test section.shear_force_n ≈ norm(force_n .- dot(normal, force_n) .* normal) rtol = 1e-5
        @test collect(section.moment_n_m) ≈ cross([0.2, 0.0, 0.0] .- collect(section.center_m), collect(force_n)) atol = 3e-3

        twisted = linear(SolidProblem(mesh, STEEL; supports=[clamp(mesh, "x_min")], loads=[surface_load_from_torque(mesh, on(mesh, "x_max"), (50.0, 0.0, 0.0))]))
        section = section_forces(twisted, (0.07, 0.0, 0.0), (1, 0, 0))
        @test section.torsion_n_m ≈ 50.0 rtol = 1e-3
        @test section.bending_n_m < 0.05
        @test norm(section.force_n) < 0.1
    end

    @testset "평면이 두 다리를 자를 때" begin
        left, right = Box((-0.03, 0.0, 0.05), (0.02, 0.02, 0.1)), Box((0.03, 0.0, 0.05), (0.02, 0.02, 0.1))
        top = Box((0.0, 0.0, 0.11), (0.08, 0.02, 0.02))
        frame = ShapeUnion([left, right, top])
        mesh = solid_mesh(frame, 0.01)
        solution = linear(SolidProblem(mesh, STEEL; supports=[clamp(mesh, "z_min"; shape=frame)],
                                       loads=[surface_load_from_force(on(mesh, "z_max"; shape=frame), (0.0, 0.0, -1000.0))]))
        nearest = section_forces(solution, (0.028, 0.0, 0.043), (0, 0, 1))
        @test nearest.piece_count == 2 && !nearest.is_whole
        @test nearest.normal_force_n ≈ -500.0 rtol = 1e-3
        @test distance(nearest.center_m, (0.03, 0.0, 0.043)) < 1e-6
        whole = section_forces(solution, (0.028, 0.0, 0.043), (0, 0, 1); all_pieces=true)
        @test whole.is_whole && whole.area_m2 ≈ 2 * nearest.area_m2
        @test whole.normal_force_n ≈ -1000.0 rtol = 1e-4
        @test distance(whole.center_m, (0.0, 0.0, 0.043)) < 1e-6
        @test_throws ArgumentError section_forces(solution, (0.0, 0.0, 0.2), (0, 0, 1))
    end

    # 양 끝을 잡고 데우면 N = −E α ΔT A (ν = 0).
    @testset "온도, 도는 물체" begin
        mesh = solid_mesh(BEAM, 0.0075)
        steel = LinearElastic(E_PA, 0.0; density_kg_m3=8000.0, thermal_expansion_1_K=1.2e-5)
        rollers = [normal_support(mesh, on(mesh, name)) for name in ("x_min", "y_min", "z_min")]
        heated = linear(SolidProblem(mesh, steel; supports=[rollers; normal_support(mesh, on(mesh, "x_max"))], temperature_rise=TemperatureRise(; rise_K=100.0)))
        @test section_forces(heated, (0.05, 0.0, 0.0), (1, 0, 0)).normal_force_n ≈ -E_PA * 1.2e-3 * AREA_M2 rtol = 2e-3
        # 도는 막대: N(x) = ρ ω² A (L² − x²) / 2
        spun = linear(SolidProblem(mesh, steel; supports=rollers, rotation=Rotation(500.0, (0.0, 0.0, 1.0), ZERO)))
        pull_n = 8000.0 * 500.0^2 * AREA_M2 * (0.2^2 - 0.05^2) / 2
        @test section_forces(spun, (0.05, 0.0, 0.0), (1, 0, 0)).normal_force_n ≈ pull_n rtol = 1e-3
    end

    # 크게 휘면 팔을 변형한 자리로 잰다. 끝 면의 힘은 넓이에 고르므로 합력은 끝 면의 평균 변위 (가운데의 변위와 거의 같다)를 따라간다.
    @testset "큰 변형" begin
        mesh = solid_mesh(BEAM, 0.01)
        force_n = (0.0, 0.0, -40e3)
        problem = SolidProblem(mesh, LinearElastic(10e9, 0.3); supports=[clamp(mesh, "x_min")], loads=[end_force(mesh, force_n)])
        solution = solve_large_deformation(problem)
        section = section_forces(solution, (0.05, 0.0, 0.0), (1, 0, 0))
        @test distance(section.force_n, force_n) < 1e-4 * 40e3
        moved(x) = collect(x) .+ collect(displacement_at(solution, x))
        arm = moved((0.2, 0.0, 0.0)) .- moved((0.05, 0.0, 0.0))
        @test arm[1] < 0.95 * 0.15
        @test section.moment_n_m[2] ≈ cross(arm, collect(force_n))[2] rtol = 2e-3
    end

    @testset "소성" begin
        mesh = solid_mesh(BEAM, 0.01)
        rollers = [normal_support(mesh, on(mesh, name)) for name in ("x_min", "y_min", "z_min")]
        problem = SolidProblem(mesh, STEEL; supports=rollers, loads=[end_force(mesh, (250e6 * AREA_M2, 0.0, 0.0))], yield_curve=YieldCurve([(240e6, 0.0), (270e6, 0.025)]))
        solution = solve_plastic(problem)
        @test section_forces(solution, (0.093, 0.0, 0.0), (1, 0, 0)).normal_force_n ≈ 250e6 * AREA_M2 rtol = 1e-3
    end
end

box_table(center, size) = Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "box", "center" => center, "size" => size)])
box_part(name, middle_m) = Dict{String, Any}("name" => name, "mesh" => Dict{String, Any}("element_size" => 0.012),
    "geometry" => box_table([0.0, 0.0, middle_m], [0.05, 0.05, 0.05]))
cut(name, height_m; keys...) = merge(Dict{String, Any}("name" => name, "position" => [0.0, 0.0, height_m], "normal" => [0.0, 0.0, 1.0]),
                                     Dict{String, Any}(string(key) => value for (key, value) in keys))

@testset "단면 케이스 파일" begin
    params = Dict{String, Any}(
        "geometry" => box_table([0.1, 0.0, 0.0], [0.2, 0.02, 0.03]),
        "material" => Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3), "mesh" => Dict{String, Any}("element_size" => 0.01),
        "fixed" => Any[Dict{String, Any}("face" => "x_min")], "load" => Any[Dict{String, Any}("face" => "x_max", "force" => [500.0, 0.0, 0.0])],
        "section" => Any[Dict{String, Any}("position" => [0.1, 0.0, 0.0], "normal" => [1.0, 0.0, 0.0])])
    result = run_solid3d_static_case(NuriCore.Case("pull", "solid3d_static", params))
    @test only(result.sections).normal_force_n ≈ 500.0 rtol = 1e-4
    @test occursin("Section section 1: area", NuriSolid3D.solid3d_summary(result))
    for entry in (Dict{String, Any}("position" => [0.1, 0.0, 0.0]), cut("a", 0.0; pieces="some"))
        @test_throws ArgumentError run_solid3d_static_case(NuriCore.Case("pull", "solid3d_static", merge(params, Dict{String, Any}("section" => Any[entry]))))
    end

    # 쌓은 블록 두 개. 접촉면에 걸친 요소를 잘라도 다른 블록이 미는 힘까지 넣어 누르는 힘과 같다.
    stacked = Dict{String, Any}("material" => params["material"], "part" => Any[box_part("lower", 0.025), box_part("upper", 0.075)],
        "fixed" => Any[Dict{String, Any}("part" => "lower", "face" => "z_min")],
        "load" => Any[Dict{String, Any}("part" => "upper", "face" => "z_max", "force" => [500.0, 0.0, -10e3])],
        "contact" => Any[Dict{String, Any}("parts" => ["lower", "upper"], "type" => "bonded")],
        "section" => Any[cut("low", 0.047; part="lower"), cut("high", 0.053; part="upper"), cut("middle", 0.02; part="lower")])
    result = run_solid3d_contact_case(NuriCore.Case("stack", "solid3d_contact", stacked))
    @test [section.name for section in result.sections] == ["low", "high", "middle"]
    for section in result.sections
        @test section.normal_force_n ≈ -10e3 rtol = 1e-3
        @test section.shear_force_n ≈ 500.0 rtol = 5e-3
        @test section.moment_n_m[2] ≈ 500.0 * (0.1 - section.center_m[3]) rtol = 5e-3
    end
    @test occursin("Section low", solid3d_contact_summary(result))
    @test_throws ArgumentError run_solid3d_contact_case(NuriCore.Case("stack", "solid3d_contact", merge(stacked, Dict{String, Any}("section" => Any[cut("low", 0.047)]))))
end

end
