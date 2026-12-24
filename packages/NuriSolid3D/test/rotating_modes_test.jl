# 도는 물체의 고유 진동 시험: 코리올리 행렬, 도는 좌표와 서 있는 좌표의 진동수, 저절로 커지는 진동, 도는 날개, 케이스 파일.
module RotatingModesTest

using Test
using LinearAlgebra
using SparseArrays
using NuriCore
using NuriGeometry
using NuriSolid3D

const DENSITY = 7800.0
const STEEL = LinearElastic(200e9, 0.3; density_kg_m3=DENSITY)
const Z_AXIS = (0.0, 0.0, 1.0)
const CENTER = (0.0, 0.0, 0.0)

# z축을 따라 선 기둥. 아래 면을 고정한다.
function column_problem(width_x, width_y, size_m)
    shape = Box((0.0, 0.0, 0.2), (width_x, width_y, 0.4))
    mesh = solid_mesh(shape, size_m)
    return SolidProblem(mesh, STEEL; supports=[FixedSupport(face_quadrature(mesh, bounding_face(shape, "z_min")), [1, 2, 3], (0.0, 0.0, 0.0))])
end

@testset "도는 물체의 고유 진동" begin
    square = column_problem(0.02, 0.02, 0.02)
    still_hz = solve_modes(square; mode_count=2).frequencies_hz
    turning(problem, speed_rad_s; mode_count=2) = solve_modes(problem; mode_count=mode_count, rotation=Rotation(speed_rad_s, Z_AXIS, CENTER))

    @testset "원심 연화와 코리올리 행렬" begin
        mass = assemble_mass(square)
        speed = 100.0
        stiffness, coriolis = NuriSolid3D.rotating_matrices(NuriSolid3D.shifted_matrix(mass, mass, -1.0), mass, Rotation(speed, Z_AXIS, CENTER))
        @test norm(coriolis + transpose(coriolis)) <= 1e-14 * norm(coriolis)
        along(axis) = [mod1(dof, 3) == axis ? 1.0 : 0.0 for dof in axes(mass, 1)]
        x, y, z = along(1), along(2), along(3)
        mass_kg = dot(x, mass * x)
        # x 방향의 속도에는 C v = 2 m Ω × v, 곧 y 방향으로 2 m Ω이 생긴다.
        @test dot(y, coriolis * x) ≈ 2 * speed * mass_kg
        @test dot(x, coriolis * y) ≈ -2 * speed * mass_kg
        @test dot(x, stiffness * x) ≈ -speed^2 * mass_kg
        @test abs(dot(z, stiffness * z)) + norm(coriolis * z) <= 1e-12 * speed^2 * mass_kg
    end

    @testset "정사각 기둥: 도는 좌표에서 |ω₀ ± Ω|, 서 있는 좌표에서 ω₀" begin
        still_rad_s = 2 * pi * still_hz[1]
        for (ratio, turn) in ((0.4, 1), (1.6, 1), (1.6, -1))
            modal = turning(square, turn * ratio * still_rad_s)
            rotating = modal.rotating
            @test modal.frequencies_hz ≈ still_hz[1] .* [abs(1 - ratio), 1 + ratio] rtol = 2e-3
            @test rotating.standing_frequencies_hz ≈ still_hz rtol = 2e-3
            @test [whirl_direction(rotating, value, mode) for (mode, value) in enumerate(modal.frequencies_hz)] == [1, -1]
            @test all(==(1), abs.(rotating.wave_numbers))
            @test rotating.growth_rates_1_s == [0.0, 0.0]
            # 원을 그리는 움직임이라 실수부와 허수부의 크기가 같다.
            @test norm(modal.modes[:, 1]) ≈ norm(rotating.quadrature_modes[:, 1]) rtol = 1e-2
        end
    end

    @testset "두 방향의 강성이 다른 기둥: 두 임계 속도 사이에서 벗어난다" begin
        flat = column_problem(0.02, 0.03, 0.01)
        soft, stiff = 2 * pi .* solve_modes(flat; mode_count=2).frequencies_hz
        speed = (soft + stiff) / 2
        # 두 방향의 모드 모양이 같으면 (λ² + a² − Ω²)(λ² + b² − Ω²) + 4 Ω² λ² = 0이다.
        half_sum = (soft^2 + stiff^2) / 2 + speed^2
        growth = sqrt(-half_sum + sqrt(half_sum^2 - (soft^2 - speed^2) * (stiff^2 - speed^2)))
        modal = turning(flat, speed)
        @test modal.frequencies_hz[1] == 0
        @test modal.rotating.growth_rates_1_s[1] ≈ growth rtol = 0.01
        @test all(==(0), turning(flat, 1.2 * stiff).rotating.growth_rates_1_s)
    end

    blade = Dict{String, Any}("type" => "box", "center" => [0.5, 0.0, 0.0], "size" => [1.0, 0.02, 0.02])
    # 외팔보의 진동수를 재는 단위 √(E I / (ρ A L⁴))
    unit_rad_s = sqrt(200e9 * 0.02^2 / (12 * DENSITY))
    base() = Dict{String, Any}("geometry" => Dict{String, Any}("shapes" => Any[blade]),
                               "material" => Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3, "density" => DENSITY),
                               "mesh" => Dict{String, Any}("element_size" => 0.02),
                               "fixed" => Any[Dict{String, Any}("face" => "x_min")],
                               "body" => Dict{String, Any}("rotation_speed" => 4 * unit_rad_s),
                               "analysis" => Dict{String, Any}("mode_count" => 4))
    run_modal(params) = run_solid3d_modal_case(NuriCore.Case("blade", "solid3d_modal", params))

    @testset "도는 날개: Wright 등 (1982)의 표, 케이스 파일" begin
        mktempdir() do directory
            params = base()
            params["output"] = Dict{String, Any}("vtk" => joinpath(directory, "modes.vtk"))
            result = run_modal(params)
            # Ω = 4일 때 도는 면에 수직인 진동 5.5850, 24.2733. 도는 면 안의 진동은 ω² − Ω²다.
            flap = [5.5850, 24.2733]
            expected = [sqrt(flap[1]^2 - 16), flap[1], sqrt(flap[2]^2 - 16), flap[2]]
            @test result.modal.frequencies_hz .* (2 * pi / unit_rad_s) ≈ expected rtol = 5e-3
            @test occursin("standing frame", solid3d_modal_summary(result))
            @test any(entry -> entry.name == "analysis.rotating_frame", result.decisions.decisions)
            @test occursin("VECTORS mode_4_imaginary double", read(joinpath(directory, "modes.vtk"), String))
        end
    end

    @testset "아직 못 푸는 경우는 오류를 낸다" begin
        params = base()
        params["part"] = Any[Dict{String, Any}("name" => "blade")]
        @test_throws "an assembly" run_modal(params)
        params = base()
        params["load"] = Any[Dict{String, Any}("face" => "x_max", "force" => [0.0, 0.0, 1.0])]
        params["analysis"] = Dict{String, Any}("frequency_range" => [1.0, 10.0])
        @test_throws "a harmonic response" run_solid3d_harmonic_case(NuriCore.Case("blade", "solid3d_harmonic", params))
        @test_throws "a random vibration" run_case(NuriCore.Case("blade", "solid3d_random", params))
    end
end

end
