# 기체의 복사 (P1 근사) 시험: 두 벽 사이의 정확한 해, 단열 벽의 균형, 케이스 파일.
import TOML

@testset "기체의 복사" begin
    root = normpath(joinpath(@__DIR__, "..", "..", ".."))
    table(pairs...) = Dict{String, Any}(pairs...)
    sigma = NuriFlow3D.STEFAN_BOLTZMANN
    side_m, cell_m = 0.1, 0.0025

    # 한 변 100 mm의 통. 왼쪽 벽 500 K, 오른쪽 벽 300 K. 중력이 아주 약해서 공기는 멈춰 있는 것과 같다.
    wall(name, face, level) = table("name" => name, "faces" => ["flow.side.$(face)"], "kind" => "temperature", "temperature" => level)
    plates(absorption, conductivity; mirrored=String[], emissivity=1.0, changes...) =
        merge(table("fluid" => table("viscosity" => 1e-5, "density" => 1.0, "conductivity" => conductivity, "specific_heat" => 1.0, "expansion" => 1e-3),
                    "geometry" => table("step" => "examples/openfoam_tutorials/shapes/cavity.step"), "symmetry" => table("faces" => ["flow.start", "flow.end", mirrored...]),
                    "temperature" => table("gravity" => [0.0, -1e-6, 0.0], "initial" => 400.0), "radiation" => table("absorption" => absorption, "emissivity" => emissivity),
                    "heat" => Any[wall("hot", "left", 500.0), wall("cold", "right", 300.0)], "grid" => table("cell_size" => cell_m),
                    "turbulence" => table("model" => "none")), table((String(key) => value for (key, value) in changes)...))
    make(params; settings...) = begin
        plan = NuriFlow3D.plan_internal_flow(params; base_directory=root)
        simulation = InternalFlowSimulation(plan.region, cell_m; nu=plan.nu, density=plan.density, reference_velocity=1.0, reference_length=side_m, settings...)
        NuriFlow3D.add_buoyant_heat!(simulation, plan.heat.boundaries; conductivity=plan.heat.conductivity, specific_heat=1.0, expansion=0.0,
                                     reference_temperature=400.0, initial_temperature=400.0, gravity=(0.0, 0.0, 0.0))
        add_radiation!(simulation; plan.heat.radiation...)
    end

    @testset "온도가 고른 기체 (정확한 해)" begin
        for (absorption, emissivity) in ((10.0, 1.0), (30.0, 0.6))
            simulation = make(plates(absorption, 1.0; mirrored=["flow.side.bottom", "flow.side.top"], emissivity))
            radiation = simulation.heat.radiation
            # G = G₀ + A cosh(m x) + B sinh(m x), m = √3 a. 벽에서 G ∓ r Γ G' = 4σT⁴, r = 2(2 − ε)/ε, Γ = 1/(3a)
            m, middle = sqrt(3) * absorption, 4 * sigma * 400.0^4
            slip = 2 * (2 - emissivity) / emissivity * m / (3 * absorption)
            c, s = cosh(m * side_m), sinh(m * side_m)
            a, b = [1.0 -slip; c + slip * s s + slip * c] \ [4 * sigma * 500.0^4 - middle, 4 * sigma * 300.0^4 - middle]
            places = [NuriFlow3D.cell_center(simulation.grid, cell)[1] for cell in only(simulation.heat.level_cells)]
            exact = @. middle + a * cosh(m * places) + b * sinh(m * places)
            @test maximum(abs, radiation.incident .- exact) < 0.003 * maximum(exact)
            solution = NuriFlow3D.buoyant_solution(simulation)
            area = sum(patch.area_m2 for patch in simulation.heat.mesh.patches if patch.boundary == 1)
            @test solution.wall_radiation_W[1] / area ≈ -m * b / (3 * absorption) rtol = 0.01
            @test solution.wall_radiation_W[2] / area ≈ m * (a * s + b * c) / (3 * absorption) rtol = 0.01
        end
    end

    @testset "복사로만 전하는 열과 단열 벽" begin
        # 전도가 거의 없으면 두 벽 사이의 열유속은 4σ(T₁⁴ − T₂⁴)/(r₁ + r₂ + 3aL)이다. 위아래의 단열 벽은 받은 만큼 내보낸다.
        result = run_flow3d(plates(10.0, 1e-5; time=table("end_time" => 3000.0)); base_directory=root)
        report = Dict(result.report)
        area = sum(patch.area_m2 for patch in result.simulation.heat.mesh.patches if patch.boundary == 1)
        exact = 4 * sigma * (500.0^4 - 300.0^4) / (2 + 2 + 3 * 10.0 * side_m)
        conduction = 1e-5 * 200.0 / side_m
        @test (report["hot_radiation_W"] + report["hot_heat_W"]) / area ≈ exact + conduction rtol = 0.01
        @test report["cold_radiation_W"] + report["cold_heat_W"] ≈ -(report["hot_radiation_W"] + report["hot_heat_W"]) rtol = 0.01
        @test abs(report["insulated_radiation_W"] + report["insulated_heat_W"]) < 1e-6 * exact * area
        @test abs(report["heat_balance_W"]) < 0.01 * exact * area
        # 되돌려 주지 않는 단열 벽에서는 받은 열이 사라진다. 두 벽의 열이 서로 맞지 않는다.
        lossy = plates(10.0, 1e-5; time=table("end_time" => 3000.0))
        lossy["radiation"]["reradiates"] = false
        lost = Dict(run_flow3d(lossy; base_directory=root).report)
        @test lost["insulated_heat_W"] == 0
        @test abs(lost["heat_balance_W"]) < 0.01 * exact * area
    end

    @testset "벽 옆만 나눈 격자" begin
        # 온도가 고른 기체의 정확한 해를 나눈 격자에서도 얻는다. 벽의 복사열은 고르게 나눈 격자의 값과 같다.
        case = plates(30.0, 1.0; mirrored=["flow.side.bottom", "flow.side.top"], emissivity=0.6)
        uniform = make(case)
        refined = make(case; turbulence=true, refinement=WallRefinement(; levels=1, layer_cells=4))
        @test length(refined.heat.radiation.incident) == sum(length, refined.heat.level_cells) > length(uniform.heat.radiation.incident)
        expected = NuriFlow3D.buoyant_solution(uniform).wall_radiation_W
        @test NuriFlow3D.buoyant_solution(refined).wall_radiation_W[1:2] ≈ expected[1:2] rtol = 0.005
        # 더운 벽과 찬 벽 사이에서 도는 난류의 공기: 더운 벽에서 나온 열이 모두 찬 벽으로 간다.
        # 더운 벽의 열 (W)은 고르게 1.25 mm 칸으로 나눈 답과 같다. 그 답은 오래 걸려서 benchmarks/long_wall_refinement.jl box2d가 다시 푼다.
        result = run_flow3d(TOML.parsefile(joinpath(root, "examples", "openfoam_tutorials", "radiating_box.toml")); base_directory=root)
        report = Dict(result.report)
        passed = report["hot_heat_W"] + report["hot_radiation_W"]
        @test abs(passed + report["cold_heat_W"] + report["cold_radiation_W"]) < 0.01 * passed
        @test report["hot_heat_W"] ≈ 0.09238 rtol = 0.05
        @test report["hot_radiation_W"] ≈ 0.19214 rtol = 0.02
    end

    @testset "잘못된 값" begin
        still = plates(10.0, 1.0)
        delete!(still["fluid"], "expansion")
        delete!(still, "temperature")
        @test_throws "needs [fluid] expansion" NuriFlow3D.plan_internal_flow(still; base_directory=root)
        unknown = plates(10.0, 1.0)
        unknown["radiation"]["scattering"] = 1.0
        @test_throws "unknown keys scattering" NuriFlow3D.plan_internal_flow(unknown; base_directory=root)
        unknown["radiation"] = table("emissivity" => 0.5)
        @test_throws "needs the absorption" NuriFlow3D.plan_internal_flow(unknown; base_directory=root)
        @test_throws "emissivity" make(plates(10.0, 1.0; emissivity=1.5))
        @test_throws "absorption" make(plates(-1.0, 1.0))
    end
end
