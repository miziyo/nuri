# 작업 310i: Nonlinear Reluctance, Eddy Current의 식, 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "magnetic_elements_fixtures.jl"))

@testset "310i Electrical Nonlinear Reluctance·Eddy Current" begin
    @testset "1. 식과 검사" begin
        table = NonlinearReluctance()
        # H 200 A/m → mmf 6.4 A, B 1.25 T → φ 2e-5 Wb. 음수는 원점 대칭.
        @test nonlinear_reluctance_flux(table, 6.4)[1] ≈ 2e-5
        @test nonlinear_reluctance_flux(table, -6.4)[1] ≈ -2e-5
        @test nonlinear_reluctance_flux(table, 3.2)[2] ≈ 1.25 * 1.6e-5 / 6.4
        linear = NonlinearReluctance(; parameterization=:linear, relative_permeability=1000)
        @test nonlinear_reluctance_flux(linear, 1.0)[2] ≈ 4pi * 1e-7 * 1000 * 1.6e-5 / 0.032
        saturation = NonlinearReluctance(; parameterization=:saturation_point)
        knee_A = 1.5 / (4pi * 1e-7 * 5000) * 0.032
        @test nonlinear_reluctance_flux(saturation, knee_A)[1] ≈ 1.5 * 1.6e-5
        @test nonlinear_reluctance_flux(saturation, 2knee_A)[2] ≈ 4pi * 1e-7 * 1.6e-5 / 0.032
        @test_throws ArgumentError NonlinearReluctance(; flux_densities_T=[0, 1, 0.5, 1.2, 1.3, 1.4])
        @test_throws ArgumentError NonlinearReluctance(; parameterization=:hysteresis)
        eddy = EddyCurrent(; initial_loop_flux_Wb=2e-6)
        @test initial_states(eddy) == [2e-6]
        @test component_states(eddy) == 1
        @test_throws ArgumentError EddyCurrent(; conductance_S=0)
        @test_throws ArgumentError EddyCurrent(; parallel_permeance_H=-1)
    end

    @testset "2. 케이스 파일 등록" begin
        reluctance = Dict{String, Any}("name" => "r", "type" => "nonlinear_reluctance", "nodes" => ["N", "S"],
            "parameterization" => "linear", "mur" => 2000)
        component = NuriNetwork.network_component_from_params(reluctance)
        @test nonlinear_reluctance_flux(component, 1.0)[2] ≈ 4pi * 1e-7 * 2000 * 1.6e-5 / 0.032
        eddy = Dict{String, Any}("name" => "e", "type" => "eddy_current", "nodes" => ["N", "S"], "G_eddy" => 0.5)
        @test NuriNetwork.network_component_from_params(eddy).conductance_S == 0.5
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalMagneticElementsFixtures.MAGNETIC_CASE_NAMES
            case = ElectricalMagneticElementsFixtures.MAGNETIC_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalMagneticElementsFixtures.magnetic_reference_outputs(name, times_s)
            system = ElectricalMagneticElementsFixtures.magnetic_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10,
                absolute_tolerance=case.absolute_tolerance); t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            # 맴돌이는 강성 (P G ≈ 1e-6 s)이라 DOPRI5 한계를 넓힌다 (벤치 주석).
            limit = startswith(name, "E") ? 2e-6 : 1e-8
            @test ElectricalMagneticElementsFixtures.magnetic_relative_error(outputs, reference) <= limit
        end
    end
end
