# 작업 310g: Nonlinear Inductor의 표, 역함수, 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "nonlinear_inductor_fixtures.jl"))

@testset "310g Electrical Nonlinear Inductor" begin
    @testset "1. 자속-전류 관계" begin
        linear = NonlinearInductor(; parameterization=:linear, inductance_H=2e-4, turns=10)
        # i_L = N_w Φ/L.
        @test nonlinear_inductor_current(linear, 1e-5) ≈ 0.5
        saturation = NonlinearInductor()
        # 포화 전류 i_sat = Φ_sat N_w/L = 0.65 A. 그 위 기울기 N_w/L_sat.
        @test nonlinear_inductor_current(saturation, 1.3e-5) ≈ 0.65
        @test nonlinear_inductor_current(saturation, 2.3e-5) ≈ 0.65 + 1e-5 * 10 / 1e-4
        @test nonlinear_inductor_current(saturation, -2.3e-5) ≈ -(0.65 + 1e-5 * 10 / 1e-4)
        table = NonlinearInductor(; parameterization=:flux_current)
        @test nonlinear_inductor_current(table, -2e-5) ≈ -1.28
        @test length(table.flux_table_Wb) == 11
        bh = NonlinearInductor(; parameterization=:bh)
        # B 0.81 T → Φ = 0.81·1.6e-5, H 200 A/m → i = 200·0.032/10.
        @test nonlinear_inductor_current(bh, 0.81 * 1.6e-5) ≈ 0.64
        @test initial_states(NonlinearInductor(; parameterization=:flux_current, initial_current_A=0.64))[1] ≈ 1.29e-5
        @test initial_states(NonlinearInductor(; initial_spec=:flux, initial_flux_Wb=3e-6))[1] == 3e-6
        @test_throws ArgumentError NonlinearInductor(; saturated_inductance_H=3e-4)
        @test_throws ArgumentError NonlinearInductor(; parameterization=:flux_current, fluxes_Wb=[0, 2, 1, 3, 4, 5])
        @test_throws ArgumentError NonlinearInductor(; parameterization=:flux_current, currents_A=[1, 2, 3],
            fluxes_Wb=[1, 2, 3])
        @test_throws ArgumentError NonlinearInductor(; parameterization=:hysteresis)
    end

    @testset "2. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "l", "type" => "nonlinear_inductor", "nodes" => ["p", "n"],
            "parameterization" => "linear", "L" => 1e-3, "Nw" => 5)
        component = NuriNetwork.network_component_from_params(params)
        @test nonlinear_inductor_current(component, 2e-4) ≈ 1.0
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalNonlinearInductorFixtures.INDUCTOR_CASE_NAMES
            case = ElectricalNonlinearInductorFixtures.INDUCTOR_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalNonlinearInductorFixtures.inductor_reference_outputs(name, times_s)
            system = ElectricalNonlinearInductorFixtures.inductor_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10,
                absolute_tolerance=case.absolute_tolerance); t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalNonlinearInductorFixtures.inductor_relative_error(outputs, reference) <= 1e-8
        end
    end
end
