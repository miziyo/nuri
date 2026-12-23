# 작업 311v·311w: Nonlinear Transformer (2권선·3권선)의 구성, Smooth·히스테리시스 자화, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "nonlinear_transformer_fixtures.jl"))

@testset "311v·311w Electrical Nonlinear Transformer" begin
    @testset "1. 구성" begin
        combined = NonlinearTransformer(; primary_turns=100, secondary_turns=250)
        @test combined.turns_ratio ≈ 0.4
        @test isnothing(combined.secondary)
        @test length(NuriNetwork.composite_parts(combined)) == 5
        separate = NonlinearTransformer(; winding_parameterization=:separate, secondary_resistance_Ohm=1.1)
        @test separate.secondary.resistance_Ohm == 1.1
        @test length(NuriNetwork.composite_parts(separate)) == 7
        three = ThreeWindingNonlinearTransformer(; tertiary_turns=40)
        @test three.tertiary_ratio ≈ 2.5
        @test length(NuriNetwork.composite_port_domains(three)) == 6
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError NonlinearTransformer(; winding_parameterization=:split)
        @test_throws ArgumentError NonlinearTransformer(; primary_turns=0)
        @test_throws ArgumentError NonlinearTransformer(; magnetizing_resistance_Ohm=0)
        @test_throws ArgumentError ThreeWindingNonlinearTransformer(; tertiary_leakage_inductance_H=-1)
    end

    @testset "3. 케이스 파일 등록" begin
        transformer = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "nonlinear_transformer", "nodes" => ["a", "b", "c", "d"], "winding_parameterization" => "separate",
            "parameterization" => "linear", "secondary_turns" => 300))
        @test transformer.turns_ratio ≈ 1 / 3
        @test transformer.secondary isa NuriNetwork.EEWindingSeries
        three = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "t",
            "type" => "three_winding_nonlinear_transformer", "nodes" => ["a", "b", "c", "d", "e", "f"],
            "tertiary_turns" => 50))
        @test three.tertiary_ratio ≈ 2
    end

    @testset "4. Smooth 보간 (311w)" begin
        # makima는 직선 자료를 그대로 지나고, 표 밖은 끝 마디 기울기로 늘린다.
        line = NuriNetwork.ee_makima_slopes([-2.0, -1, 0, 1, 2], [-4.0, -2, 0, 2, 4])
        @test all(line .≈ 2)
        table = NonlinearInductor(; parameterization=:flux_current, interpolation=:smooth)
        @test nonlinear_inductor_current(table, 1.29e-5) ≈ 0.64
        @test nonlinear_inductor_current(table, -2e-5) ≈ -1.28
        @test length(table.current_slopes_A_Wb) == 11
        outside = nonlinear_inductor_current(table, 3e-5) - nonlinear_inductor_current(table, 2.9e-5)
        @test outside ≈ table.current_slopes_A_Wb[end] * 1e-6
        @test initial_states(NonlinearInductor(; parameterization=:flux_current, interpolation=:smooth,
            initial_current_A=0.64))[1] ≈ 1.29e-5
        @test_throws ArgumentError NonlinearInductor(; interpolation=:cubic)
    end

    @testset "5. 히스테리시스 (311w)" begin
        saturation, shape = NuriNetwork.ee_anhysteretic_shape(0.005, 1.49, 1000)
        @test shape ≈ 111.7431 atol = 1e-4
        @test saturation ≈ 3 * (0.005 / (4pi * 1e-7) - 1) * shape
        inductor = NonlinearInductor(; parameterization=:hysteresis, initial_flux_density_T=0.5, initial_field_strength_A_m=10)
        @test NuriNetwork.component_states(inductor) == 2
        @test initial_states(inductor) ≈ [10, 0.5 / (4pi * 1e-7) - 10]
        model = inductor.hysteresis
        # 원점, 오르는 방향: D = 0이라 dM/dH = c M'(0) = c M_s/(3a).
        @test NuriNetwork.jiles_atherton_slope(model, 0.0, 0.0, 1.0) ≈ 0.1 * model.saturation_magnetization_A_m /
            (3 * model.shape_A_m)
        @test NuriNetwork.jiles_atherton_slope(model, 100.0, 0.0, 1.0) > NuriNetwork.jiles_atherton_slope(model, 100.0, 0.0, -1.0)
        @test_throws ArgumentError NonlinearInductor(; parameterization=:hysteresis, reversible_coefficient=1)
        @test_throws ArgumentError NonlinearInductor(; parameterization=:hysteresis, anhysteretic_flux_density_T=1e-4)
        registered = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "l",
            "type" => "nonlinear_inductor", "nodes" => ["a", "b"], "parameterization" => "hysteresis", "K" => 300,
            "interpolation_option" => "smooth"))
        @test registered.hysteresis.bulk_coupling_A_m == 300
    end

    @testset "6. 기준해 비교 (BDF)" begin
        for name in ("saturation_point", "loaded_three", "bh_smooth", "hysteresis_minor")
            case = ElectricalNonlinearTransformerFixtures.NONLINEAR_TRANSFORMER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalNonlinearTransformerFixtures.nonlinear_transformer_reference(name, times_s)[1:(end - 2), :]
            system = ElectricalNonlinearTransformerFixtures.nonlinear_transformer_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalNonlinearTransformerFixtures.nonlinear_transformer_relative_error(result.outputs["net"],
                reference) <= 5e-7
        end
    end
end
