# 작업 310z: Piezo Stack의 집중 계수, 조립, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "piezo_stack_fixtures.jl"))

@testset "310z Electrical Piezo Stack" begin
    @testset "1. 집중 계수" begin
        sheet = piezo_stack_coefficients()
        # 데이터시트 기본: k = F_b/x₀, α = F_b/V₀, C_S = C_T − α²/k.
        @test sheet.stiffness_N_m ≈ 1e8
        @test sheet.force_factor_N_V ≈ 3800 / 120
        @test sheet.clamped_capacitance_F ≈ 13e-6 - (3800 / 120)^2 / 1e8
        material = piezo_stack_coefficients(; parameterization=:material)
        # 자유 변위 α V/k = N d V, 자유 용량 C_S + α²/k = N ε A/t.
        @test material.force_factor_N_V * 100 / material.stiffness_N_m ≈ 50 * 500e-12 * 100
        @test material.clamped_capacitance_F + material.force_factor_N_V^2 / material.stiffness_N_m ≈
            50 * 2.124e-8 * 100e-6 / 0.3e-3
        @test_throws ArgumentError piezo_stack_coefficients(; capacitance_F=1e-6)
        @test_throws ArgumentError piezo_stack_coefficients(; parameterization=:table)
        @test_throws ArgumentError piezo_stack_coefficients(; parameterization=:material, layers=0)
    end

    @testset "2. 질량·감쇠 조립" begin
        bare = PiezoStack()
        @test length(NuriNetwork.composite_parts(bare)) == 1
        tuned = PiezoStack(; resonant_frequency_Hz=20e3, quality_factor=10)
        @test tuned.mass_kg ≈ 1e8 / (2pi * 20e3)^2
        @test tuned.damping_N_s_m ≈ sqrt(tuned.mass_kg * 1e8) / 10
        parts = NuriNetwork.composite_parts(tuned)
        @test length(parts) == 3
        @test parts[2][3] == (4,)
        @test parts[3][3] == (4, 3)
    end

    @testset "3. 정적 자유 변위" begin
        # 부하 없이 일정 전압 V₀ (용량 처음 전압도 V₀)이면 자유 변위 x₀ (감쇠로 진동이 사라진 뒤).
        network = PhysicalNetwork()
        add_component!(network, "source", DCVoltageSource(; voltage_V=120), "p", "ground")
        add_component!(network, "stack", PiezoStack(; resonant_frequency_Hz=20e3, quality_factor=0.5,
            initial_voltage_V=120), "p",
            "ground", "ground", "r")
        add_component!(network, "motion", TranslationalMotionSensor(), "r", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        result = simulate(system, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-14); t_end=2e-3, n_steps=10)
        @test result.outputs["net"][2, end] ≈ 0.038e-3 rtol = 1e-6
    end

    @testset "4. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "p", "type" => "piezo_stack", "nodes" => ["p", "n", "c", "r"],
            "parameterization" => "material", "layers" => 20)
        stack = NuriNetwork.network_component_from_params(params)
        @test stack.core.stiffness_N_m ≈ 100e-6 / (19e-12 * 20 * 0.3e-3)
    end

    @testset "5. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalPiezoStackFixtures.PIEZO_CASE_NAMES
            case = ElectricalPiezoStackFixtures.PIEZO_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalPiezoStackFixtures.piezo_reference_outputs(name, times_s)
            system = ElectricalPiezoStackFixtures.piezo_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalPiezoStackFixtures.piezo_relative_error(result.outputs["net"], reference) <= 6e-10
        end
    end
end
