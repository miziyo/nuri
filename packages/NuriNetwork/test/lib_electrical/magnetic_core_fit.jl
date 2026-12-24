# 작업 312s: Magnetic Core의 자기 특성 (데이터시트)·Saturated BH 표 방식 JA 맞춤.

@testset "312s Magnetic Core datasheet and B-H table parameterizations" begin
    mu0 = NuriNetwork.MAGNETIC_CONSTANT_WB_M_A
    @testset "1. 고리 적분은 Simscape 고리와 같다 (같은 JA 값)" begin
        # PC 측정 (docs/problems/312r-pc-probe.md 1절): Simscape가 기본 데이터시트에서 맞춘 JA 값과 그 고리.
        branch = NuriNetwork.ee_core_rising_branch((1.25 / mu0, 75.0416, 1.029205e-4, 0.001, 160.0730), 3000.0)
        remanence_T, coercivity_A_m = NuriNetwork.ee_core_remanence_coercivity(branch)
        @test isapprox(remanence_T, 0.7188; atol=5e-5)
        @test isapprox(coercivity_A_m, 138.6; atol=0.05)
    end

    @testset "2. 데이터시트 값을 지나는 JA 값" begin
        core = MagneticCore(; parameterization=:magnetic_characteristics)
        @test isapprox(core.saturation_magnetization_A_m, 1.25 / mu0; rtol=1e-14)
        @test core.reversible_coefficient == 0.001
        @test core.interdomain_coupling == 0.0
        branch = NuriNetwork.ee_core_rising_branch((core.saturation_magnetization_A_m, core.shape_A_m, 0.0, 0.001,
            core.bulk_coupling_A_m), 3000.0)
        remanence_T, coercivity_A_m = NuriNetwork.ee_core_remanence_coercivity(branch)
        @test isapprox(remanence_T, 0.68; rtol=1e-8)
        @test isapprox(coercivity_A_m, 151.0; rtol=1e-8)
        # PC 측정: 값은 거의 B_r/B_m과 H_m/H_c에만 달려 있다 (B를 2배로 하면 a, k 그대로, H를 2배로 하면 2배).
        # B = μ₀(H + M)의 μ₀H 항 (H_m에서 0.004 T)은 이 비례를 따르지 않아 정확히 같지는 않다 (차이 3e-4).
        scaled_b = MagneticCore(; parameterization=:magnetic_characteristics, remanence_T=1.36,
            saturation_flux_density_T=2.5)
        @test isapprox(scaled_b.shape_A_m, core.shape_A_m; rtol=1e-3)
        scaled_h = MagneticCore(; parameterization=:magnetic_characteristics, coercivity_A_m=302,
            saturation_field_A_m=6000)
        @test isapprox(scaled_h.bulk_coupling_A_m, 2 * core.bulk_coupling_A_m; rtol=1e-3)
        @test_throws ArgumentError MagneticCore(; parameterization=:magnetic_characteristics, remanence_T=1.3)
        @test_throws ArgumentError MagneticCore(; parameterization=:magnetic_characteristics, coercivity_A_m=4000)
        @test_throws ArgumentError MagneticCore(; parameterization=:datasheet)
    end

    @testset "3. 모의한 고리가 데이터시트 값을 지난다 (부품 식, 1 Hz 준정적)" begin
        core = MagneticCore(; parameterization=:magnetic_characteristics)
        length_m = core.path_length_m
        network = PhysicalNetwork()
        add_component!(network, "drive", ControlledMMFSource(), "n", "ground")
        add_component!(network, "core", core, "n", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "drive_signal", SineWave(; amplitude=3000 * length_m, frequency_Hz=1))
        connect!(system, ("drive_signal", 1), ("net", 1))
        steps = 20000
        result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-10); t_end=1.25,
            n_steps=steps)
        outputs = result.outputs["net"]
        times_s = range(0, 1.25; length=steps + 1)
        falling = findall(t -> 0.25 <= t <= 0.75, times_s)
        fields = outputs[1, falling]
        densities = outputs[2, falling]
        # 내려가는 가지: H는 줄고 B도 준다. 뒤집어 보간한다.
        remanence_T = NuriNetwork.ee_linear_extrapolate(reverse(fields), reverse(densities), 0.0)
        coercivity_A_m = -NuriNetwork.ee_linear_extrapolate(reverse(densities), reverse(fields), 0.0)
        @test isapprox(remanence_T, 0.68; rtol=1e-3)
        @test isapprox(coercivity_A_m, 151.0; rtol=1e-3)
    end

    @testset "4. Saturated BH 표 맞춤" begin
        fields = NuriNetwork.EE_CORE_DEFAULT_BH_FIELDS_A_M
        densities = NuriNetwork.EE_CORE_DEFAULT_BH_DENSITIES_T
        core = MagneticCore(; parameterization=:bh_curve)
        @test isapprox(core.saturation_magnetization_A_m, 1.25 / mu0; rtol=1e-14)
        branch = NuriNetwork.ee_core_rising_branch((core.saturation_magnetization_A_m, core.shape_A_m,
            core.interdomain_coupling, 0.001, core.bulk_coupling_A_m), 3000.0)
        errors = [NuriNetwork.ee_core_falling_density(branch, H) - B for (H, B) in zip(fields, densities)]
        # 맞춘 고리와 표의 차이 (B_m 대비). JA 모델이 표 모양을 다 따르지 못한다: 가장 큰 차이는 고리 끝
        # (H_m에서 1.222 T, 표 1.25 T, 2.3 %), 제곱 평균 1.5 %.
        @test maximum(abs, errors) / 1.25 <= 0.03
        @test sqrt(sum(abs2, errors) / length(errors)) / 1.25 <= 0.02
        @test_throws ArgumentError MagneticCore(; parameterization=:bh_curve, bh_fields_A_m=[0.0, 1, 2],
            bh_densities_T=[0.0, 1, 2])
        @test_throws ArgumentError MagneticCore(; parameterization=:bh_curve, bh_fields_A_m=[-2.0, -1, 1, 2],
            bh_densities_T=[-1.0, 0.5, 0.4, 1])
    end

    @testset "5. 케이스 파일 키" begin
        core = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "core", "type" => "magnetic_core",
            "nodes" => ["n", "ground"], "parameterization" => "bh_curve",
            "bh_fields_A_m" => Any[-3000, -147, 0, 400, 3000], "bh_densities_T" => Any[-1.25, 0, 0.7, 1.1, 1.25]),
            "magnetic_core")
        @test core isa MagneticCore
        @test isapprox(core.saturation_magnetization_A_m, 1.25 / mu0; rtol=1e-14)
    end
end
