# 작업 310q: SPICE NJFET·PJFET의 매개변수, 채널 식, 합성 구조, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "spice_jfet_fixtures.jl"))

@testset "310q Electrical SPICE NJFET·PJFET" begin
    @testset "1. 매개변수와 구조" begin
        njfet = SpiceNJFET()
        @test njfet.core.polarity == 1
        @test SpicePJFET().core.polarity == -1
        @test SpicePJFET().core.threshold_V == -2
        # 면적: BETA, IS × AREA·SCALE, RD, RS ÷ AREA·SCALE.
        scaled = SpiceNJFET(; area=2, scale=3, BETA=1e-3, IS=1e-15, RD=6, RS=1.2)
        @test scaled.core.beta_A_V2 ≈ 6e-3
        @test scaled.core.saturation_current_A ≈ 6e-15
        @test scaled.drain_resistance_Ohm ≈ 1
        @test scaled.source_resistance_Ohm ≈ 0.2
        # 온도: IS(T) = IS r^(XTI/N) exp((r − 1) EG/U), β에는 온도 보정이 없다 (Simscape).
        # U는 옛 SPICE 상수로 계산한다.
        hot = SpiceNJFET(; TOFFSET=30, XTI=3, N=1.5)
        ratio = 330.15 / 300.15
        emission_V = 1.5 * NuriNetwork.ee_spice_thermal_voltage_V(330.15)
        @test hot.core.saturation_current_A ≈ 1e-14 * ratio^2 * exp((ratio - 1) * 1.11 / emission_V)
        @test hot.core.beta_A_V2 ≈ 1e-4
        @test SpiceNJFET(; TOFFSET=30, beta_temperature_scaling=true).core.beta_A_V2 ≈ 1e-4 * ratio
        @test SpiceNJFET(; temperature=:fixed, TFIXED=350).core.emission_V ≈ NuriNetwork.ee_spice_thermal_voltage_V(350)
        # 합성 부품: RD = RS = 0이면 저항 부품이 없다.
        @test length(NuriNetwork.composite_parts(SpiceNJFET(; RD=0, RS=0))) == 1
        @test length(NuriNetwork.composite_parts(njfet)) == 3
        charged = SpiceNJFET(; junction_capacitance=true, CGS=1e-12, CGD=1e-12, initial_condition=true, ICVGS=-1,
            ICVDS=3)
        @test component_states(charged.core) == 2
        @test component_internals(charged.core) == 2
        @test initial_states(charged.core) == [-1.0, -4.0]
        @test component_states(njfet.core) == 0
        @test_throws ArgumentError SpiceNJFET(; junction_capacitance=true)
        @test_throws ArgumentError SpiceNJFET(; FC=0.97)
        @test_throws ArgumentError SpiceNJFET(; M=1)
        @test_throws ArgumentError SpiceNJFET(; temperature=:ambient)
        @test_throws ArgumentError SpiceNJFET(; polarity=:x)
    end

    @testset "2. 채널 식" begin
        core = SpiceNJFET(; BETA=1e-3, VTO=-2, LAMBDA=0.05).core
        # 포화: β (v_gs − VTO)² (1 + λ v_ds).
        @test spice_jfet_channel_A(core, -1.0, 5.0)[1] ≈ 1e-3 * 1.25
        # 선형: β v_ds (2 (v_gs − VTO) − v_ds) (1 + λ v_ds).
        @test spice_jfet_channel_A(core, 0.0, 1.0)[1] ≈ 1e-3 * 3 * 1.05
        @test spice_jfet_channel_A(core, -3.0, 5.0)[1] == 0
        # 역방향은 드레인·소스를 바꾼 값의 음수다: I(v_gs, v_ds) = −I(v_gd, −v_ds).
        for (gs, ds) in ((-1.0, -0.5), (-1.0, -3.0), (0.5, -1.0))
            @test spice_jfet_channel_A(core, gs, ds)[1] ≈ -spice_jfet_channel_A(core, gs - ds, -ds)[1]
        end
        # 해석 미분과 중심 차분 (네 영역).
        h = 1e-7
        for (gs, ds) in ((-1.0, 5.0), (0.0, 1.0), (-1.0, -0.5), (-1.0, -3.0))
            _, slope_gs, slope_ds = spice_jfet_channel_A(core, gs, ds)
            @test slope_gs ≈ (spice_jfet_channel_A(core, gs + h, ds)[1] - spice_jfet_channel_A(core, gs - h, ds)[1]) /
                (2h) rtol = 1e-6
            @test slope_ds ≈ (spice_jfet_channel_A(core, gs, ds + h)[1] - spice_jfet_channel_A(core, gs, ds - h)[1]) /
                (2h) rtol = 1e-6
        end
        # 영역 경계 v_ds = v_gs − VTO에서 값이 이어진다.
        @test spice_jfet_channel_A(core, -1.0, 1.0 - 1e-9)[1] ≈ spice_jfet_channel_A(core, -1.0, 1.0 + 1e-9)[1] rtol = 1e-7
    end

    @testset "3. 케이스 파일 등록" begin
        njfet = Dict{String, Any}("name" => "j", "type" => "spice_njfet", "nodes" => ["g", "d", "s"], "BETA" => 2e-3,
            "AREA" => 2)
        @test NuriNetwork.network_component_from_params(njfet).core.beta_A_V2 ≈ 4e-3
        pjfet = Dict{String, Any}("name" => "j", "type" => "spice_pjfet", "nodes" => ["g", "d", "s"],
            "temperature" => "fixed", "TFIXED" => 320)
        @test NuriNetwork.network_component_from_params(pjfet).core.polarity == -1
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalSpiceJFETFixtures.SPICE_JFET_CASE_NAMES
            case = ElectricalSpiceJFETFixtures.SPICE_JFET_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSpiceJFETFixtures.spice_jfet_reference_outputs(name, times_s)
            system = ElectricalSpiceJFETFixtures.spice_jfet_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-14);
                t_end=case.stop_s, n_steps=case.steps)
            error = ElectricalSpiceJFETFixtures.spice_jfet_relative_error(result.outputs["net"][1:2, :], reference)
            @test error <= 2e-9
        end
    end
end
