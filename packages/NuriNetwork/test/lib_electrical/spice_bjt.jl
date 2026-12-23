# 작업 310p: SPICE NPN·PNP의 매개변수, 정적 식, 전하 식, 합성 구조, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "spice_bjt_fixtures.jl"))

@testset "310p Electrical SPICE NPN·PNP" begin
    @testset "1. 매개변수와 구조" begin
        npn = SpiceNPN()
        @test npn.core.polarity == 1
        @test SpicePNP().core.polarity == -1
        # 면적: IS × AREA·SCALE, 저항 ÷ AREA·SCALE.
        scaled = SpiceNPN(; area=2, scale=3, IS=1e-15, RB=6, RE=0.6, RC=1.2)
        @test scaled.core.saturation_current_A ≈ 6e-15
        @test scaled.core.base_resistance_Ohm ≈ 1
        @test scaled.emitter_resistance_Ohm ≈ 0.1
        @test scaled.collector_resistance_Ohm ≈ 0.2
        # 온도: IS(T) = IS r^XTI exp((r − 1) EG/U_T), β(T) = β r^XTB.
        hot = SpiceNPN(; TOFFSET=30, XTB=2)
        ratio = 330.15 / 300.15
        @test hot.core.saturation_current_A ≈ 1e-16 * ratio^3 * exp((ratio - 1) * 1.11 /
            NuriNetwork.ee_spice_thermal_voltage_V(330.15))
        @test hot.core.forward_beta ≈ 100 * ratio^2
        @test SpiceNPN(; temperature=:fixed, TFIXED=350).core.forward_emission_V ≈
            NuriNetwork.ee_spice_thermal_voltage_V(350)
        # 합성 부품: RE = RC = 0이면 저항 부품이 없다.
        @test length(NuriNetwork.composite_parts(SpiceNPN(; RE=0, RC=0))) == 1
        @test length(NuriNetwork.composite_parts(npn)) == 3
        # 전하 상태: u_be, u_bc, [u_bx], [u_cs].
        charged = SpiceNPN(; junction_capacitance=true, CJE=1e-12, CJC=1e-12, XCJC=0.5, CJS=1e-12)
        @test component_states(charged.core) == 4
        @test component_internals(charged.core) == 5
        merged = SpiceNPN(; junction_capacitance=true, CJE=1e-12, CJC=1e-12, XCJC=0.5, RB=0)
        @test component_states(merged.core) == 2
        @test merged.core.bc_fraction == 1
        @test initial_states(SpiceNPN(; junction_capacitance=true, CJE=1e-12, CJC=1e-12, initial_condition=true,
            ICVBE=0.7, ICVCE=2).core) == [0.7, -1.3]
        @test_throws ArgumentError SpiceNPN(; junction_capacitance=true)
        @test_throws ArgumentError SpiceNPN(; RBM=2, RB=1)
        @test_throws ArgumentError SpiceNPN(; FC=0.97)
        @test_throws ArgumentError SpiceNPN(; MJE=1)
        @test_throws ArgumentError SpiceNPN(; temperature=:ambient)
        @test_throws ArgumentError SpiceNPN(; polarity=:x)
    end

    @testset "2. 정적 식과 전하 식" begin
        core = SpiceNPN(; IS=1e-14, GMIN=0).core
        # 이상 순방향 (VAF·IKF 무한): I_C = I_bef/q_b, I_B = I_bef/BF, q_b ≈ 1.
        static = spice_bjt_static(core, 0.7, -2.0)
        @test static.qb ≈ 1 atol = 1e-8
        @test static.base_A ≈ static.bef_A / 100 + static.bcr_A
        # 해석 미분과 중심 차분.
        h = 1e-7
        plus = spice_bjt_static(SpiceNPN(; IS=1e-14, VAF=30, IKF=0.01, ISE=1e-13).core, 0.75 + h, -1.0)
        minus = spice_bjt_static(SpiceNPN(; IS=1e-14, VAF=30, IKF=0.01, ISE=1e-13).core, 0.75 - h, -1.0)
        center = spice_bjt_static(SpiceNPN(; IS=1e-14, VAF=30, IKF=0.01, ISE=1e-13).core, 0.75, -1.0)
        @test center.collector_be ≈ (plus.collector_A - minus.collector_A) / (2h) rtol = 1e-6
        @test center.qb_be ≈ (plus.qb - minus.qb) / (2h) rtol = 1e-6
        # IRB 유한: I_B → 0이면 r_bb → RB.
        finite = SpiceNPN(; RB=10, RBM=2, IRB=1e-3).core
        resistance, _, _ = spice_bjt_base_resistance_Ohm(finite, spice_bjt_static(finite, 0.0, 0.0))
        @test resistance ≈ 10 rtol = 1e-6
        # 공핍 전하는 FC·VJ에서 값과 용량이 이어진다.
        below = spice_depletion_charge_C(1e-12, 0.75, 0.33, 0.5, 0.375 - 1e-9)
        above = spice_depletion_charge_C(1e-12, 0.75, 0.33, 0.5, 0.375 + 1e-9)
        @test below[1] ≈ above[1] rtol = 1e-7
        @test below[2] ≈ above[2] rtol = 1e-7
        @test spice_depletion_charge_C(1e-12, 0.75, 0.33, 0.5, 0.2)[2] ≈ 1e-12 * (1 - 0.2 / 0.75)^(-0.33)
    end

    @testset "3. 케이스 파일 등록" begin
        npn = Dict{String, Any}("name" => "q", "type" => "spice_npn", "nodes" => ["b", "c", "e", "s"], "BF" => 50,
            "AREA" => 2)
        @test NuriNetwork.network_component_from_params(npn).core.forward_beta == 50
        pnp = Dict{String, Any}("name" => "q", "type" => "spice_pnp", "nodes" => ["b", "c", "e", "s"],
            "temperature" => "fixed", "TFIXED" => 320)
        @test NuriNetwork.network_component_from_params(pnp).core.polarity == -1
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalSpiceBJTFixtures.SPICE_BJT_CASE_NAMES
            case = ElectricalSpiceBJTFixtures.SPICE_BJT_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSpiceBJTFixtures.spice_bjt_reference_outputs(name, times_s)
            system = ElectricalSpiceBJTFixtures.spice_bjt_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-14);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalSpiceBJTFixtures.spice_bjt_relative_error(result.outputs["net"][1:2, :], reference) <= 4e-9
        end
    end
end
