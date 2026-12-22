# 작업 310r: SPICE NMOS·PMOS의 매개변수, 채널 식, 용량 마디 묶음, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "spice_mos_fixtures.jl"))

@testset "310r Electrical SPICE NMOS·PMOS" begin
    @testset "1. 매개변수와 구조" begin
        nmos = SpiceNMOS()
        @test nmos.core.polarity == 1
        @test SpicePMOS().core.polarity == -1
        # β = KP W/(L − 2 LD) × AREA·SCALE, VBI = VTO − γ √PHI.
        scaled = SpiceNMOS(; area=2, scale=3, KP=1e-4, W=2e-5, L=1.2e-5, LD=1e-6, VTO=1, GAMMA=0.4, PHI=0.64, RD=6,
            RS=1.2, IS=1e-15)
        @test scaled.core.beta_A_V2 ≈ 6 * 1e-4 * 2e-5 / 1e-5
        @test scaled.core.builtin_V ≈ 1 - 0.4 * 0.8
        @test scaled.drain_resistance_Ohm ≈ 1
        @test scaled.source_resistance_Ohm ≈ 0.2
        @test scaled.core.bulk_drain_A ≈ 6e-15
        # JS AD가 있으면 IS_bd = JS AD, RD = 0이면 RSH NRD.
        dense = SpiceNMOS(; JS=1e-3, AD=1e-10, RSH=20, NRD=2)
        @test dense.core.bulk_drain_A ≈ 1e-13
        @test dense.core.bulk_source_A ≈ 1e-14
        @test dense.drain_resistance_Ohm ≈ 40
        # 합성 부품: RD = RS = 0이면 저항 부품이 없다.
        @test length(NuriNetwork.composite_parts(nmos)) == 1
        # 용량 마디 묶음: G–s만 있으면 상태 1 (s), 모두 있으면 G 뿌리로 상태 3 (d, s, B).
        single = SpiceNMOS(; CGSO=1e-9).core
        @test single.state_of_port == (0, 0, 1, 0)
        @test component_states(single) == 1
        full = SpiceNMOS(; CGSO=1e-9, CGDO=1e-9, CGBO=1e-9, junction_capacitance=true, CBD=1e-12, CBS=1e-12).core
        @test full.roots == (1, 1, 1, 1)
        @test component_states(full) == 3
        @test component_internals(full) == 3
        # 접합 전하만 있으면 d가 뿌리 (s, B 상태).
        junction = SpiceNMOS(; junction_capacitance=true, CBD=1e-12, CBS=1e-12).core
        @test junction.state_of_port == (0, 0, 1, 2)
        # 처음 조건: 소스 기준 (G, d, s, B) = (ICVGS, ICVDS, 0, ICVBS)를 뿌리 G 기준으로.
        started = SpiceNMOS(; CGSO=1e-9, CGDO=1e-9, CGBO=1e-9, junction_capacitance=true, CBD=1e-12, CBS=1e-12,
            initial_condition=true, ICVGS=2, ICVDS=3, ICVBS=-1).core
        @test initial_states(started) == [1.0, -2.0, -3.0]
        @test_throws ArgumentError SpiceNMOS(; level=2)
        @test_throws ArgumentError SpiceNMOS(; intrinsic_capacitance=:meyer)
        @test_throws ArgumentError SpiceNMOS(; junction_capacitance=true)
        @test_throws ArgumentError SpiceNMOS(; L=1e-6, LD=1e-6)
        @test_throws ArgumentError SpiceNMOS(; FC=0.97)
        @test_throws ArgumentError SpiceNMOS(; temperature=:ambient)
    end

    @testset "2. 채널 식" begin
        core = SpiceNMOS(; KP=1e-4, W=1e-4, L=1e-5, VTO=1, GAMMA=0.5, PHI=0.6, LAMBDA=0.02).core
        # Level 1 포화 (β/2)(v_gs − Von)² (1 + λ v_ds), Von = VBI + γ √(PHI − v_bs).
        threshold = 1 - 0.5 * sqrt(0.6) + 0.5 * sqrt(1.6)
        @test spice_mos_channel_A(core, 3.0, 4.0, -1.0) ≈ 1e-3 / 2 * (3 - threshold)^2 * 1.08
        # Level 1 선형: β v_ds (v_gs − VTO − v_ds/2)(1 + λ v_ds).
        @test spice_mos_channel_A(core, 3.0, 0.5, 0.0) ≈ 1e-3 * 0.5 * (2 - 0.25) * 1.01
        @test spice_mos_channel_A(core, 0.5, 1.0, 0.0) == 0
        level3 = SpiceNMOS(; level=3, KP=1e-4, W=5e-5, L=5e-6, LD=5e-7, VTO=1, GAMMA=0.5, NSUB=1e15, XJ=3e-7,
            THETA=0.05, ETA=1, VMAX=1e5, NFS=1e11, DELTA=0.5).core
        for model in (core, level3)
            # 역방향: I(v_gs, v_ds, v_bs) = −I(v_gd, −v_ds, v_bd).
            @test spice_mos_channel_A(model, 2.0, -0.4, -0.5) ≈ -spice_mos_channel_A(model, 2.4, 0.4, -0.1)
            # 이중수 미분과 중심 차분.
            h = 1e-6
            for point in ((2.5, 3.0, -0.5), (2.5, 0.3, 0.0), (1.2, 1.0, -0.2))
                duals = NuriNetwork.seed_duals(point)
                derivative = spice_mos_channel_A(model, duals...)
                for k in 1:3
                    plus = collect(point)
                    minus = collect(point)
                    plus[k] += h
                    minus[k] -= h
                    difference = (spice_mos_channel_A(model, plus...) - spice_mos_channel_A(model, minus...)) / (2h)
                    @test derivative.partials[k] ≈ difference rtol = 1e-5 atol = 1e-12
                end
            end
        end
        # Level 3 약반전: 문턱 아래에서도 전류가 양수이고 v_gs와 함께 지수로 커진다.
        weak = spice_mos_channel_A(level3, 0.6, 1.0, 0.0)
        @test 0 < weak < spice_mos_channel_A(level3, 0.7, 1.0, 0.0)
    end

    @testset "3. 케이스 파일 등록" begin
        nmos = Dict{String, Any}("name" => "m", "type" => "spice_nmos", "nodes" => ["g", "d", "s", "b"],
            "level" => 3, "KP" => 2e-5)
        @test NuriNetwork.network_component_from_params(nmos).core.level == 3
        pmos = Dict{String, Any}("name" => "m", "type" => "spice_pmos", "nodes" => ["g", "d", "s", "b"],
            "temperature" => "fixed", "TFIXED" => 320)
        @test NuriNetwork.network_component_from_params(pmos).core.polarity == -1
    end

    @testset "4. 기준해 비교 (BDF)" begin
        for name in ElectricalSpiceMOSFixtures.SPICE_MOS_CASE_NAMES
            case = ElectricalSpiceMOSFixtures.SPICE_MOS_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSpiceMOSFixtures.spice_mos_reference_outputs(name, times_s)
            system = ElectricalSpiceMOSFixtures.spice_mos_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-14); t_end=case.stop_s,
                n_steps=case.steps)
            error = ElectricalSpiceMOSFixtures.spice_mos_relative_error(result.outputs["net"][1:3, :], reference)
            @test error <= 2.5e-9
        end
    end
end
