# 작업 305c: D Flip-Flop, D Latch, S-R Latch의 진리표, 모드 전환, 시작 정리, 등록을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "sequential_logic_fixtures.jl"))

@testset "305c Electrical D Flip-Flop·D Latch·S-R Latch" begin
    @testset "1. 진리표" begin
        falling = DFlipFlop()
        rising = DFlipFlop(; edge=:rising)
        # (D, Clk): 하강 가장자리에서만 Q = D.
        @test sequential_next_q(falling, (true, true), (true, false), false)
        @test !(sequential_next_q(falling, (true, false), (true, true), false))
        @test sequential_next_q(rising, (true, false), (true, true), false)
        @test !(sequential_next_q(rising, (false, true), (true, true), false))
        @test !(sequential_next_q(falling, nothing, (true, false), false))
        latch = DLatch()
        @test sequential_next_q(latch, nothing, (true, true), false)
        @test sequential_next_q(latch, (true, true), (false, false), true)
        sr = SRLatch()
        @test [sequential_next_q(sr, nothing, bits, true) for bits in ((false, false), (false, true), (true, false),
            (true, true))] == [true, false, true, false]
    end

    @testset "2. 모드와 구조" begin
        flip_flop = DFlipFlop(; initial_output=:high)
        @test port_domains(flip_flop) == ntuple(_ -> Electrical, 4)
        # 312h: 이상 !Q는 출력 단 상태가 없고 내부 미지수 (전류) 하나를 더 쓴다.
        @test component_states(flip_flop) == 3
        @test initial_states(flip_flop) == [0.0, 0.0, 5.0]
        @test NuriNetwork.component_internals(flip_flop) == 4
        old_flip_flop = DFlipFlop(; initial_output=:high, ideal_complement=false)
        @test component_states(old_flip_flop) == 4
        @test initial_states(old_flip_flop) == [0.0, 0.0, 5.0, 0.0]
        # 예전 문턱 모델 (edge_rule = :threshold): 모드 비트 = 확정 입력 값 + Q.
        threshold_flip_flop = DFlipFlop(; initial_output=:high, edge_rule=:threshold)
        @test NuriNetwork.initial_mode(threshold_flip_flop) == 4 + 8
        # 모드 3 = D 1, Clk 1, Q 0. 감시 함수 2 (Clk)가 지나면 하강 가장자리 → Q = 1 (모드 1 + 4).
        @test NuriNetwork.next_mode(threshold_flip_flop, 3, 2) == 5
        # 모드 5에서 D가 바뀌어도 Q는 그대로다.
        @test NuriNetwork.next_mode(threshold_flip_flop, 5, 1) == 4
        @test threshold_flip_flop.stage.output_capacitance_F ≈ 25e-9 / 25
        # Simscape 규칙 (기본): 감시 함수 7개, 모드 1 = 시작 기록, 유지 시간 5 ns, C_out = (t_pd − t_hold)/R_out.
        @test NuriNetwork.initial_mode(flip_flop) == 1
        @test NuriNetwork.component_guards(flip_flop) == 7
        @test flip_flop.hold_time_s == 5e-9
        @test flip_flop.stage.output_capacitance_F ≈ 20e-9 / 25
        @test DFlipFlop(; propagation_delay_s=2e-9).hold_time_s == 2e-9
        @test_throws ArgumentError DFlipFlop(; edge_rule=:threshold, hold_time_s=1e-9)
        @test_throws ArgumentError DFlipFlop(; hold_time_s=30e-9)
        @test_throws ArgumentError DFlipFlop(; edge_rule=:other)
        sr = SRLatch(; input_capacitance_F=0, propagation_delay_s=0)
        @test port_domains(sr) == (Electrical, Electrical, Electrical)
        @test component_states(sr) == 0
        @test_throws ArgumentError DFlipFlop(; edge=:both)
        @test_throws ArgumentError DLatch(; low_output_V=5, high_output_V=1)
    end

    @testset "3. 시작 정리와 기본값 D Latch" begin
        # E = 5 V, D = 5 V로 시작 → 처음 Q는 D (1). 출력 Q는 Low에서 V_OH R_L/(R_L + R_out)로 다가간다.
        network = PhysicalNetwork()
        add_component!(network, "d", DCVoltageSource(; voltage_V=5), "d", "ground")
        add_component!(network, "e", DCVoltageSource(; voltage_V=5), "e1", "ground")
        add_component!(network, "series", Resistor(; resistance_Ohm=1e3), "e1", "e")
        add_component!(network, "latch", DLatch(; input_capacitance_F=0), "d", "e", "q", "qn")
        add_component!(network, "load_q", Resistor(; resistance_Ohm=1e4), "q", "ground")
        add_component!(network, "load_qn", Resistor(; resistance_Ohm=1e4), "qn", "ground")
        add_component!(network, "voltage_q", VoltageSensor(), "q", "ground")
        add_component!(network, "voltage_qn", VoltageSensor(), "qn", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=50e-9,
            n_steps=2)
        tau_s = 1e-9 * (25 * 1e4 / (25 + 1e4))
        high_V = 5 * 1e4 / (1e4 + 25)
        @test result.outputs["net"][1, end] ≈ high_V * (1 - exp(-50e-9 / tau_s)) rtol = 1e-8
        # 312h: !Q = clamp(V_OL + V_OH − v_Q, V_OL, V_OH) = 5 − v_Q.
        @test result.outputs["net"][2, end] ≈ 5 - result.outputs["net"][1, end] rtol = 1e-10
    end

    @testset "4. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "f", "type" => "d_flip_flop", "nodes" => ["d", "c", "q", "qn"],
            "edge" => "rising", "Tpd" => 0)
        flip_flop = NuriNetwork.network_component_from_params(params)
        @test flip_flop.rising_edge
        @test flip_flop.stage.output_capacitance_F == 0
        rule = Dict{String, Any}("name" => "g", "type" => "d_flip_flop", "nodes" => ["d", "c", "q", "qn"],
            "edge_rule" => "threshold")
        @test !(NuriNetwork.network_component_from_params(rule).simscape_rule)
        latch = Dict{String, Any}("name" => "l", "type" => "d_latch", "nodes" => ["d", "e", "q", "qn"], "VIH" => 4)
        @test NuriNetwork.network_component_from_params(latch).threshold_V == 3
        sr = Dict{String, Any}("name" => "s", "type" => "sr_latch", "nodes" => ["s", "r", "q"],
            "initial_output" => "high")
        @test NuriNetwork.network_component_from_params(sr).stage.initial_high
    end

    @testset "5. 기준해 비교 S1~S4 (DOPRI5)" begin
        for name in ElectricalSequentialLogicFixtures.SEQUENTIAL_CASE_NAMES
            case = ElectricalSequentialLogicFixtures.SEQUENTIAL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSequentialLogicFixtures.sequential_reference_outputs(name, times_s)
            # 기준해의 Q가 시험 구간에서 여러 번 바뀌는지 (진리표가 실제로 쓰이는지) 확인한다.
            @test count(diff(reference[1, :] .> 2.5) .!= 0) >= 3
            system = ElectricalSequentialLogicFixtures.sequential_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalSequentialLogicFixtures.sequential_relative_error(outputs, reference) <= 1e-8
        end
    end

    @testset "4. S-R Latch 되먹임 모델 (Simscape)" begin
        latch = SRLatch()
        # u = (1 − f(v_R)) min(1, f(v_S) + f(v_Q)), 둘 다 V_IL 위면 0.
        @test latch.output_feedback
        @test !NuriNetwork.is_linear(latch)
        @test NuriNetwork.ee_latch_level(latch, 2.5) ≈ 0.5
        @test NuriNetwork.ee_latch_level(latch, 1.0) == 0
        @test NuriNetwork.next_mode(latch, 0, 2) == 2
        @test NuriNetwork.next_mode(latch, 3, 1) == 2
        old = SRLatch(; output_feedback=false)
        @test NuriNetwork.is_linear(old)
        @test NuriNetwork.initial_mode(old) == 8
    end

    @testset "6. D Flip-Flop Simscape 규칙 (PC 탐침, 기준해)" begin
        # rising_sine_VIL1: 활성 에지 뒤 기다리는 동안 같은 방향 클록 사건을 막는 규칙이 쓰인다.
        fixtures = ElectricalSequentialLogicFixtures
        case = fixtures.FLIP_FLOP_PROBES[findfirst(c -> c.name == "rising_sine_VIL1", fixtures.FLIP_FLOP_PROBES)]
        grid = collect(range(0.0, case.stop_s; length=1601))
        reference = fixtures.flip_flop_probe_outputs(case, grid)
        @test count(diff(reference[1, :] .> 2.5) .!= 0) >= 3
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12, maximum_step_s=0.5e-6)
        result = simulate(fixtures.flip_flop_probe_system(case), method; t_end=case.stop_s, n_steps=1600)
        @test maximum(abs, result.outputs["net"] .- reference) / 5 <= 1e-8
    end
end
