# 작업 305b: CMOS 논리 게이트와 Schmitt Trigger의 진리표, 모드 전환, 입력·출력 단, 등록을 검증한다.

@testset "305b Electrical CMOS 논리 게이트·Schmitt Trigger" begin
    @testset "1. 진리표" begin
        cases = ((false, false), (false, true), (true, false), (true, true))
        @test [logic_output(:and, collect(bits)) for bits in cases] == [false, false, false, true]
        @test [logic_output(:nand, collect(bits)) for bits in cases] == [true, true, true, false]
        @test [logic_output(:or, collect(bits)) for bits in cases] == [false, true, true, true]
        @test [logic_output(:nor, collect(bits)) for bits in cases] == [true, false, false, false]
        @test [logic_output(:xor, collect(bits)) for bits in cases] == [false, true, true, false]
        @test logic_output(:not, [true]) == false
        @test logic_output(:buffer, [true]) == true
    end

    @testset "2. 모드와 구조" begin
        gate = CMOSLogicGate(; logic=:nand)
        @test gate.threshold_V == 2.5
        @test gate.stage.output_capacitance_F ≈ 25e-9 / 25
        @test component_states(gate) == 3
        @test component_guards(gate) == 2
        # 감시 함수 2 (입력 B)가 지나면 비트 2가 뒤집힌다.
        @test NuriNetwork.next_mode(gate, 1, 2) == 3
        @test NuriNetwork.next_mode(gate, 3, 1) == 2
        @test component_states(CMOSLogicGate(; input_capacitance_F=0, propagation_delay_s=0)) == 0
        @test initial_states(CMOSLogicGate(; initial_output=:high)) == [0.0, 5.0]
        trigger = SchmittTrigger(; initial_output=:high)
        @test NuriNetwork.initial_mode(trigger) == 1
        @test NuriNetwork.next_mode(trigger, 0, 1) == 1
        @test NuriNetwork.next_mode(trigger, 1, 2) == 0
        @test_throws ArgumentError CMOSLogicGate(; logic=:xnor)
        @test_throws ArgumentError CMOSLogicGate(; low_input_V=3, high_input_V=2)
        @test_throws ArgumentError SchmittTrigger(; initial_output=:unknown)
    end

    @testset "3. 입력 용량과 출력 RC (기본값)" begin
        # NOT 기본값, 입력은 1 kΩ을 거쳐 0 V (LOW) → 출력 HIGH. 출력 마디는 V_OH R_L/(R_L + R_out)로 다가간다.
        network = PhysicalNetwork()
        add_component!(network, "source", DCVoltageSource(; voltage_V=0), "s", "ground")
        add_component!(network, "series", Resistor(; resistance_Ohm=1e3), "s", "in")
        add_component!(network, "gate", CMOSLogicGate(), "in", "out")
        add_component!(network, "load", Resistor(; resistance_Ohm=1e4), "out", "ground")
        add_component!(network, "voltage", VoltageSensor(), "out", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=50e-9,
            n_steps=2)
        # τ = C_out (R_out ∥ R_L), C_out = 1 nF.
        tau_s = 1e-9 * (25 * 1e4 / (25 + 1e4))
        target_V = 5 * 1e4 / (1e4 + 25)
        @test result.outputs["net"][1, end] ≈ target_V * (1 - exp(-50e-9 / tau_s)) rtol = 1e-8
    end

    @testset "4. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "g", "type" => "cmos_logic_gate", "nodes" => ["a", "b", "out"],
            "logic" => "xor", "Tpd" => 0)
        gate = NuriNetwork.network_component_from_params(params)
        @test gate.logic == :xor
        @test gate.stage.output_capacitance_F == 0
        trigger = Dict{String, Any}("name" => "s", "type" => "schmitt_trigger", "nodes" => ["a", "out"], "VIH" => 4)
        @test NuriNetwork.network_component_from_params(trigger).high_input_V == 4
    end
end
