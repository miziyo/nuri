# 작업 306b: 3상 원천, RLC·부하, 연결 블록의 매개변수, 구조, 연결 식, 등록을 검증한다.

@testset "306b Electrical 3상 원천·부하·연결" begin
    @testset "1. 원천 임피던스와 파형" begin
        resistance, inductance = three_phase_source_impedance(:xr_ratio, 100.0, 50.0, 1e4, 3.0, 0.0, 0.0)
        @test resistance ≈ 1e4 / (1e4 * sqrt(10))
        @test inductance ≈ 3 * resistance / (100pi)
        @test three_phase_source_impedance(:none, 100.0, 50.0, 1e4, 3.0, 1.0, 1.0) == (0.0, 0.0)
        @test three_phase_source_impedance(:series_rl, 100.0, 50.0, 1e4, 3.0, 2.0, 0.1) == (2.0, 0.1)
        source = ThreePhaseVoltageSource(; impedance=:none, harmonic_orders=[5.0], harmonic_ratios=[0.2])
        # 선간 √3·100/√2 V → 상 최대 100 V. 5차 고조파는 상 b에서 −5·2π/3만큼 늦는다.
        t = 1.3e-3
        angle = 120pi * t - 2pi / 3
        @test NuriNetwork.waveform_value(source.phase_waveforms[2], t) ≈ 100 * (sin(angle) + 0.2 * sin(5 * angle))
        @test length(NuriNetwork.composite_parts(source)) == 3
        @test length(NuriNetwork.composite_parts(ThreePhaseVoltageSource())) == 9
        @test_throws ArgumentError ThreePhaseVoltageSource(; impedance=:series_x)
        @test_throws ArgumentError ThreePhaseVoltageSource(; harmonic_orders=[5.0])
    end

    @testset "2. RLC 가지와 부하 값" begin
        branch = RLCBranch(:series_RLC, 1.0, 2.0, 3.0, 0.5, 0.25)
        # 직렬 RLC에서 축전기 직렬 기생 저항은 쓰지 않고 인덕터 병렬 기생 컨덕턴스는 쓴다.
        @test branch.capacitor_series_resistance_Ohm == 0
        @test branch.inductor_parallel_conductance_S == 0.25
        parts = NuriNetwork.ee_push_branch_parts!(Tuple{String, Component, Tuple}[], branch, "a", 1, 2)
        @test [part[3] for part in parts] == [(1, "a_node_2"), ("a_node_2", "a_node_3"), ("a_node_3", 2)]
        @test RLCBranch(:L, 1.0, 2.0, 3.0, 0.5, 0.25).resistance_Ohm == 0
        # 312h: 병렬 구조의 r은 묶음 앞에 직렬 (Simscape), 예전 방식은 축전기에만.
        bundle = NuriNetwork.ee_push_branch_parts!(Tuple{String, Component, Tuple}[],
            RLCBranch(:parallel_RC, 20.0, 0.0, 1e-4, 0.1, 0.0), "ab", 1, 2)
        @test [part[1] for part in bundle] == ["ab_r", "ab_R", "ab_C"]
        @test bundle[1][3] == (1, "ab_bundle") && bundle[2][3] == ("ab_bundle", 2) && bundle[3][3] == ("ab_bundle", 2)
        @test bundle[3][2].series_resistance_Ohm == 0
        old = NuriNetwork.ee_push_branch_parts!(Tuple{String, Component, Tuple}[],
            RLCBranch(:parallel_RC, 20.0, 0.0, 1e-4, 0.1, 0.0, false), "ab", 1, 2)
        @test length(old) == 2 && old[2][2].series_resistance_Ohm == 0.1
        wye = ThreePhaseLoad(; structure=:parallel_RLC, rated_voltage_V=400, real_power_W=3000, frequency_Hz=50,
            inductive_power_var=1000, capacitive_power_var=-500)
        @test wye.branch.resistance_Ohm ≈ 400^2 / 3000
        @test wye.branch.inductance_H ≈ 400^2 / (100pi * 1000)
        @test wye.branch.capacitance_F ≈ 500 / (100pi * 400^2)
        delta = ThreePhaseLoad(; connection=:delta, structure=:R, rated_voltage_V=400, real_power_W=3000)
        @test delta.branch.resistance_Ohm ≈ 3 * 400^2 / 3000
        @test length(NuriNetwork.composite_port_domains(delta)) == 3
        @test_throws ArgumentError ThreePhaseLoad(; structure=:series_RL)
        @test_throws ArgumentError ThreePhaseLoad(; structure=:C, capacitive_power_var=100)
        @test_throws ArgumentError RLCThreePhase(; structure=:RLC)
    end

    @testset "3. 연결 블록" begin
        # 이상 원천 → Phase Permute → 각 상 저항: a1 → c2, b1 → a2, c1 → b2.
        network = PhysicalNetwork()
        add_component!(network, "va", DCVoltageSource(; voltage_V=1), "a1", "ground")
        add_component!(network, "vb", DCVoltageSource(; voltage_V=2), "b1", "ground")
        add_component!(network, "vc", DCVoltageSource(; voltage_V=3), "c1", "ground")
        add_component!(network, "permute", PhasePermute(), "a1", "b1", "c1", "a2", "b2", "c2")
        add_component!(network, "load", ThreePhaseLoad(; parameterization=:values, resistance_Ohm=1), "a2", "b2", "c2",
            "n")
        add_component!(network, "neutral", NeutralPort(; parasitic_conductance_S=0), "na", "nb", "nc", "n")
        add_component!(network, "grounded", GroundedNeutral(), "na", "nb", "nc")
        for phase in ("a", "b", "c")
            add_component!(network, "sensor_$phase", VoltageSensor(), "$(phase)2", "ground")
        end
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        result = simulate(system, DormandPrince(); t_end=1e-3, n_steps=1)
        @test result.outputs["net"][:, end] ≈ [2.0, 3.0, 1.0]
        # Delta Reference는 v_a + v_b + v_c = 0으로 삼각 결선 전위를 정한다.
        delta = PhysicalNetwork()
        add_component!(delta, "vab", DCVoltageSource(; voltage_V=3), "a", "b")
        add_component!(delta, "load", ThreePhaseLoad(; connection=:delta, parameterization=:values,
            resistance_Ohm=1), "a", "b", "c")
        add_component!(delta, "reference", DeltaReference(), "a", "b", "c")
        for phase in ("a", "b", "c")
            add_component!(delta, "sensor_$phase", VoltageSensor(), phase, "ground")
        end
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(delta))
        voltages = simulate(system, DormandPrince(); t_end=1e-3, n_steps=1).outputs["net"][:, end]
        # 같은 저항 셋이라 c는 a, b의 가운데 전위이고, 합 0에서 v = (1.5, −1.5, 0)이다.
        @test voltages ≈ [1.5, -1.5, 0.0] atol = 1e-12
    end

    @testset "4. 케이스 파일 등록" begin
        source = Dict{String, Any}("name" => "s", "type" => "voltage_source_three_phase",
            "nodes" => ["a", "b", "c", "ground"], "V" => 400, "impedance" => "none")
        @test NuriNetwork.network_component_from_params(source).resistance_Ohm == 0
        load = Dict{String, Any}("name" => "l", "type" => "three_phase_load", "nodes" => ["a", "b", "c"],
            "connection" => "delta", "parameterization" => "values", "structure" => "series_RL", "R" => 2, "L" => 0.1)
        @test NuriNetwork.network_component_from_params(load).branch.inductance_H == 0.1
        controlled = Dict{String, Any}("name" => "c", "type" => "controlled_source_three_phase",
            "nodes" => ["a", "b", "c", "n"], "quantity" => "current", "input_type" => "sinusoidal")
        @test component_inputs(NuriNetwork.network_component_from_params(controlled)) == 2
        neutral = Dict{String, Any}("name" => "f", "type" => "floating_neutral", "nodes" => ["a", "b", "c"], "G" => 1e-9)
        @test NuriNetwork.network_component_from_params(neutral).parasitic_conductance_S == 1e-9
    end
end
