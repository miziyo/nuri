# 작업 312s: Modular Multilevel Converter Arm, Leg, (Three-Phase)을 독립 기준해 (이상 스위칭 함수 선형 식, 행렬 지수)에
# 비교한다. 회로 연결과 게이트 순서는 표준 MMC 가정이다 (Simscape 확인 전, docs/reports/312s).

include(joinpath(REPO, "benchmarks", "lib_electrical", "mmc_fixtures.jl"))

@testset "312s Modular Multilevel Converter" begin
    mmc = ElectricalMMCFixtures
    solver = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-10)
    relative_error(values, reference) = maximum(abs, values .- reference) / maximum(abs, reference)

    @testset "1. 매개변수와 포트" begin
        arm = ModularMultilevelConverterArm(; submodules=3)
        @test length(NuriNetwork.composite_port_domains(arm)) == 2
        @test count(part -> part[2] isa SwitchingDevice, arm.parts) == 6
        @test count(part -> part[2] isa VoltageSensor, arm.parts) == 3
        full = ModularMultilevelConverterArm(; topology=:full_bridge, submodules=2, capacitor_voltages=:none)
        @test count(part -> part[2] isa SwitchingDevice, full.parts) == 8
        @test count(part -> part[2] isa VoltageSensor, full.parts) == 0
        leg = ModularMultilevelConverterLeg(; fidelity=:pwm_equivalent, submodules=2)
        @test length(NuriNetwork.composite_port_domains(leg)) == 3
        @test count(part -> part[2] isa EEMMCSubmodule, leg.parts) == 4
        three = ModularMultilevelConverterThreePhase(; fidelity=:waveform_equivalent, submodules=4)
        @test length(NuriNetwork.composite_port_domains(three)) == 5
        @test count(part -> part[2] isa EEMMCArmAverage, three.parts) == 6
        @test count(part -> part[2] isa Inductor, three.parts) == 6
        @test_throws ArgumentError ModularMultilevelConverterArm(; topology=:three_level)
        @test_throws ArgumentError ModularMultilevelConverterArm(; fidelity=:averaged)
        @test_throws ArgumentError ModularMultilevelConverterArm(; submodules=0)
        @test_throws ArgumentError ModularMultilevelConverterArm(; submodules=2, capacitance_F=[1e-3, 1e-3, 1e-3])
        @test_throws ArgumentError ModularMultilevelConverterLeg(; arm_inductance_H=0)
    end

    @testset "2. PWM 등가 모델 = 이상 스위칭 함수 기준해" begin
        for name in ("half_bridge", "full_bridge")
            case = mmc.MMC_ARM_CASES[name]
            steps = 400
            values = simulate(mmc.mmc_arm_system(name; fidelity=:pwm_equivalent), solver; t_end=case.times_s[end],
                n_steps=steps).outputs["net"]
            reference = mmc.mmc_arm_reference(name, range(0, case.times_s[end]; length=steps + 1))
            for row in axes(reference, 1)
                @test relative_error(values[row, :], reference[row, :]) <= 1e-8
            end
        end
    end

    @testset "3. 상세 모델 (소자 R_on 1 mΩ, 다이오드, 꺼짐 누설) ≈ 기준해" begin
        for name in ("half_bridge", "full_bridge")
            case = mmc.MMC_ARM_CASES[name]
            steps = 400
            values = simulate(mmc.mmc_arm_system(name; fidelity=:detailed), solver; t_end=case.times_s[end],
                n_steps=steps).outputs["net"]
            reference = mmc.mmc_arm_reference(name, range(0, case.times_s[end]; length=steps + 1))
            # 차이는 소자 손실 (R_on, ESR)과 꺼짐 누설 (1e-5 S)이다: 0.15 % 안.
            for row in axes(reference, 1)
                @test relative_error(values[row, :], reference[row, :]) <= 2e-3
            end
        end
    end

    @testset "4. 게이트를 모두 끄면 다이오드가 이어받고 막힌다" begin
        values = simulate(mmc.mmc_arm_system("half_bridge_blocked"; fidelity=:pwm_equivalent), solver; t_end=4e-3,
            n_steps=400).outputs["net"]
        # 전류는 음이 되지 않는다 (아래 다이오드로 우회하면 커패시터가 원천을 막지 못하므로 전류는 오르는 쪽).
        @test minimum(values[1, :]) >= -1e-9
        # 막힌 뒤: 전류 = 꺼짐 누설 G_off v (원천 900 V < 두 커패시터 합), 커패시터 전압 일정.
        @test values[1, end] <= 1e-5 * 900 + 1e-9
        @test values[2:3, end] ≈ values[2:3, 201] atol=1e-9
        @test sum(values[2:3, end]) > 900
        detailed = simulate(mmc.mmc_arm_system("half_bridge_blocked"; fidelity=:detailed), solver; t_end=4e-3,
            n_steps=400).outputs["net"]
        @test relative_error(detailed[2:3, :], values[2:3, :]) <= 2e-3
    end

    @testset "5. 다리 파형 제어 등가 모델 = 기준해" begin
        steps = 200
        values = simulate(mmc.mmc_leg_system(), solver; t_end=0.02, n_steps=steps).outputs["net"]
        reference = mmc.mmc_leg_reference(range(0, 0.02; length=steps + 1))
        for row in axes(reference, 1)
            @test relative_error(values[row, :], reference[row, :]) <= 1e-8
        end
    end

    @testset "6. 3상 파형 제어: 상마다 다리와 같다" begin
        case = mmc.MMC_LEG_CASE
        network = PhysicalNetwork()
        add_component!(network, "upper_source", DCVoltageSource(; voltage_V=case.voltage_V / 2), "plus", "ground")
        add_component!(network, "lower_source", DCVoltageSource(; voltage_V=case.voltage_V / 2), "ground", "minus")
        for phase in ("a", "b", "c")
            add_component!(network, "i_$phase", CurrentSensor(), phase, "load_$phase")
            add_component!(network, "load_$phase", Resistor(; resistance_Ohm=case.load_Ohm), "load_$phase", "ground")
        end
        add_component!(network, "mmc", ModularMultilevelConverterThreePhase(; fidelity=:waveform_equivalent,
            submodules=case.submodules, capacitance_F=case.capacitance_F,
            initial_capacitor_voltage_V=repeat(case.initial_V, 3), arm_inductance_H=case.arm_inductance_H,
            arm_resistance_Ohm=case.arm_resistance_Ohm), "a", "b", "c", "plus", "minus")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        for k in 1:6
            add_block!(system, "ref_$k", Constant(case.references[isodd(k) ? 1 : 2]))
            connect!(system, ("ref_$k", 1), ("net", k))
        end
        steps = 200
        values = simulate(system, solver; t_end=0.02, n_steps=steps).outputs["net"]
        reference = mmc.mmc_leg_reference(range(0, 0.02; length=steps + 1))
        # 출력: 상 전류 3개, 그다음 a 위·a 아래·b 위… 커패시터 전압 (팔마다 2개).
        for phase in 0:2
            @test relative_error(values[1 + phase, :], reference[1, :]) <= 1e-8
            @test relative_error(values[4 + 4phase, :], reference[2, :]) <= 1e-8
            @test relative_error(values[7 + 4phase, :], reference[5, :]) <= 1e-8
        end
    end
end

@testset "312s MMC case file keys" begin
    arm = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "arm",
        "type" => "modular_multilevel_converter_arm", "nodes" => ["p", "n"], "topology" => "full_bridge",
        "fidelity" => "pwm_equivalent", "submodules" => 3, "initial_capacitor_voltage_V" => Any[1, 2, 3]),
        "modular_multilevel_converter_arm")
    @test count(part -> part[2] isa EEMMCSubmodule, arm.parts) == 3
    @test arm.parts[3][2].full_bridge
    @test arm.parts[3][2].initial_voltage_V == 3.0
end
