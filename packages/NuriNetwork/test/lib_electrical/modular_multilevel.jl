# 작업 312s·312t: Modular Multilevel Converter Arm, Leg, (Three-Phase)을 PC Simscape 기록
# (docs/problems/312t-pc-probe.md)에 비교한다. 전체 24사례는 benchmarks/lib_electrical/bench_mmc.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "mmc_fixtures.jl"))

@testset "312t Modular Multilevel Converter" begin
    mmc = ElectricalMMCFixtures
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8)

    @testset "1. 매개변수와 포트" begin
        arm = ModularMultilevelConverterArm(; submodules=3)
        @test length(NuriNetwork.composite_port_domains(arm)) == 2
        @test count(part -> part[2] isa SwitchingDevice, arm.parts) == 6
        @test count(part -> part[2] isa NuriNetwork.EEMMCCapacitor, arm.parts) == 3
        full = ModularMultilevelConverterArm(; topology=:full_bridge, submodules=2, capacitor_voltages=:none)
        @test count(part -> part[2] isa SwitchingDevice, full.parts) == 8
        leg = ModularMultilevelConverterLeg(; fidelity=:pwm_equivalent, submodules=2)
        @test length(NuriNetwork.composite_port_domains(leg)) == 3
        arms = [part[2] for part in leg.parts if part[2] isa EEMMCArmEquivalent]
        @test length(arms) == 2
        @test NuriNetwork.component_inputs(arms[1]) == 4
        @test NuriNetwork.component_outputs(arms[1]) == 2
        three = ModularMultilevelConverterThreePhase(; fidelity=:waveform_equivalent, submodules=4,
            initial_arm_current_A=[1, 2, 3, 4, 5, 6])
        @test length(NuriNetwork.composite_port_domains(three)) == 5
        @test count(part -> part[2] isa EEMMCArmEquivalent, three.parts) == 6
        @test [part[2].initial_current_A for part in three.parts if part[2] isa Inductor] == [1, 2, 3, 4, 5, 6]
        # 등가 모델 팔 용량 C/N과 처음 전압 N v₀.
        @test arms[1].capacitance_F == 1e-7
        @test NuriNetwork.initial_states(arms[1]) == [1000.0]
        @test_throws ArgumentError ModularMultilevelConverterArm(; topology=:three_level)
        @test_throws ArgumentError ModularMultilevelConverterArm(; fidelity=:averaged)
        @test_throws ArgumentError ModularMultilevelConverterArm(; submodules=0)
        @test_throws ArgumentError ModularMultilevelConverterArm(; submodules=2, capacitance_F=[1e-3, 1e-3, 1e-3])
        @test_throws ArgumentError ModularMultilevelConverterArm(; fidelity=:waveform_equivalent, zero_reference=:open)
        @test_throws ArgumentError ModularMultilevelConverterLeg(; arm_inductance_H=0)
    end

    @testset "2. Simscape 기록: $name" for name in ("mm_half", "mm_full", "mm_half_pwm", "mm_gates_full_p",
            "mm_pwm_half_m", "mm_wave_half_p", "mm_wave_zero", "mm_leg_wave", "mm_three_wave")
        errors = mmc.mmc_errors(name, solver)
        for column in sort(collect(keys(errors)))
            @test errors[column] <= 1e-5
        end
    end
end

@testset "312s MMC case file keys" begin
    arm = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "arm",
        "type" => "modular_multilevel_converter_arm", "nodes" => ["p", "n"], "topology" => "full_bridge",
        "fidelity" => "pwm_equivalent", "submodules" => 3, "initial_capacitor_voltage_V" => Any[1, 2, 3],
        "zero_reference" => "half"), "modular_multilevel_converter_arm")
    equivalent = only(part[2] for part in arm.parts)
    @test equivalent isa EEMMCArmEquivalent
    @test equivalent.full_bridge
    @test equivalent.initial_voltage_V == 2.0
    @test equivalent.zero_blocks == false
end
