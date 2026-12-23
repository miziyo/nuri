# 작업 311l: Semiconductor Switch Selector (Switch)의 선택, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "switch_selector_fixtures.jl"))

@testset "311l Electrical Semiconductor Switch Selector" begin
    @testset "1. 선택한 부품" begin
        @test SemiconductorSwitchSelector() isa SwitchingDevice
        @test SemiconductorSwitchSelector().kind === :switch
        igbt = SemiconductorSwitchSelector(; switching_device=:igbt, library_block=:igbt_ideal_switching,
            forward_voltage_V=1.2)
        @test igbt.kind === :igbt
        @test igbt.forward_voltage_V == 1.2
        @test SemiconductorSwitchSelector(; switching_device=:thyristor,
            library_block=:thyristor_piecewise_linear).kind === :thyristor
        @test SemiconductorSwitchSelector(; switching_device=:gto, library_block=:gto).kind === :gto
        @test SemiconductorSwitchSelector(; library_block=:n_channel_mosfet) == NChannelMOSFET()
        @test SemiconductorSwitchSelector(; library_block=:p_channel_mosfet) == PChannelMOSFET()
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError SemiconductorSwitchSelector(; switching_device=:bjt)
        @test_throws ArgumentError SemiconductorSwitchSelector(; switching_device=:igbt, library_block=:gto)
        @test_throws ArgumentError SemiconductorSwitchSelector(; switching_device=:thyristor,
            library_block=:ideal_semiconductor_switch)
    end

    @testset "3. 케이스 파일 등록" begin
        device = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "q",
            "type" => "semiconductor_switch_selector", "nodes" => ["a", "k"], "switching_device" => "gto",
            "library_block" => "gto", "holding_current_A" => 2))
        @test device.kind === :gto
        @test device.holding_current_A == 2
    end

    @testset "4. 기준해 비교 (BDF)" begin
        method() = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
        for name in ElectricalSwitchSelectorFixtures.SWITCH_SELECTOR_CASE_NAMES
            case = ElectricalSwitchSelectorFixtures.SWITCH_SELECTOR_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            run(system) = simulate(system, method(); t_end=case.stop_s, n_steps=case.steps).outputs["net"]
            reference = ElectricalSwitchSelectorFixtures.switch_selector_reference_outputs(name, times_s;
                simulate_direct=run)
            outputs = run(ElectricalSwitchSelectorFixtures.switch_selector_case_system(name))
            @test ElectricalSwitchSelectorFixtures.switch_selector_relative_error(outputs, reference) <= 1e-12
        end
    end
end
