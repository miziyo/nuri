# 작업 302: 스위치, 퓨즈, 계전기, SPICE 제어 스위치의 포트, 모드 규칙, 매개변수 검사, 등록을 검증한다.

@testset "302 Electrical 스위치" begin
    @testset "1. 포트와 감시 함수" begin
        # 부품, 포트 수, 상태 수, 입력 수, 감시 함수 수.
        components = (
            (SPDTSwitch(), 3, 0, 1, 1), (DPSTSwitch(), 4, 0, 1, 1), (DPDTSwitch(), 6, 0, 1, 1),
            (ThreePhaseSPSTSwitch(), 6, 0, 1, 1), (ThreePhaseSPDTSwitch(), 9, 0, 1, 1), (CircuitBreaker(), 2, 0, 1, 2),
            (CircuitBreaker(; opening=:immediate), 2, 0, 1, 1),
            (SPMTSwitch(; throw_count=4), 5, 0, 1, 2), (Fuse(), 2, 1, 0, 1), (SPSTRelay(), 4, 1, 0, 2),
            (SPDTRelay(), 5, 1, 0, 2), (VoltageControlledSwitch(), 4, 0, 0, 2), (CurrentControlledSwitch(), 4, 0, 0, 2),
        )
        for (component, ports, states, inputs, guards) in components
            @test length(port_domains(component)) == ports
            @test component_states(component) == states
            @test length(initial_states(component)) == states
            @test component_inputs(component) == inputs
            @test component_guards(component) == guards
        end
        @test component_internals(CurrentControlledSwitch()) == 1
        @test initial_mode(SPMTSwitch()) == 1
        @test initial_mode(Fuse()) == 1
        @test initial_mode(SPSTRelay(; initial_current_A=0.1)) == 1
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError GangedSwitch(; port_count=2, closed_branches=((1, 3),))
        @test_throws ArgumentError GangedSwitch(; port_count=2, closed_branches=((1, 1),))
        @test_throws ArgumentError SPDTSwitch(; closed_resistance_Ohm=0)
        @test_throws ArgumentError SPMTSwitch(; throw_count=1)
        @test_throws ArgumentError Fuse(; blow_current_multiple=1)
        @test_throws ArgumentError Relay(; contact=:dpdt)
        @test_throws ArgumentError SPSTRelay(; pull_in_current_A=0.01, drop_out_current_A=0.02)
        @test_throws ArgumentError VoltageControlledSwitch(; hysteresis_V=-1)
        @test_throws ArgumentError SpiceControlledSwitch(; control=:power)
    end

    @testset "3. 퓨즈 문턱과 SPICE 저항" begin
        # 기본 (Simscape): E_b = k² I_r² t_b. 예전 방식: E_b = (k² − 1) I_r² t_b.
        @test Fuse(; rated_current_A=2, blow_current_multiple=3, blow_time_s=0.5).blow_energy_A2s == 18.0
        @test Fuse(; rated_current_A=2, blow_current_multiple=3, blow_time_s=0.5, melting=:excess).blow_energy_A2s == 16.0
        resistor = SpiceResistor(; resistance_Ohm=100, scale=2, first_coefficient_1_K=1e-3,
            second_coefficient_1_K2=1e-5, temperature_K=310.15, nominal_temperature_K=300.15)
        @test resistor.resistance_Ohm ≈ 200 * (1 + 1e-2 + 1e-3)
    end

    @testset "4. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "s", "type" => "spmt_switch", "nodes" => ["a", "b", "c", "d"],
            "throw_count" => 3)
        @test NuriNetwork.network_component_from_params(params).throw_count == 3
        relay = Dict{String, Any}("name" => "k", "type" => "spdt_relay", "nodes" => ["a", "b", "c", "d", "e"],
            "I_pull" => 0.1, "I_drop" => 0.05)
        @test NuriNetwork.network_component_from_params(relay).contact === :spdt
    end
end
