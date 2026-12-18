# 작업 304b: 게이트 구동기, Current Limiter, Optocoupler의 포트, 논리, 식, 매개변수 검사, 등록을 검증한다.

@testset "304b Electrical 구동기·제한기" begin
    @testset "1. 포트" begin
        @test length(port_domains(GateDriver())) == 2
        @test component_inputs(GateDriver()) == 1
        @test length(port_domains(GateDriver(; input=:electrical))) == 4
        @test component_inputs(GateDriver(; input=:electrical)) == 0
        @test length(NuriNetwork.composite_port_domains(HalfBridgeDriver())) == 4
        @test length(NuriNetwork.composite_port_domains(HalfBridgeDriver(; input=:electrical))) == 6
        @test length(port_domains(CurrentLimiter(; thermal_port=true))) == 3
        @test component_inputs(CurrentLimiter(; limiter=:variable)) == 1
        @test length(port_domains(Optocoupler())) == 4
    end

    @testset "2. 구동기 논리" begin
        driver = GateDriver(; turn_on_delay_s=1e-6, turn_off_delay_s=2e-6)
        # 낮음: 입력 여유 u − 0.7. 켜짐 지연: s − 1 µs. 높음: 0.3 − u. 꺼짐 지연: s − (1 + 2) µs.
        @test driver_demand(driver, 0.8, 0.0, 0) ≈ 0.1
        @test next_mode(driver, 0, 1) == 1
        @test driver_demand(driver, 0.0, 0.5e-6, 1) ≈ -0.5e-6
        @test next_mode(driver, 1, 1) == 2 + 4
        @test driver_demand(driver, 0.2, 1e-6, 6) ≈ 0.1
        @test next_mode(driver, 6, 1) == 3 + 4
        @test driver_demand(driver, 0.2, 2e-6, 7) ≈ -1e-6
        @test next_mode(driver, 7, 1) == 8
        # 지연이 0이면 바로 높음으로 간다.
        @test next_mode(GateDriver(; turn_on_delay_s=0), 0, 1) == 6
        # 아래 구동기 (inverted)는 u < 0.3에서 켠다.
        low = HalfBridgeDriver().low
        @test low.inverted
        @test driver_demand(low, 0.1, 0.0, 0) ≈ 0.2
        # 상승·하강 시간: R = t/(C ln 9).
        timed = GateDriver(; parameterization=:rise_fall, rise_time_s=20e-9, load_capacitance_F=10e-9)
        @test timed.on_resistance_Ohm ≈ 2 / log(9)
    end

    @testset "3. 전류 제한 식" begin
        limiter = CurrentLimiter()
        @test limiter_current_A(limiter, 0.1, 0.0)[1] ≈ tanh(4) + 1e-4
        asymmetric = CurrentLimiter(; limiter=:asymmetric, reverse_current_limit_A=0.5)
        @test limiter_current_A(asymmetric, -1.0, 0.0)[1] ≈ -0.5 * tanh(40) - 1e-3
        variable = CurrentLimiter(; limiter=:variable)
        @test limiter_current_A(variable, 1.0, 2.0)[1] ≈ 2 * tanh(40) + 1e-3
        current_A, conductance_S = limiter_current_A(limiter, 0.01, 0.0)
        step_V = 1e-7
        @test conductance_S ≈ (limiter_current_A(limiter, 0.01 + step_V, 0.0)[1] - current_A) / step_V rtol = 1e-5
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError GateDriver(; input=:digital)
        @test_throws ArgumentError GateDriver(; logic1=0.2, logic0=0.3)
        @test_throws ArgumentError GateDriver(; turn_on_delay_s=-1)
        @test_throws ArgumentError GateDriver(; parameterization=:table)
        @test_throws ArgumentError CurrentLimiter(; limiter=:soft)
        @test_throws ArgumentError CurrentLimiter(; limit_voltage_V=0)
        @test_throws ArgumentError Optocoupler(; current_transfer_ratio=-1)
    end

    @testset "5. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "gd", "type" => "gate_driver", "nodes" => ["g", "s"], "delay_on" => 0)
        @test NuriNetwork.network_component_from_params(params).turn_on_delay_s == 0
        limiter = Dict{String, Any}("name" => "cl", "type" => "current_limiter", "nodes" => ["a", "b"],
            "limiter" => "asymmetric", "i_lim_reverse" => 2)
        @test NuriNetwork.network_component_from_params(limiter).reverse_current_limit_A == 2
        bridge = Dict{String, Any}("name" => "hb", "type" => "half_bridge_driver", "nodes" => ["ho", "hs", "lo", "ls"])
        @test NuriNetwork.network_component_from_params(bridge) isa HalfBridgeDriver
    end
end
