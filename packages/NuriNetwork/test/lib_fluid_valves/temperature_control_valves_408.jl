# 작업 408: 온도 제어 밸브 (G, TL, MA).
# 면적 규칙, 국부 조임 위임, 감지 온도 열의 야코비안, 감지 동역학, 망에서 같은 면적의 국부 조임과 같은 해.

# 포트 압력과 온도로 보기와 미지수를 만든다 (MA의 셋째 절점은 습도 0.005).
function temperature_valve_point(valve, pressures, temperatures)
    view = valve_local_view(valve)
    width = NuriNetwork.temperature_port_width(valve)
    values = Float64[]
    for (pressure, temperature) in zip(pressures, temperatures)
        push!(values, pressure)
        push!(values, temperature)
        if width == 3
            push!(values, 0.005)
        end
    end
    # 감지 포트: 열 포트는 온도 400 K, 유체 포트는 (3e5 Pa, 400 K, 습도).
    if valve.sensing === :thermal_port
        push!(values, 400.0)
    elseif valve.sensing === :fluid_port
        push!(values, 3e5)
        push!(values, 400.0)
        if width == 3
            push!(values, 0.005)
        end
    end
    return view, vcat(values, initial_internals(valve))
end

@testset "408. 온도 제어 밸브 (G, TL, MA): 면적, 위임, 감지 온도 야코비안" begin
    cases = (
        ("G", TemperatureControlValveG(; sensor_time_constant_s=0, smoothing_factor=0)),
        ("TL", TemperatureControlValveTL(; sensor_time_constant_s=0, smoothing_factor=0)),
        ("MA", TemperatureControlValveMA(; sensor_time_constant_s=0, smoothing_factor=0)),
        ("TL 닫힘", TemperatureControlValveTL(; sensor_time_constant_s=0, valve_operation=:closes_above)),
    )
    for (label, valve) in cases
        view, z = temperature_valve_point(valve, [3e5, 2e5], [333.0, 335.0])
        point = NetworkPoint(z, Float64[], Float64[], 0.0)
        mode = initial_mode(valve)
        residual = zeros(length(z))
        jacobian = zeros(length(z), length(z))
        evaluate!(residual, jacobian, valve, view, point, mode)
        area, area_slope = NuriNetwork.temperature_valve_area(valve, view, point)
        if valve.rule.normally_open
            @test area_slope < 0
        else
            # T_in = 334 K, T̂ = (334 − 330)/8 = 0.5.
            @test area ≈ 1e-10 + 0.5 * (1e-4 - 1e-10) rtol = 1e-12
            @test area_slope ≈ (1e-4 - 1e-10) / 8 rtol = 1e-12
        end
        reference = zeros(length(z))
        evaluate!(reference, NuriNetwork.NoJacobian(), NuriNetwork.fixed_area_restriction(valve.flow, area), view, point,
            mode)
        @test residual == reference
        width = NuriNetwork.temperature_port_width(valve)
        for column in (2, width + 2)
            step = 1e-3
            upper_z = copy(z)
            lower_z = copy(z)
            upper_z[column] += step
            lower_z[column] -= step
            upper = zeros(length(z))
            lower = zeros(length(z))
            evaluate!(upper, NuriNetwork.NoJacobian(), valve, view, NetworkPoint(upper_z, Float64[], Float64[], 0.0), mode)
            evaluate!(lower, NuriNetwork.NoJacobian(), valve, view, NetworkPoint(lower_z, Float64[], Float64[], 0.0), mode)
            difference = (upper - lower) / (2 * step)
            scale = maximum(abs, difference) + eps()
            @test maximum(abs, jacobian[:, column] - difference) <= 1e-4 * scale
        end
        println("TEMPERATURE_VALVE_408 $label 통과")
    end
    # 감지 포트: 열 포트 T의 온도만 면적을 정한다.
    valve = TemperatureControlValveTL(; sensor_time_constant_s=0, smoothing_factor=0, temperature_sensing=:thermal_port,
        activation_temperature_K=396)
    @test port_domains(valve)[end] == NuriNetwork.Thermal
    view, z = temperature_valve_point(valve, [3e5, 2e5], [333.0, 335.0])
    area, _ = NuriNetwork.temperature_valve_area(valve, view, NetworkPoint(z, Float64[], Float64[], 0.0))
    @test area ≈ 1e-10 + 0.5 * (1e-4 - 1e-10) rtol = 1e-12
    fluid_port = TemperatureControlValveG(; sensor_time_constant_s=0, temperature_sensing=:fluid_port)
    @test length(port_domains(fluid_port)) == 6
    # 감지 동역학: dT_S/dt = (T_in − T_S)/τ, 면적은 상태 T_S로 정한다.
    lagged = TemperatureControlValveTL(; sensor_time_constant_s=1.5, smoothing_factor=0)
    @test initial_states(lagged) == [293.15]
    view, z = temperature_valve_point(lagged, [3e5, 2e5], [333.0, 335.0])
    point = NetworkPoint(z, [332.0], Float64[], 0.0)
    dx = zeros(1)
    NuriNetwork.state_derivatives!(dx, lagged, view, point, initial_mode(lagged))
    @test dx[1] ≈ (334 - 332) / 1.5 rtol = 1e-12
    area, area_slope = NuriNetwork.temperature_valve_area(lagged, view, point)
    @test area ≈ 1e-10 + 0.25 * (1e-4 - 1e-10) rtol = 1e-12
    @test area_slope == 0
    @test_throws ArgumentError TemperatureControlValveTL(; temperature_range_K=0)
    @test_throws ArgumentError TemperatureControlValveG(; leakage_fraction=1)
    @test_throws ArgumentError TemperatureControlValveMA(; temperature_sensing=:wall)
end

@testset "408. 온도 제어 밸브 (G, TL, MA): 망에서 다 열린 밸브는 같은 면적의 국부 조임과 같다" begin
    # 작동 온도 200 K: 망 온도 (약 293 K)에서 밸브는 다 열려 S = S_max다.
    cases = (
        (:G, TemperatureControlValveG, LocalRestrictionG),
        (:TL, TemperatureControlValveTL, LocalRestrictionTL),
        (:MA, TemperatureControlValveMA, LocalRestrictionMA),
    )
    method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    for (domain, valve_type, restriction_type) in cases
        valve = valve_type(; activation_temperature_K=200, smoothing_factor=0, maximum_area_m2=1e-5, port_area_m2=1e-3)
        restriction = restriction_type(; restriction_type=:fixed, restriction_area_m2=1e-5, area_m2=1e-3)
        if domain === :G || domain === :MA
            # 기체·습공기 밸브는 이상 노즐 유량 식을 쓴다 (작업 175).
            restriction = NuriNetwork.valve_nozzle(restriction)
        end
        outputs = Matrix{Float64}[]
        for element in (valve, restriction)
            system = BlockSystem()
            add_block!(system, "net", NetworkBlock(domain_orifice_network(domain, element)))
            push!(outputs, simulate(system, method; t_end=0.05, n_steps=5).outputs["net"])
        end
        difference = maximum(abs, outputs[1] - outputs[2])
        println("TEMPERATURE_VALVE_408 망 $domain 차이 = $difference")
        @test difference <= 1e-9 * maximum(abs, outputs[2])
    end
end
