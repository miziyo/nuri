# 사건형 IGBT와 저항의 교점을 식으로 구한다. 상용 소프트웨어 자료에 의존하지 않는다.
using NuriODE: BDF, NDF

function test_event_igbt(; options...)
    settings = (; current_A=[0, 10, 50], voltage_V=[0, 1, 1.4], threshold_V=6.0,
        off_conductance_S=1e-5, miller_resistance_Ohm=0.1, turn_on_delay_s=0.1e-6,
        rise_time_s=0.4e-6, turn_off_delay_s=0.2e-6, fall_time_s=0.6e-6, measurement_voltage_V=120.0)
    return EventIGBT(; settings..., options...)
end

function event_igbt_system(width_s; initial_V=0.0, supply_V=80.0, linear_solver=:auto, options...)
    circuit = PhysicalNetwork()
    add_component!(circuit, "source", DCVoltageSource(; voltage_V=supply_V), "s", "ground")
    gate = PulseVoltageSource(; initial_V, pulsed_V=12 - initial_V, delay_s=1e-6, rise_s=1e-7,
        fall_s=1e-7, width_s, period_s=8e-6)
    add_component!(circuit, "gate", gate, "g", "ground")
    add_component!(circuit, "load", Resistor(; resistance_Ohm=4.0), "s", "a")
    add_component!(circuit, "device", test_event_igbt(; options...), "g", "c", "ground")
    add_component!(circuit, "voltage", VoltageSensor(), "c", "ground")
    add_component!(circuit, "current", CurrentSensor(), "a", "c")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(circuit; linear_solver))
    return system
end

function event_igbt_reference(t, width_s; delay_s=1e-7)
    # i = (80 − v)/4이며 켜진 동안 표의 둘째 구간에서 v = 0.9 + 0.01 i이다.
    off_V = 80 / (1 + 4e-5)
    on_A = (80 - 0.9) / 4.01
    on_V = 80 - 4 * on_A
    # 문턱에 도달한 때부터 지연을 센다. 직렬 저항이 켤 때의 전압 기울기를 줄인다.
    start_s = 1.05e-6 + delay_s
    decrease_V_s = 120 / 0.4e-6 * 4 / 4.1
    finish_s = start_s + (off_V - on_V) / decrease_V_s
    stop_s = max(finish_s, 1.15e-6 + width_s) + 0.2e-6
    if t <= start_s
        return off_V
    elseif t <= finish_s
        return off_V - (t - start_s) * decrease_V_s
    elseif t <= stop_s
        return on_V
    end
    return min(off_V, on_V + (t - stop_s) * 120 / 0.6e-6)
end

@testset "사건형 IGBT의 지연, 짧은 펄스와 도통 전압" begin
    @test_throws ArgumentError test_event_igbt(; current_A=[0, 1])
    @test_throws ArgumentError test_event_igbt(; current_A=[0, 2, 2])
    @test_throws ArgumentError test_event_igbt(; voltage_V=[1, 2, 3])
    @test_throws ArgumentError test_event_igbt(; off_conductance_S=10.0)
    @test_throws ArgumentError test_event_igbt(; rise_time_s=0.0)
    @test_throws ArgumentError test_event_igbt(; turn_off_delay_s=-1e-7)
    @test_throws ArgumentError test_event_igbt(; measurement_voltage_V=NaN)
    for (width_s, delay_s, linear_solver) in ((2e-6, 1e-7, :auto), (5e-8, 1e-7, :sparse), (2e-6, 0.0, :auto))
        system = event_igbt_system(width_s; linear_solver, turn_on_delay_s=delay_s)
        # 같은 객체에서 여러 번 계산한다. 이전 풀이의 전환 시각이나 전압을 기억하면 안 된다.
        for method in (DormandPrince, BDF, NDF)
            result = simulate(system, method(; maximum_step_s=2e-8); t_end=6e-6, n_steps=1200)
            reference_V = [event_igbt_reference(t, width_s; delay_s) for t in result.t]
            @test maximum(abs, result.outputs["net"][1, :] .- reference_V) < 1e-7
            @test maximum(abs, result.outputs["net"][2, :] .- (80 .- reference_V) ./ 4) < 1e-7
        end
    end
    high = event_igbt_system(2e-6; initial_V=12.0)
    high_result = simulate(high, BDF(; maximum_step_s=2e-8); t_end=0.5e-6, n_steps=10)
    @test all(isapprox.(@view(high_result.outputs["net"][2, :]), (80 - 0.9) / 4.01; atol=1e-9))
    reverse = event_igbt_system(2e-6; initial_V=12.0, supply_V=-2.0)
    reverse_result = simulate(reverse, BDF(; maximum_step_s=2e-8); t_end=6e-6, n_steps=30)
    @test all(isapprox.(@view(reverse_result.outputs["net"][1, :]), -2 / (1 + 4e-5); atol=1e-9))
end
