# 전기 부품의 해석해와 다이오드 회로의 시작·전환·되먹임을 확인한다.

@testset "3. 부품 식 E1~E7" begin
    for case_number in 1:7, (name, method) in ELECTRICAL_METHODS
        @testset "E$case_number $name" begin
            system, t_end, exact = component_case(Val(case_number))
            result = simulate(system, electrical_method(method, 1e-10); t_end, n_steps=100)
            reference = reduce(hcat, map(exact, result.t))
            limit = name == "dopri5" ? 2e-9 : 1e-8
            @test electrical_relative_error(result.outputs["circuit"], reference) <= limit
        end
    end
end

function diode_chain(source, diode)
    network = PhysicalNetwork()
    add_component!(network, "V", source, "source", "ground")
    add_component!(network, "R", Resistor(; resistance_Ohm=1e3), "source", "a")
    add_component!(network, "iD", CurrentSensor(), "a", "out")
    add_component!(network, "D", diode, "out", "ground")
    add_component!(network, "uD", VoltageSensor(), "out", "ground")
    return network
end

@testset "6. 처음부터 순방향" begin
    method = electrical_method(ELECTRICAL_METHODS[2][2], 1e-8)
    source = DCVoltageSource(; voltage_V=5)
    ideal = simulate(circuit_system(diode_chain(source, ideal_diode())), method; t_end=1e-3, n_steps=100)
    @test maximum(abs, ideal.outputs["circuit"][1, :] .- 5e-3) <= 1e-12

    diode = ExponentialDiode(; saturation_current_A=1e-12, emission_coefficient=1.8)
    result = simulate(circuit_system(diode_chain(source, diode)), method; t_end=1e-3, n_steps=100)
    current_A = result.outputs["circuit"][1, :]
    voltage_V = result.outputs["circuit"][2, :]
    emission_voltage_V = 1.8 * (1.380649e-23 * 298.15 / 1.602176634e-19)
    expected_A = 1e-12 .* expm1.(voltage_V ./ emission_voltage_V)
    @test maximum(abs, current_A - expected_A) <= 1e-12
end

function sine_inductor_system(diode)
    network = PhysicalNetwork()
    add_component!(network, "V", ACVoltageSource(; frequency_Hz=1e3), "source", "ground")
    add_component!(network, "R", Resistor(; resistance_Ohm=100), "source", "a")
    add_component!(network, "L", Inductor(; inductance_H=1e-3, parallel_conductance_S=0), "a", "b")
    add_component!(network, "iL", CurrentSensor(), "b", "d")
    add_component!(network, "R2", Resistor(; resistance_Ohm=1e6), "d", "ground")
    add_component!(network, "D", diode, "d", "ground")
    return circuit_system(network)
end

@testset "7. 시작 탐침" begin
    bdf = electrical_method(ELECTRICAL_METHODS[2][2], 1e-8)
    full = simulate(sine_inductor_system(c21_shockley()), bdf; t_end=1e-3, n_steps=100)
    for (name, method_type) in ELECTRICAL_METHODS
        @testset "$name" begin
            method = electrical_method(method_type, 1e-8)
            ramp = voltage_ramp_system(diode_chain(ControlledVoltageSource(), ideal_diode()), 1000.0)
            ramp_result = simulate(ramp, method; t_end=1e-3, n_steps=100)
            @test maximum(abs, ramp_result.outputs["circuit"][1, :] - ramp_result.t) <= 1e-12

            ideal = simulate(sine_inductor_system(ideal_diode()), method; t_end=1e-3, n_steps=100)
            @test length(ideal.events) == 1
            @test abs(only(ideal.events).time_s - 5.10e-4) <= 1e-5
            @test maximum(ideal.outputs["circuit"][1, :]) > 9e-3

            cutoff = simulate(sine_inductor_system(c21_shockley(; cutoff=true)), method; t_end=1e-3, n_steps=100)
            @test length(cutoff.events) == 1
            @test abs(only(cutoff.events).time_s - 5.0e-4) <= 1e-5
            @test maximum(cutoff.outputs["circuit"][1, :]) > 6e-3
            @test maximum(abs, cutoff.outputs["circuit"][1, :] - full.outputs["circuit"][1, :]) <= 1e-7
        end
    end
end

@testset "017c 7. RK4 시작 탐침" begin
    network = diode_chain(ControlledVoltageSource(), ideal_diode())
    system = voltage_ramp_system(network, 1000.0)
    result = simulate(system, RK4(); t_end=1e-3, n_steps=100)
    @test maximum(abs, result.outputs["circuit"][1, :] - result.t) <= 1e-12
    @test isempty(result.events)
end

function series_diode_system(double)
    network = PhysicalNetwork()
    add_component!(network, "V", ACVoltageSource(; amplitude_V=5, frequency_Hz=1e3), "source", "ground")
    add_component!(network, "R", Resistor(; resistance_Ohm=100), "source", "out")
    add_component!(network, "L", Inductor(; inductance_H=10e-3, parallel_conductance_S=0), "out", "ground")
    add_component!(network, "uD", VoltageSensor(), "out", "ground")
    if double
        diode = PiecewiseLinearDiode(; forward_voltage_V=0.3, on_resistance_Ohm=1, off_conductance_S=1e-6)
        add_component!(network, "D1", diode, "out", "between")
        add_component!(network, "D2", diode, "between", "ground")
    else
        diode = PiecewiseLinearDiode(; forward_voltage_V=0.6, on_resistance_Ohm=2, off_conductance_S=0.5e-6)
        add_component!(network, "D", diode, "out", "ground")
    end
    return circuit_system(network)
end

@testset "8. 직렬 다이오드의 동시 전환" begin
    for (name, method_type) in ELECTRICAL_METHODS
        @testset "$name" begin
            method = electrical_method(method_type, 1e-10)
            double = simulate(series_diode_system(true), method; t_end=3e-3, n_steps=300)
            single = simulate(series_diode_system(false), method; t_end=3e-3, n_steps=300)
            @test length(double.events) == 14
            @test length(single.events) == 7
            @test electrical_relative_error(double.outputs["circuit"], single.outputs["circuit"]) <= 1e-8
        end
    end
end

function feedback_system(feedback, sensor_port)
    network = PhysicalNetwork()
    add_component!(network, "V", ControlledVoltageSource(), "source", "ground")
    add_component!(network, "iC", CurrentSensor(), "source", "a")
    add_component!(network, "R", Resistor(; resistance_Ohm=1e3), "a", "out")
    add_component!(network, "C", Capacitor(; series_resistance_Ohm=0, initial_voltage_V=1), "out", "ground")
    add_component!(network, "uC", VoltageSensor(), "out", "ground")
    system = circuit_system(network)
    add_block!(system, "feedback", feedback)
    connect!(system, ("circuit", sensor_port), ("feedback", 1))
    connect!(system, ("feedback", 1), ("circuit", 1))
    return system
end

@testset "9. 직접 전달과 되먹임" begin
    for (name, method_type) in ELECTRICAL_METHODS
        @testset "$name" begin
            method = electrical_method(method_type, 1e-10)
            integrating = simulate(feedback_system(Integrator(0.0), 2), method; t_end=5e-3, n_steps=100)
            matrix = [-1000.0 1000.0; 1.0 0.0]
            expected_V = [(exp(matrix * t) * [1.0, 0.0])[1] for t in integrating.t]
            @test maximum(abs, integrating.outputs["circuit"][2, :] - expected_V) <= 1e-8

            algebraic = simulate(feedback_system(Gain(-500.0), 1), method; t_end=5e-3, n_steps=100)
            expected_V = exp.(-algebraic.t ./ (1.5e3 * 1e-6))
            @test maximum(abs, algebraic.outputs["circuit"][2, :] - expected_V) <= 1e-8
        end
    end
end

# 1 V 원천, 1 Ω, 직렬 저항이 r인 1 µF와 2 µF의 병렬. 두 커패시터가 전하를 나누는 시간 상수는 약 2 r C₁C₂/(C₁ + C₂)로, r = 1e-6 Ω이면 1.3e-12 s다.
@testset "136. 직렬 저항이 아주 작은 병렬 커패시터 r = $r, $name" for r in (1e-6, 1e-4), (name, method_type) in ELECTRICAL_METHODS[2:3]
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "source", "ground")
    add_component!(network, "R", Resistor(), "source", "a")
    add_component!(network, "C1", Capacitor(; capacitance_F=1e-6, series_resistance_Ohm=r), "a", "ground")
    add_component!(network, "C2", Capacitor(; capacitance_F=2e-6, series_resistance_Ohm=r), "a", "ground")
    add_component!(network, "u", VoltageSensor(), "a", "ground")
    t_end = 6e-6
    result = simulate(circuit_system(network), method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end, n_steps=100)
    # 마디 전압 v = (r + x₁ + x₂)/(r + 2), 두 상태의 지수 해. 전하를 나누는 빠른 모드는 끝 시각에 사라져 느린 모드만 남는다.
    rate_matrix = [1/(r + 2)-1 1/(r + 2); 1/(2(r + 2)) (1/(r + 2)-1)/2] ./ (r * 1e-6)
    x = [1.0, 1.0] - exp(rate_matrix * t_end) * [1.0, 1.0]
    @test result.outputs["circuit"][1, end] ≈ (r + sum(x)) / (r + 2) atol = 2e-9
end
