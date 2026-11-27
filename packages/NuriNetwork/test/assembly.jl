# 회로망 연결 검사, 부품 매개변수와 대수식의 특이 오류를 확인한다.

struct OtherDomain <: Domain end
struct OtherResistor <: Component end
NuriNetwork.port_domains(::OtherResistor) = (OtherDomain, OtherDomain)

function NuriNetwork.evaluate!(F, J, ::OtherResistor, view, p, mode)
    flow = across(p, view, 1) - across(p, view, 2)
    add_flow!(F, view, 1, flow)
    add_flow!(F, view, 2, -flow)
    stamp_conductance!(J, view, 1, 2, 1.0)
    return nothing
end

@testset "1. 조립 오류와 복사" begin
    network = PhysicalNetwork()
    @test_throws ArgumentError NetworkBlock(network)
    add_component!(network, "R", Resistor(), "a", "ground")
    @test_throws ArgumentError add_component!(network, "R", Resistor(), "b", "ground")
    @test_throws ArgumentError add_component!(network, "S", VoltageSensor(), "a")
    error = try
        add_component!(network, "other", OtherResistor(), "unconnected", "a")
    catch exception
        exception
    end
    @test error isa ArgumentError
    message = sprint(showerror, error)
    @test all(word -> occursin(word, message), ("other", "port 2", "Electrical", "OtherDomain"))
    @test add_component!(network, "R2", Resistor(), "unconnected", "ground") == 2
    block = NetworkBlock(network)
    add_component!(network, "sensor", VoltageSensor(), "a", "ground")
    @test n_outputs(block) == 0
    @test n_outputs(NetworkBlock(network)) == 1
end

@testset "2. 부품 매개변수 검사" begin
    @test_throws ArgumentError Resistor(; resistance_Ohm=0)
    @test_throws ArgumentError Capacitor(; capacitance_F=0)
    @test_throws ArgumentError Capacitor(; series_resistance_Ohm=-1)
    @test_throws ArgumentError Capacitor(; parallel_conductance_S=-1)
    @test_throws ArgumentError Inductor(; inductance_H=0)
    @test_throws ArgumentError Inductor(; series_resistance_Ohm=-1)
    @test_throws ArgumentError Inductor(; parallel_conductance_S=-1)
    @test_throws ArgumentError ACVoltageSource(; frequency_Hz=0)
    @test_throws ArgumentError ACCurrentSource(; frequency_Hz=-1)
    @test_throws ArgumentError PiecewiseLinearDiode(; forward_voltage_V=-1)
    @test_throws ArgumentError PiecewiseLinearDiode(; on_resistance_Ohm=-1)
    @test_throws ArgumentError PiecewiseLinearDiode(; off_conductance_S=-1)
    @test_throws ArgumentError ExponentialDiode(; saturation_current_A=0)
    @test_throws ArgumentError ExponentialDiode(; emission_coefficient=0)
    @test_throws ArgumentError ExponentialDiode(; temperature_K=0)
end

function parallel_capacitors(resistance_Ohm)
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "source", "ground")
    add_component!(network, "R", Resistor(), "source", "out")
    add_component!(network, "C1", Capacitor(; capacitance_F=1e-6, series_resistance_Ohm=resistance_Ohm), "out", "ground")
    add_component!(network, "C2", Capacitor(; capacitance_F=2e-6, series_resistance_Ohm=resistance_Ohm), "out", "ground")
    add_component!(network, "uC", VoltageSensor(), "out", "ground")
    return network
end

@testset "4. 종속 상태 처리 (019)" begin
    shared_capacitors = parallel_capacitors(0)
    parallel_voltage = PhysicalNetwork()
    add_component!(parallel_voltage, "V", DCVoltageSource(), "out", "ground")
    add_component!(parallel_voltage, "C", Capacitor(; series_resistance_Ohm=0), "out", "ground")

    series_inductors = PhysicalNetwork()
    add_component!(series_inductors, "V", DCVoltageSource(), "source", "ground")
    add_component!(series_inductors, "L1", Inductor(; inductance_H=1e-3, parallel_conductance_S=0), "source", "m")
    add_component!(series_inductors, "L2", Inductor(; inductance_H=2e-3, parallel_conductance_S=0), "m", "out")
    add_component!(series_inductors, "R", Resistor(), "out", "ground")

    series_current = PhysicalNetwork()
    add_component!(series_current, "I", DCCurrentSource(; current_A=1e-3), "out", "ground")
    add_component!(series_current, "L", Inductor(; parallel_conductance_S=0), "out", "ground")

    parallel_diode = PhysicalNetwork()
    add_component!(parallel_diode, "V", DCVoltageSource(), "source", "ground")
    add_component!(parallel_diode, "R", Resistor(), "source", "out")
    add_component!(parallel_diode, "D", ideal_diode(), "out", "ground")
    add_component!(parallel_diode, "C", Capacitor(; series_resistance_Ohm=0), "out", "ground")

    method = electrical_method(ELECTRICAL_METHODS[2][2], 1e-8)
    run_circuit(network) = simulate(circuit_system(network), method; t_end=10e-3, n_steps=100)
    @testset "가" begin
        result = run_circuit(shared_capacitors)
        @test abs(result.outputs["circuit"][1, end] - 1.0) <= 1e-6
    end
    for (label, network) in (("나", parallel_voltage), ("라", series_current))
        @testset "$label" begin
            caught = try
                run_circuit(network)
                nothing
            catch exception
                exception
            end
            @test caught isa ArgumentError
            @test occursin("inconsistent dependent states", sprint(showerror, caught))
        end
    end
    for (label, network) in (("다", series_inductors), ("마", parallel_diode))
        @testset "$label" begin
            @test begin
                run_circuit(network)
                true
            end
        end
    end
end

@testset "5. 커패시터 직렬 저항으로 종속 해소" begin
    for (name, method) in ELECTRICAL_METHODS[2:3]
        @testset "$name" begin
            system = circuit_system(parallel_capacitors(0.01))
            result = simulate(system, electrical_method(method, 1e-8); t_end=10e-3, n_steps=100)
            @test abs(result.outputs["circuit"][1, end] - 1.0) <= 1e-6
        end
    end
end
