# 단위 테스트, 수치 벤치마크, 시간 측정에 공통으로 쓰는 전기 회로와 기준해다.
module ElectricalNetworkFixtures

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem

export circuit_system, voltage_ramp_system, c21_network, rectifier_network, c21_shockley,
       component_case, ELECTRICAL_METHODS, electrical_method, electrical_relative_error,
       read_electrical_columns

const ELECTRICAL_METHODS = (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))

function electrical_method(method, rtol)
    return method(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
end

function circuit_system(network)
    system = BlockSystem()
    add_block!(system, "circuit", NetworkBlock(network))
    return system
end

function voltage_ramp_system(network, slope)
    system = BlockSystem()
    add_block!(system, "slope", Constant(slope))
    add_block!(system, "ramp", Integrator(0.0))
    add_block!(system, "circuit", NetworkBlock(network))
    connect!(system, ("slope", 1), ("ramp", 1))
    connect!(system, ("ramp", 1), ("circuit", 1))
    return system
end

function c21_network(diode)
    network = PhysicalNetwork()
    add_component!(network, "u0", ACVoltageSource(; amplitude_V=1, shift_deg=180, frequency_Hz=150e3), "source", "ground")
    add_component!(network, "R1", Resistor(; resistance_Ohm=1e3), "source", "a")
    add_component!(network, "L", Inductor(; inductance_H=25.3e-6, parallel_conductance_S=0), "a", "b")
    add_component!(network, "iL", CurrentSensor(), "b", "A")
    add_component!(network, "R2", Resistor(; resistance_Ohm=20), "A", "c")
    add_component!(network, "C", Capacitor(; capacitance_F=100e-9, series_resistance_Ohm=0), "c", "ground")
    add_component!(network, "uC", VoltageSensor(), "c", "ground")
    add_component!(network, "D", diode, "A", "ground")
    return network
end

function rectifier_network()
    network = PhysicalNetwork()
    add_component!(network, "u0", ACVoltageSource(; amplitude_V=5, frequency_Hz=50), "source", "ground")
    add_component!(network, "D", ExponentialDiode(; emission_coefficient=1.8), "source", "out")
    add_component!(network, "R", Resistor(; resistance_Ohm=1e3), "out", "ground")
    add_component!(network, "C", Capacitor(; capacitance_F=10e-6, series_resistance_Ohm=0), "out", "ground")
    add_component!(network, "uC", VoltageSensor(), "out", "ground")
    return network
end

function c21_shockley(; cutoff=false)
    thermal_voltage_V = 1.380649e-23 * 298.15 / 1.602176634e-19
    return ExponentialDiode(; saturation_current_A=1e-8, emission_coefficient=26e-3 / thermal_voltage_V,
        reverse_cutoff=cutoff)
end

function voltage_load_network(source, resistance_Ohm, load; series_inductor=nothing)
    network = PhysicalNetwork()
    add_component!(network, "V", source, "source", "ground")
    add_component!(network, "R", Resistor(; resistance_Ohm), "source", "a")
    sensor_node = "a"
    if series_inductor !== nothing
        add_component!(network, "L", series_inductor, "a", "b")
        sensor_node = "b"
    end
    add_component!(network, "iC", CurrentSensor(), sensor_node, "out")
    add_component!(network, "C", load, "out", "ground")
    add_component!(network, "uC", VoltageSensor(), "out", "ground")
    return network
end

function current_load_network(source, resistance_Ohm, capacitance_F)
    network = PhysicalNetwork()
    add_component!(network, "I", source, "out", "ground")
    capacitor = Capacitor(; capacitance_F, series_resistance_Ohm=0)
    add_component!(network, "C", capacitor, "out", "ground")
    add_component!(network, "iR", CurrentSensor(), "out", "a")
    add_component!(network, "R", Resistor(; resistance_Ohm), "a", "ground")
    add_component!(network, "uR", VoltageSensor(), "out", "ground")
    return network
end

# E1: 직류 전압원, 직렬 저항, 누설이 있는 커패시터.
function component_case(::Val{1})
    source_V = 2.5
    resistance_Ohm = 1000.0
    capacitance_F = 2.2e-6
    series_Ohm = 47.0
    conductance_S = 1e-4
    initial_V = 0.3
    capacitor = Capacitor(; capacitance_F, series_resistance_Ohm=series_Ohm,
        parallel_conductance_S=conductance_S, initial_voltage_V=initial_V)
    network = voltage_load_network(DCVoltageSource(; voltage_V=source_V), resistance_Ohm, capacitor)
    total_Ohm = resistance_Ohm + series_Ohm
    decay = (1 / total_Ohm + conductance_S) / capacitance_F
    steady_V = source_V / (total_Ohm * capacitance_F * decay)
    function exact(t)
        capacitor_V = steady_V + (initial_V - steady_V) * exp(-decay * t)
        current_A = (source_V - capacitor_V) / total_Ohm
        return [current_A, capacitor_V + series_Ohm * current_A]
    end
    return circuit_system(network), 10e-3, exact
end

# E2: 직류 전압원, 직렬 저항, 누설이 있는 인덕터.
function component_case(::Val{2})
    source_V = 1.5
    resistance_Ohm = 10.0
    inductance_H = 4.7e-3
    series_Ohm = 3.3
    conductance_S = 1e-3
    initial_A = 0.02
    inductor = Inductor(; inductance_H, series_resistance_Ohm=series_Ohm,
        parallel_conductance_S=conductance_S, initial_current_A=initial_A)
    network = voltage_load_network(DCVoltageSource(; voltage_V=source_V), resistance_Ohm, inductor)
    conductance_factor = 1 + resistance_Ohm * conductance_S
    decay = (resistance_Ohm / conductance_factor + series_Ohm) / inductance_H
    steady_A = source_V / (conductance_factor * inductance_H * decay)
    function exact(t)
        current_A = steady_A + (initial_A - steady_A) * exp(-decay * t)
        voltage_V = (source_V - resistance_Ohm * current_A) / conductance_factor
        return [(source_V - voltage_V) / resistance_Ohm, voltage_V]
    end
    return circuit_system(network), 5e-3, exact
end

# x' = A x + b amp sin(ωt + φ). 처음 상태가 0인 계에 페이저 특수해를 더한다.
function sinusoidal_solution(matrix, forcing, amplitude, frequency_Hz, shift_deg)
    omega = 2pi * frequency_Hz
    phase = deg2rad(shift_deg)
    phasor = (im * omega * I - matrix) \ (forcing * amplitude)
    particular(t) = imag.(phasor * exp(im * (omega * t + phase)))
    initial_particular = particular(0.0)
    return t -> particular(t) - exp(matrix * t) * initial_particular
end

# E3: 위상이 있는 교류 전압원과 직렬 RLC.
function component_case(::Val{3})
    amplitude_V = 3.0
    frequency_Hz = 1e3
    shift_deg = 30.0
    resistance_Ohm = 50.0
    inductance_H = 10e-3
    capacitance_F = 1e-6
    source = ACVoltageSource(; amplitude_V, shift_deg, frequency_Hz)
    inductor = Inductor(; inductance_H, parallel_conductance_S=0)
    capacitor = Capacitor(; capacitance_F, series_resistance_Ohm=0)
    network = voltage_load_network(source, resistance_Ohm, capacitor; series_inductor=inductor)
    matrix = [-resistance_Ohm/inductance_H -1/inductance_H; 1/capacitance_F 0.0]
    exact = sinusoidal_solution(matrix, [1 / inductance_H, 0.0], amplitude_V, frequency_Hz, shift_deg)
    return circuit_system(network), 5e-3, exact
end

# E4: 직류 전류원과 병렬 RC. 전류 센서는 저항 가지에 있다.
function component_case(::Val{4})
    source_A = 3e-3
    resistance_Ohm = 500.0
    capacitance_F = 2e-6
    network = current_load_network(DCCurrentSource(; current_A=source_A), resistance_Ohm, capacitance_F)
    tau_s = resistance_Ohm * capacitance_F
    function exact(t)
        voltage_V = source_A * resistance_Ohm * (1 - exp(-t / tau_s))
        return [voltage_V / resistance_Ohm, voltage_V]
    end
    return circuit_system(network), 5e-3, exact
end

# E5: 위상이 있는 교류 전류원과 병렬 RC.
function component_case(::Val{5})
    amplitude_A = 2e-3
    frequency_Hz = 500.0
    shift_deg = -45.0
    resistance_Ohm = 1e3
    capacitance_F = 1e-6
    source = ACCurrentSource(; amplitude_A, shift_deg, frequency_Hz)
    network = current_load_network(source, resistance_Ohm, capacitance_F)
    matrix = fill(-1 / (resistance_Ohm * capacitance_F), 1, 1)
    voltage = sinusoidal_solution(matrix, [1 / capacitance_F], amplitude_A, frequency_Hz, shift_deg)
    function exact(t)
        voltage_V = only(voltage(t))
        return [voltage_V / resistance_Ohm, voltage_V]
    end
    return circuit_system(network), 10e-3, exact
end

# E6: 1000 V/s의 램프가 제어 전압원을 거쳐 직렬 RC를 구동한다.
function component_case(::Val{6})
    slope_V_s = 1000.0
    resistance_Ohm = 1e3
    capacitance_F = 1e-6
    capacitor = Capacitor(; capacitance_F, series_resistance_Ohm=0)
    network = voltage_load_network(ControlledVoltageSource(), resistance_Ohm, capacitor)
    tau_s = resistance_Ohm * capacitance_F
    function exact(t)
        decay = exp(-t / tau_s)
        return [slope_V_s * capacitance_F * (1 - decay), slope_V_s * (t - tau_s + tau_s * decay)]
    end
    return voltage_ramp_system(network, slope_V_s), 5e-3, exact
end

# E7: 2 A/s의 램프가 제어 전류원을 거쳐 병렬 RC를 구동한다.
function component_case(::Val{7})
    slope_A_s = 2.0
    resistance_Ohm = 500.0
    capacitance_F = 2e-6
    network = current_load_network(ControlledCurrentSource(), resistance_Ohm, capacitance_F)
    tau_s = resistance_Ohm * capacitance_F
    function exact(t)
        current_A = slope_A_s * (t - tau_s + tau_s * exp(-t / tau_s))
        return [current_A, current_A * resistance_Ohm]
    end
    return voltage_ramp_system(network, slope_A_s), 5e-3, exact
end

function electrical_relative_error(output, reference; scales=maximum(abs, reference; dims=2))
    return maximum(maximum(abs, output - reference; dims=2) ./ scales)
end

function read_electrical_columns(path, columns)
    lines = readlines(path)
    values = Matrix{Float64}(undef, length(columns), length(lines) - 1)
    for (i, line) in enumerate(view(lines, 2:length(lines)))
        fields = split(line, ',')
        for (row, column) in enumerate(columns)
            values[row, i] = parse(Float64, fields[column])
        end
    end
    return values
end

end
