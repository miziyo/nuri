# 055a의 시험 회로 A1~A11과 센서 순서에 맞춘 해석해를 정의한다.
module ElectricalTwoportsFixtures

using LinearAlgebra: exp
using NuriNetwork
using NuriSystem: BlockSystem, add_block!

export electrical_twoports_circuit, build_electrical_twoports_system,
       electrical_twoports_reference, electrical_twoports_relative_error

# 055a B1 한계. 행은 DOPRI5, BDF, NDF 순이고 각 행은 rtol 1e-6, 1e-8, 1e-10 순이다.
# 시제품 measure.jl의 해석해 대비 오차를 3배 한 뒤 올린 명세 값을 쓴다.
const STANDARD_REFERENCE_LIMITS = ((5e-7, 6e-9, 6e-11), (4e-6, 9e-8, 3e-9), (5e-6, 1e-7, 3e-9))
const MOTOR_REFERENCE_LIMITS = ((7e-6, 6e-8, 3e-10), (3e-6, 8e-8, 2e-9), (3e-6, 8e-8, 2e-9))
const COIL_REFERENCE_LIMITS = ((2e-6, 2e-8, 2e-10), (3e-5, 6e-7, 2e-8), (3e-5, 6e-7, 2e-8))

function reference_limits(name)
    if name == "A4"
        return MOTOR_REFERENCE_LIMITS
    elseif name == "A5"
        return COIL_REFERENCE_LIMITS
    end
    return STANDARD_REFERENCE_LIMITS
end

function ideal_capacitor(capacitance_F)
    return Capacitor(; capacitance_F, series_resistance_Ohm=0, parallel_conductance_S=0, initial_voltage_V=0)
end

# A1 손실 적분기. 출력은 연산 증폭기 전압 [V]과 부하 전류 [A]다.
function circuit(::Val{:A1})
    network = PhysicalNetwork()
    add_component!(network, "Vin", DCVoltageSource(; voltage_V=1), "in", "ground")
    add_component!(network, "R1", Resistor(; resistance_Ohm=1e3), "in", "m")
    add_component!(network, "U", OpAmp(), "ground", "m", "o")
    add_component!(network, "Rf", Resistor(; resistance_Ohm=10e3), "m", "o")
    add_component!(network, "C", ideal_capacitor(1e-6), "m", "o")
    add_component!(network, "Vo", VoltageSensor(), "o", "ground")
    add_component!(network, "IL", CurrentSensor(), "o", "l")
    add_component!(network, "RL", Resistor(; resistance_Ohm=2e3), "l", "ground")

    function exact(t)
        output_voltage_V = 10 * expm1(-t / 10e-3)
        load_current_A = output_voltage_V / 2e3
        return [output_voltage_V, load_current_A]
    end
    return (network=network, stop_s=30e-3, exact=exact)
end

# A2 Gyrator. 1차 쪽 등가 인덕턴스는 C/G²이다.
function circuit(::Val{:A2})
    conductance_S = 0.01
    capacitance_F = 1e-6
    resistance_Ohm = 100.0
    network = PhysicalNetwork()
    add_component!(network, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(network, "R", Resistor(; resistance_Ohm), "s", "a")
    add_component!(network, "I1", CurrentSensor(), "a", "b")
    add_component!(network, "Gy", Gyrator(; conductance_S), "b", "ground", "c", "ground")
    add_component!(network, "C", ideal_capacitor(capacitance_F), "c", "ground")
    add_component!(network, "V2", VoltageSensor(), "c", "ground")

    inductance_H = capacitance_F / conductance_S^2
    tau_s = inductance_H / resistance_Ohm
    function exact(t)
        primary_current_A = -expm1(-t / tau_s) / resistance_Ohm
        secondary_voltage_V = primary_current_A / conductance_S
        return [primary_current_A, secondary_voltage_V]
    end
    return (network=network, stop_s=5e-4, exact=exact)
end

# A3 변압기. 2차 저항과 커패시터를 1차 쪽으로 환산해 시정수를 구한다.
function circuit(::Val{:A3})
    winding_ratio = 2.0
    source_voltage_V = 10.0
    primary_resistance_Ohm = 10.0
    load_resistance_Ohm = 100.0
    capacitance_F = 10e-6
    network = PhysicalNetwork()
    add_component!(network, "Vs", DCVoltageSource(; voltage_V=source_voltage_V), "s", "ground")
    add_component!(network, "R1", Resistor(; resistance_Ohm=primary_resistance_Ohm), "s", "a")
    add_component!(network, "I1", CurrentSensor(), "a", "b")
    add_component!(network, "T", IdealTransformer(; winding_ratio), "b", "ground", "c", "ground")
    add_component!(network, "I2", CurrentSensor(), "c", "d")
    add_component!(network, "R2", Resistor(; resistance_Ohm=load_resistance_Ohm), "d", "e")
    add_component!(network, "C", ideal_capacitor(capacitance_F), "e", "ground")
    add_component!(network, "VC", VoltageSensor(), "e", "ground")

    equivalent_resistance_Ohm = primary_resistance_Ohm + winding_ratio^2 * load_resistance_Ohm
    equivalent_capacitance_F = capacitance_F / winding_ratio^2
    tau_s = equivalent_resistance_Ohm * equivalent_capacitance_F
    function exact(t)
        primary_current_A = (source_voltage_V / equivalent_resistance_Ohm) * exp(-t / tau_s)
        load_current_A = winding_ratio * primary_current_A
        capacitor_voltage_V = -(source_voltage_V / winding_ratio) * expm1(-t / tau_s)
        return [primary_current_A, load_current_A, capacitor_voltage_V]
    end
    return (network=network, stop_s=7e-3, exact=exact)
end

# A4 전동기. 상태와 출력 순서는 전류 [A], 각속도 [rad/s], 각 [rad]이다.
function circuit(::Val{:A4})
    source_voltage_V = 12.0
    resistance_Ohm = 2.0
    inductance_H = 0.01
    constant_V_s_rad = 0.05
    inertia_kg_m2 = 1e-3
    damping_N_m_s_rad = 1e-4
    network = PhysicalNetwork()
    add_component!(network, "Vs", DCVoltageSource(; voltage_V=source_voltage_V), "s", "ground")
    add_component!(network, "R", Resistor(; resistance_Ohm), "s", "a")
    inductor = Inductor(; inductance_H, series_resistance_Ohm=0, parallel_conductance_S=0, initial_current_A=0)
    add_component!(network, "L", inductor, "a", "b")
    add_component!(network, "I", CurrentSensor(), "b", "c")
    motor = RotationalElectromechanicalConverter(; constant_V_s_rad)
    add_component!(network, "M", motor, "c", "ground", "w", "ground")
    add_component!(network, "J", Inertia(; inertia_kg_m2, initial_velocity_rad_s=0), "w")
    add_component!(network, "B", RotationalDamper(; damping_N_m_s_rad), "w", "ground")
    add_component!(network, "S", RotationalMotionSensor(), "w", "ground")

    # 마지막 좌표를 1로 두면 확대 행렬의 마지막 열이 상수 입력에 대한 해가 된다.
    augmented = [
        (-resistance_Ohm / inductance_H) (-constant_V_s_rad / inductance_H) 0 (source_voltage_V / inductance_H)
        (constant_V_s_rad / inertia_kg_m2) (-damping_N_m_s_rad / inertia_kg_m2) 0 0
        0 1 0 0
        0 0 0 0
    ]
    exact(t) = exp(augmented * t)[1:3, 4]
    return (network=network, stop_s=0.5, exact=exact)
end

# A5 음성 코일. 전류를 소거하면 역기전력이 감쇠 K²/R을 더한다.
function circuit(::Val{:A5})
    source_voltage_V = 5.0
    resistance_Ohm = 4.0
    constant_V_s_m = 2.0
    mass_kg = 0.05
    stiffness_N_m = 400.0
    damping_N_s_m = 0.5
    network = PhysicalNetwork()
    add_component!(network, "Vs", DCVoltageSource(; voltage_V=source_voltage_V), "s", "ground")
    add_component!(network, "R", Resistor(; resistance_Ohm), "s", "a")
    add_component!(network, "I", CurrentSensor(), "a", "b")
    coil = TranslationalElectromechanicalConverter(; constant_V_s_m)
    add_component!(network, "M", coil, "b", "ground", "x", "ground")
    add_component!(network, "m", Mass(; mass_kg, initial_velocity_m_s=0), "x")
    add_component!(network, "k", TranslationalSpring(; stiffness_N_m, initial_deformation_m=0), "x", "ground")
    add_component!(network, "c", TranslationalDamper(; damping_N_s_m), "x", "ground")
    add_component!(network, "S", TranslationalMotionSensor(), "x", "ground")

    effective_damping_N_s_m = damping_N_s_m + constant_V_s_m^2 / resistance_Ohm
    force_N = constant_V_s_m * source_voltage_V / resistance_Ohm
    augmented = [
        0 1 0
        (-stiffness_N_m / mass_kg) (-effective_damping_N_s_m / mass_kg) (force_N / mass_kg)
        0 0 0
    ]
    function exact(t)
        displacement_m, velocity_m_s = exp(augmented * t)[1:2, 3]
        current_A = (source_voltage_V - constant_V_s_m * velocity_m_s) / resistance_Ohm
        return [current_A, velocity_m_s, displacement_m]
    end
    return (network=network, stop_s=0.5, exact=exact)
end

# A6~A9와 A11의 입력은 1 V, 1 kΩ, 1 µF의 RC 회로다.
const INPUT_TAU_S = 1e-3

function input_source_resistor()
    network = PhysicalNetwork()
    add_component!(network, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(network, "R", Resistor(; resistance_Ohm=1e3), "s", "a")
    return network
end

input_capacitor_voltage_V(t) = -expm1(-t / INPUT_TAU_S)
input_capacitor_current_A(t) = 1e-3 * exp(-t / INPUT_TAU_S)

# A6 전압 제어 전압원. 부하 전류를 읽는다.
function circuit(::Val{:A6})
    gain = 5.0
    load_resistance_Ohm = 500.0
    network = input_source_resistor()
    add_component!(network, "C", ideal_capacitor(1e-6), "a", "ground")
    add_component!(network, "E", VoltageControlledVoltageSource(; gain), "a", "ground", "o", "ground")
    add_component!(network, "I", CurrentSensor(), "o", "l")
    add_component!(network, "RL", Resistor(; resistance_Ohm=load_resistance_Ohm), "l", "ground")

    exact(t) = [gain * input_capacitor_voltage_V(t) / load_resistance_Ohm]
    return (network=network, stop_s=5e-3, exact=exact)
end

# A7 전압 제어 전류원. 부하 커패시터의 전류와 전압을 읽는다.
function circuit(::Val{:A7})
    transconductance_S = 1e-3
    load_capacitance_F = 2e-6
    network = input_source_resistor()
    add_component!(network, "C", ideal_capacitor(1e-6), "a", "ground")
    add_component!(network, "G", VoltageControlledCurrentSource(; transconductance_S), "a", "ground", "o", "ground")
    add_component!(network, "I", CurrentSensor(), "o", "l")
    add_component!(network, "C2", ideal_capacitor(load_capacitance_F), "l", "ground")
    add_component!(network, "V", VoltageSensor(), "l", "ground")

    function exact(t)
        input_voltage_V = input_capacitor_voltage_V(t)
        load_current_A = transconductance_S * input_voltage_V
        charge_C = transconductance_S * (t - INPUT_TAU_S * input_voltage_V)
        return [load_current_A, charge_C / load_capacitance_F]
    end
    return (network=network, stop_s=5e-3, exact=exact)
end

function add_current_control_load!(network, load_resistance_Ohm)
    add_component!(network, "C", ideal_capacitor(1e-6), "b", "ground")
    add_component!(network, "RL", Resistor(; resistance_Ohm=load_resistance_Ohm), "o", "ground")
    add_component!(network, "V", VoltageSensor(), "o", "ground")
    return nothing
end

# A8 전류 제어 전압원. 제어 전류에 비례하는 출력 전압을 읽는다.
function circuit(::Val{:A8})
    transresistance_Ohm = 100.0
    network = input_source_resistor()
    add_component!(network, "H", CurrentControlledVoltageSource(; transresistance_Ohm), "a", "b", "o", "ground")
    add_current_control_load!(network, 500.0)

    exact(t) = [transresistance_Ohm * input_capacitor_current_A(t)]
    return (network=network, stop_s=5e-3, exact=exact)
end

# A9 전류 제어 전류원. 출력 전류를 부하 전압으로 읽는다.
function circuit(::Val{:A9})
    gain = 3.0
    load_resistance_Ohm = 500.0
    network = input_source_resistor()
    add_component!(network, "F", CurrentControlledCurrentSource(; gain), "a", "b", "o", "ground")
    add_current_control_load!(network, load_resistance_Ohm)

    exact(t) = [gain * input_capacitor_current_A(t) * load_resistance_Ohm]
    return (network=network, stop_s=5e-3, exact=exact)
end

# A10 기준 절점이 없는 회로. 두 절점 식의 차로 전압차를 구한다.
function circuit(::Val{:A10})
    capacitance_F = 1e-6
    parasitic_conductance_S = 1e-3
    resistance_Ohm = 2e3
    source_current_A = 1e-3
    network = PhysicalNetwork()
    reference = FloatingReference(; capacitance_F, parasitic_conductance_S)
    add_component!(network, "Is", DCCurrentSource(; current_A=source_current_A), "a", "b")
    add_component!(network, "FA", reference, "a")
    add_component!(network, "FB", reference, "b")
    add_component!(network, "IR", CurrentSensor(), "a", "r")
    add_component!(network, "R", Resistor(; resistance_Ohm), "r", "b")
    add_component!(network, "V", VoltageSensor(), "a", "b")

    difference_conductance_S = parasitic_conductance_S + 2 / resistance_Ohm
    rate_per_s = difference_conductance_S / capacitance_F
    final_voltage_V = 2 * source_current_A / difference_conductance_S
    function exact(t)
        voltage_V = -final_voltage_V * expm1(-rate_per_s * t)
        return [voltage_V / resistance_Ohm, voltage_V]
    end
    return (network=network, stop_s=2.5e-3, exact=exact)
end

# A11 개방 소자를 붙인 RC 회로. 커패시터 전압을 읽는다.
function circuit(::Val{:A11})
    network = input_source_resistor()
    add_component!(network, "Rinf", InfiniteResistance(), "s", "a")
    add_component!(network, "C", ideal_capacitor(1e-6), "a", "ground")
    add_component!(network, "Open", OpenCircuit(), "a")
    add_component!(network, "V", VoltageSensor(), "a", "ground")

    exact(t) = [input_capacitor_voltage_V(t)]
    return (network=network, stop_s=5e-3, exact=exact)
end

"""
    electrical_twoports_circuit(name)

055a 회로의 회로망, 적분 끝 시각 [s], 센서 출력 y(t)의 해석해 함수를 반환한다.
"""
electrical_twoports_circuit(name) = circuit(Val(Symbol(name)))

"""
    build_electrical_twoports_system(network; linear_solver=:auto)

절점 전류 보존식 Σi = 0과 부품 식을 푸는 회로망을 시스템의 net 블록으로 감싼다.
"""
function build_electrical_twoports_system(network; linear_solver=:auto)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    return system
end

"""
    electrical_twoports_reference(name; simscape=false)

기준 CSV에서 기록 시각 t [s]와 출력 y(t)를 읽는다.
출력 행렬의 행은 센서, 열은 기록 시각 순이다.
"""
function electrical_twoports_reference(name; simscape=false)
    prefix = simscape ? "simscape_electrical_twoports" : "electrical_twoports_reference"
    path = joinpath(@__DIR__, "data", "$(prefix)_$name.csv")
    lines = readlines(path)
    column_count = length(split(first(lines), ','))
    records = Matrix{Float64}(undef, column_count, length(lines) - 1)
    for (i, line) in enumerate(view(lines, 2:length(lines)))
        records[:, i] = parse.(Float64, split(line, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    electrical_twoports_relative_error(outputs, reference)

출력별 maxₜ |y(t) − y_ref(t)| / maxₜ |y_ref(t)| 중 가장 큰 값을 반환한다.
"""
function electrical_twoports_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        reference_row = view(reference, row, :)
        scale = max(maximum(abs, reference_row), 1e-300)
        error = maximum(abs, view(outputs, row, :) .- reference_row)
        worst = max(worst, error / scale)
    end
    return worst
end

end
