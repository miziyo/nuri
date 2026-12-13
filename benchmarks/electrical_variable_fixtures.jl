# 055b 시험 회로와 기준해 및 Simscape 기록을 읽는 함수를 정의한다.
module ElectricalVariableFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export electrical_variable_circuit, build_electrical_variable_system,
       electrical_variable_reference, electrical_variable_relative_error

# 055b B1 한계. 시제품의 기준해 오차를 3배 한 뒤 올린 명세 값이다.
# 각 회로의 행은 DOPRI5, BDF, NDF 순이고 열은 rtol 1e-6, 1e-8, 1e-10 순이다.
const REFERENCE_LIMITS = (
    ((5e-7, 6e-9, 6e-11), (9e-6, 2e-7, 3e-9), (2e-5, 2e-7, 3e-9)),
    ((2e-5, 9e-8, 1e-9), (8e-6, 3e-7, 7e-9), (1e-5, 3e-7, 7e-9)),
    ((3e-5, 7e-8, 2e-9), (3e-5, 7e-7, 2e-8), (5e-5, 6e-7, 3e-8)),
    ((4e-6, 5e-9, 6e-11), (4e-6, 1e-7, 3e-9), (5e-6, 1e-7, 3e-9)),
    ((1e-13, 1e-13, 1e-13), (5e-6, 4e-8, 2e-9), (3e-6, 4e-8, 2e-9)),
)

# 055b B2 한계. Simscape R2026a ode15s 기록과 시제품의 최대 차이를
# 3배 한 뒤 올린 명세 값이며 C1~C5 순이다.
const SIMSCAPE_LIMITS = (3e-9, 5e-9, 3e-8, 3e-9, 2e-9)

function circuit_capacitor()
    return Capacitor(; capacitance_F=10e-6, series_resistance_Ohm=0,
        parallel_conductance_S=0, initial_voltage_V=0)
end

# C1. 스위치로 RC 부하를 연결하며 전원 전류 [A]와 커패시터 전압 [V]을 기록한다.
function circuit(::Val{1})
    network = PhysicalNetwork()
    add_component!(network, "Vs", DCVoltageSource(; voltage_V=10), "s", "ground")
    add_component!(network, "R", Resistor(; resistance_Ohm=100), "s", "a")
    add_component!(network, "I", CurrentSensor(), "a", "b")
    add_component!(network, "SW", ElectricalSwitch(), "b", "c")
    add_component!(network, "C", circuit_capacitor(), "c", "ground")
    add_component!(network, "RL", Resistor(; resistance_Ohm=1e3), "c", "ground")
    add_component!(network, "V", VoltageSensor(), "c", "ground")
    control = SineWave(; amplitude=1, bias=0, frequency_Hz=50)
    return (; network, control, stop_s=0.04)
end

# C2. R = 50 + 100 sin(2π 100 t) [Ω]로 구동한 RC 회로의 전류와 전압을 기록한다.
function circuit(::Val{2})
    network = PhysicalNetwork()
    add_component!(network, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(network, "I", CurrentSensor(), "s", "a")
    add_component!(network, "RV", VariableResistor(; minimum_resistance_Ohm=10), "a", "c")
    add_component!(network, "C", circuit_capacitor(), "c", "ground")
    add_component!(network, "V", VoltageSensor(), "c", "ground")
    control = SineWave(; amplitude=100, bias=50, frequency_Hz=100)
    return (; network, control, stop_s=0.02)
end

# C3. 정현파 전류로 구동한 멤리스터의 전압 [V]을 기록한다.
function circuit(::Val{3})
    network = PhysicalNetwork()
    add_component!(network, "Is", ACCurrentSource(; amplitude_A=0.01, shift_deg=0, frequency_Hz=1), "a", "ground")
    add_component!(network, "M", Memristor(; initial_fraction=0.5), "a", "ground")
    add_component!(network, "V", VoltageSensor(), "a", "ground")
    return (; network, control=nothing, stop_s=2.0)
end

# C4. 직류 전원을 연결한 뒤 두 권선의 + 포트로 들어가는 전류 [A]를 기록한다.
function circuit(::Val{4})
    network = PhysicalNetwork()
    add_component!(network, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(network, "R1", Resistor(; resistance_Ohm=10), "s", "a")
    add_component!(network, "I1", CurrentSensor(), "a", "b")
    add_component!(network, "MI", MutualInductor(; L1_H=10e-3, L2_H=4e-3, coupling=0.9),
        "b", "ground", "c", "ground")
    add_component!(network, "I2", CurrentSensor(), "d", "c")
    add_component!(network, "R2", Resistor(; resistance_Ohm=5), "d", "ground")
    return (; network, control=nothing, stop_s=5e-3)
end

# C5. 단열 저항의 발열에 따른 전류 [A]와 온도 [K]를 기록한다.
function circuit(::Val{5}; parameterization=:time_constant)
    network = PhysicalNetwork()
    add_component!(network, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(network, "I", CurrentSensor(), "s", "a")
    resistor = ElectricalThermalResistor(; nominal_resistance_Ohm=10, temperature_coefficient_1_K=4e-3, parameterization)
    add_component!(network, "RT", resistor, "a", "ground", "h")
    add_component!(network, "INS", PerfectInsulator(), "h")
    add_component!(network, "T", TemperatureSensor(), "h", "ground")
    return (; network, control=nothing, stop_s=10.0)
end

"""
    electrical_variable_circuit(index)

055b 회로 C1~C5의 회로망, 입력 신호 (또는 nothing), 끝 시각 [s]을 반환한다.
"""
electrical_variable_circuit(index) = circuit(Val(index))

"""
    build_electrical_variable_system(circuit; linear_solver=:auto)

회로망을 `net` 블록으로 만들고, 제어 신호가 있으면 첫 회로망 입력에 연결한다.
"""
function build_electrical_variable_system(circuit; linear_solver=:auto)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(circuit.network; linear_solver))
    if circuit.control !== nothing
        add_block!(system, "vT", circuit.control)
        connect!(system, ("vT", 1), ("net", 1))
    end
    return system
end

"""
    electrical_variable_reference(index; simscape=false)

회로의 기준해 또는 Simscape CSV에서 시각 [s]과 센서 순서의 출력 행렬을 읽는다.
출력 행렬의 각 열은 한 기록 시각에 대응한다.
"""
function electrical_variable_reference(index; simscape=false)
    prefix = simscape ? "simscape_electrical_variable" : "electrical_variable_reference"
    path = joinpath(@__DIR__, "data", "$(prefix)_C$index.csv")
    lines = readlines(path)
    column_count = length(split(first(lines), ','))
    records = Matrix{Float64}(undef, column_count, length(lines) - 1)
    for (i, line) in enumerate(view(lines, 2:length(lines)))
        records[:, i] = parse.(Float64, split(line, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    electrical_variable_relative_error(outputs, reference)

출력별 maxₜ |y(t) − y_ref(t)| / maxₜ |y_ref(t)| 중 가장 큰 값을 반환한다.
"""
function electrical_variable_relative_error(outputs, reference)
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
