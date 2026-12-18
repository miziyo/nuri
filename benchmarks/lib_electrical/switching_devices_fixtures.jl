# 작업 304a: 이상 스위칭 반도체 시험 모델 D1~D4와 기준해를 만든다.
#
# 모든 모델은 소자가 저항 부하의 절점 하나를 정하는 대수 회로다. 기준해는 블록 코드와 따로 쓴 식이다:
# 모드마다 절점 전압을 닫힌 식으로 구하고, 모드는 1 µs 격자로 원천과 게이트를 훑으며 소자 규칙을 적용해 정한다.
# - D1: 100 V 50 Hz → 사이리스터 (게이트 5 V 고정) → 10 Ω. I_hold = 0.5 A.
# - D2: 50 V 직류 → 소자 → 5 Ω을 세 벌 (Ideal Semiconductor Switch, MOSFET, IGBT). 게이트 10 sin(2π 200 t).
# - D3: 100 V 50 Hz → GTO → 10 Ω. 게이트 2 sin(2π 100 t) (켜짐 문턱 1 V, 끄는 문턱 −1 V, I_hold = 0.5 A).
#   GTO는 ωt ≈ 0.26에서 켜지고, 게이트가 1 V 아래로 내려가도 유지 전류로 버티다가 G < −1 V (ωt ≈ 1.83)에서 꺼진다.
# - D4: 100 V 직류의 하프 브리지, 중간점 → 10 Ω. 위 게이트 10 sin(2π 100 t), 아래 게이트는 그 음수.
module ElectricalSwitchingDevicesFixtures

using NuriNetwork
using NuriSystem

export DEVICE_CASE_NAMES, DEVICE_CASES, device_case_system, device_reference_outputs, device_relative_error

const DEVICE_CASE_NAMES = ("D1", "D2", "D3", "D4")
const DEVICE_CASES = Dict("D1" => (stop_s=0.04, steps=400), "D2" => (stop_s=0.01, steps=400),
    "D3" => (stop_s=0.04, steps=400), "D4" => (stop_s=0.02, steps=400))

const ON_OHM = 1e-3
const OFF_S = 1e-6
const LINE = (amplitude_V=100.0, frequency_Hz=50.0, load_Ohm=10.0)
const THYRISTOR = (threshold_V=1.0, forward_V=0.8, holding_A=0.5, gate_V=5.0)
const GTO_GATE = (amplitude_V=2.0, frequency_Hz=100.0, threshold_V=1.0, off_threshold_V=-1.0)
const CHOPPER = (supply_V=50.0, load_Ohm=5.0, gate_amplitude_V=10.0, gate_frequency_Hz=200.0, forward_V=0.8)
const BRIDGE = (supply_V=100.0, load_Ohm=10.0, gate_amplitude_V=10.0, gate_frequency_Hz=100.0, threshold_V=0.5,
    diode_forward_V=0.8, diode_on_Ohm=1e-3, diode_off_S=1e-8)

line_voltage(t) = LINE.amplitude_V * sin(2pi * LINE.frequency_Hz * t)

function line_device_network(device)
    network = PhysicalNetwork()
    add_component!(network, "source", ACVoltageSource(; amplitude_V=LINE.amplitude_V, frequency_Hz=LINE.frequency_Hz),
        "s", "ground")
    add_component!(network, "device", device, "s", "k")
    add_component!(network, "load", Resistor(; resistance_Ohm=LINE.load_Ohm), "k", "ground")
    add_component!(network, "sensor", VoltageSensor(), "k", "ground")
    return network
end

function chopper_devices()
    return (IdealSemiconductorSwitch(; on_resistance_Ohm=ON_OHM, off_conductance_S=OFF_S, threshold_V=0.5),
        IdealMOSFET(; on_resistance_Ohm=ON_OHM, off_conductance_S=OFF_S, threshold_V=6.0),
        IdealIGBT(; on_resistance_Ohm=ON_OHM, off_conductance_S=OFF_S, threshold_V=6.0, forward_voltage_V=CHOPPER.forward_V))
end

"""
    device_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function device_case_system(name)
    system = BlockSystem()
    if name == "D1"
        thyristor = PiecewiseLinearThyristor(; on_resistance_Ohm=ON_OHM, off_conductance_S=OFF_S,
            threshold_V=THYRISTOR.threshold_V, forward_voltage_V=THYRISTOR.forward_V, holding_current_A=THYRISTOR.holding_A)
        add_block!(system, "gate", Constant(THYRISTOR.gate_V))
        add_block!(system, "net", NetworkBlock(line_device_network(thyristor)))
        connect!(system, ("gate", 1), ("net", 1))
    elseif name == "D2"
        network = PhysicalNetwork()
        add_component!(network, "supply", DCVoltageSource(; voltage_V=CHOPPER.supply_V), "s", "ground")
        for (k, device) in enumerate(chopper_devices())
            add_component!(network, "device$k", device, "s", "k$k")
            add_component!(network, "load$k", Resistor(; resistance_Ohm=CHOPPER.load_Ohm), "k$k", "ground")
            add_component!(network, "sensor$k", VoltageSensor(), "k$k", "ground")
        end
        add_block!(system, "gate", SineWave(; amplitude=CHOPPER.gate_amplitude_V, frequency_Hz=CHOPPER.gate_frequency_Hz))
        add_block!(system, "net", NetworkBlock(network))
        for k in 1:3
            connect!(system, ("gate", 1), ("net", k))
        end
    elseif name == "D3"
        gto = GTO(; on_resistance_Ohm=ON_OHM, off_conductance_S=OFF_S, threshold_V=GTO_GATE.threshold_V,
            turn_off_threshold_V=GTO_GATE.off_threshold_V, forward_voltage_V=THYRISTOR.forward_V,
            holding_current_A=THYRISTOR.holding_A)
        add_block!(system, "gate", SineWave(; amplitude=GTO_GATE.amplitude_V, frequency_Hz=GTO_GATE.frequency_Hz))
        add_block!(system, "net", NetworkBlock(line_device_network(gto)))
        connect!(system, ("gate", 1), ("net", 1))
    elseif name == "D4"
        network = PhysicalNetwork()
        add_component!(network, "supply", DCVoltageSource(; voltage_V=BRIDGE.supply_V), "p", "ground")
        bridge = HalfBridge(; on_resistance_Ohm=ON_OHM, off_conductance_S=OFF_S, threshold_V=BRIDGE.threshold_V,
            diode_forward_voltage_V=BRIDGE.diode_forward_V, diode_on_resistance_Ohm=BRIDGE.diode_on_Ohm,
            diode_off_conductance_S=BRIDGE.diode_off_S)
        add_component!(network, "bridge", bridge, "p", "ground", "m")
        add_component!(network, "load", Resistor(; resistance_Ohm=BRIDGE.load_Ohm), "m", "ground")
        add_component!(network, "sensor", VoltageSensor(), "m", "ground")
        add_block!(system, "upper_gate", SineWave(; amplitude=BRIDGE.gate_amplitude_V, frequency_Hz=BRIDGE.gate_frequency_Hz))
        add_block!(system, "lower_gate", SineWave(; amplitude=-BRIDGE.gate_amplitude_V, frequency_Hz=BRIDGE.gate_frequency_Hz))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("upper_gate", 1), ("net", 1))
        connect!(system, ("lower_gate", 1), ("net", 2))
    else
        throw(ArgumentError("unknown case $name"))
    end
    return system
end

# 소자 (A–K 사이)와 부하 R의 절점 전압. 켜짐: 소자 전류 (v_s − v − V_f)/R_on, 꺼짐: G_off (v_s − v).
function device_node_voltage(source_V, mode, forward_V, load_Ohm)
    if mode == 1
        return (source_V - forward_V) * load_Ohm / (load_Ohm + ON_OHM)
    end
    return source_V * OFF_S * load_Ohm / (1 + OFF_S * load_Ohm)
end

# 사이리스터·GTO 규칙으로 모드를 1 µs 격자에서 정한다. gate(t)는 게이트 전압, gto면 끄는 문턱을 쓴다.
function latched_modes(times_s, gate, gto)
    modes = zeros(Int, length(times_s))
    mode = 0
    scan_s = 0.0
    step_s = 1e-6
    for (k, t) in enumerate(times_s)
        while scan_s < t
            scan_s = min(scan_s + step_s, t)
            source_V = line_voltage(scan_s)
            gate_V = gate(scan_s)
            node_V = device_node_voltage(source_V, mode, THYRISTOR.forward_V, LINE.load_Ohm)
            device_V = source_V - node_V
            if mode == 0
                if gate_V > THYRISTOR.threshold_V && device_V > THYRISTOR.forward_V
                    mode = 1
                end
            else
                current_A = (device_V - THYRISTOR.forward_V) / ON_OHM
                # 게이트 신호가 있으면 전류가 0 아래로 갈 때, 없으면 유지 전류 아래로 갈 때 꺼진다.
                latch_A = gate_V > THYRISTOR.threshold_V ? 0.0 : THYRISTOR.holding_A
                if current_A < latch_A || (gto && gate_V < GTO_GATE.off_threshold_V)
                    mode = 0
                end
            end
        end
        modes[k] = mode
    end
    return modes
end

function line_reference(times_s, gate, gto)
    modes = latched_modes(times_s, gate, gto)
    values = [device_node_voltage(line_voltage(t), mode, THYRISTOR.forward_V, LINE.load_Ohm)
        for (t, mode) in zip(times_s, modes)]
    return [values]
end

function chopper_reference(times_s)
    rows = Vector{Vector{Float64}}()
    thresholds = (0.5, 6.0, 6.0)
    forward_voltages = (0.0, 0.0, CHOPPER.forward_V)
    for k in 1:3
        values = map(times_s) do t
            gate_V = CHOPPER.gate_amplitude_V * sin(2pi * CHOPPER.gate_frequency_Hz * t)
            # 직류 원천에서 순방향 전압 조건은 늘 참이므로 게이트만 모드를 정한다.
            mode = gate_V > thresholds[k] ? 1 : 0
            device_node_voltage(CHOPPER.supply_V, mode, forward_voltages[k], CHOPPER.load_Ohm)
        end
        push!(rows, values)
    end
    return rows
end

# 하프 브리지 중간점 m의 절점 식: 위 가지 (p–m)와 아래 가지 (m–0)의 컨덕턴스, 부하 1/R.
# 다이오드는 모두 역바이어스라 G_off (v_anode − v_cathode)다 (위 다이오드 m→p, 아래 다이오드 0→m).
function bridge_reference(times_s)
    values = map(times_s) do t
        upper_gate_V = BRIDGE.gate_amplitude_V * sin(2pi * BRIDGE.gate_frequency_Hz * t)
        upper_S = upper_gate_V > BRIDGE.threshold_V ? 1 / ON_OHM : OFF_S
        lower_S = -upper_gate_V > BRIDGE.threshold_V ? 1 / ON_OHM : OFF_S
        # p에서 m으로: upper_S (p − m) + G_d (p − m)의 역방향 누설 = m에서 0으로: lower_S m + G_d m + m/R.
        upper_total_S = upper_S + BRIDGE.diode_off_S
        lower_total_S = lower_S + BRIDGE.diode_off_S + 1 / BRIDGE.load_Ohm
        upper_total_S * BRIDGE.supply_V / (upper_total_S + lower_total_S)
    end
    return [values]
end

"""
    device_reference_outputs(name, times_s)

기준 출력 행렬 (행 = 센서, 열 = 시각)을 돌려준다.
"""
function device_reference_outputs(name, times_s)
    if name == "D1"
        rows = line_reference(times_s, t -> THYRISTOR.gate_V, false)
    elseif name == "D2"
        rows = chopper_reference(times_s)
    elseif name == "D3"
        gate(t) = GTO_GATE.amplitude_V * sin(2pi * GTO_GATE.frequency_Hz * t)
        rows = line_reference(times_s, gate, true)
    elseif name == "D4"
        rows = bridge_reference(times_s)
    else
        throw(ArgumentError("unknown case $name"))
    end
    return permutedims(reduce(hcat, rows))
end

function device_relative_error(result, reference)
    worst = 0.0
    for row in 1:size(reference, 1)
        scale = max(1.0, maximum(abs, reference[row, :]))
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
