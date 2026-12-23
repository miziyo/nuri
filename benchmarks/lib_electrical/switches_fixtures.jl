# 작업 302: 스위치·퓨즈·계전기·SPICE 제어 스위치 시험 모델 X1~X4와 기준해를 만든다.
#
# 기준해는 블록 코드와 따로 쓴 식이다.
# - X1: 공통 단자를 10 V에 묶고 던짐마다 10 Ω 부하를 단다. 던짐 전압은 v = 10 R_L/(R_L + R_가지)다.
#   R_가지는 닫히면 R_closed, 열리면 1/G_open이다. 모드는 입력 u = t (SPMT는 u = 3 t)가 정한다.
# - X2: 3 V → 퓨즈 → 1 Ω. 끊어지는 시각 t_b = E_b / (i² − I_r²)는 닫힌 식이다.
# - X3: 50 Hz 사인 10 V가 계전기 코일 (100 Ω, 0.1 H)을 구동한다. 코일 전류는 RL 회로의 닫힌 해이고,
#   접점 모드는 그 해를 1 µs 격자로 훑어 끌림·놓음 문턱을 적용해 정한다.
# - X4: SPICE 전압·전류 제어 스위치. 제어값은 사인이고 모드는 같은 방법으로 정한다.
module ElectricalSwitchesFixtures

using NuriNetwork
using NuriODE: BDF, DormandPrince
using NuriSystem

export SWITCH_CASE_NAMES, SWITCH_CASES, switch_case_system, switch_reference_outputs, switch_relative_error,
       fuse_blow_time_s

const SWITCH_CASE_NAMES = ("X1", "X2", "X3", "X4")
const SWITCH_CASES = Dict("X1" => (stop_s=1.0, steps=101), "X2" => (stop_s=1.0, steps=100),
    "X3" => (stop_s=0.06, steps=600), "X4" => (stop_s=0.04, steps=400))

const CLOSED_OHM = 0.01
const OPEN_S = 1e-8
const LOAD_OHM = 10.0
const SUPPLY_V = 10.0

# X2 퓨즈: 정격 1 A, 2배에서 1 s.
const FUSE = (supply_V=3.0, load_Ohm=1.0, rated_A=1.0, multiple=2.0, blow_s=1.0)
# X3 계전기.
const RELAY = (amplitude_V=10.0, frequency_Hz=50.0, coil_Ohm=100.0, coil_H=0.1, pull_A=0.05, drop_A=0.02,
    contact_V=5.0)
# X4 SPICE 스위치: 전압 제어 VT = 0.5 V, VH = 0.2 V. 전류 제어 IT = 0.2 A, IH = 0.1 A (제어 전류 = v/2 Ω).
const SPICE_SWITCH = (amplitude_V=2.0, frequency_Hz=50.0, threshold_V=0.5, hysteresis_V=0.2, threshold_A=0.2,
    hysteresis_A=0.1, on_Ohm=1.0, off_Ohm=1e6, supply_V=5.0)

# X1의 스위치: (이름, 부품, 공통 포트 수 = 묶음 수, 던짐 묶음, 입력 기울기).
function x1_switches()
    return (
        ("spdt", SPDTSwitch(), [[1, 2, 3]], 1.0),
        ("dpst", DPSTSwitch(), [[1, 2], [3, 4]], 1.0),
        ("dpdt", DPDTSwitch(), [[1, 2, 3], [4, 5, 6]], 1.0),
        ("spst3", ThreePhaseSPSTSwitch(), [[1, 4], [2, 5], [3, 6]], 1.0),
        ("spdt3", ThreePhaseSPDTSwitch(), [[1, 4, 7], [2, 5, 8], [3, 6, 9]], 1.0),
        ("breaker", CircuitBreaker(), [[1, 2]], 1.0),
        ("spmt", SPMTSwitch(; throw_count=3), [[1, 2, 3, 4]], 3.0),
    )
end

"""
    switch_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function switch_case_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    if name == "X1"
        add_component!(network, "supply", DCVoltageSource(; voltage_V=SUPPLY_V), "s", "ground")
        for (label, switch, groups, _) in x1_switches()
            port_count = length(port_domains(switch))
            nodes = fill("", port_count)
            for group in groups
                # 묶음의 첫 포트는 공통 단자로 10 V에, 나머지 포트는 10 Ω 부하에 잇는다.
                nodes[group[1]] = "s"
                for port in group[2:end]
                    nodes[port] = "$(label)_$(port)"
                    add_component!(network, "$(label)_load_$(port)", Resistor(; resistance_Ohm=LOAD_OHM),
                        nodes[port], "ground")
                    add_component!(network, "$(label)_sensor_$(port)", VoltageSensor(), nodes[port], "ground")
                end
            end
            add_component!(network, label, switch, nodes...)
        end
        add_block!(system, "one", Constant(1.0))
        add_block!(system, "three", Constant(3.0))
        add_block!(system, "ramp", Integrator(0.0))
        add_block!(system, "fast_ramp", Integrator(0.0))
        connect!(system, ("one", 1), ("ramp", 1))
        connect!(system, ("three", 1), ("fast_ramp", 1))
        add_block!(system, "net", NetworkBlock(network))
        for (k, (_, _, _, slope)) in enumerate(x1_switches())
            connect!(system, (slope == 1.0 ? "ramp" : "fast_ramp", 1), ("net", k))
        end
        return system
    elseif name == "X2"
        add_component!(network, "supply", DCVoltageSource(; voltage_V=FUSE.supply_V), "s", "ground")
        fuse = Fuse(; rated_current_A=FUSE.rated_A, blow_current_multiple=FUSE.multiple, blow_time_s=FUSE.blow_s,
            closed_resistance_Ohm=CLOSED_OHM, open_conductance_S=OPEN_S)
        add_component!(network, "fuse", fuse, "s", "a")
        add_component!(network, "load", Resistor(; resistance_Ohm=FUSE.load_Ohm), "a", "ground")
        add_component!(network, "sensor", VoltageSensor(), "a", "ground")
    elseif name == "X3"
        coil_source = ACVoltageSource(; amplitude_V=RELAY.amplitude_V, frequency_Hz=RELAY.frequency_Hz)
        add_component!(network, "coil_source", coil_source, "c", "ground")
        add_component!(network, "coil_sensor", CurrentSensor(), "c", "cp")
        add_component!(network, "contact_source", DCVoltageSource(; voltage_V=RELAY.contact_V), "k", "ground")
        relay = SPDTRelay(; coil_resistance_Ohm=RELAY.coil_Ohm, coil_inductance_H=RELAY.coil_H,
            pull_in_current_A=RELAY.pull_A, drop_out_current_A=RELAY.drop_A, closed_resistance_Ohm=CLOSED_OHM,
            open_conductance_S=OPEN_S)
        add_component!(network, "relay", relay, "cp", "ground", "k", "no", "nc")
        for node in ("no", "nc")
            add_component!(network, "load_$node", Resistor(; resistance_Ohm=LOAD_OHM), node, "ground")
            add_component!(network, "sensor_$node", VoltageSensor(), node, "ground")
        end
    elseif name == "X4"
        control = ACVoltageSource(; amplitude_V=SPICE_SWITCH.amplitude_V, frequency_Hz=SPICE_SWITCH.frequency_Hz)
        add_component!(network, "control", control, "v", "ground")
        add_component!(network, "control_resistor", Resistor(; resistance_Ohm=2.0), "v", "ic")
        add_component!(network, "supply", DCVoltageSource(; voltage_V=SPICE_SWITCH.supply_V), "s", "ground")
        voltage_switch = VoltageControlledSwitch(; threshold_V=SPICE_SWITCH.threshold_V,
            hysteresis_V=SPICE_SWITCH.hysteresis_V, on_resistance_Ohm=SPICE_SWITCH.on_Ohm,
            off_resistance_Ohm=SPICE_SWITCH.off_Ohm)
        current_switch = CurrentControlledSwitch(; threshold_A=SPICE_SWITCH.threshold_A,
            hysteresis_A=SPICE_SWITCH.hysteresis_A, on_resistance_Ohm=SPICE_SWITCH.on_Ohm,
            off_resistance_Ohm=SPICE_SWITCH.off_Ohm)
        add_component!(network, "voltage_switch", voltage_switch, "s", "a", "v", "ground")
        add_component!(network, "current_switch", current_switch, "s", "b", "ic", "ground")
        for node in ("a", "b")
            add_component!(network, "load_$node", Resistor(; resistance_Ohm=LOAD_OHM), node, "ground")
            add_component!(network, "sensor_$node", VoltageSensor(), node, "ground")
        end
    else
        throw(ArgumentError("unknown case $name"))
    end
    add_block!(system, "net", NetworkBlock(network))
    return system
end

divider_voltage(supply_V, branch_Ohm) = supply_V * LOAD_OHM / (LOAD_OHM + branch_Ohm)

# 2모드 스위치의 묶음 [공통, 던짐 1, 던짐 2]에서 던짐 포트 순서대로 가지 저항을 돌려준다.
function throw_resistances(group_length, mode)
    closed = CLOSED_OHM
    opened = 1 / OPEN_S
    if group_length == 2
        return [mode == 1 ? closed : opened]
    end
    return [mode == 1 ? closed : opened, mode == 1 ? opened : closed]
end

function x1_reference(times_s)
    rows = Vector{Vector{Float64}}()
    for (label, switch, groups, slope) in x1_switches()
        for group in groups
            for (k, port) in enumerate(group[2:end])
                values = Float64[]
                for t in times_s
                    selector = slope * t
                    if label == "spmt"
                        selected = clamp(round(Int, selector, RoundNearestTiesUp), 1, 3)
                        branch_Ohm = k == selected ? CLOSED_OHM : 1 / OPEN_S
                    else
                        mode = selector > 0.5 ? 1 : 0
                        if label == "breaker"
                            # 차단기는 문턱 아래에서 닫히고, 문턱을 넘으면 전류 영점에서 연다 (docs/problems/173 3번).
                            # 직류라 영점이 없어 계속 닫혀 있다.
                            mode = 1
                        end
                        branch_Ohm = throw_resistances(length(group), mode)[k]
                    end
                    push!(values, divider_voltage(SUPPLY_V, branch_Ohm))
                end
                push!(rows, values)
            end
        end
    end
    return rows
end

function fuse_blow_time_s()
    closed_current_A = FUSE.supply_V / (FUSE.load_Ohm + CLOSED_OHM)
    # I²t: |i| > I_r이면 ∫ i² dt = k² I_r² t_b에서 끊어진다 (docs/problems/173 4번).
    blow_energy_A2s = FUSE.multiple^2 * FUSE.rated_A^2 * FUSE.blow_s
    return blow_energy_A2s / closed_current_A^2
end

function x2_reference(times_s)
    blow_s = fuse_blow_time_s()
    values = map(times_s) do t
        branch_Ohm = t < blow_s ? CLOSED_OHM : 1 / OPEN_S
        FUSE.supply_V * FUSE.load_Ohm / (FUSE.load_Ohm + branch_Ohm)
    end
    return [values]
end

# RL 회로 L di/dt + R i = A sin(ω t), i(0) = 0의 닫힌 해.
function coil_current_A(t)
    omega = 2pi * RELAY.frequency_Hz
    impedance_Ohm = hypot(RELAY.coil_Ohm, omega * RELAY.coil_H)
    lag_rad = atan(omega * RELAY.coil_H, RELAY.coil_Ohm)
    time_constant_s = RELAY.coil_H / RELAY.coil_Ohm
    amplitude_A = RELAY.amplitude_V / impedance_Ohm
    return amplitude_A * (sin(omega * t - lag_rad) + sin(lag_rad) * exp(-t / time_constant_s))
end

# 제어값을 1 µs 격자로 훑어 히스테리시스 모드를 정한다. 기록 시각마다 그때의 모드를 돌려준다.
function hysteresis_modes(control, times_s, upper, lower, initial_mode)
    modes = zeros(Int, length(times_s))
    mode = initial_mode
    scan_s = 0.0
    step_s = 1e-6
    for (k, t) in enumerate(times_s)
        while scan_s < t
            scan_s = min(scan_s + step_s, t)
            value = control(scan_s)
            if mode == 0 && value >= upper
                mode = 1
            elseif mode == 1 && value <= lower
                mode = 0
            end
        end
        modes[k] = mode
    end
    return modes
end

function x3_reference(times_s)
    currents_A = coil_current_A.(times_s)
    # 코일 전류의 부호를 본다 (docs/problems/173 5번).
    modes = hysteresis_modes(t -> coil_current_A(t), times_s, RELAY.pull_A, RELAY.drop_A, 0)
    open_Ohm = 1 / OPEN_S
    normally_open = [divider_voltage(RELAY.contact_V, mode == 1 ? CLOSED_OHM : open_Ohm) for mode in modes]
    normally_closed = [divider_voltage(RELAY.contact_V, mode == 1 ? open_Ohm : CLOSED_OHM) for mode in modes]
    return [currents_A, normally_open, normally_closed]
end

function x4_reference(times_s)
    control_V(t) = SPICE_SWITCH.amplitude_V * sin(2pi * SPICE_SWITCH.frequency_Hz * t)
    control_A(t) = control_V(t) / 2.0
    voltage_modes = hysteresis_modes(control_V, times_s, SPICE_SWITCH.threshold_V + SPICE_SWITCH.hysteresis_V,
        SPICE_SWITCH.threshold_V - SPICE_SWITCH.hysteresis_V, 0)
    current_modes = hysteresis_modes(control_A, times_s, SPICE_SWITCH.threshold_A + SPICE_SWITCH.hysteresis_A,
        SPICE_SWITCH.threshold_A - SPICE_SWITCH.hysteresis_A, 0)
    branch(mode) = mode == 1 ? SPICE_SWITCH.on_Ohm : SPICE_SWITCH.off_Ohm
    return [[divider_voltage(SPICE_SWITCH.supply_V, branch(mode)) for mode in voltage_modes],
        [divider_voltage(SPICE_SWITCH.supply_V, branch(mode)) for mode in current_modes]]
end

"""
    switch_reference_outputs(name, times_s)

기준 출력 행렬 (행 = 센서, 열 = 시각)을 돌려준다.
"""
function switch_reference_outputs(name, times_s)
    if name == "X1"
        rows = x1_reference(times_s)
    elseif name == "X2"
        rows = x2_reference(times_s)
    elseif name == "X3"
        rows = x3_reference(times_s)
    elseif name == "X4"
        rows = x4_reference(times_s)
    else
        throw(ArgumentError("unknown case $name"))
    end
    return permutedims(reduce(hcat, rows))
end

function switch_relative_error(result, reference)
    worst = 0.0
    for row in 1:size(reference, 1)
        scale = max(1.0, maximum(abs, reference[row, :]))
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
