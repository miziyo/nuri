# 작업 312d: Fully Differential Op-Amp 시험 모델 (PC Simscape 측정 lib_electrical_311y_probe.m G 사례와 같은 회로).
#
# - G1, G1b, G1c, G1d: 닫힌 루프 (입력 ±0.05 V 1 kHz 사인, R1 1 kΩ, R2 10 kΩ). cm 0 V, 0.5 V, 열림, 열림 + V₋ₛ = −3 V.
#   2 ms, 기록 2 µs. 출력: 차동 입력, 출력 +, 출력 −, v₊, v₋, v_cm.
# - G2, G2b, G2c (차동 입력 직선, cm 0, 0.5, 2 V), G3 (cm 단자 직선 ±6 V), G4 (두 입력 같은 직선 ±2 V): 열린 루프 1 ms.
# - G5, G6: 1 ns에 차동 계단 1 mV, 100 mV (열린 루프, 5 ns). 여기서는 계단 뒤 4 ns를 시각 0부터 푼다.
#   열린 루프 출력: 출력 +, 출력 −, 입력 전류 i₊, i₋, i_cm (원천에서 단자로 들어감).
module ElectricalFullyDifferentialFixtures

using NuriNetwork
using NuriSystem

export FD_CLOSED_CASES, FD_OPEN_CASES, FD_CSV_NAMES, FD_COMPARED_CASES, fd_case_system, fd_case_times, fd_closed_loop,
    fd_simscape_record, fd_errors

# 비교하는 사례. G1b, G1d, G2b, G2c, G4는 시작 상태가 0이고 시작 기울기가 커서 NuriODE BDF 시작 걸음이 1e-15 s로
# 잡혀 첫 걸음에서 멈춘다 (공통 풀이기 문제, 코디네이터에 보고). 고쳐지면 더한다.
const FD_COMPARED_CASES = ("G1", "G1b", "G1c", "G1d", "G2", "G2b", "G2c", "G3", "G4", "G5", "G6")

const FD_CLOSED_CASES = ("G1", "G1b", "G1c", "G1d")
const FD_OPEN_CASES = ("G2", "G2b", "G2c", "G3", "G4", "G5", "G6")
const FD_CSV_NAMES = Dict("G1" => "G1_opamp_closed_loop", "G1b" => "G1b_opamp_closed_loop_cm05",
    "G1c" => "G1c_opamp_closed_loop_cm_open", "G1d" => "G1d_opamp_closed_loop_cm_open_supply_m3",
    "G2" => "G2_opamp_differential_sweep", "G2b" => "G2b_opamp_differential_sweep_cm05",
    "G2c" => "G2c_opamp_differential_sweep_cm2", "G3" => "G3_opamp_cm_port_sweep", "G4" => "G4_opamp_cm_input_sweep",
    "G5" => "G5_opamp_step_1mV", "G6" => "G6_opamp_step_100mV")

fd_closed_loop(name) = name in FD_CLOSED_CASES

function fd_case_times(name)
    if fd_closed_loop(name)
        return collect((0:1000) .* 2e-6)
    elseif name in ("G5", "G6")
        # Simscape 기록 100~500행 (t = 1~5 ns)과 맞춘다.
        return collect((0:400) .* 1e-11)
    end
    return collect((0:400) .* 2.5e-6)
end

# 열린 루프 입력 표 (시각, +, −, cm).
function fd_open_tables(name)
    T = 1e-3
    ramp(first, last) = ([0, T / 5, T], [0, first, last])
    fixed(level) = ([0, T], [level, level])
    if name == "G2"
        return ramp(-1.5e-3, 1.5e-3), ramp(1.5e-3, -1.5e-3), fixed(0.0)
    elseif name == "G2b"
        return ramp(-3e-3, 3e-3), ramp(3e-3, -3e-3), fixed(0.5)
    elseif name == "G2c"
        return ramp(-6e-3, 6e-3), ramp(6e-3, -6e-3), fixed(2.0)
    elseif name == "G3"
        return fixed(0.0), fixed(0.0), ramp(-6.0, 6.0)
    elseif name == "G4"
        return ramp(-2.0, 2.0), ramp(-2.0, 2.0), fixed(0.0)
    end
    level = name == "G5" ? 5e-4 : 5e-2
    # Simscape 표는 1 ns에서 0에서 바로 뛴다. 그 앞은 모두 0이라, 여기서는 계단 뒤 4 ns만 푼다 (시각 0 = 계단).
    # 입력 용량은 원천 직렬 1 mΩ (시간 상수 ≈ 4 fs, 출력 영향 < 1e-7)을 거쳐 처음 몇 fs에 충전된다 (Simscape의 계단 시각
    # 충전 전류). 출력 단 상태는 0에서 시작한다. 강성이라 BDF로 푼다.
    held(value) = ([0, 4e-9], [value, value])
    return held(level), held(-level), ([0, 4e-9], [0.0, 0.0])
end

"""
    fd_simscape_record(path, name)

CSV에서 시험 모델 출력 순서의 기록을 꺼낸다 (G5, G6은 계단 뒤 100~500행).
"""
function fd_simscape_record(path, name)
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]])
    if fd_closed_loop(name)
        return data[2:7, :]
    end
    return name in ("G5", "G6") ? data[5:9, 101:end] : data[5:9, :]
end

"""
    fd_errors(name, result, record)

(전압 행 최대 상대 오차, 입력 전류 행 상대 오차 중앙값)이다. 닫힌 루프는 모든 행이 전압이다.
입력 전류는 원천 꺾임 점 기록 (용량 전류가 뛰는 곳)과 Simscape 계단 직후 해 잡음 때문에 중앙값으로 본다.
"""
function fd_errors(name, result, record)
    # 0인 기록 (cm 단자를 0 V로 고정한 G1 등)은 전압 1 µV를 척도로 둔다.
    floor_value(row) = fd_closed_loop(name) || row <= 2 ? 1e-6 : 1e-15
    relative(row) = abs.(result[row, :] .- record[row, :]) ./ max(floor_value(row), maximum(abs, record[row, :]))
    voltage_rows = fd_closed_loop(name) ? axes(record, 1) : (1:2)
    voltage = maximum(row -> maximum(relative(row)), voltage_rows)
    if fd_closed_loop(name)
        return voltage, 0.0
    end
    current = 0.0
    for row in 3:5
        if maximum(abs, record[row, :]) > 0
            values = sort(relative(row)[2:end])
            current = max(current, values[(length(values) + 1) ÷ 2])
        end
    end
    return voltage, current
end

"""
    fd_case_system(name)

시험 모델의 BlockSystem이다 (입력 없음). 회로망 출력은 머리 주석의 순서다.
"""
function fd_case_system(name)
    network = PhysicalNetwork()
    supply_V = name == "G1d" ? -3.0 : -5.0
    add_component!(network, "amplifier", FullyDifferentialOpAmp(; negative_supply_V=supply_V), "n", "cm", "p", "op", "on")
    if fd_closed_loop(name)
        add_component!(network, "in_p", SineVoltageSource(; amplitude_V=0.05, frequency_Hz=1000), "sp", "ground")
        add_component!(network, "in_n", SineVoltageSource(; amplitude_V=-0.05, frequency_Hz=1000), "sn", "ground")
        add_component!(network, "r1p", Resistor(; resistance_Ohm=1e3), "sp", "p")
        add_component!(network, "r1n", Resistor(; resistance_Ohm=1e3), "sn", "n")
        add_component!(network, "r2p", Resistor(; resistance_Ohm=1e4), "on", "p")
        add_component!(network, "r2n", Resistor(; resistance_Ohm=1e4), "op", "n")
        if name == "G1"
            add_component!(network, "common", DCVoltageSource(; voltage_V=0.0), "cm", "ground")
        elseif name == "G1b"
            add_component!(network, "common", DCVoltageSource(; voltage_V=0.5), "cm", "ground")
        end
        add_component!(network, "diff", VoltageSensor(), "sp", "sn")
        add_component!(network, "v_op", VoltageSensor(), "op", "ground")
        add_component!(network, "v_on", VoltageSensor(), "on", "ground")
        add_component!(network, "v_p", VoltageSensor(), "p", "ground")
        add_component!(network, "v_n", VoltageSensor(), "n", "ground")
        add_component!(network, "v_cm", VoltageSensor(), "cm", "ground")
    else
        positive, negative, common = fd_open_tables(name)
        add_component!(network, "in_p", PiecewiseLinearVoltageSource(; times_s=positive[1], voltages_V=positive[2]),
            "sp", "ground")
        add_component!(network, "in_n", PiecewiseLinearVoltageSource(; times_s=negative[1], voltages_V=negative[2]),
            "sn", "ground")
        add_component!(network, "in_cm", PiecewiseLinearVoltageSource(; times_s=common[1], voltages_V=common[2]),
            "sc", "ground")
        add_component!(network, "v_op", VoltageSensor(), "op", "ground")
        add_component!(network, "v_on", VoltageSensor(), "on", "ground")
        if name in ("G5", "G6")
            add_component!(network, "rs_p", Resistor(; resistance_Ohm=1e-3), "sp", "rp")
            add_component!(network, "rs_n", Resistor(; resistance_Ohm=1e-3), "sn", "rn")
            add_component!(network, "i_p", CurrentSensor(), "rp", "p")
            add_component!(network, "i_n", CurrentSensor(), "rn", "n")
        else
            add_component!(network, "i_p", CurrentSensor(), "sp", "p")
            add_component!(network, "i_n", CurrentSensor(), "sn", "n")
        end
        add_component!(network, "i_cm", CurrentSensor(), "sc", "cm")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

end
