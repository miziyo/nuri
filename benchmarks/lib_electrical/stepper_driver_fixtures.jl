# 작업 312r: Stepper Motor Driver, Unipolar Stepper Motor Driver 시험 모델과 Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312r_probe.m의 driver_cases와 같다 (docs/problems/312r-pc-probe.md).
# ENA: 0/5 V 펄스 (지연 2 ms, 상승·하강 1 µs, 폭 5 ms, 주기 10 ms), REV: 64 ms에 0 → 5 V. 상 부하 R (또는 1 Ω + 2 mH),
# A−, B−는 1 kΩ로 접지. 평균 방식: ENA = −3 + 10 t, REV는 0.8 s에 0 → 5 V.
module ElectricalStepperDriverFixtures

using NuriNetwork
using NuriSystem

export DRIVER_CASES, driver_system, record_driver, driver_compare_rows, driver_columns

# 이름 => (부품 키워드, 양극형인가, 부하 (:R 저항 Ω, :rl), ENA 신호 (:pulse, :high, :rise), 전원 포트, 끝 시각, 걸음 수)
const DRIVER_CASES = Dict{String, Tuple}(
    "sd_full" => ((; stepping_mode=:full), true, 5.0, :pulse, false, 0.12, 2400),
    "sd_half" => ((; stepping_mode=:half), true, 5.0, :pulse, false, 0.12, 2400),
    "sd_micro" => ((; stepping_mode=:micro), true, 5.0, :pulse, false, 0.12, 2400),
    "sd_micro_rl" => ((; stepping_mode=:micro), true, :rl, :pulse, false, 0.12, 6000),
    "sd_micro_weak" => ((; stepping_mode=:micro), true, 20.0, :pulse, false, 0.12, 2400),
    "sd_enable_high" => ((; stepping_mode=:full), true, 5.0, :high, false, 0.01, 1000),
    "sd_averaged" => ((; simulation=:averaged), true, 5.0, :rise, false, 1.0, 100),
    "sd_averaged_half" => ((; simulation=:averaged, stepping_mode=:half), true, 5.0, :rise, false, 1.0, 100),
    "sd_supply_full" => ((; stepping_mode=:full, power_supply=:external), true, 5.0, :pulse, true, 0.12, 2400),
    "sd_supply_micro" => ((; stepping_mode=:micro, power_supply=:external), true, 5.0, :pulse, true, 0.12, 2400),
    "su_full" => ((; stepping_mode=:full), false, 5.0, :pulse, false, 0.12, 2400),
    "su_half" => ((; stepping_mode=:half), false, 5.0, :pulse, false, 0.12, 2400),
    "su_averaged" => ((; simulation=:averaged), false, 5.0, :rise, false, 1.0, 100))

function enable_signals!(network, system, kind)
    if kind === :pulse
        add_component!(network, "enable", PulseVoltageSource(; initial_V=0, pulsed_V=5, delay_s=2e-3, rise_s=1e-6,
            fall_s=1e-6, width_s=5e-3, period_s=10e-3), "ena", "ground")
        add_block!(system, "reverse", Step(0.064, 0.0, 5.0; zero_crossing=true))
    elseif kind === :high
        add_block!(system, "enable", Step(5e-3, 5.0, 0.0; zero_crossing=true))
        add_block!(system, "reverse", Constant(0.0))
    else
        add_block!(system, "enable", Ramp(; slope=10.0, start_time_s=0.0, initial_output=-3.0))
        add_block!(system, "reverse", Step(0.8, 0.0, 5.0; zero_crossing=true))
    end
    if kind !== :pulse
        add_component!(network, "enable_source", ControlledVoltageSource(), "ena", "ground")
    end
    add_component!(network, "reverse_source", ControlledVoltageSource(), "rev", "ground")
    return nothing
end

function driver_system(name; keywords...)
    driver_keywords, bipolar, load, enable, supply, _, _ = DRIVER_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    enable_signals!(network, system, enable)
    if bipolar
        ports = ("ena", "ground", "rev", "ap", "am", "bp", "bm")
        if supply
            ports = (ports..., "vm", "ground")
            add_component!(network, "motor", DCVoltageSource(; voltage_V=12.0), "vs", "ground")
            add_component!(network, "i_supply", CurrentSensor(), "vs", "vm")
        end
        add_component!(network, "driver", StepperMotorDriver(; driver_keywords..., keywords...), ports...)
        for (positive, negative, middle) in (("ap", "am", "xa"), ("bp", "bm", "xb"))
            # 전류 센서: 구동기 + 단자에서 부하로 나가는 전류.
            add_component!(network, "i_$(positive)", CurrentSensor(), positive, "l$(positive)")
            if load === :rl
                add_component!(network, "r_$(positive)", Resistor(; resistance_Ohm=1.0), "l$(positive)", middle)
                add_component!(network, "l_$(positive)", Inductor(; inductance_H=2e-3), middle, negative)
            else
                add_component!(network, "r_$(positive)", Resistor(; resistance_Ohm=load), "l$(positive)", negative)
            end
            add_component!(network, "tie_$(positive)", Resistor(; resistance_Ohm=1e3), negative, "ground")
        end
        for node in ("ap", "am", "bp", "bm")
            add_component!(network, "v_$(node)", VoltageSensor(), node, "ground")
        end
    else
        add_component!(network, "driver", UnipolarStepperMotorDriver(; driver_keywords..., keywords...), "ena", "ground",
            "rev", "ap", "a0", "am", "bp", "b0", "bm")
        for (outer, tap) in (("ap", "a0"), ("am", "a0"), ("bp", "b0"), ("bm", "b0"))
            add_component!(network, "r_$(outer)", Resistor(; resistance_Ohm=5.0), outer, tap)
        end
        for node in ("ap", "a0", "am", "bp", "b0", "bm")
            add_component!(network, "v_$(node)", VoltageSensor(), node, "ground")
        end
    end
    add_block!(system, "net", NetworkBlock(network))
    # 회로망 입력 순서는 부품 추가 순서다 (ENA 원천이 있으면 먼저).
    if enable !== :pulse
        connect!(system, ("enable", 1), ("net", 1))
        connect!(system, ("reverse", 1), ("net", 2))
    else
        connect!(system, ("reverse", 1), ("net", 1))
    end
    return system
end

function record_driver(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312r_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# (기록 열, 회로망 출력 행, 부호). 출력 순서는 센서 추가 순서다.
function driver_columns(name)
    _, bipolar, _, _, supply, _, _ = DRIVER_CASES[name]
    if !bipolar
        return [("Ap_V", 1, 1.0), ("A0_V", 2, 1.0), ("Am_V", 3, 1.0), ("Bp_V", 4, 1.0), ("B0_V", 5, 1.0), ("Bm_V", 6, 1.0)]
    end
    offset = supply ? 1 : 0
    columns = [("Ap_V", offset + 3, 1.0), ("Am_V", offset + 4, 1.0), ("Bp_V", offset + 5, 1.0), ("Bm_V", offset + 6, 1.0)]
    if supply
        push!(columns, ("supply_A", 1, -1.0))
    elseif DRIVER_CASES[name][4] !== :rise
        push!(columns, ("iA_into_Ap_A", 1, -1.0))
        push!(columns, ("iB_into_Bp_A", 2, -1.0))
    end
    return columns
end

# 걸음 순간 (ENA·REV 기록이 앞뒤 점과 다른 점)의 앞뒤 한 점은 뺀다 (PC 검산과 같은 규칙).
function driver_compare_rows(name, record)
    enable = record["ENA_V"]
    reverse = record["REV_V"]
    count = length(enable)
    rows = Int[]
    averaged = DRIVER_CASES[name][4] === :rise
    for k in 1:count
        window = max(1, k - 1):min(count, k + 1)
        changing = any(reverse[j] != reverse[k] for j in window)
        if !averaged
            changing = changing || any(enable[j] != enable[k] for j in window)
        end
        if !changing
            push!(rows, k)
        end
    end
    return rows
end

end
