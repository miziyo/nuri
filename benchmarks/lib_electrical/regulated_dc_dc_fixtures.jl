# 작업 312q: DC-DC Converter (`RegulatedDCDCConverter`) 시험 모델과 Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312q_probe.m과 같다 (docs/problems/312q-pc-probe.md).
# 신호는 (처음 값, 경사 기울기, 경사 시작, [(계단 시각, 바뀌는 양), …])로 적는다.
# 회로: 입력 전압원 s → 전류 센서 → a (1+), 1−·2−는 접지, 2+ = p ← 전류 센서 ← q (부하 쪽).
# 회로망 출력: [소산 전력, v₁, i₁ (1+로 들어감), v₂, i₂ (2+로 들어감), (H 온도)].
module ElectricalRegulatedDCDCFixtures

using NuriNetwork
using NuriSystem

export DCDC_CASES, dcdc_system, record_312q, dcdc_compare_rows

const BIDIRECTIONAL = (; bidirectional=true)
const DYNAMIC = (; dynamics=true, initial_voltage_V=4.0)
const EXTERNAL = (; voltage_reference=:external)
const PERCENT = (; droop_parameterization=:percent)
const TABLE = (; losses=:tabulated)
const VALUES = [60.0 64 70; 70 75 82; 78 80 88; 71 74 79]
const BY_VOLTAGE = (; losses=:tabulated, table_variables=:current_voltage, efficiency_table_percent=VALUES)
const BY_TEMPERATURE = (; thermal=true, losses=:tabulated, table_variables=:current_temperature,
    efficiency_table_percent=VALUES)
const BY_BOTH = (; thermal=true, losses=:tabulated, table_variables=:current_voltage_temperature,
    efficiency_table_percent=cat(VALUES, VALUES .- 10, VALUES .- 30; dims=3))

constant(value) = (value, 0.0, 0.0, ())
const TO_ZERO = (-3.0, 3.0, 0.0, ())

# 이름 => (블록 키워드, 입력 전압 신호, 부하 (종류, 신호), 외부 기준 신호 또는 nothing, 열 (:none, :convection, 온도 K),
#          끝 시각, 걸음 수). 부하 종류: :resistance (가변 저항 입력), :resistor (값 Ω), :inject (q로 밀어 넣는 전류),
#          :backfeed (10 Ω을 거친 전압원).
const DCDC_CASES = Dict(
    "dc_load" => ((;), constant(24.0), (:resistance, (100.0, -99.0, 0.0, ())), nothing, :none, 1.0, 1000),
    "dc_input_down" => ((;), (30.0, -30.0, 0.0, ()), (:resistor, 20.0), nothing, :none, 1.0, 1000),
    "dc_input_low" => ((;), (0.0, 0.85, 0.0, ()), (:resistor, 20.0), nothing, :none, 1.0, 500),
    "dc_uni_backfeed" => ((;), constant(24.0), (:backfeed, (5.0, 10.0, 0.0, ())), nothing, :none, 1.0, 500),
    "dc_bi_reverse" => (BIDIRECTIONAL, constant(24.0), (:inject, (2.0, -1.9, 0.0, ())), nothing, :none, 1.0, 500),
    "dc_bi_step" => (BIDIRECTIONAL, constant(24.0), (:inject, (-1.0, 0.0, 0.0, ((0.5, 2.0),))), nothing, :none, 1.0, 500),
    "dc_bi_crossing" => (BIDIRECTIONAL, constant(24.0), (:inject, (-1.0, 2.0, 0.0, ())), nothing, :none, 1.0, 500),
    "dc_dynamics" => (DYNAMIC, constant(24.0), (:inject, (-0.2, 0.0, 0.0, ((0.3, -1.0),))), nothing, :none, 0.6, 1200),
    "dc_external" => (merge(DYNAMIC, EXTERNAL), constant(24.0), (:inject, (-0.2, 0.0, 0.0, ((0.45, -1.0),))),
        (8.0, 0.0, 0.0, ((0.3, 4.0),)), :none, 0.6, 1200),
    "dc_droop_percent" => (PERCENT, constant(24.0), (:inject, TO_ZERO), nothing, :none, 1.0, 300),
    "dc_droop_percent_external" => (merge(PERCENT, EXTERNAL, (; droop_reference_V=8.0)), constant(24.0),
        (:inject, TO_ZERO), constant(12.0), :none, 1.0, 300),
    "dc_table1" => (TABLE, constant(24.0), (:inject, TO_ZERO), nothing, :none, 1.0, 600),
    "dc_table2_V10" => (merge(BY_VOLTAGE, BIDIRECTIONAL), constant(10.0), (:inject, (-3.0, 2.95, 0.0, ())), nothing,
        :none, 1.0, 590),
    "dc_table2_V24" => (merge(BY_VOLTAGE, BIDIRECTIONAL), constant(24.0), (:inject, (-3.0, 2.95, 0.0, ())), nothing,
        :none, 1.0, 590),
    "dc_table2_V36" => (merge(BY_VOLTAGE, BIDIRECTIONAL), constant(36.0), (:inject, (-3.0, 2.95, 0.0, ())), nothing,
        :none, 1.0, 590),
    "dc_table2_V60" => (merge(BY_VOLTAGE, BIDIRECTIONAL), constant(60.0), (:inject, (-3.0, 2.95, 0.0, ())), nothing,
        :none, 1.0, 590),
    "dc_table2_reverse" => (merge(BY_VOLTAGE, BIDIRECTIONAL), constant(24.0), (:inject, (3.0, -2.95, 0.0, ())), nothing,
        :none, 1.0, 590),
    "dc_heat" => ((; thermal=true), constant(24.0), (:inject, (-0.5, 0.0, 0.0, ((50.0, -1.5),))), nothing, :convection,
        400.0, 2000),
    "dc_table_T270" => (BY_TEMPERATURE, constant(24.0), (:inject, TO_ZERO), nothing, 270.0, 1.0, 600),
    "dc_table_T290" => (BY_TEMPERATURE, constant(24.0), (:inject, TO_ZERO), nothing, 290.0, 1.0, 600),
    "dc_table_T310" => (BY_TEMPERATURE, constant(24.0), (:inject, TO_ZERO), nothing, 310.0, 1.0, 600),
    "dc_table_VT290" => (BY_BOTH, constant(24.0), (:inject, TO_ZERO), nothing, 290.0, 1.0, 600))

# 신호 블록을 만들고 이름을 돌려준다.
function signal!(system, name, spec)
    initial, slope, start_s, steps = spec
    add_block!(system, "$(name)_ramp", Ramp(; slope=slope, start_time_s=start_s, initial_output=initial))
    parts = ["$(name)_ramp"]
    for (k, (time_s, change)) in enumerate(steps)
        add_block!(system, "$(name)_step_$k", Step(time_s, 0.0, change; zero_crossing=true))
        push!(parts, "$(name)_step_$k")
    end
    if length(parts) == 1
        return parts[1]
    end
    add_block!(system, name, Sum(ones(Int, length(parts))))
    for (k, part) in enumerate(parts)
        connect!(system, (part, 1), (name, k))
    end
    return name
end

function dcdc_system(name; keywords...)
    block_keywords, supply, (load_kind, load), reference, heat, _, _ = DCDC_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    if heat isa Real
        block_keywords = merge(block_keywords, (; initial_temperature_K=heat))
    end
    converter = RegulatedDCDCConverter(; block_keywords..., keywords...)
    if converter.thermal
        add_component!(network, "converter", converter, "a", "ground", "p", "ground", "h")
    else
        add_component!(network, "converter", converter, "a", "ground", "p", "ground")
    end
    add_component!(network, "v1", VoltageSensor(), "a", "ground")
    add_component!(network, "i1", CurrentSensor(), "s", "a")
    add_component!(network, "v2", VoltageSensor(), "p", "ground")
    add_component!(network, "i2", CurrentSensor(), "q", "p")
    if converter.thermal
        add_component!(network, "temperature", TemperatureSensor(), "h", "ground")
        if heat === :convection
            add_component!(network, "convection", ThermalResistance(; resistance_K_W=2.0), "h", "air")
            add_component!(network, "ambient", TemperatureSource(; temperature_K=300.0), "air")
        else
            add_component!(network, "heat", TemperatureSource(; temperature_K=heat), "h")
        end
    end
    add_component!(network, "supply", ControlledVoltageSource(), "s", "ground")
    if load_kind === :resistance
        add_component!(network, "load", VariableResistor(), "q", "ground")
    elseif load_kind === :resistor
        add_component!(network, "load", Resistor(; resistance_Ohm=load), "q", "ground")
    elseif load_kind === :inject
        add_component!(network, "load", ControlledCurrentSource(), "q", "ground")
    else
        add_component!(network, "source", ControlledVoltageSource(), "r", "ground")
        add_component!(network, "load", Resistor(; resistance_Ohm=10.0), "r", "q")
    end
    add_block!(system, "net", NetworkBlock(network))
    port = 1
    if reference !== nothing
        connect!(system, (signal!(system, "reference", reference), 1), ("net", port))
        port += 1
    end
    connect!(system, (signal!(system, "supply", supply), 1), ("net", port))
    port += 1
    if load_kind !== :resistor
        connect!(system, (signal!(system, "load", load), 1), ("net", port))
    end
    return system
end

function record_312q(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312q_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# 비교하는 기록 점. 계단 시각의 점은 뺀다 (Nuri 출력은 사건 앞 값, Simscape 기록은 사건 뒤 값).
# dc_input_down: v₁ < v₁,min (1 V)인 점은 뺀다 (Simscape는 입력 전류로 전환해 꺼지지 않는다, 문서 1절).
# v₁ ≥ v₁,min에서 |i₁| R₁ < v₁,min (|i₁| < 1 mA)인 점도 뺀다 (Simscape는 그때 입력 전류로 전환 B₁ < 1, Nuri는 B = 1).
# dc_bi_crossing: 부하 전류가 0을 지난 뒤 (t ≥ 0.5 s)는 뺀다 (Simscape는 역전력이 사라지는 다른 해에 머문다).
function dcdc_compare_rows(name, record)
    times_s = record["t_s"]
    _, _, (_, load), reference, _, _, _ = DCDC_CASES[name]
    events = Float64[]
    for signal in (load, reference)
        if signal isa Tuple
            append!(events, [time_s for (time_s, _) in signal[4]])
        end
    end
    rows = findall(t -> all(event -> abs(t - event) > 1e-9, events), times_s)
    rows = filter(k -> record["v1_V"][k] < 1.0 || abs(record["i1_A"][k]) >= 1e-3, rows)
    if name == "dc_input_down"
        rows = filter(k -> record["v1_V"][k] >= 1.0, rows)
    elseif name == "dc_bi_crossing"
        rows = filter(k -> times_s[k] < 0.5 - 1e-9, rows)
    end
    return rows
end

end
