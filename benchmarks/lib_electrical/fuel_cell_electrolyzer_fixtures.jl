# 작업 312p: Fuel Cell, Electrolyzer (ee_lib/Sources) 시험 모델과 Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312p_probe.m과 같다 (docs/problems/312p-pc-probe.md).
# 신호는 (처음 값, 경사 기울기, 경사 시작, [(계단 시각, 바뀌는 양), …])로 적는다.
# 연료 전지: 전류원 (+에서 나가는 전류) 또는 전압원. Detailed는 압력 [bar], 유량 [l/min]을 SI로 바꿔 넣고 H는 온도원 또는
# 200 W/K 대류로 300 K 외기. 회로망 출력: [소산 전력, (배기, 물), 단자 전압, 전류].
# 전해조: 단자 전압원, 입력 purge, 물 부피, 온도. 회로망 출력: [purge 부피, pH, 수소, 물, 전류].
module ElectricalFuelCellElectrolyzerFixtures

using NuriNetwork
using NuriSystem

export FUEL_CELL_CASES, ELECTROLYZER_CASES, fuel_cell_system, electrolyzer_system, record_312p, case_span,
       compare_rows, ph_rows, current_rows

const DETAILED = Dict("nominal" => (1.5, 1.0, 600.0, 3000.0, 338.15, (;)),
    "cold" => (1.5, 1.0, 600.0, 3000.0, 313.15, (;)), "pressurized" => (2.5, 2.0, 600.0, 3000.0, 338.15, (;)),
    "lean" => (1.5, 1.0, 600.0, 3000.0, 338.15, (; hydrogen_fraction=0.8, oxygen_fraction=0.15)),
    "starved" => (1.5, 1.0, 150.0, 3000.0, 338.15, (;)), "steam" => (1.5, 1.0, 600.0, 3000.0, 383.15, (;)))

const CURRENT_RAMP = (1e-3, 15.0, 0.0, ())
const CURRENT_STEP = (20.0, 0.0, 0.0, ((5.0, 80.0),))

# 이름 => (블록 키워드, 구동 (:current 또는 :voltage), 신호, 상세 조건 이름 또는 nothing, 끝 시각, 걸음 수, 열 (:fixed, :convection))
const FUEL_CELL_CASES = Dict(
    "fc_simple_ramp" => ((; fidelity=:simplified), :current, CURRENT_RAMP, nothing, 10.0, 1000),
    "fc_simple_small" => ((; fidelity=:simplified), :voltage, (1000.0, -500.0, 0.0, ()), nothing, 1.0, 1000),
    "fc_simple_delay_step" => ((; fidelity=:simplified, activation_delay=true), :current, CURRENT_STEP, nothing, 60.0, 3000),
    "fc_simple_delay_ramp" => ((; fidelity=:simplified, activation_delay=true), :current, (1e-3, 10.0, 0.0, ()), nothing,
        10.0, 1000),
    "fc_det_nominal" => ((;), :current, CURRENT_RAMP, "nominal", 10.0, 1000),
    "fc_det_cold" => ((;), :current, CURRENT_RAMP, "cold", 10.0, 1000),
    "fc_det_pressurized" => ((;), :current, CURRENT_RAMP, "pressurized", 10.0, 1000),
    "fc_det_lean" => ((;), :current, CURRENT_RAMP, "lean", 10.0, 1000),
    "fc_det_starved" => ((;), :current, CURRENT_RAMP, "starved", 10.0, 1000),
    "fc_det_steam" => ((;), :current, CURRENT_RAMP, "steam", 10.0, 1000),
    "fc_det_delay_step" => ((; activation_delay=true), :current, CURRENT_STEP, "nominal", 60.0, 3000),
    "fc_det_heat" => ((;), :current, CURRENT_STEP, "heat", 600.0, 3000))

# 이름 => (블록 키워드, 전압, purge, 부피, 온도, 끝 시각, 걸음 수)
const CONSTANT_ZERO = (0.0, 0.0, 0.0, ())
const ONE_M3 = (1.0, 0.0, 0.0, ())
warm(value) = (value, 0.0, 0.0, ())
const CHARGE = (1e4, 0.0, 0.0, ((5.0, -1e4),))
const ELECTROLYZER_CASES = Dict(
    "el_ramp_T280" => ((;), (0.0, 2e4, 0.0, ()), CONSTANT_ZERO, ONE_M3, warm(280.0), 1.0, 1000),
    "el_ramp_T298" => ((;), (0.0, 2e4, 0.0, ()), CONSTANT_ZERO, ONE_M3, warm(298.0), 1.0, 1000),
    "el_ramp_T350" => ((;), (0.0, 2e4, 0.0, ()), CONSTANT_ZERO, ONE_M3, warm(350.0), 1.0, 1000),
    "el_step" => ((;), (0.0, 0.0, 0.0, ((1.0, 5e3), (3.0, 5e3), (5.0, -9e3))), CONSTANT_ZERO, ONE_M3, warm(298.0), 7.0,
        1400),
    "el_negative" => ((;), (-2e4, 4e4, 0.0, ()), CONSTANT_ZERO, ONE_M3, warm(298.0), 1.0, 1000),
    "el_efficiency" => ((; efficiency=[0.5, 0.6, 0.75, 0.8, 0.9]), (1e4, 0.0, 0.0, ()), CONSTANT_ZERO, ONE_M3,
        (250.0, 15.0, 0.0, ()), 10.0, 1000),
    "el_ph_volume" => ((;), CHARGE, CONSTANT_ZERO, (1.0, 0.2, 6.0, ()), warm(298.0), 16.0, 1600),
    "el_ph_temperature" => ((;), CHARGE, CONSTANT_ZERO, ONE_M3, (260.0, 10.0, 6.0, ()), 20.0, 2000),
    "el_dyn_ph" => ((; ph_model=:dynamic), (5e3, 0.0, 0.0, ()), CONSTANT_ZERO, ONE_M3, warm(298.0), 60.0, 3000),
    "el_dyn_purge" => ((; ph_model=:dynamic, initial_ph=7), (5e3, 0.0, 0.0, ()),
        (0.0, 0.0, 0.0, ((6.0, 1.0), (8.0, -1.0), (10.0, 2.0), (24.0, -2.0))), ONE_M3, warm(298.0), 40.0, 4000))

# 신호 블록을 만들고 이름을 돌려준다.
function signal!(system, name, spec)
    initial, slope, start_s, steps = spec
    parts = String[]
    add_block!(system, "$(name)_ramp", Ramp(; slope=slope, start_time_s=start_s, initial_output=initial))
    push!(parts, "$(name)_ramp")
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

function fuel_cell_system(name; keywords...)
    block_keywords, drive, signal, condition, _, _ = FUEL_CELL_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    detailed = condition !== nothing
    gas = detailed ? DETAILED[condition == "heat" ? "nominal" : condition] : nothing
    cell_keywords = detailed ? merge(block_keywords, gas[6], (; initial_temperature_K=condition == "heat" ? 338.15 : gas[5])) :
                    block_keywords
    if detailed
        add_component!(network, "cell", FuelCell(; cell_keywords..., keywords...), "p", "ground", "h")
        if condition == "heat"
            add_component!(network, "convection", ThermalResistance(; resistance_K_W=1 / 200), "h", "air")
            add_component!(network, "ambient", TemperatureSource(; temperature_K=300.0), "air")
        else
            add_component!(network, "heat", TemperatureSource(; temperature_K=gas[5]), "h")
        end
    else
        add_component!(network, "cell", FuelCell(; cell_keywords..., keywords...), "p", "ground")
    end
    if drive === :current
        add_component!(network, "load", ControlledCurrentSource(), "ground", "p")
    else
        add_component!(network, "terminal", ControlledVoltageSource(), "p", "ground")
    end
    add_component!(network, "voltage", VoltageSensor(), "p", "ground")
    add_block!(system, "net", NetworkBlock(network))
    if detailed
        values = (gas[1] * 1e5, gas[2] * 1e5, gas[3] / 60000, gas[4] / 60000)
        for (k, value) in enumerate(values)
            add_block!(system, "gas_$k", Constant(value))
            connect!(system, ("gas_$k", 1), ("net", k))
        end
    end
    connect!(system, (signal!(system, "demand", signal), 1), ("net", detailed ? 5 : 1))
    return system
end

function electrolyzer_system(name; keywords...)
    block_keywords, voltage, purge, volume, temperature, _, _ = ELECTROLYZER_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "tank", Electrolyzer(; block_keywords..., keywords...), "p", "ground")
    add_component!(network, "terminal", ControlledVoltageSource(), "s", "ground")
    add_component!(network, "current", CurrentSensor(), "s", "p")
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, (signal!(system, "purge", purge), 1), ("net", 1))
    connect!(system, (signal!(system, "volume", volume), 1), ("net", 2))
    connect!(system, (signal!(system, "temperature", temperature), 1), ("net", 3))
    connect!(system, (signal!(system, "voltage", voltage), 1), ("net", 4))
    return system
end

function record_312p(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312p_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

case_span(name) = haskey(FUEL_CELL_CASES, name) ? FUEL_CELL_CASES[name][5:6] : ELECTROLYZER_CASES[name][6:7]

# 계단 시각의 기록 점은 뺀다 (Nuri 출력은 사건 앞 값, Simscape 기록은 사건 뒤 값).
function compare_rows(name, times_s)
    signals = haskey(FUEL_CELL_CASES, name) ? (FUEL_CELL_CASES[name][3],) : ELECTROLYZER_CASES[name][2:5]
    events = Float64[time_s for signal in signals for (time_s, _) in signal[4]]
    return findall(t -> all(event -> abs(t - event) > 1e-9, events), times_s)
end

# 동적 pH에서 ρ(pH)가 0에 가까우면 (pH − 4.81818 < 0.05) 전류가 pH 차이를 1/(pH − 4.81818)배로 키운다. 물 밀도 표의
# 0.01 kg/m³ 차이 (pH 1e-6)가 전류 1e-2가 되므로 이 점들은 전류·수소·물 비교에서 뺀다.
function current_rows(name, record)
    rows = compare_rows(name, record["t_s"])
    if ELECTROLYZER_CASES[name][1] == (; ph_model=:dynamic)
        collapse_ph = 5 - (2000 - 0.1) / 11000
        rows = filter(k -> record["pH"][k] - collapse_ph >= 0.05, rows)
    end
    return rows
end

# pH 비교에서는 물 온도 363.15 K 넘는 점도 뺀다 (물 밀도 표가 373.15 K에서 0.45 kg/m³ 다름, PC 측정).
function ph_rows(name, record)
    rows = compare_rows(name, record["t_s"])
    return filter(k -> record["T_K"][k] <= 363.15, rows)
end

end
