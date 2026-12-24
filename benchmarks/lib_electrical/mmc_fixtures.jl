# 작업 312s·312t: Modular Multilevel Converter 시험 모델과 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312t_probe.m의 converter_cases와 같다
# (docs/problems/312t-pc-probe.md). 전류의 +는 팔의 + 단자로 들어가는 쪽이다.
# - 팔 회로: 직류 V → R 1 Ω → L 1 mH → 팔 → 접지, C 1 mF. 기록 [i_arm, v_arm, vc…].
# - 정적 회로: 전류원 ±10 A → 팔 → 접지, C 1 F, ESR 0.5 Ω, 스위치 R_on 0.02 Ω, 다이오드 R_on 0.05 Ω. 게이트를 1 ms마다
#   바꾼다 (기록 [gate…, v_arm, vc]). 파형 등가는 ref를 −l → l로 1 s에 올린다 (기록 [ref, v_arm, vc…]).
# - 다리: ±500 V, 부하 10 Ω, C 2 mF, 팔 인덕터 5 mH + 0.5 Ω. 기록 [v_a, i_upper, i_lower, vc…].
# - 3상: ±V, 상마다 부하 10 Ω. 기록 [v_a, v_b, v_c, 팔 전류 6개, vc…] (Nuri는 팔 전류를 비교하지 않는다).
module ElectricalMMCFixtures

using NuriNetwork
using NuriSystem

export MMC_CASES, mmc_system, record_mmc, mmc_columns, mmc_errors

const HALF_TIMES = [0.0, 1e-3, 2e-3, 3e-3]
const HALF_GATES = [[1, 0, 0, 1], [1, 0, 1, 0], [0, 1, 1, 0], [0, 1, 0, 1]]
const FULL_TIMES = [0.0, 1e-3, 2e-3]
const FULL_GATES = [[1, 0, 0, 1], [0, 1, 1, 0], [1, 0, 1, 0]]
const BLOCKED_GATES = [[1, 0, 0, 1], [0, 0, 0, 0]]
const FULL_COMBOS = [[a, b, c, d] for a in 0:1 for b in 0:1 for c in 0:1 for d in 0:1 if !(a == 1 && b == 1) && !(c == 1 && d == 1)]
const BIG = (; capacitance_F=1.0, capacitor_esr_Ohm=0.5, initial_capacitor_voltage_V=500.0, on_resistance_Ohm=0.02,
    diode_on_resistance_Ohm=0.05)
const PWM = (; fidelity=:pwm_equivalent)
const WAVE = (; fidelity=:waveform_equivalent)
const FULL = (; topology=:full_bridge)
const BRANCH = (; capacitance_F=2e-3, arm_inductance_H=5e-3, arm_resistance_Ohm=0.5)

function one_by_one()
    rows = Vector{Vector{Float64}}()
    for k in 1:6
        gates = zeros(12)
        gates[2:2:12] .= 10
        gates[2k - 1] = 10
        gates[2k] = 0
        push!(rows, gates)
    end
    return rows
end

# 이름 => (종류, 키워드, 구간 시각, 구간마다 신호 벡터, 끝 시각, 걸음 수, 종류별 값)
const MMC_CASES = Dict{String, NamedTuple}(
    "mm_half" => (; kind=:arm, keywords=(; submodules=2, capacitance_F=1e-3, initial_capacitor_voltage_V=[400.0, 450.0]),
        times=HALF_TIMES, signals=[10.0 .* g for g in HALF_GATES], stop=4e-3, steps=2000, source=900.0, start=0.0),
    "mm_full" => (; kind=:arm, keywords=(; FULL..., capacitance_F=1e-3, initial_capacitor_voltage_V=500.0),
        times=FULL_TIMES, signals=[10.0 .* g for g in FULL_GATES], stop=3e-3, steps=2000, source=300.0, start=0.0),
    "mm_half_blocked" => (; kind=:arm, keywords=(; submodules=2, capacitance_F=1e-3, initial_capacitor_voltage_V=[400.0, 450.0]),
        times=[0.0, 1e-3], signals=[10.0 .* g for g in BLOCKED_GATES], stop=4e-3, steps=2000, source=900.0, start=0.0),
    "mm_half_pwm" => (; kind=:arm, keywords=(; PWM..., submodules=2, capacitance_F=1e-3, initial_capacitor_voltage_V=425.0),
        times=HALF_TIMES, signals=[1.0 .* g for g in HALF_GATES], stop=4e-3, steps=2000, source=900.0, start=1.0),
    "mm_full_pwm" => (; kind=:arm, keywords=(; PWM..., FULL..., capacitance_F=1e-3, initial_capacitor_voltage_V=500.0),
        times=FULL_TIMES, signals=[1.0 .* g for g in FULL_GATES], stop=3e-3, steps=2000, source=300.0, start=0.0),
    "mm_blocked_pwm" => (; kind=:arm, keywords=(; PWM..., submodules=2, capacitance_F=1e-3, initial_capacitor_voltage_V=425.0),
        times=[0.0, 1e-3], signals=[1.0 .* g for g in BLOCKED_GATES], stop=4e-3, steps=2000, source=900.0, start=1.0),
    "mm_leg" => (; kind=:leg, keywords=(; BRANCH..., submodules=2, initial_capacitor_voltage_V=[260.0, 250, 240, 230]),
        times=HALF_TIMES, signals=[10.0 .* g for g in ([1, 0, 0, 1, 0, 1, 0, 1], [0, 1, 1, 0, 0, 1, 0, 1],
            [0, 1, 0, 1, 1, 0, 0, 1], [0, 1, 0, 1, 0, 1, 1, 0])], stop=4e-3, steps=2000, source=500.0),
    "mm_leg_wave" => (; kind=:leg, keywords=(; BRANCH..., WAVE..., submodules=2, initial_capacitor_voltage_V=250.0),
        times=[0.0], signals=[[0.4, -0.4]], stop=20e-3, steps=2000, source=500.0),
    "mm_leg_pwm" => (; kind=:leg, keywords=(; BRANCH..., PWM..., submodules=2, initial_capacitor_voltage_V=250.0),
        times=[0.0], signals=[[0.7, 0.3, 0.7, 0.3, 0.3, 0.7, 0.3, 0.7]], stop=20e-3, steps=2000, source=500.0),
    "mm_three" => (; kind=:three, keywords=(; BRANCH..., initial_capacitor_voltage_V=[100.0, 110, 120, 130, 140, 150]),
        times=collect((0:5) .* 1e-3), signals=one_by_one(), stop=6e-3, steps=3000, source=50.0),
    "mm_three_wave" => (; kind=:three, keywords=(; BRANCH..., WAVE..., initial_capacitor_voltage_V=500.0),
        times=[0.0], signals=[[0.4, -0.4, 0.1, -0.1, -0.5, 0.5]], stop=20e-3, steps=2000, source=500.0))

for (suffix, ampere) in (("p", 10.0), ("m", -10.0))
    MMC_CASES["mm_gates_half_$suffix"] = (; kind=:static, keywords=BIG, ampere,
        signals=[10.0 .* g for g in ([0, 0], [1, 0], [0, 1])])
    MMC_CASES["mm_gates_full_$suffix"] = (; kind=:static, keywords=(; BIG..., FULL...), ampere,
        signals=[10.0 .* g for g in FULL_COMBOS])
    MMC_CASES["mm_pwm_half_$suffix"] = (; kind=:static, keywords=(; BIG..., PWM...), ampere,
        signals=[[0.0, 0], [1.0, 0], [0.0, 1], [1.0, 1], [0.5, 0.5], [0.5, 0], [0.3, 0.2], [2.0, 0], [-0.5, 0]])
    MMC_CASES["mm_pwm_full_$suffix"] = (; kind=:static, keywords=(; BIG..., PWM..., FULL...), ampere,
        signals=vcat([Float64.(g) for g in FULL_COMBOS], [[0.7, 0.3, 0.2, 0.8], [0.5, 0, 0, 0], [0.0, 0, 0.5, 0]]))
    MMC_CASES["mm_wave_half_$suffix"] = (; kind=:sweep, keywords=(; BIG..., WAVE..., submodules=2), ampere, limit=1.5)
    MMC_CASES["mm_wave_full_$suffix"] = (; kind=:sweep, keywords=(; BIG..., WAVE..., FULL..., submodules=2), ampere,
        limit=1.5)
end
MMC_CASES["mm_wave_zero"] = (; kind=:sweep, keywords=(; BIG..., WAVE..., submodules=2), ampere=10.0, limit=0.002)

# 구간마다 일정한 신호 하나를 Constant와 Step 합으로 만든다.
function piecewise_signal!(system, name, times_s, values)
    add_block!(system, name, Sum(ones(Int, length(values))))
    for (k, value) in enumerate(values)
        step_name = "$(name)_$k"
        if k == 1
            add_block!(system, step_name, Constant(value))
        else
            add_block!(system, step_name, Step(times_s[k], 0.0, value - values[k - 1]; zero_crossing=true))
        end
        connect!(system, (step_name, 1), (name, k))
    end
    return system
end

function connect_signals!(system, times_s, rows)
    for g in eachindex(rows[1])
        piecewise_signal!(system, "signal_$g", times_s, [row[g] for row in rows])
        connect!(system, ("signal_$g", 1), ("net", g))
    end
    return system
end

function mmc_system(name; keywords...)
    case = MMC_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    if case.kind === :arm
        add_component!(network, "source", DCVoltageSource(; voltage_V=case.source), "s", "ground")
        add_component!(network, "i_arm", CurrentSensor(), "s", "r")
        add_component!(network, "resistor", Resistor(; resistance_Ohm=1.0), "r", "m")
        add_component!(network, "inductor", Inductor(; inductance_H=1e-3, series_resistance_Ohm=0,
            parallel_conductance_S=0, initial_current_A=case.start), "m", "p")
        add_component!(network, "v_arm", VoltageSensor(), "p", "ground")
        add_component!(network, "arm", ModularMultilevelConverterArm(; case.keywords..., keywords...), "p", "ground")
        add_block!(system, "net", NetworkBlock(network))
        connect_signals!(system, case.times, case.signals)
    elseif case.kind === :static || case.kind === :sweep
        add_component!(network, "drive", DCCurrentSource(; current_A=case.ampere), "p", "ground")
        add_component!(network, "v_arm", VoltageSensor(), "p", "ground")
        add_component!(network, "arm", ModularMultilevelConverterArm(; case.keywords..., keywords...), "p", "ground")
        add_block!(system, "net", NetworkBlock(network))
        if case.kind === :static
            connect_signals!(system, collect((0:(length(case.signals) - 1)) .* 1e-3), case.signals)
        else
            add_block!(system, "reference", Ramp(; slope=2 * case.limit, initial_output=-case.limit))
            connect!(system, ("reference", 1), ("net", 1))
        end
    else
        add_component!(network, "upper", DCVoltageSource(; voltage_V=case.source), "rail_plus", "ground")
        add_component!(network, "lower", DCVoltageSource(; voltage_V=case.source), "ground", "rail_minus")
        add_component!(network, "i_upper", CurrentSensor(), "rail_plus", "plus")
        add_component!(network, "i_lower", CurrentSensor(), "minus", "rail_minus")
        phases = case.kind === :leg ? ("a",) : ("a", "b", "c")
        for phase in phases
            add_component!(network, "v_$phase", VoltageSensor(), phase, "ground")
            add_component!(network, "load_$phase", Resistor(; resistance_Ohm=10.0), phase, "ground")
        end
        if case.kind === :leg
            add_component!(network, "mmc", ModularMultilevelConverterLeg(; case.keywords..., keywords...),
                "plus", "minus", "a")
        else
            add_component!(network, "mmc", ModularMultilevelConverterThreePhase(; case.keywords..., keywords...),
                "a", "b", "c", "plus", "minus")
        end
        add_block!(system, "net", NetworkBlock(network))
        connect_signals!(system, case.times, case.signals)
    end
    return system
end

function record_mmc(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312t_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# (기록 열, 회로망 출력 행).
function mmc_columns(name)
    case = MMC_CASES[name]
    record = record_mmc(name)
    vc = sort([key for key in keys(record) if startswith(key, "vc")])
    if case.kind === :arm
        return vcat([("i_arm_A", 1), ("v_arm_V", 2)], [(column, 2 + k) for (k, column) in enumerate(vc)])
    elseif case.kind === :static || case.kind === :sweep
        return vcat([("v_arm_V", 1)], [(column, 1 + k) for (k, column) in enumerate(vc)])
    elseif case.kind === :leg
        # 출력: i_upper, i_lower, v_a, vc…
        return vcat([("i_upper_A", 1), ("i_lower_A", 2), ("v_a_V", 3)], [(column, 3 + k) for (k, column) in enumerate(vc)])
    end
    return vcat([("v_a_V", 3), ("v_b_V", 4), ("v_c_V", 5)], [(column, 5 + k) for (k, column) in enumerate(vc)])
end

# 신호가 바뀌는 시각의 기록 점은 뺀다 (회로망 출력은 사건 시각에 사건 앞 값을 낸다).
function mmc_kept_rows(name, times_s)
    case = MMC_CASES[name]
    if case.kind === :sweep
        return trues(length(times_s))
    end
    changes = case.kind === :static ? collect((1:(length(case.signals) - 1)) .* 1e-3) : case.times[2:end]
    return [all(abs(t - change) > 1e-12 for change in changes) for t in times_s]
end

# 열마다 (최대 차이)/(기록 최대 크기). 다리·3상의 처음 팔 전류는 기록 첫 줄을 쓴다 (Simscape 파형 등가는 0이 아닌 값에서
# 시작한다, PC 측정 4절).
function mmc_errors(name, solver)
    case = MMC_CASES[name]
    record = record_mmc(name)
    times_s = record["t_s"]
    keywords = (;)
    if case.kind === :leg
        keywords = (; initial_arm_current_A=[record["i_upper_A"][1], record["i_lower_A"][1]])
    elseif case.kind === :three
        keywords = (; initial_arm_current_A=[record["i_$(arm)_$(phase)_A"][1] for phase in ("a", "b", "c")
            for arm in ("upper", "lower")])
    end
    values = simulate(mmc_system(name; keywords...), solver; t_end=times_s[end],
        n_steps=length(times_s) - 1).outputs["net"]
    kept = mmc_kept_rows(name, times_s)
    return Dict(column => maximum(abs, (values[row, :] .- record[column])[kept]) / maximum(abs, record[column])
                for (column, row) in mmc_columns(name))
end

end
