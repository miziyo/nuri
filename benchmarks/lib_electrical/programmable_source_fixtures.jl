# 작업 310u: Programmable Voltage Source (단상, 3상)의 시험 모델과 기준해를 만든다.
#
# 단상: 원천 (+, 접지) → 전류 센서 → 저항 R 10 Ω → 인덕터 L 10 mH → 접지, 원천 단자 전압 센서. 출력 [전류, 전압].
# 3상: 원천 (a, b, c, n=접지) → 상마다 전류 센서 → R 10 Ω → L 10 mH → 접지. 출력 [i_a, i_b, i_c].
# 0.1 s, 기록 50 구간 (2 ms). 변화 창의 시작·정지 시각은 기록 시각 위에 둔다.
#
# 기준해는 블록 코드와 따로 쓴 원천 식과 L di/dt = v − R i다. 위상각 θ = 2π ∫ F dt + Φ는 기록 구간마다 같이 적분한다
# (상태에 넣는다). 변화 창의 켜짐·꺼짐은 구간 가운데 시각으로 정한다 (구간 안에서 값이 이어지게). NuriODE DOPRI5
# (rtol 1e-12)로 푼다.
# - S1: 크기 경사 (100 V, 500 V/s, 0.02~0.06 s), 주파수 계단 (60 Hz, +20 Hz, 0.03~0.07 s), 직류 변조 (0 V, 10 V,
#       25 Hz, 0.01~0.09 s).
# - S2: 위상 변조 (30°, 20°, 15 Hz, 0.02~0.08 s), 크기 계단 (100 V, −30 V, 0.04~0.1 s), 고조파 (3, 5차, 비 0.2·0.1,
#       위상 0°·45°, 0.05~∞ s), 직류 경사 (0 V, 200 V/s, 0.06~0.08 s).
# - T1: 3상, 선간 실효 400 V, 주파수 경사 (50 Hz, 200 Hz/s, 0.02~0.08 s), 크기 변조 (50 V, 10 Hz, 0.01~0.09 s),
#       원천 임피던스 X/R (S_sc 1 MVA, X/R 15), 누설 G 0.
# - T2: 3상, 선간 실효 400 V, 50 Hz, 위상 계단 (0°, 30°, 0.04~0.1 s), 고조파 5·7·3차 (비 0.1·0.08·0.05, 상순 2·1·0),
#       임피던스 없음.
module ElectricalProgrammableSourceFixtures

using NuriNetwork
using NuriODE: DormandPrince, ODEProblem, solve_ode
using NuriSystem

export PROGRAMMABLE_CASE_NAMES, PROGRAMMABLE_CASES, programmable_case_system, programmable_reference_outputs,
    programmable_relative_error

const PROGRAMMABLE_CASE_NAMES = ("S1", "S2", "T1", "T2")
const PROGRAMMABLE_CASES = Dict(name => (stop_s=0.1, steps=50) for name in PROGRAMMABLE_CASE_NAMES)

const LOAD_OHM = 10.0
const LOAD_H = 0.01

const KEYWORDS = Dict(
    "S1" => (; magnitude_mode=:ramp, magnitude_V=100, magnitude_rate_V_s=500, magnitude_start_s=0.02,
        magnitude_stop_s=0.06, frequency_mode=:step, frequency_Hz=60, frequency_step_Hz=20, frequency_start_s=0.03,
        frequency_stop_s=0.07, dc_mode=:modulation, dc_V=0, dc_modulation_V=10, dc_modulation_Hz=25, dc_start_s=0.01,
        dc_stop_s=0.09),
    "S2" => (; phase_mode=:modulation, phase_deg=30, phase_modulation_deg=20, phase_modulation_Hz=15,
        phase_start_s=0.02, phase_stop_s=0.08, magnitude_mode=:step, magnitude_V=100, magnitude_step_V=-30,
        magnitude_start_s=0.04, magnitude_stop_s=0.1, harmonics=true, harmonic_orders=[3, 5],
        harmonic_ratios=[0.2, 0.1], harmonic_phases_deg=[0, 45], harmonic_start_s=0.05, dc_mode=:ramp, dc_V=0,
        dc_rate_V_s=200, dc_start_s=0.06, dc_stop_s=0.08),
    "T1" => (; line_voltage_rms_V=400, frequency_mode=:ramp, frequency_Hz=50, frequency_rate_Hz_s=200,
        frequency_start_s=0.02, frequency_stop_s=0.08, magnitude_mode=:modulation, magnitude_modulation_V=50,
        magnitude_modulation_Hz=10, magnitude_start_s=0.01, magnitude_stop_s=0.09, impedance=:xr_ratio,
        short_circuit_power_VA=1e6, xr_ratio=15, parasitic_conductance_S=0),
    "T2" => (; line_voltage_rms_V=400, frequency_Hz=50, phase_mode=:step, phase_step_deg=30, phase_start_s=0.04,
        phase_stop_s=0.1, harmonics=true, harmonic_orders=[5, 7, 3], harmonic_ratios=[0.1, 0.08, 0.05],
        harmonic_phases_deg=[0, 0, 0], harmonic_sequences=[2, 1, 0]))

three_phase(name) = startswith(name, "T")

function programmable_case_system(name)
    network = PhysicalNetwork()
    if three_phase(name)
        add_component!(network, "source", ProgrammableVoltageSourceThreePhase(; KEYWORDS[name]...), "a", "b", "c",
            "ground")
        for phase in ("a", "b", "c")
            add_component!(network, "current_$phase", CurrentSensor(), phase, "x_$phase")
            add_component!(network, "resistor_$phase", Resistor(; resistance_Ohm=LOAD_OHM), "x_$phase", "y_$phase")
            add_component!(network, "inductor_$phase", Inductor(; inductance_H=LOAD_H, parallel_conductance_S=0),
                "y_$phase", "ground")
        end
    else
        add_component!(network, "source", ProgrammableVoltageSource(; KEYWORDS[name]...), "p", "ground")
        add_component!(network, "current", CurrentSensor(), "p", "x")
        add_component!(network, "resistor", Resistor(; resistance_Ohm=LOAD_OHM), "x", "y")
        add_component!(network, "inductor", Inductor(; inductance_H=LOAD_H, parallel_conductance_S=0), "y", "ground")
        add_component!(network, "voltage", VoltageSensor(), "p", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해: 변화 값 (창 안이면 바뀐 값), 그 시간 미분 (θ 적분용 주파수).

function varied(keywords, prefix, base, t, window_time)
    mode = get(keywords, Symbol(prefix, "_mode"), :constant)
    start = get(keywords, Symbol(prefix, "_start_s"), 1.0)
    stop = get(keywords, Symbol(prefix, "_stop_s"), 2.0)
    if mode === :ramp && window_time >= stop
        # 경사는 정지 시각 뒤에도 마지막 값을 지킨다 (docs/problems/173 1번).
        rate_unit = prefix == "phase" ? "deg" : (prefix == "frequency" ? "Hz" : "V")
        return base + get(keywords, Symbol(prefix, "_rate_", rate_unit, "_s"), 1.0) * (stop - start)
    end
    if mode === :constant || window_time < start || window_time >= stop
        return base
    end
    unit = prefix == "phase" ? "deg" : (prefix == "frequency" ? "Hz" : "V")
    if mode === :ramp
        rate = get(keywords, Symbol(prefix, "_rate_", unit, "_s"), 1.0)
        return base + rate * (t - start)
    elseif mode === :step
        return base + get(keywords, Symbol(prefix, "_step_", unit), 1.0)
    end
    if prefix == "frequency"
        size = get(keywords, :frequency_modulation_Hz, 1.0)
        rate_Hz = get(keywords, :frequency_modulation_frequency_Hz, 1.0)
    else
        size = get(keywords, Symbol(prefix, "_modulation_", unit), 1.0)
        rate_Hz = get(keywords, Symbol(prefix, "_modulation_Hz"), 1.0)
    end
    return base + size * sin(2pi * rate_Hz * (t - start))
end

phase_offsets() = (0.0, -2pi / 3, 2pi / 3)

# 원천 전압 (상 k). θ_F = 2π ∫ F dt는 상태로 받는다.
function source_voltage(name, t, frequency_angle, window_time, k)
    keywords = KEYWORDS[name]
    if three_phase(name)
        magnitude = varied(keywords, "magnitude", keywords.line_voltage_rms_V, t, window_time) * sqrt(2 / 3)
        offset = phase_offsets()[k]
        dc = 0.0
    else
        magnitude = varied(keywords, "magnitude", keywords.magnitude_V, t, window_time)
        offset = 0.0
        dc = varied(keywords, "dc", get(keywords, :dc_V, 0.0), t, window_time)
    end
    phase = deg2rad(varied(keywords, "phase", get(keywords, :phase_deg, 0.0), t, window_time))
    theta = frequency_angle + phase
    shape = sin(theta + offset)
    harmonic_start = get(keywords, :harmonic_start_s, -Inf)
    if get(keywords, :harmonics, false) && window_time >= harmonic_start
        orders = keywords.harmonic_orders
        sequences = get(keywords, :harmonic_sequences, ones(length(orders)))
        for n in eachindex(orders)
            sequence_sign = sequences[n] == 1 ? 1.0 : (sequences[n] == 2 ? -1.0 : 0.0)
            # 고조파 각에는 위상 변화를 넣지 않는다 (docs/problems/173 2번).
            shape += keywords.harmonic_ratios[n] * sin(orders[n] * frequency_angle +
                deg2rad(keywords.harmonic_phases_deg[n]) + sequence_sign * offset)
        end
    end
    return dc + magnitude * shape
end

function source_impedance(name)
    keywords = KEYWORDS[name]
    if get(keywords, :impedance, :none) === :xr_ratio
        resistance = keywords.line_voltage_rms_V^2 / (keywords.short_circuit_power_VA * sqrt(1 + keywords.xr_ratio^2))
        return resistance, keywords.xr_ratio * resistance / (2pi * keywords.frequency_Hz)
    end
    return 0.0, 0.0
end

function programmable_reference_outputs(name, times_s)
    keywords = KEYWORDS[name]
    phases = three_phase(name) ? 3 : 1
    extra_R, extra_L = source_impedance(name)
    resistance = LOAD_OHM + extra_R
    inductance = LOAD_H + extra_L
    frequency_base = get(keywords, :frequency_Hz, 60.0)
    window_time = 0.0
    function rhs!(du, u, t)
        frequency = varied(keywords, "frequency", frequency_base, t, window_time)
        for k in 1:phases
            du[k] = (source_voltage(name, t, u[end], window_time, k) - resistance * u[k]) / inductance
        end
        du[end] = 2pi * frequency
        return nothing
    end
    state = zeros(phases + 1)
    outputs = three_phase(name) ? 3 : 2
    values = zeros(outputs, length(times_s))
    record(u, t, side_time) = three_phase(name) ? u[1:3] : [u[1], source_voltage(name, t, u[end], side_time, 1)]
    values[:, 1] = record(state, 0.0, 0.0)
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    for k in 2:length(times_s)
        window_time = (times_s[k - 1] + times_s[k]) / 2
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        # 기록 시각 값은 블록과 같이 오른쪽 창 규칙 (t ≥ 시작이면 켜짐)으로 계산한다.
        values[:, k] = record(state, times_s[k], times_s[k])
    end
    return values
end

function programmable_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
