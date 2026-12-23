# 작업 310w: Transmission Line (Three-Phase)의 시험 모델과 기준해를 만든다.
#
# 회로: 3상 원천 (선간 실효 11 kV, 50 Hz, 상마다 직렬 R 0.5 Ω + L 10 mH, n = 접지) → 상마다 전류 센서 → 선로 끝 1 (a1, b1, c1).
# 선로 끝 2 (a2, b2, c2) → 상마다 R 50 Ω + L 0.1 H 부하 → 접지. g1, g2는 접지. 끝 2 a상 전압 센서.
# 출력 [i_a, i_b, i_c (보내는 끝), v_a2]. 40 ms, 기록 40 구간.
#
# 원천 직렬 L이 시작 전류를 막아 용량 전압 0에서 시작해도 모순이 없다 (임피던스 없는 원천은 t = 0에 용량 직렬 R로 큰 전류가
# 흘러 BDF 첫 걸음이 실패한다). 기준해는 블록 코드와 따로 손으로 세운 회로 식이다. 상태는 원천 전류, 구간 직렬 전류, 용량 전압 (대지·선간), 부하 전류이고 마디 전압은
# 전류 법칙 (선형)으로 푼다. 원천을 진동자 상태 (sin ωt, cos ωt)로 넣으면 계 전체가 x' = A x인 선형 시불변 계라 기록 구간마다
# 행렬 지수 exp(A Δt)로 정확히 푼다 (용량 직렬 저항 때문에 강성이 커서 적분기 대신 쓴다). A는 선형 식의 열을 단위
# 벡터로 뽑아 만든다.
# - P1: 물리 값 (R 0.05 Ω/km, R_m 0.01, L 1.0 mH/km, M 0.3, C_l 0.004 µF/km, C_g 0.01 µF/km), 50 km, 구간 3,
#       용량 직렬 저항 3 Ω (구간당 1 Ω), 누설 G 1e-6 S.
# - S1: 정상·영상 값 (R1 0.03, R0 0.12 Ω/km, L1 0.9, L0 2.7 mH/km, C1 0.013, C0 0.008 µF/km), 80 km, 구간 1,
#       용량 직렬 저항 2 Ω, 누설 G 0. (C1은 0.012에서 0.013으로 바꿨다: 0.012이면 정상 성분 속도가 빛보다 빨라
#       Simscape가 받지 않는다. Simscape 기록 이름은 S1p였다, docs/problems/173.)
module ElectricalTransmissionLineThreePhaseFixtures

using LinearAlgebra
using NuriNetwork
using NuriSystem

export LINE_CASE_NAMES, LINE_CASES, line_case_system, line_reference_outputs, line_relative_error

const LINE_CASE_NAMES = ("P1", "S1")
const LINE_CASES = Dict(name => (stop_s=0.04, steps=40) for name in LINE_CASE_NAMES)

const LINE_VOLTAGE_V = 11e3
const FREQUENCY_HZ = 50.0
const LOAD_OHM = 50.0
const LOAD_H = 0.1
const SOURCE_OHM = 0.5
const SOURCE_H = 0.01

const KEYWORDS = Dict(
    "P1" => (; length_km=50, resistance_Ohm_km=0.05, mutual_resistance_Ohm_km=0.01, inductance_mH_km=1.0,
        mutual_inductance_mH_km=0.3, line_line_capacitance_uF_km=0.004, line_ground_capacitance_uF_km=0.01,
        segments=3, parasitic_series_resistance_Ohm=3, parasitic_parallel_conductance_S=1e-6),
    "S1" => (; length_km=80, parameterization=:sequence, positive_resistance_Ohm_km=0.03, zero_resistance_Ohm_km=0.12,
        positive_inductance_mH_km=0.9, zero_inductance_mH_km=2.7, positive_capacitance_uF_km=0.013,
        zero_capacitance_uF_km=0.008, segments=1, parasitic_series_resistance_Ohm=2,
        parasitic_parallel_conductance_S=0))

function line_case_system(name)
    network = PhysicalNetwork()
    add_component!(network, "source", ThreePhaseVoltageSource(; line_voltage_rms_V=LINE_VOLTAGE_V,
        frequency_Hz=FREQUENCY_HZ, impedance=:series_rl, resistance_Ohm=SOURCE_OHM, inductance_H=SOURCE_H), "sa", "sb", "sc", "ground")
    for phase in ("a", "b", "c")
        add_component!(network, "current_$phase", CurrentSensor(), "s$phase", "$(phase)1")
    end
    add_component!(network, "line", TransmissionLineThreePhase(; KEYWORDS[name]...), "a1", "b1", "c1", "a2", "b2",
        "c2", "ground", "ground")
    for phase in ("a", "b", "c")
        add_component!(network, "load_r_$phase", Resistor(; resistance_Ohm=LOAD_OHM), "$(phase)2", "l$phase")
        add_component!(network, "load_l_$phase", Inductor(; inductance_H=LOAD_H, parallel_conductance_S=0), "l$phase",
            "ground")
    end
    add_component!(network, "voltage", VoltageSensor(), "a2", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해.

# 구간당 물리 값 (R, R_m [Ω], L, M [H], C_l, C_g [F], 용량 직렬 R [Ω], 누설 G [S]).
function segment_values(name)
    keywords = KEYWORDS[name]
    N = keywords.segments
    span = keywords.length_km / N
    if name == "P1"
        R = keywords.resistance_Ohm_km
        Rm = keywords.mutual_resistance_Ohm_km
        L = keywords.inductance_mH_km
        M = keywords.mutual_inductance_mH_km
        Cl = keywords.line_line_capacitance_uF_km
        Cg = keywords.line_ground_capacitance_uF_km
    else
        R = (2 * 0.03 + 0.12) / 3
        Rm = (0.12 - 0.03) / 3
        L = (2 * 0.9 + 2.7) / 3
        M = (2.7 - 0.9) / 3
        Cl = (0.013 - 0.008) / 3
        Cg = 0.008
    end
    return (N=N, R=R * span, Rm=Rm * span, L=L * 1e-3 * span, M=M * 1e-3 * span, Cl=Cl * 1e-6 * span,
        Cg=Cg * 1e-6 * span, Rp=keywords.parasitic_series_resistance_Ohm / N,
        G=keywords.parasitic_parallel_conductance_S / N)
end

const PAIRS = ((1, 2), (2, 3), (3, 1))

# 상태 배치: 원천 전류 3 (맨 뒤), 구간 전류 3N, 대지 용량 3(N+1), 선간 용량 3(N+1), 부하 전류 3, 진동자 (s, c) 2.
function state_layout(N)
    series = 0
    ground = 3N
    line = ground + 3 * (N + 1)
    load = line + 3 * (N + 1)
    oscillator = load + 3
    source = oscillator + 2
    return (series=series, ground=ground, line=line, load=load, oscillator=oscillator, source=source, size=source + 3)
end

source_peak() = sqrt(2 / 3) * LINE_VOLTAGE_V
phase_offsets() = (0.0, -2pi / 3, 2pi / 3)

# 마디 전압 (모두 미지수 V)과 상태로 각 가지 전류를 계산해 (전류 법칙 잔차, 상태 미분)을 돌려준다.
function circuit(values, x, unknown_V)
    N = values.N
    layout = state_layout(N)
    s = x[layout.oscillator + 1]
    c = x[layout.oscillator + 2]
    node_V = zeros(N + 1, 3)
    for n in 0:N
        for k in 1:3
            node_V[n + 1, k] = unknown_V[3n + k]
        end
    end
    leaving = zeros(N + 1, 3)
    dx = zeros(layout.size)
    for k in 1:3
        index = layout.source + k
        emf = source_peak() * (s * cos(phase_offsets()[k]) + c * sin(phase_offsets()[k]))
        dx[index] = (emf - SOURCE_OHM * x[index] - node_V[1, k]) / SOURCE_H
        leaving[1, k] -= x[index]
    end
    inductance = [values.L values.M values.M; values.M values.L values.M; values.M values.M values.L]
    resistance = [values.R values.Rm values.Rm; values.Rm values.R values.Rm; values.Rm values.Rm values.R]
    for segment in 1:N
        currents = x[layout.series + 3 * (segment - 1) .+ (1:3)]
        drop = node_V[segment, :] .- node_V[segment + 1, :]
        dx[layout.series + 3 * (segment - 1) .+ (1:3)] = inductance \ (drop .- resistance * currents)
        for k in 1:3
            through = currents[k] + values.G * drop[k]
            leaving[segment, k] += through
            leaving[segment + 1, k] -= through
        end
    end
    for n in 0:N
        share = n == 0 || n == N ? 0.5 : 1.0
        for k in 1:3
            index = layout.ground + 3n + k
            current = (node_V[n + 1, k] - x[index]) / (share == 0.5 ? values.Rp : 2 * values.Rp)
            dx[index] = current
            leaving[n + 1, k] += current
        end
        # 바꿈 26: 상마다 저항 하나가 용량 행렬 (대지 + 선간)과 직렬이다. 끝 마디 R_p/N, 안쪽 마디 2 R_p/N.
        self_F = share * (values.Cg + 2 * values.Cl)
        mutual_F = -share * values.Cl
        phases = layout.ground + 3n .+ (1:3)
        dx[phases] = [self_F mutual_F mutual_F; mutual_F self_F mutual_F; mutual_F mutual_F self_F] \ dx[phases]
        for (p, pair) in enumerate(PAIRS)
            index = layout.line + 3n + p
            current = 0.0    # 선간 용량은 위의 행렬에 있다.
            dx[index] = current / (share * values.Cl)
            leaving[n + 1, pair[1]] += current
            leaving[n + 1, pair[2]] -= current
        end
    end
    for k in 1:3
        index = layout.load + k
        dx[index] = (node_V[N + 1, k] - LOAD_OHM * x[index]) / LOAD_H
        leaving[N + 1, k] += x[index]
    end
    omega = 2pi * FREQUENCY_HZ
    dx[layout.oscillator + 1] = omega * c
    dx[layout.oscillator + 2] = -omega * s
    # 모든 마디의 전류 법칙 잔차.
    residual = vec(permutedims(leaving))
    return residual, dx, x[layout.source .+ (1:3)], node_V
end

# 상태 x에서 미지수 마디 전압을 푼다 (전류 법칙이 V에 선형).
function solve_nodes(values, x)
    count = 3 * (values.N + 1)
    base, _, _, _ = circuit(values, x, zeros(count))
    matrix = zeros(count, count)
    for j in 1:count
        unit = zeros(count)
        unit[j] = 1.0
        matrix[:, j] = circuit(values, x, unit)[1] .- base
    end
    return -(matrix \ base)
end

function evaluate(values, x)
    unknown_V = solve_nodes(values, x)
    _, dx, source_current, node_V = circuit(values, x, unknown_V)
    return dx, [source_current; node_V[end, 1]]
end

function line_reference_outputs(name, times_s)
    values = segment_values(name)
    layout = state_layout(values.N)
    # 선형 계 x' = A x의 A를 단위 벡터 열로 만든다.
    A = zeros(layout.size, layout.size)
    for j in 1:layout.size
        unit = zeros(layout.size)
        unit[j] = 1.0
        A[:, j] = evaluate(values, unit)[1]
    end
    state = zeros(layout.size)
    state[layout.oscillator + 2] = 1.0
    outputs = zeros(4, length(times_s))
    outputs[:, 1] = evaluate(values, state)[2]
    for k in 2:length(times_s)
        state = exp(A * (times_s[k] - times_s[k - 1])) * state
        outputs[:, k] = evaluate(values, state)[2]
    end
    return outputs
end

function line_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
