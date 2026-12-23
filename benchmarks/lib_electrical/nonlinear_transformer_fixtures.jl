# 작업 311v: Nonlinear Transformer, Three-Winding Nonlinear Transformer의 시험 모델과 기준해를 만든다 (블록 코드와 따로 씀).
#
# 시간 사례 (PC Simscape 무부하 기록과 같은 설정): 1차에 14 V 진폭 60 Hz 사인 전압 (1− 접지), 2차 (3차) − 접지.
# 블록 기본값 (N₁ 100, N₂ 200, N₃ 200, R_m 100 Ω, 자화 기본 표)에 분리 모드 R₁ 0.5 Ω, L₁ 2 mH.
# - linear, saturation_point, flux_current, bh: 자화 매개변수화 (2권선, 2차 열림).
# - initial_current: 포화점, 자화 처음 전류 0.3 A. initial_flux: 포화점, 처음 자속 −1e-4 Wb.
# - three_winding: 3권선, 포화점, 2·3차 열림.
# - loaded_combined: 결합 모드 (R_eq 0.5 Ω, L_eq 2 mH), 포화점, 2차 부하 400 Ω.
# - loaded_three: 3권선 포화점, 2차 부하 400 Ω, 3차 부하 300 Ω.
# - 작업 311w: flux_current_smooth, bh_smooth (Smooth 보간), hysteresis (Jiles-Atherton 기본값),
#   hysteresis_minor (9 V 60 Hz + 40 V 420 Hz, 작은 고리), hysteresis_other (α 2e-4, c 0.2, K 300, H₁ 600, B₁ 1.3,
#   dB/dH(0) 0.008).
# 0.05 s, 기록 250 구간. 기록 (출력 순서): 1차 전류 (센서), 2차 전압 (2+ − 2−), (3차 전압).
# 기준해: 상태 (1차 누설 전류, 자속 Φ, 2차·3차 누설 전류)의 상미분 방정식을 자화 마디 전압 e에 대한 선형 식으로 닫아
# NuriODE DOPRI5 (rtol 1e-12)로 푼다. 자화 전류 i_m(Φ)는 문서 식 (선형, 포화점, 표의 역보간, B-H)을 따로 쓴다.
# Smooth는 makima 기울기와 Hermite 보간을 따로 쓰고, 히스테리시스는 상태 (H, M)의 Jiles-Atherton 식을 따로 쓴다.
# 선형 단자 어드미턴스도 같은 등가 회로로 만든다 (Simscape 측정과 비교).
module ElectricalNonlinearTransformerFixtures

using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, ODEProblem, solve_ode

export NONLINEAR_TRANSFORMER_CASE_NAMES, NONLINEAR_TRANSFORMER_CASES, nonlinear_transformer_case_system,
    nonlinear_transformer_reference, nonlinear_transformer_relative_error, nonlinear_transformer_admittance

const NONLINEAR_TRANSFORMER_CASE_NAMES = ("linear", "saturation_point", "flux_current", "bh", "initial_current",
    "initial_flux", "three_winding", "loaded_combined", "loaded_three", "flux_current_smooth", "bh_smooth", "hysteresis",
    "hysteresis_minor", "hysteresis_other")
const NONLINEAR_TRANSFORMER_CASES = Dict(name => (stop_s=0.05, steps=250) for name in NONLINEAR_TRANSFORMER_CASE_NAMES)
const AMPLITUDE_V, FREQ = 14.0, 60.0
const MU0 = 4pi * 1e-7
const N1, N2, N3 = 100.0, 200.0, 200.0
const RM = 100.0
const L_UNSAT, L_SAT, FLUX_SAT = 4e-2, 1e-2, 1.6e-4
const TABLE_I = [0, 0.4, 0.8, 1.2, 1.6, 2.0]
const TABLE_PHI = [0, 0.161, 0.25, 0.284, 0.295, 0.299] .* 1e-3
const TABLE_H = [0, 200, 400, 600, 800, 1000.0]
const TABLE_B = [0, 0.81, 1.25, 1.42, 1.48, 1.49]
const LENGTH_M, AREA_M2 = 0.2, 2e-4
const PRIMARY = (R=0.5, L=2e-3, G=1e-9)
const DEFAULT_WINDING = (R=0.01, L=1e-4, G=1e-9)

function parameterization(name)
    if name in ("linear", "flux_current", "bh")
        return Symbol(name)
    elseif endswith(name, "_smooth")
        return Symbol(replace(name, "_smooth" => ""))
    end
    return startswith(name, "hysteresis") ? :hysteresis : :saturation_point
end
smooth(name) = endswith(name, "_smooth")
# Jiles-Atherton 매개변수 (dB/dH(0), B₁, H₁, c, K, α).
hysteresis_values(name) = name == "hysteresis_other" ? (gradient=0.008, B1=1.3, H1=600.0, c=0.2, K=300.0, alpha=2e-4) :
    (gradient=0.005, B1=1.49, H1=1000.0, c=0.1, K=200.0, alpha=1e-4)
source_amplitudes(name) = name == "hysteresis_minor" ? (9.0, 40.0) : (AMPLITUDE_V, 0.0)
source_voltage(name, t) = source_amplitudes(name)[1] * sin(2pi * FREQ * t) + source_amplitudes(name)[2] * sin(2pi * 7FREQ * t)
three(name) = name in ("three_winding", "loaded_three")
loads(name) = name == "loaded_combined" ? (400.0,) : name == "loaded_three" ? (400.0, 300.0) :
    three(name) ? (Inf, Inf) : (Inf,)

function transformer_block(name)
    magnetization = (; parameterization=parameterization(name), magnetizing_resistance_Ohm=RM,
        interpolation=smooth(name) ? :smooth : :linear)
    if name == "hysteresis_other"
        values = hysteresis_values(name)
        magnetization = merge(magnetization, (; anhysteretic_gradient_T_m_A=values.gradient,
            anhysteretic_flux_density_T=values.B1, anhysteretic_field_strength_A_m=values.H1,
            reversible_coefficient=values.c, bulk_coupling_A_m=values.K, interdomain_coupling=values.alpha))
    end
    if name == "initial_current"
        magnetization = merge(magnetization, (; initial_current_A=0.3))
    elseif name == "initial_flux"
        magnetization = merge(magnetization, (; initial_spec=:flux, initial_flux_Wb=-1e-4))
    end
    if three(name)
        return ThreeWindingNonlinearTransformer(; primary_turns=N1, secondary_turns=N2, tertiary_turns=N3,
            primary_resistance_Ohm=PRIMARY.R, primary_leakage_inductance_H=PRIMARY.L, magnetization...)
    elseif name == "loaded_combined"
        return NonlinearTransformer(; primary_turns=N1, secondary_turns=N2, combined_resistance_Ohm=PRIMARY.R,
            combined_leakage_inductance_H=PRIMARY.L, magnetization...)
    end
    return NonlinearTransformer(; primary_turns=N1, secondary_turns=N2, winding_parameterization=:separate,
        primary_resistance_Ohm=PRIMARY.R, primary_leakage_inductance_H=PRIMARY.L, magnetization...)
end

"""
    nonlinear_transformer_case_system(name)

시험 모델의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function nonlinear_transformer_case_system(name)
    network = PhysicalNetwork()
    first_V, second_V = source_amplitudes(name)
    lower = second_V > 0 ? "h" : "ground"
    add_component!(network, "source", WaveformVoltageSource(SineWaveform(; amplitude=first_V, frequency_Hz=FREQ)),
        "s", lower)
    if second_V > 0
        add_component!(network, "harmonic", WaveformVoltageSource(SineWaveform(; amplitude=second_V,
            frequency_Hz=7FREQ)), "h", "ground")
    end
    add_component!(network, "current", CurrentSensor(), "s", "p")
    nodes = ["p", "ground", "q2", "ground"]
    if three(name)
        append!(nodes, ["q3", "ground"])
    end
    add_component!(network, "transformer", transformer_block(name), nodes...)
    for (k, load_Ohm) in enumerate(loads(name))
        if isfinite(load_Ohm)
            add_component!(network, "load$(k + 1)", Resistor(; resistance_Ohm=load_Ohm), "q$(k + 1)", "ground")
        end
        add_component!(network, "voltage$(k + 1)", VoltageSensor(), "q$(k + 1)", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준해

# 표 (x, y)의 선형 보간, 끝 구간 기울기로 연장. 양수 표는 원점 대칭으로 펼친다.
function table_value(x_table, y_table, x)
    xs = vcat(-reverse(x_table[2:end]), x_table)
    ys = vcat(-reverse(y_table[2:end]), y_table)
    k = clamp(searchsortedlast(xs, x), 1, length(xs) - 1)
    return ys[k] + (ys[k + 1] - ys[k]) / (xs[k + 1] - xs[k]) * (x - xs[k])
end

# modified Akima 마디 기울기 (끝은 구간 기울기 두 개를 직선으로 늘림).
function makima_slopes(x, y)
    secants = diff(y) ./ diff(x)
    left_end = 2secants[1] - secants[2]
    right_end = 2secants[end] - secants[end - 1]
    padded = [2left_end - secants[1]; left_end; secants; right_end; 2right_end - secants[end]]
    slopes = similar(x)
    for k in eachindex(x)
        before, left, right, after = padded[k], padded[k + 1], padded[k + 2], padded[k + 3]
        weight_left = abs(after - right) + abs(after + right) / 2
        weight_right = abs(left - before) + abs(left + before) / 2
        total = weight_left + weight_right
        slopes[k] = total == 0 ? 0.0 : (weight_left * left + weight_right * right) / total
    end
    return slopes
end

# 원점 대칭으로 펼친 표의 makima 보간. 밖은 끝 마디 기울기로 늘린다.
function smooth_value(x_table, y_table, x)
    xs = vcat(-reverse(x_table[2:end]), x_table)
    ys = vcat(-reverse(y_table[2:end]), y_table)
    d = makima_slopes(xs, ys)
    n = length(xs)
    if x <= xs[1]
        return ys[1] + d[1] * (x - xs[1])
    elseif x >= xs[n]
        return ys[n] + d[n] * (x - xs[n])
    end
    k = searchsortedlast(xs, x)
    h = xs[k + 1] - xs[k]
    u = (x - xs[k]) / h
    return (1 + 2u) * (1 - u)^2 * ys[k] + u * (1 - u)^2 * h * d[k] + u^2 * (3 - 2u) * ys[k + 1] - u^2 * (1 - u) * h * d[k + 1]
end

langevin(x) = abs(x) < 1e-4 ? x / 3 - x^3 / 45 : coth(x) - 1 / x
langevin_slope(x) = abs(x) < 1e-4 ? 1 / 3 - x^2 / 15 : 1 - coth(x)^2 + 1 / x^2

# M_s, a 반복 (원점 기울기와 점 (H₁, B₁)).
function anhysteretic(values)
    chi = values.gradient / MU0 - 1
    target = values.B1 / MU0 - values.H1
    shape = values.H1 / 10
    while abs(3chi * shape * langevin(values.H1 / shape) - target) >= 1e-3 * target
        shape = target / (3chi * langevin(values.H1 / shape))
    end
    return 3chi * shape, shape
end

# Jiles-Atherton dM/dH (δ = dH/dt 부호).
function ja_slope(values, saturation, shape, field, magnetization, direction)
    effective = (field + values.alpha * magnetization) / shape
    anhysteretic_M = saturation * langevin(effective)
    derivative = saturation / shape * langevin_slope(effective)
    irreversible = (magnetization - values.c * anhysteretic_M) / (1 - values.c)
    gap = anhysteretic_M - irreversible
    if gap * direction > 0
        return (values.c * derivative + (1 - values.c) * gap / (values.K * direction - values.alpha * gap)) /
            (1 - values.alpha * values.c * derivative)
    end
    return values.c * derivative
end

"""
    magnetizing_current(mode, flux_Wb)

자속 Φ에서 1차 쪽 자화 전류 i_m [A] (문서 식을 따로 씀).
"""
function magnetizing_current(mode, flux_Wb, interpolate_smooth=false)
    if interpolate_smooth
        return mode === :flux_current ? smooth_value(TABLE_PHI, TABLE_I, flux_Wb) :
            LENGTH_M * smooth_value(TABLE_B, TABLE_H, flux_Wb / AREA_M2) / N1
    elseif mode === :linear
        return N1 * flux_Wb / L_UNSAT
    elseif mode === :saturation_point
        if abs(flux_Wb) <= FLUX_SAT
            return N1 * flux_Wb / L_UNSAT
        end
        offset_Wb = FLUX_SAT * (1 - L_SAT / L_UNSAT)
        return N1 * (flux_Wb - sign(flux_Wb) * offset_Wb) / L_SAT
    elseif mode === :flux_current
        return table_value(TABLE_PHI, TABLE_I, flux_Wb)
    end
    return LENGTH_M * table_value(TABLE_B, TABLE_H, flux_Wb / AREA_M2) / N1
end

# 처음 자속: 자화 전류 0.3 A의 역, 또는 지정 자속.
function initial_flux(name)
    if name == "initial_flux"
        return -1e-4
    elseif name == "initial_current"
        return 0.3 * L_UNSAT / N1 > FLUX_SAT ? FLUX_SAT + L_SAT / N1 * (0.3 - FLUX_SAT * N1 / L_UNSAT) :
            0.3 * L_UNSAT / N1
    end
    return 0.0
end

# 2차 쪽 목록: (권수비 N_j/N₁, 직렬 R, L, G (L = 0이면 직렬 없음), 부하).
function secondaries(name)
    if name == "loaded_combined"
        return [(N2 / N1, 0.0, 0.0, 0.0, 400.0)]
    end
    windings = three(name) ? [N2 / N1, N3 / N1] : [N2 / N1]
    return [(ratio, DEFAULT_WINDING.R, DEFAULT_WINDING.L, DEFAULT_WINDING.G, loads(name)[k])
        for (k, ratio) in enumerate(windings)]
end

"""
    nonlinear_transformer_reference(name, times_s)

시각마다 [1차 전류 (누설 인덕터 + 기생 컨덕턴스 = 단자 전류), 2차 (3차) 단자 전압, 자화 전류, 자속]을 쌓은 행렬이다.
"""
function nonlinear_transformer_reference(name, times_s)
    times_s = collect(times_s)
    mode = parameterization(name)
    sides = secondaries(name)
    primary = name == "loaded_combined" ? (R=PRIMARY.R, L=PRIMARY.L, G=1e-9) : PRIMARY
    # x = [i_L1, Φ (또는 H, M), i_L2, (i_L3)]. 자화 마디 전압 e는 선형 식 a e = b로 닫힌다.
    hysteresis = mode === :hysteresis
    core = hysteresis ? 2 : 1
    coefficients = hysteresis_values(name)
    saturation, shape = anhysteretic(coefficients)
    function closure(x, t)
        source_V = source_voltage(name, t)
        magnetizing_A = hysteresis ? x[2] * LENGTH_M / N1 : magnetizing_current(mode, x[2], smooth(name))
        # 1차: i₁ (1 + G₁R₁) = i_L1 + G₁ v₁ − G₁ e.
        scale = 1 + primary.G * primary.R
        a = 1 / RM + primary.G / scale
        b = (x[1] + primary.G * source_V) / scale - magnetizing_A
        # 2차 j: 이상 변압기 2차 전류 i_s (부하 쪽으로) = c_j + d_j e. 1차 쪽 전류는 k_j i_s.
        terms = Tuple{Float64, Float64}[]
        for (j, (ratio, R, L, G, load_Ohm)) in enumerate(sides)
            if L == 0
                c, d = 0.0, ratio / load_Ohm
            elseif isfinite(load_Ohm)
                factor = 1 + G * (R + load_Ohm)
                c, d = x[1 + core + j] / factor, G * ratio / factor
            else
                c, d = 0.0, 0.0
            end
            push!(terms, (c, d))
            a += ratio * d
            b -= ratio * c
        end
        e = b / a
        primary_A = e / RM + magnetizing_A + sum(sides[j][1] * (terms[j][1] + terms[j][2] * e) for j in eachindex(sides))
        return source_V, e, primary_A, magnetizing_A, terms
    end
    function rhs!(dx, x, t)
        source_V, e, primary_A, _, terms = closure(x, t)
        leakage_V = source_V - primary.R * primary_A - e
        dx[1] = leakage_V / primary.L
        if hysteresis
            slope = ja_slope(coefficients, saturation, shape, x[2], x[3], sign(e))
            dx[2] = e / (N1 * MU0 * AREA_M2 * (1 + slope))
            dx[3] = slope * dx[2]
        else
            dx[2] = e / N1
        end
        for (j, (ratio, R, L, G, load_Ohm)) in enumerate(sides)
            if L > 0
                secondary_A = terms[j][1] + terms[j][2] * e
                # 열린 쪽은 누설 전류가 L·G (≈1e-13 s) 안에 0이 되므로 0으로 둔다.
                dx[1 + core + j] = isfinite(load_Ohm) ? (ratio * e - (R + load_Ohm) * secondary_A) / L : 0.0
            end
        end
        return nothing
    end
    function record(x, t)
        source_V, e, primary_A, magnetizing_A, terms = closure(x, t)
        voltages = Float64[]
        for (j, (ratio, R, L, G, load_Ohm)) in enumerate(sides)
            secondary_A = terms[j][1] + terms[j][2] * e
            push!(voltages, isfinite(load_Ohm) ? load_Ohm * secondary_A : ratio * e)
        end
        flux_Wb = hysteresis ? MU0 * (x[2] + x[3]) * AREA_M2 : x[2]
        return vcat(primary_A, voltages, magnetizing_A, flux_Wb)
    end
    state = vcat(0.0, hysteresis ? [0.0, 0.0] : initial_flux(name), zeros(length(sides)))
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    values = reshape(record(state, times_s[1]), :, 1)
    for k in 2:length(times_s)
        state = solve_ode(ODEProblem(rhs!, state, (times_s[k - 1], times_s[k])), method).x[:, end]
        values = hcat(values, record(state, times_s[k]))
    end
    return values
end

"""
    nonlinear_transformer_admittance(kind, frequency_Hz)

선형 자화 (PC 측정 값: N₁ 100, N₂ 250, (N₃ 40), R_m 700 Ω, L 0.4 H)의 단자 어드미턴스 행렬 (단자 1+, 1−, 2+, 2−, (3+, 3−)).
kind는 "combined", "separate", "three_winding"이다.
"""
function nonlinear_transformer_admittance(kind, frequency_Hz)
    omega = 2pi * frequency_Hz
    series(R, L, G) = R + 1 / (1 / (im * omega * L) + G)
    turns = kind == "three_winding" ? [250.0, 40.0] : [250.0]
    primary_Z = kind == "combined" ? series(0.9, 4e-3, 2e-3) : series(0.7, 3e-3, 2e-3)
    secondary_Z = kind == "combined" ? [0.0] : kind == "separate" ? [series(1.1, 5e-3, 5e-3)] :
        [series(1.1, 5e-3, 5e-3), series(0.3, 4e-4, 3e-2)]
    core_Y = 1 / 700 + 1 / (im * omega * 0.4)
    # 마디 해석: 마디 (1+, m, 2+, 3+, ...)의 전압 차 대신 포트 전압 (v₁, v₂, (v₃))로 2단자쌍 Y를 구한다.
    ports = 1 + length(turns)
    Y = zeros(ComplexF64, ports, ports)
    for column in 1:ports
        v = zeros(ComplexF64, ports)
        v[column] = 1
        # e를 미지수로: 1차 전류 (v₁ − e)/Z₁ = core_Y e + Σ k_j i_j, i_j = (k_j e − v_j)/Z_j (2차 직렬 있음).
        ratios = turns ./ 100
        if kind == "combined"
            # 2차 직렬 없음: 2차 전압 = k e로 묶여 e = v₂/k.
            e = v[2] / ratios[1]
            primary_A = (v[1] - e) / primary_Z
            secondary_A = (primary_A - core_Y * e) / ratios[1]
            Y[1, column] = primary_A
            Y[2, column] = -secondary_A
            continue
        end
        a = 1 / primary_Z + core_Y + sum(ratios[j]^2 / secondary_Z[j] for j in eachindex(ratios))
        b = v[1] / primary_Z + sum(ratios[j] * v[1 + j] / secondary_Z[j] for j in eachindex(ratios))
        e = b / a
        Y[1, column] = (v[1] - e) / primary_Z
        for j in eachindex(ratios)
            Y[1 + j, column] = -(ratios[j] * e - v[1 + j]) / secondary_Z[j]
        end
    end
    terminals = 2ports
    full = zeros(ComplexF64, terminals, terminals)
    for row in 1:ports, column in 1:ports
        block = Y[row, column] * [1 -1; -1 1]
        full[(2row - 1):(2row), (2column - 1):(2column)] = block
    end
    return full
end

# 출력마다 따로 최대 크기로 나눈 상대 오차의 최댓값.
function nonlinear_transformer_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
