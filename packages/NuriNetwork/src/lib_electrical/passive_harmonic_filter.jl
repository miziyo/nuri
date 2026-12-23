# 작업 310x: Passive Harmonic Filter (Three-Phase).
#
# 식 출처는 MathWorks 문서 (passiveharmonicfilterthreephase)다. 정격 무효 전력, 정격 전압, 동조 차수, 품질 계수에서
# 가지마다 R, L, C를 구하고 기존 Resistor, Inductor, Capacitor로 조립한다.

"""
    passive_harmonic_filter_values(filter_type, branch_voltage_V, branch_reactive_power_var, frequency_Hz,
                                   quality_factor, tuned_order, tuned_order_1, tuned_order_2; tuned_reactance=true)

가지 하나의 소자 값 (R, L, C, L₂, C₂)을 구한다 (V = 가지 전압 실효값, Q_r = 가지 정격 무효 전력, ω₀ = 2π f₀):

    단일 동조 (:single_tuned):   C = Q_r/(ω₀ V²) (n²−1)/n²,  L = 1/(C (n ω₀)²),  R = 1/(n ω₀ C Q_f)
    2차 고역 (:high_pass):        C, L은 단일 동조와 같고 R = n ω₀ L Q_f
    이중 동조 (:double_tuned):    C = Q_r/(2 ω₀ V²) [(n₁²−1)/n₁² + (n₂²−1)/n₂²],  L = 2V²/(Q_r ω₀ (n₁² + n₂² − 2)),
                                  f_s = 1/(2π√(LC)),  f_p = f₁ f₂/f_s,  f_m = √(f₁ f₂),
                                  L₂ = (1 − f₁²/f_s²)(1 − f₁²/f_p²)/(C (2π f₁)²),  C₂ = 1/(L₂ (2π f_p)²),
                                  R = 2π f_m L₂ Q_f

단일 동조와 2차 고역에서 L₂, C₂는 0이다. 단일 동조 R은 동조 주파수의 리액턴스를 Q_f로 나눈 값이다 (Simscape,
docs/problems/173 25번). `tuned_reactance=false`면 예전 식 R = 1/(ω₀ C Q_f)다.
"""
function passive_harmonic_filter_values(filter_type, branch_voltage_V, branch_reactive_power_var, frequency_Hz,
                                        quality_factor, tuned_order, tuned_order_1, tuned_order_2; tuned_reactance=true)
    omega = 2pi * frequency_Hz
    V2 = branch_voltage_V^2
    if filter_type === :single_tuned || filter_type === :high_pass
        n = tuned_order
        capacitance = branch_reactive_power_var / (omega * V2) * (n^2 - 1) / n^2
        inductance = 1 / (capacitance * (n * omega)^2)
        if filter_type === :single_tuned
            resistance = 1 / ((tuned_reactance ? n : 1) * omega * capacitance * quality_factor)
        else
            resistance = n * omega * inductance * quality_factor
        end
        return (resistance_Ohm=resistance, inductance_H=inductance, capacitance_F=capacitance, inductance_2_H=0.0,
            capacitance_2_F=0.0)
    elseif filter_type === :double_tuned
        n1 = tuned_order_1
        n2 = tuned_order_2
        capacitance = branch_reactive_power_var / (2 * omega * V2) * ((n1^2 - 1) / n1^2 + (n2^2 - 1) / n2^2)
        inductance = 2 * V2 / (branch_reactive_power_var * omega * (n1^2 + n2^2 - 2))
        f1 = n1 * frequency_Hz
        f2 = n2 * frequency_Hz
        series_Hz = 1 / (2pi * sqrt(inductance * capacitance))
        parallel_Hz = f1 * f2 / series_Hz
        mean_Hz = sqrt(f1 * f2)
        inductance_2 = (1 - f1^2 / series_Hz^2) * (1 - f1^2 / parallel_Hz^2) / (capacitance * (2pi * f1)^2)
        capacitance_2 = 1 / (inductance_2 * (2pi * parallel_Hz)^2)
        resistance = 2pi * mean_Hz * inductance_2 * quality_factor
        return (resistance_Ohm=resistance, inductance_H=inductance, capacitance_F=capacitance,
            inductance_2_H=inductance_2, capacitance_2_F=capacitance_2)
    end
    throw(ArgumentError("filter_type must be :single_tuned, :double_tuned or :high_pass"))
end

"""
    PassiveHarmonicFilterThreePhase(; rated_reactive_power_var=100e6, rated_voltage_V=4160, frequency_Hz=60,
                                    quality_factor=10, filter_type=:single_tuned, connection=:wye_floating,
                                    tuned_order=5, tuned_order_1=7, tuned_order_2=11,
                                    capacitor_series_resistance_Ohm=1e-4, inductor_parallel_conductance_S=1e-6,
                                    tuned_reactance=true)

Passive Harmonic Filter (Three-Phase)다. 포트 (a, b, c), `connection=:wye_neutral`이면 (a, b, c, n). 가지 전압은 Y 결선
V_LL/√3, 델타 결선 V_LL이고, 가지 정격 무효 전력은 Q/3이다. 가지 회로:

    단일 동조:  R — L — C 직렬
    2차 고역:   C — (R ∥ L) 직렬
    이중 동조:  L — C — (R ∥ L₂ ∥ C₂) 직렬

소자 값은 `passive_harmonic_filter_values`. 결선: `:wye_floating` (중성점 안쪽), `:wye_neutral` (중성점 포트 n),
`:wye_grounded` (중성점을 0 V에), `:delta` (ab, bc, ca 가지). C형 고역 필터는 없다 (문서 식이 서로 맞지 않는다).
용량에는 직렬 기생 R, 인덕터에는 병렬 기생 G가 있다. 기본값 1e-4 Ω, 1e-6 S는 Simscape 기록에 맞춘 추정이다
(블록 안의 값을 알 수 없어 1e-4 정도 차이가 남는다, docs/reports/312h). 떠 있는 중성점과 델타 결선은
바깥 회로에 접지로 가는 길 (원천 누설 등)이 있어야 공통 모드 전압이 정해진다.
"""
struct PassiveHarmonicFilterThreePhase <: CompositeComponent
    filter_type::Symbol
    connection::Symbol
    resistance_Ohm::Float64
    inductance_H::Float64
    capacitance_F::Float64
    inductance_2_H::Float64
    capacitance_2_F::Float64
    capacitor_resistance_Ohm::Float64
    inductor_conductance_S::Float64
end

function PassiveHarmonicFilterThreePhase(; rated_reactive_power_var=100e6, rated_voltage_V=4160, frequency_Hz=60,
                                         quality_factor=10, filter_type=:single_tuned, connection=:wye_floating,
                                         tuned_order=5, tuned_order_1=7, tuned_order_2=11,
                                         capacitor_series_resistance_Ohm=1e-4, inductor_parallel_conductance_S=1e-6,
                                         tuned_reactance=true)
    if connection !== :wye_floating && connection !== :wye_neutral && connection !== :wye_grounded &&
            connection !== :delta
        throw(ArgumentError("connection must be :wye_floating, :wye_neutral, :wye_grounded or :delta"))
    end
    if filter_type === :c_type
        throw(ArgumentError("C-type filter is not supported (documented equations are inconsistent)"))
    end
    reactive_power = ee_positive_parameter(rated_reactive_power_var, :rated_reactive_power_var)
    line_voltage = ee_positive_parameter(rated_voltage_V, :rated_voltage_V)
    frequency = ee_positive_parameter(frequency_Hz, :frequency_Hz)
    quality = ee_positive_parameter(quality_factor, :quality_factor)
    if tuned_order <= 1
        throw(ArgumentError("tuned_order must be greater than 1"))
    end
    if tuned_order_1 <= 1
        throw(ArgumentError("tuned_order_1 must be greater than 1"))
    end
    if tuned_order_2 <= tuned_order_1
        throw(ArgumentError("tuned_order_2 must be greater than tuned_order_1"))
    end
    branch_voltage = connection === :delta ? line_voltage : line_voltage / sqrt(3)
    values = passive_harmonic_filter_values(filter_type, branch_voltage, reactive_power / 3, frequency, quality,
        tuned_order, tuned_order_1, tuned_order_2; tuned_reactance=Bool(tuned_reactance))
    return PassiveHarmonicFilterThreePhase(filter_type, connection, values.resistance_Ohm, values.inductance_H,
        values.capacitance_F, values.inductance_2_H, values.capacitance_2_F,
        ee_nonnegative_parameter(capacitor_series_resistance_Ohm, :capacitor_series_resistance_Ohm),
        ee_nonnegative_parameter(inductor_parallel_conductance_S, :inductor_parallel_conductance_S))
end

function composite_port_domains(filter::PassiveHarmonicFilterThreePhase)
    if filter.connection === :wye_neutral
        return ntuple(_ -> Electrical, 4)
    end
    return ntuple(_ -> Electrical, 3)
end

# 가지 하나 (start → finish)의 부품을 넣는다. 가지 안 마디 이름은 접두사로 구분한다.
function passive_harmonic_filter_branch!(parts, filter, prefix, start, finish)
    inductor = Inductor(; inductance_H=filter.inductance_H, parallel_conductance_S=filter.inductor_conductance_S)
    capacitor = Capacitor(; capacitance_F=filter.capacitance_F, series_resistance_Ohm=filter.capacitor_resistance_Ohm)
    if filter.filter_type === :single_tuned
        push!(parts, ("$(prefix)_R", Resistor(; resistance_Ohm=filter.resistance_Ohm), (start, "$(prefix)_1")))
        push!(parts, ("$(prefix)_L", inductor, ("$(prefix)_1", "$(prefix)_2")))
        push!(parts, ("$(prefix)_C", capacitor, ("$(prefix)_2", finish)))
    elseif filter.filter_type === :high_pass
        push!(parts, ("$(prefix)_C", capacitor, (start, "$(prefix)_1")))
        push!(parts, ("$(prefix)_R", Resistor(; resistance_Ohm=filter.resistance_Ohm), ("$(prefix)_1", finish)))
        push!(parts, ("$(prefix)_L", inductor, ("$(prefix)_1", finish)))
    else
        push!(parts, ("$(prefix)_L", inductor, (start, "$(prefix)_1")))
        push!(parts, ("$(prefix)_C", capacitor, ("$(prefix)_1", "$(prefix)_2")))
        push!(parts, ("$(prefix)_R", Resistor(; resistance_Ohm=filter.resistance_Ohm), ("$(prefix)_2", finish)))
        push!(parts, ("$(prefix)_L2", Inductor(; inductance_H=filter.inductance_2_H,
            parallel_conductance_S=filter.inductor_conductance_S),
            ("$(prefix)_2", finish)))
        push!(parts, ("$(prefix)_C2", Capacitor(; capacitance_F=filter.capacitance_2_F,
            series_resistance_Ohm=filter.capacitor_resistance_Ohm),
            ("$(prefix)_2", finish)))
    end
    return parts
end

function composite_parts(filter::PassiveHarmonicFilterThreePhase)
    parts = Tuple{String, Component, Tuple}[]
    if filter.connection === :delta
        passive_harmonic_filter_branch!(parts, filter, "ab", 1, 2)
        passive_harmonic_filter_branch!(parts, filter, "bc", 2, 3)
        passive_harmonic_filter_branch!(parts, filter, "ca", 3, 1)
        return parts
    end
    neutral = filter.connection === :wye_neutral ? 4 : "neutral"
    passive_harmonic_filter_branch!(parts, filter, "a", 1, neutral)
    passive_harmonic_filter_branch!(parts, filter, "b", 2, neutral)
    passive_harmonic_filter_branch!(parts, filter, "c", 3, neutral)
    if filter.connection === :wye_grounded
        push!(parts, ("ground", ElectricalReference(), ("neutral",)))
    end
    return parts
end
