# 작업 310w: Transmission Line (Three-Phase).
#
# 식 출처는 MathWorks 문서 (transmissionlinethreephase)다. 집중 정수 pi 선로를 구간 N개로 나눈다. 구간마다 직렬
# 결합 R·L (자기 R, L, 상호 R_m, M)과 병렬 누설 G, 양 끝에 반씩 나눈 선간 용량 C_l과 대지 용량 C_g가 있다.

"""
    transmission_line_sequence_to_physical(R1, R0, L1, L0, C1, C0)

정상·영상 값에서 물리 선로 값 (R, R_m, L, M, C_l, C_g)을 구한다 (단위 길이당):

    R = (2 R1 + R0)/3,  R_m = (R0 − R1)/3,  L = (2 L1 + L0)/3,  M = (L0 − L1)/3,  C_l = (C1 − C0)/3,  C_g = C0
"""
function transmission_line_sequence_to_physical(R1, R0, L1, L0, C1, C0)
    return (2 * R1 + R0) / 3, (R0 - R1) / 3, (2 * L1 + L0) / 3, (L0 - L1) / 3, (C1 - C0) / 3, C0
end

"""
    TransmissionLineThreePhase(; length_km=1, parameterization=:physical, resistance_Ohm_km=0.02,
                               mutual_resistance_Ohm_km=0, inductance_mH_km=0.5, mutual_inductance_mH_km=0.1,
                               line_line_capacitance_uF_km=0.3, line_ground_capacitance_uF_km=0.1,
                               positive_resistance_Ohm_km=0.01, zero_resistance_Ohm_km=0.04,
                               positive_inductance_mH_km=0.4, zero_inductance_mH_km=0.7,
                               positive_capacitance_uF_km=1, zero_capacitance_uF_km=0.1, segments=1,
                               parasitic_series_resistance_Ohm=1e-6, parasitic_parallel_conductance_S=1e-6)

Transmission Line (Three-Phase)다. 포트 (a1, b1, c1, a2, b2, c2, g1, g2). 길이 ℓ = 길이/N인 구간 N개를 잇는다.
구간마다

    직렬 (상 k, 1 → 2):  V = R ℓ I + L ℓ dI/dt  (R, L은 자기 값 대각 + 상호 값 비대각, `CoupledLinesThreePhase`)
    병렬 누설:           G_p/N (직렬 R·L과 병렬)
    양 끝 병렬:          C_g ℓ/2 (상 → 대지), C_l ℓ/2 (ab, bc, ca 선간), 각 용량에 직렬 R_p/N

이다. 구간 사이 마디에서는 두 구간의 반 용량을 합친다. 대지 용량은 끝 1의 것은 g1, 끝 2의 것은 g2, 가운데 마디의 것은
g1에 잇는다. `parameterization=:sequence`면 `transmission_line_sequence_to_physical`로 바꾼다. 두 구간 모델과 고장
선택지는 없다.
"""
struct TransmissionLineThreePhase <: CompositeComponent
    segments::Int
    series::CoupledLines
    line_ground_F::Float64
    line_line_F::Float64
    capacitor_resistance_Ohm::Float64
end

function TransmissionLineThreePhase(; length_km=1, parameterization=:physical, resistance_Ohm_km=0.02,
                                    mutual_resistance_Ohm_km=0, inductance_mH_km=0.5, mutual_inductance_mH_km=0.1,
                                    line_line_capacitance_uF_km=0.3, line_ground_capacitance_uF_km=0.1,
                                    positive_resistance_Ohm_km=0.01, zero_resistance_Ohm_km=0.04,
                                    positive_inductance_mH_km=0.4, zero_inductance_mH_km=0.7,
                                    positive_capacitance_uF_km=1, zero_capacitance_uF_km=0.1, segments=1,
                                    parasitic_series_resistance_Ohm=1e-6, parasitic_parallel_conductance_S=1e-6)
    if parameterization === :physical
        resistance = resistance_Ohm_km
        mutual_resistance = mutual_resistance_Ohm_km
        inductance = inductance_mH_km
        mutual_inductance = mutual_inductance_mH_km
        line_line = line_line_capacitance_uF_km
        line_ground = line_ground_capacitance_uF_km
    elseif parameterization === :sequence
        if zero_resistance_Ohm_km <= positive_resistance_Ohm_km
            throw(ArgumentError("zero-sequence resistance must exceed positive-sequence resistance"))
        end
        if zero_inductance_mH_km <= positive_inductance_mH_km
            throw(ArgumentError("zero-sequence inductance must exceed positive-sequence inductance"))
        end
        if zero_capacitance_uF_km >= positive_capacitance_uF_km
            throw(ArgumentError("zero-sequence capacitance must be less than positive-sequence capacitance"))
        end
        resistance, mutual_resistance, inductance, mutual_inductance, line_line, line_ground =
            transmission_line_sequence_to_physical(positive_resistance_Ohm_km, zero_resistance_Ohm_km,
                positive_inductance_mH_km, zero_inductance_mH_km, positive_capacitance_uF_km, zero_capacitance_uF_km)
    else
        throw(ArgumentError("parameterization must be :physical or :sequence"))
    end
    if mutual_resistance >= resistance
        throw(ArgumentError("mutual resistance must be less than resistance"))
    end
    if mutual_inductance >= inductance
        throw(ArgumentError("mutual inductance must be less than inductance"))
    end
    segments = Int(ee_positive_parameter(segments, :segments))
    segment_km = ee_positive_parameter(length_km, :length_km) / segments
    series = CoupledLinesThreePhase(; line_inductance_H=ee_positive_parameter(inductance, :inductance_mH_km) * 1e-3 *
        segment_km, mutual_inductance_H=mutual_inductance * 1e-3 * segment_km,
        line_resistance_Ohm=ee_nonnegative_parameter(resistance, :resistance_Ohm_km) * segment_km,
        mutual_resistance_Ohm=ee_nonnegative_parameter(mutual_resistance, :mutual_resistance_Ohm_km) * segment_km,
        leakage_conductance_S=ee_nonnegative_parameter(parasitic_parallel_conductance_S,
        :parasitic_parallel_conductance_S) / segments)
    line_ground_F = ee_positive_parameter(line_ground, :line_ground_capacitance_uF_km) * 1e-6 * segment_km
    line_line_F = ee_nonnegative_parameter(line_line, :line_line_capacitance_uF_km) * 1e-6 * segment_km
    capacitor_resistance = ee_positive_parameter(parasitic_series_resistance_Ohm, :parasitic_series_resistance_Ohm) /
        segments
    return TransmissionLineThreePhase(segments, series, line_ground_F, line_line_F, capacitor_resistance)
end

composite_port_domains(::TransmissionLineThreePhase) = ntuple(_ -> Electrical, 8)

# 마디 n (0 = 끝 1, N = 끝 2)의 상 k 마디 이름 또는 바깥 포트.
function transmission_line_node(composite::TransmissionLineThreePhase, node, phase)
    if node == 0
        return phase
    elseif node == composite.segments
        return phase + 3
    end
    return "node_$(node)_$(phase)"
end

function composite_parts(composite::TransmissionLineThreePhase)
    parts = Tuple{String, Component, Tuple}[]
    for segment in 1:composite.segments
        left = ntuple(phase -> transmission_line_node(composite, segment - 1, phase), 3)
        right = ntuple(phase -> transmission_line_node(composite, segment, phase), 3)
        push!(parts, ("series_$segment", composite.series, (left..., right...)))
    end
    phase_pairs = ((1, 2), (2, 3), (3, 1))
    for node in 0:composite.segments
        # 끝 마디는 반 구간, 가운데 마디는 두 반 구간의 용량이다.
        share = node == 0 || node == composite.segments ? 0.5 : 1.0
        ground = node == composite.segments ? 8 : 7
        for phase in 1:3
            capacitor = Capacitor(; capacitance_F=share * composite.line_ground_F,
                series_resistance_Ohm=composite.capacitor_resistance_Ohm)
            push!(parts, ("ground_capacitor_$(node)_$phase", capacitor,
                (transmission_line_node(composite, node, phase), ground)))
        end
        if composite.line_line_F > 0
            for pair in phase_pairs
                capacitor = Capacitor(; capacitance_F=share * composite.line_line_F,
                    series_resistance_Ohm=composite.capacitor_resistance_Ohm)
                push!(parts, ("line_capacitor_$(node)_$(pair[1])$(pair[2])", capacitor,
                    (transmission_line_node(composite, node, pair[1]), transmission_line_node(composite, node, pair[2]))))
            end
        end
    end
    return parts
end
