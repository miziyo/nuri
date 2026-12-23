# 작업 311r: Earthing Transformer (지그재그 접지 변압기). 자기 회로 합성 부품이다.
#
# 식 출처: MathWorks 문서 (earthingtransformer)의 자기 회로 식 (R_L = 2n²/L_l, R = 9n²/L_m, L_eddy = 9n²/R_m)과
# PC Simscape 단자 어드미턴스 측정 (반권선 배치, pu 기준 V²/S). 측정 행렬과 2e-13로 맞음.

"""
    EarthingTransformer(; rated_power_VA=100e6, rated_voltage_V=24e3, rated_frequency_Hz=60, units=:pu,
        zero_sequence_resistance_pu=0.01, zero_sequence_reactance_pu=0.3, magnetizing_resistance_pu=500,
        magnetizing_reactance_pu=500, zero_sequence_resistance_Ohm=0.0576, zero_sequence_inductance_H=1.728,
        magnetizing_resistance_Ohm=2880, magnetizing_inductance_H=2880)

Simscape Earthing Transformer (지그재그 접지 변압기)다. 포트는 (a, b, c, n)이다. `units`는 `:pu` 또는 `:si`다.
pu 기준은 Z_b = V²/S (V는 선간 전압)이다. 반권선 권수 n = V/√3 (단자 식에서는 약분됨).

상 k 경로: 단자 → R_w → 다리 k 반권선 (+) → 다리 k+1 반권선 (−) → 중성점 n.
다리 k (아래 요크 기준 → 위 마디 t_k): 상 k−1의 (−) 반권선, 상 k의 (+) 반권선이 사슬로 있고 반권선마다 누설
R_L = 2n²/L_l이 병렬이다. 위 마디 사이는 Δ로 R = 9n²/L_m과 맴돌이 고리 (G = 9n²/R_m)가 직렬로 잇는다.
영상 전류는 다리 mmf가 0이라 Z₀ = R_w + jωL_l, 정상분은 Z₁ = R_w + jωL_l + (R_m ∥ jωL_m)이다.
"""
struct EarthingTransformer <: CompositeComponent
    rated_power_VA::Float64
    rated_voltage_V::Float64
    rated_frequency_Hz::Float64
    winding_resistance_Ohm::Float64
    leakage_inductance_H::Float64
    magnetizing_resistance_Ohm::Float64
    magnetizing_inductance_H::Float64
end

function EarthingTransformer(; rated_power_VA=100e6, rated_voltage_V=24e3, rated_frequency_Hz=60, units=:pu,
        zero_sequence_resistance_pu=0.01, zero_sequence_reactance_pu=0.3, magnetizing_resistance_pu=500,
        magnetizing_reactance_pu=500, zero_sequence_resistance_Ohm=0.0576, zero_sequence_inductance_H=1.728,
        magnetizing_resistance_Ohm=2880, magnetizing_inductance_H=2880)
    power_VA = ee_positive_parameter(rated_power_VA, :rated_power_VA)
    voltage_V = ee_positive_parameter(rated_voltage_V, :rated_voltage_V)
    frequency_Hz = ee_positive_parameter(rated_frequency_Hz, :rated_frequency_Hz)
    if units === :pu
        base_Ohm = voltage_V^2 / power_VA
        omega = 2pi * frequency_Hz
        return EarthingTransformer(power_VA, voltage_V, frequency_Hz,
            ee_positive_parameter(zero_sequence_resistance_pu, :zero_sequence_resistance_pu) * base_Ohm,
            ee_positive_parameter(zero_sequence_reactance_pu, :zero_sequence_reactance_pu) * base_Ohm / omega,
            ee_positive_parameter(magnetizing_resistance_pu, :magnetizing_resistance_pu) * base_Ohm,
            ee_positive_parameter(magnetizing_reactance_pu, :magnetizing_reactance_pu) * base_Ohm / omega)
    elseif units === :si
        return EarthingTransformer(power_VA, voltage_V, frequency_Hz,
            ee_positive_parameter(zero_sequence_resistance_Ohm, :zero_sequence_resistance_Ohm),
            ee_positive_parameter(zero_sequence_inductance_H, :zero_sequence_inductance_H),
            ee_positive_parameter(magnetizing_resistance_Ohm, :magnetizing_resistance_Ohm),
            ee_positive_parameter(magnetizing_inductance_H, :magnetizing_inductance_H))
    end
    throw(ArgumentError("units must be :pu or :si"))
end

composite_port_domains(::EarthingTransformer) = ntuple(_ -> Electrical, 4)

function composite_parts(transformer::EarthingTransformer)
    parts = Tuple{String, Component, Tuple}[]
    turns = transformer.rated_voltage_V / sqrt(3)
    leakage_reluctance = 2turns^2 / transformer.leakage_inductance_H
    magnetizing_reluctance = 9turns^2 / transformer.magnetizing_inductance_H
    conductance_S = 9turns^2 / transformer.magnetizing_resistance_Ohm
    phases = ("a", "b", "c")
    for (k, phase) in enumerate(phases)
        next = phases[mod1(k + 1, 3)]
        push!(parts, ("resistor_$phase", Resistor(; resistance_Ohm=transformer.winding_resistance_Ohm), (k, "w$phase")))
        # (+) 반권선은 다리 k의 위쪽 (t_k → x_k), (−) 반권선은 다리 k+1의 아래쪽 (x_{k+1} → core), 전류는 중성점 → h.
        push!(parts, ("winding_positive_$phase", ElectromagneticConverter(; turns=turns),
            ("w$phase", "h$phase", "t$phase", "x$phase")))
        push!(parts, ("winding_negative_$phase", ElectromagneticConverter(; turns=turns),
            (4, "h$phase", "x$next", "core")))
        push!(parts, ("leakage_upper_$phase", FundamentalReluctance(; reluctance_1_H=leakage_reluctance),
            ("x$phase", "t$phase")))
        push!(parts, ("leakage_lower_$phase", FundamentalReluctance(; reluctance_1_H=leakage_reluctance),
            ("core", "x$phase")))
        push!(parts, ("magnetizing_$phase", FundamentalReluctance(; reluctance_1_H=magnetizing_reluctance),
            ("t$phase", "d$phase")))
        push!(parts, ("eddy_$phase", EddyCurrent(; conductance_S=conductance_S, series_reluctance_1_H=0,
            parallel_permeance_H=0), ("d$phase", "t$next")))
    end
    push!(parts, ("core_reference", EECoreReference(), ("core",)))
    return parts
end
