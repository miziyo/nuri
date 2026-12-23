# 작업 310v: Load Flow Source.
#
# 식 출처는 MathWorks 문서 (loadflowsource)다. 문서는 시간 영역 식을 쓰지 않고 "Y 결선 3상 전압원, 임피던스 None이면
# 크기를 지키는 이상 원천"이라고 쓴다. Swing, PV, PQ 모선은 Simscape 초기화 풀이기가 내부 원천의 크기·위상을 찾는다.
# Nuri에는 그 초기화 (load-flow)가 없어서 이 작업은 위상을 정할 필요가 없는 두 방식만 만든다.

"""
    LoadFlowSource(; source_type=:swing, line_voltage_rms_V=√3·100/√2, frequency_Hz=60, terminal_voltage_pu=1,
                   source_voltage_pu=1, source_phase_deg=0, impedance=:none, short_circuit_power_VA=1e6, xr_ratio=15,
                   resistance_Ohm=0.01, inductance_H=3.97e-4, parasitic_conductance_S=0)

Load Flow Source다. 포트 (a, b, c, n). 상 k (n 기준) 원천 전압은

    v_k = √2 (u V_rated/√3) sin(2π f t + φ + θ_k),   θ_a = 0, θ_b = −2π/3, θ_c = 2π/3

이다. `source_type=:swing`은 u = terminal_voltage_pu, φ = 0 (기준 모선)이고 임피던스가 없어야 한다 (임피던스가 있으면
단자 전압을 지키는 내부 원천을 초기화 풀이로 찾아야 한다). `:series_impedance`는 u = source_voltage_pu,
φ = source_phase_deg이고 원천 뒤 직렬 R, L과 병렬 누설 G는 Voltage Source (Three-Phase)와 같다
(`three_phase_source_impedance`, 정격 선간 전압 기준). `:pv`, `:pq`는 load-flow 초기화가 필요해서 아직 없다.
"""
function LoadFlowSource(; source_type=:swing, line_voltage_rms_V=sqrt(3) * 100 / sqrt(2), frequency_Hz=60,
                        terminal_voltage_pu=1, source_voltage_pu=1, source_phase_deg=0, impedance=:none,
                        short_circuit_power_VA=1e6, xr_ratio=15, resistance_Ohm=0.01, inductance_H=3.97e-4,
                        parasitic_conductance_S=0)
    rated_V = positive_electrical_parameter(line_voltage_rms_V, :line_voltage_rms_V)
    if source_type === :swing
        if impedance !== :none
            throw(ArgumentError("swing bus source needs impedance = :none (no load-flow initialization)"))
        end
        magnitude_pu = ee_nonnegative_parameter(terminal_voltage_pu, :terminal_voltage_pu)
        phase_rad = 0.0
    elseif source_type === :series_impedance
        magnitude_pu = ee_nonnegative_parameter(source_voltage_pu, :source_voltage_pu)
        phase_rad = deg2rad(finite_electrical_parameter(source_phase_deg, :source_phase_deg))
    elseif source_type === :pv || source_type === :pq
        throw(ArgumentError("PV and PQ bus sources need load-flow initialization, which is not implemented"))
    else
        throw(ArgumentError("source_type must be :swing or :series_impedance"))
    end
    frequency_Hz = positive_electrical_parameter(frequency_Hz, :frequency_Hz)
    peak_V = sqrt(2) * magnitude_pu * rated_V / sqrt(3)
    waveforms = Waveform[]
    for phase in 1:3
        push!(waveforms, SineWaveform(; amplitude=peak_V, frequency_Hz=frequency_Hz,
            phase_rad=phase_rad + ee_phase_offset_rad(phase)))
    end
    resistance, inductance = three_phase_source_impedance(impedance, rated_V, frequency_Hz, short_circuit_power_VA,
        xr_ratio, resistance_Ohm, inductance_H)
    return ThreePhaseVoltageSource(waveforms, resistance, inductance,
        ee_nonnegative_parameter(parasitic_conductance_S, :parasitic_conductance_S))
end
