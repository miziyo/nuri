# 작업 310u Programmable Voltage Source (단상, 3상)를 케이스 파일 (CLI) 부품 type으로 등록한다. 케이스 키는
# 생성자 키워드 이름과 같다.

const EE_PROGRAMMABLE_SOURCE_KEYS =
    (:magnitude_mode, :magnitude_V, :magnitude_rate_V_s, :magnitude_step_V, :magnitude_modulation_V,
    :magnitude_modulation_Hz, :magnitude_start_s, :magnitude_stop_s, :frequency_mode, :frequency_Hz,
    :frequency_rate_Hz_s, :frequency_step_Hz, :frequency_modulation_Hz, :frequency_modulation_frequency_Hz,
    :frequency_start_s, :frequency_stop_s, :phase_mode, :phase_deg, :phase_rate_deg_s, :phase_step_deg,
    :phase_modulation_deg, :phase_modulation_Hz, :phase_start_s, :phase_stop_s, :dc_mode, :dc_V, :dc_rate_V_s,
    :dc_step_V, :dc_modulation_V, :dc_modulation_Hz, :dc_start_s, :dc_stop_s, :harmonics, :harmonic_orders,
    :harmonic_ratios, :harmonic_phases_deg, :harmonic_start_s, :harmonic_stop_s, :ramp_hold, :harmonics_follow_phase)
const EE_PROGRAMMABLE_THREE_PHASE_KEYS =
    (:magnitude_mode, :line_voltage_rms_V, :magnitude_rate_V_s, :magnitude_step_V, :magnitude_modulation_V,
    :magnitude_modulation_Hz, :magnitude_start_s, :magnitude_stop_s, :frequency_mode, :frequency_Hz,
    :frequency_rate_Hz_s, :frequency_step_Hz, :frequency_modulation_Hz, :frequency_modulation_frequency_Hz,
    :frequency_start_s, :frequency_stop_s, :phase_mode, :phase_deg, :phase_rate_deg_s, :phase_step_deg,
    :phase_modulation_deg, :phase_modulation_Hz, :phase_start_s, :phase_stop_s, :impedance,
    :short_circuit_power_VA, :xr_ratio, :resistance_Ohm, :inductance_H, :parasitic_conductance_S, :harmonics,
    :harmonic_orders, :harmonic_ratios, :harmonic_phases_deg, :harmonic_sequences, :harmonic_start_s,
    :harmonic_stop_s, :ramp_hold, :harmonics_follow_phase)

register_network_component!("programmable_voltage_source", ProgrammableVoltageSource,
    NamedTuple{EE_PROGRAMMABLE_SOURCE_KEYS}(EE_PROGRAMMABLE_SOURCE_KEYS);
    symbol_keywords=(:magnitude_mode, :frequency_mode, :phase_mode, :dc_mode))
register_network_component!("programmable_voltage_source_three_phase", ProgrammableVoltageSourceThreePhase,
    NamedTuple{EE_PROGRAMMABLE_THREE_PHASE_KEYS}(EE_PROGRAMMABLE_THREE_PHASE_KEYS);
    symbol_keywords=(:magnitude_mode, :frequency_mode, :phase_mode, :impedance))
