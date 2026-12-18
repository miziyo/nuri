# 작업 305a 연산 증폭기, Multiplier, Comparator를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("finite_gain_op_amp", FiniteGainOpAmp,
    (; A=:gain, Rin=:input_resistance_Ohm, Rout=:output_resistance_Ohm, Vmin=:minimum_output_V,
        Vmax=:maximum_output_V))
register_network_component!("band_limited_op_amp", BandLimitedOpAmp,
    (; A=:gain, Rin=:input_resistance_Ohm, Rout=:output_resistance_Ohm, Vmin=:minimum_output_V,
        Vmax=:maximum_output_V, Vdot=:slew_rate_V_s, f=:bandwidth_Hz, V0=:initial_output_V))
register_network_component!("multiplier_electrical", EEMultiplier,
    (; K=:scaling_V, A=:gain, Rin=:input_resistance_Ohm, Vdiff_max=:differential_range_V,
        Rout=:output_resistance_Ohm, Vmin=:minimum_output_V, Vmax=:maximum_output_V, Vdot=:slew_rate_V_s,
        f=:bandwidth_Hz, V0=:initial_output_V))
register_network_component!("comparator_electrical", EEComparator,
    (; Vth=:threshold_V, VOL=:low_output_V, VOH=:high_output_V, Rout=:output_resistance_Ohm))
