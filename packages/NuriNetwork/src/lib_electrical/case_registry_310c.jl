# 작업 310c 3상 유도 기계를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("induction_machine_squirrel_cage", InductionMachineSquirrelCage,
    (; cage=:cage, zero_sequence=:zero_sequence, FRated=:frequency_Hz, nPolePairs=:pole_pairs,
        Rs=:stator_resistance_Ohm, Xls=:stator_leakage_reactance_Ohm, Rrd=:rotor_resistance_Ohm,
        Xlrd=:rotor_leakage_reactance_Ohm, Rrd2=:rotor_resistance_2_Ohm, Xlrd2=:rotor_leakage_reactance_2_Ohm,
        Xm=:magnetizing_reactance_Ohm, X0=:zero_reactance_Ohm);
    symbol_keywords=(:cage, :zero_sequence))
register_network_component!("induction_machine_wound_rotor", InductionMachineWoundRotor,
    (; zero_sequence=:zero_sequence, FRated=:frequency_Hz, nPolePairs=:pole_pairs, Rs=:stator_resistance_Ohm,
        Xls=:stator_leakage_reactance_Ohm, Rrd=:rotor_resistance_Ohm, Xlrd=:rotor_leakage_reactance_Ohm,
        Xm=:magnetizing_reactance_Ohm, X0=:zero_reactance_Ohm, angle0=:initial_angle_rad);
    symbol_keywords=(:zero_sequence,))
