# 작업 310j Battery (Table-Based)를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("table_battery", TableBattery,
    (; SOC_vec=:soc_points, V0_vec=:open_circuit_voltages_V, R0_vec=:series_resistances_Ohm, AH=:capacity_Ah,
        directional=:directional, R0_charge_vec=:charge_resistances_Ohm, R0_discharge_vec=:discharge_resistances_Ohm,
        T_vec=:temperatures_K, T_sim=:temperature_K, R_rc=:rc_resistances_Ohm, tau_rc=:rc_time_constants_s,
        self_discharge=:self_discharge, R_leak=:self_discharge_resistance_Ohm, extrapolation=:extrapolation,
        expose_soc=:expose_soc, SOC0=:initial_soc, V_rc0=:initial_rc_voltages_V);
    symbol_keywords=(:extrapolation,))
