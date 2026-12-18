# 작업 303b 전기-열 변환기와 Strain Gauge를 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_THERMAL_BODY_KEYS = (tc=:time_constant_s, Kd=:dissipation_factor_W_K, T_init=:initial_temperature_K)

register_network_component!("thermistor", Thermistor,
    (; R0=:nominal_resistance_Ohm, B=:B_K, T0=:reference_temperature_K, EE_THERMAL_BODY_KEYS...))
register_network_component!("ptc_thermistor", PTCThermistor,
    (; parameterization=:parameterization, R0=:nominal_resistance_Ohm, alpha0=:alpha0_1_K,
        T0=:reference_temperature_K, R1=:R1_Ohm, alpha1=:alpha1_1_K, T1=:T1_K, A=:A_1_degC, B=:B_1_degC2,
        C=:C_1_degC4, EE_THERMAL_BODY_KEYS...);
    symbol_keywords=(:parameterization,))
register_network_component!("thermocouple", Thermocouple,
    (; coefficients=:coefficients_mV, exponential=:exponential_mV, T_ref=:reference_temperature_K,
        EE_THERMAL_BODY_KEYS...))
register_network_component!("peltier_device", PeltierDevice,
    (; alpha=:seebeck_V_K, R=:resistance_Ohm, K=:thermal_conductance_W_K))
register_network_component!("strain_gauge", StrainGauge, (; R=:resistance_Ohm, gauge_factor=:gauge_factor))
