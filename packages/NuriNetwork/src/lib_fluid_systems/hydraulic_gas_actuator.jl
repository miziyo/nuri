# 502r 유압 변환기와 가스 챔버를 반대 방향으로 결합한다.
"""
    DoubleActingActuatorHG(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, stroke_m=0.1, ...)

포트는 (A 유압, B 기체, R, C, H 기체 쪽 열 포트)다. 초기 거리는 A 쪽에서 재는 양의 길이다.
구동력은 ε[S_A p_A − S_B(p_B − p_env)] [N]이다. A는 게이지 압력이고 B는 절대 압력이다.
위치 [m]의 표시 기준은 :from_a 또는 :from_zero다. 두 경우의 초기 체적과 힘은 같다.
"""
struct DoubleActingActuatorHG <: FluidAssembly
    liquid::TranslationalHydroMechanicalConverter
    gas::TranslationalMechanicalConverterG
    stop::TranslationalHardStop
    measurement::Symbol
end

function DoubleActingActuatorHG(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, gas_port_area_m2=1e-3,
        stroke_m=0.1, orientation=:positive, initial_distance_m=0, piston_measurement=:from_a,
        compressibility=false, dead_volume_a_m3=1e-4, dead_volume_b_m3=1e-4, specific_heat_ratio=1.4,
        initial_pressure_a_Pa=0, initial_pressure_b_Pa=101325, initial_temperature_b_K=293.15,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, stiffness_N_m=1e6, stop...)
    stiffness_N_m = positive_liquid_parameter(stiffness_N_m, :stiffness_N_m)
    distance = nonnegative_valve_parameter(initial_distance_m, :initial_distance_m)
    bounds = actuator_travel_bounds(orientation, stroke_m, cushion_direction(orientation) * distance)
    other = bounds.direction === :positive ? :negative : :positive
    measurement = liquid_choice(piston_measurement, :piston_measurement, (:from_a, :from_zero))
    liquid = TranslationalHydroMechanicalConverter(; piston_area_m2=piston_area_a_m2, orientation,
        initial_position_m=distance, compressibility, dead_volume_m3=dead_volume_a_m3,
        initial_pressure_Pa=initial_pressure_a_Pa, specific_heat_ratio)
    gas = TranslationalMechanicalConverterG(; interface_area_m2=piston_area_b_m2, area_A_m2=gas_port_area_m2,
        dead_volume_m3=dead_volume_b_m3, orientation=other, initial_displacement_m=bounds.start - bounds.endpoint,
        initial_pressure_Pa=initial_pressure_b_Pa, initial_temperature_K=initial_temperature_b_K,
        environment_spec, environment_pressure_Pa)
    return DoubleActingActuatorHG(liquid, gas, linear_actuator_stop(bounds; stiffness_N_m, stop...), measurement)
end

composite_port_domains(::DoubleActingActuatorHG) =
    (Hydraulic, GAS_PORT..., MechanicalTranslational, MechanicalTranslational, Thermal)
port_node_suffixes(::DoubleActingActuatorHG) = ("", GAS_PORT_SUFFIXES..., "", "", "")

function composite_parts(component::DoubleActingActuatorHG)
    initial = component.measurement === :from_a ? component.stop.initial_position : 0.0
    sensor = ActuatorTravel{MechanicalTranslational}(initial)
    return Tuple{String,Component,Tuple}[
        ("liquid", component.liquid, (1, 4, 5)),
        ("gas", component.gas, (2, 3, 4, 5, 6)),
        ("stop", component.stop, (4, 5)),
        ("position", sensor, (4, 5)),
    ]
end

register_network_component!("double_acting_actuator_h_g", DoubleActingActuatorHG,
    (mech_orientation=:orientation, stroke=:stroke_m, x0=:initial_distance_m, hardstop_model=:stop_model,
        stiff_coeff=:stiffness_N_m, damping_coeff=:damping_N_s_m, transition=:transition_m, coeff_rest=:restitution,
        v_tol=:velocity_tolerance_m_s, f_tol=:force_tolerance_N, piston_area_A=:piston_area_a_m2,
        dead_volume_A=:dead_volume_a_m3, compressibility=:compressibility, k_sh=:specific_heat_ratio,
        p0_A=:initial_pressure_a_Pa, piston_measurement=:piston_measurement, piston_area_B=:piston_area_b_m2,
        area_B=:gas_port_area_m2, dead_volume_B=:dead_volume_b_m3, p0_B=:initial_pressure_b_Pa,
        T0_B=:initial_temperature_b_K, environment_spec=:environment_spec, p_environment=:environment_pressure_Pa);
    symbol_keywords=(:orientation, :stop_model, :piston_measurement, :environment_spec))
