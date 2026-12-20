# 502j 기체와 열액체를 피스톤 하나로 연결한다. 두 쪽의 환경 압력은 독립적이다.
"""
    DoubleActingActuatorTLG(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, stroke_m=0.1, ...)

포트는 (A 열액체, B 기체, R, C, HA 액체 쪽 열 포트, HB 기체 쪽 열 포트)이고 출력은 상대 변위 x [m]다.
기체 체적은 V_B = V₀B + S_B(L − ε x) [m³]이며 ε는 기계 방향 부호다.
피스톤 구동력은 ε[S_A(p_A − p_env,A) − S_B(p_B − p_env,B)] [N]이다.
두 열 포트와 주변 압력은 독립이다. 액체 압축성을 끄면 공칭 밀도와 체적 변화율로 유량을 계산한다.
"""
struct DoubleActingActuatorTLG <: FluidAssembly
    liquid::Union{TranslationalMechanicalConverterTL,VolumeDrivenChamberTL}
    gas::TranslationalMechanicalConverterG
    stop::TranslationalHardStop
end

function DoubleActingActuatorTLG(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, gas_port_area_m2=1e-3,
        stroke_m=0.1, orientation=:positive, initial_position_m=0, dynamic_compressibility=true,
        dead_volume_a_m3=1e-4, dead_volume_b_m3=1e-4, initial_pressure_a_Pa=101325,
        initial_temperature_a_K=293.15, nominal_pressure_a_Pa=101325, nominal_temperature_a_K=293.15,
        initial_pressure_b_Pa=101325, initial_temperature_b_K=293.15,
        environment_spec_a=:atmospheric, environment_spec_b=:atmospheric,
        environment_pressure_a_Pa=101325, environment_pressure_b_Pa=101325,
        stiffness_N_m=1e6, stop...)
    bounds = actuator_travel_bounds(orientation, stroke_m, initial_position_m)
    other = bounds.direction === :positive ? :negative : :positive
    liquid = thermal_actuator_chamber(; interface_area_m2=piston_area_a_m2, orientation,
        dead_volume_m3=dead_volume_a_m3, initial_displacement_m=bounds.start, dynamic_compressibility,
        initial_pressure_Pa=initial_pressure_a_Pa, nominal_pressure_Pa=nominal_pressure_a_Pa,
        initial_temperature_K=initial_temperature_a_K, nominal_temperature_K=nominal_temperature_a_K,
        environment_spec=environment_spec_a, environment_pressure_Pa=environment_pressure_a_Pa)
    gas = TranslationalMechanicalConverterG(; interface_area_m2=piston_area_b_m2, area_A_m2=gas_port_area_m2,
        dead_volume_m3=dead_volume_b_m3, orientation=other, initial_displacement_m=bounds.start - bounds.endpoint,
        initial_pressure_Pa=initial_pressure_b_Pa, initial_temperature_K=initial_temperature_b_K,
        environment_spec=environment_spec_b, environment_pressure_Pa=environment_pressure_b_Pa)
    return DoubleActingActuatorTLG(liquid, gas, linear_actuator_stop(bounds; stiffness_N_m, stop...))
end

composite_port_domains(::DoubleActingActuatorTLG) =
    (TL_PORT..., GAS_PORT..., MechanicalTranslational, MechanicalTranslational, Thermal, Thermal)
port_node_suffixes(::DoubleActingActuatorTLG) = (TL_PORT_SUFFIXES..., GAS_PORT_SUFFIXES..., "", "", "", "")

function composite_parts(component::DoubleActingActuatorTLG)
    sensor = ActuatorTravel{MechanicalTranslational}(component.stop.initial_position)
    return Tuple{String,Component,Tuple}[
        ("liquid", component.liquid, (1, 2, 5, 6, 7)),
        ("gas", component.gas, (3, 4, 5, 6, 8)),
        ("stop", component.stop, (5, 6)),
        ("position", sensor, (5, 6)),
    ]
end

register_network_component!("double_acting_actuator_tl_g", DoubleActingActuatorTLG,
    (mech_orientation=:orientation, stroke=:stroke_m, x0=:initial_position_m, hardstop_model=:stop_model,
        stiff_coeff=:stiffness_N_m, damping_coeff=:damping_N_s_m, transition=:transition_m, coeff_rest=:restitution,
        v_tol=:velocity_tolerance_m_s, f_tol=:force_tolerance_N, piston_area_A=:piston_area_a_m2,
        dead_volume_A=:dead_volume_a_m3, compressibility=:dynamic_compressibility,
        T0_A=:initial_temperature_a_K, T_nominal_A=:nominal_temperature_a_K,
        p0_A=:initial_pressure_a_Pa, p_nominal_A=:nominal_pressure_a_Pa, environment_spec_A=:environment_spec_a,
        environment_p_A=:environment_pressure_a_Pa, piston_area_B=:piston_area_b_m2, area_B=:gas_port_area_m2,
        dead_volume_B=:dead_volume_b_m3, p0_B=:initial_pressure_b_Pa, T0_B=:initial_temperature_b_K,
        environment_spec_B=:environment_spec_b, environment_p_B=:environment_pressure_b_Pa);
    symbol_keywords=(:orientation, :stop_model, :environment_spec_a, :environment_spec_b))
