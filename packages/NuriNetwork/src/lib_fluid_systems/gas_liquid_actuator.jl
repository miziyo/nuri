# 502h 기체와 등온 액체를 피스톤 하나로 연결한다. 두 쪽의 환경 압력은 독립적이다.
"""
    DoubleActingActuatorGIL(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, stroke_m=0.1, ...)

포트는 (A 등온 액체, B 기체, R, C, H 기체 쪽 열 포트)이고 출력은 상대 변위 x [m]다.
기체 체적은 V_B = V₀B + S_B(L − ε x) [m³]이며 ε는 기계 방향 부호다.
피스톤 구동력은 ε[S_A(p_A − p_env,A) − S_B(p_B − p_env,B)] [N]이다.
기본 :independent는 두 환경 압력을 따로 쓴다. environment_model=:simscape_r2026a는
R2026a 대조 회로처럼 양쪽 모두 지정한 경우 A의 지정값을 공유하고 나머지는 대기압을 쓴다.
"""
struct DoubleActingActuatorGIL <: FluidAssembly
    liquid::TranslationalMechanicalConverterIL
    gas::TranslationalMechanicalConverterG
    stop::TranslationalHardStop
end

function DoubleActingActuatorGIL(; piston_area_a_m2=0.01, piston_area_b_m2=0.01, gas_port_area_m2=1e-3,
        stroke_m=0.1, orientation=:positive, initial_position_m=0, dynamic_compressibility=true,
        dead_volume_a_m3=1e-5, dead_volume_b_m3=1e-5, initial_pressure_a_Pa=101325,
        nominal_pressure_a_Pa=101325, initial_pressure_b_Pa=101325, initial_temperature_b_K=293.15,
        environment_spec_a=:atmospheric, environment_spec_b=:atmospheric,
        environment_pressure_a_Pa=101325, environment_pressure_b_Pa=101325,
        environment_model=:independent, stop...)
    bounds = actuator_travel_bounds(orientation, stroke_m, initial_position_m)
    other = bounds.direction === :positive ? :negative : :positive
    model = liquid_choice(environment_model, :environment_model, (:independent, :simscape_r2026a))
    spec_a, pressure_a = converter_environment_spec(environment_spec_a, environment_pressure_a_Pa)
    spec_b, pressure_b = converter_environment_spec(environment_spec_b, environment_pressure_b_Pa)
    if model === :simscape_r2026a
        # R2026a에서 양쪽을 지정해도 B의 값만 바꾸면 힘이 변하지 않았다.
        # 한쪽만 대기압으로 바꿨을 때도 두 면적 모두 대기압을 기준으로 삼았다.
        if spec_a === :specified && spec_b === :specified
            pressure_b = pressure_a
        else
            spec_a = :atmospheric
            spec_b = :atmospheric
        end
    end
    liquid = TranslationalMechanicalConverterIL(; interface_area_m2=piston_area_a_m2, orientation,
        dead_volume_m3=dead_volume_a_m3, initial_displacement_m=bounds.start, dynamic_compressibility,
        initial_pressure_Pa=initial_pressure_a_Pa, nominal_pressure_Pa=nominal_pressure_a_Pa,
        environment_spec=spec_a, environment_pressure_Pa=pressure_a)
    gas = TranslationalMechanicalConverterG(; interface_area_m2=piston_area_b_m2, area_A_m2=gas_port_area_m2,
        dead_volume_m3=dead_volume_b_m3, orientation=other, initial_displacement_m=bounds.start - bounds.endpoint,
        initial_pressure_Pa=initial_pressure_b_Pa, initial_temperature_K=initial_temperature_b_K,
        environment_spec=spec_b, environment_pressure_Pa=pressure_b)
    return DoubleActingActuatorGIL(liquid, gas, linear_actuator_stop(bounds; stop...))
end

composite_port_domains(::DoubleActingActuatorGIL) =
    (IsothermalLiquid, GAS_PORT..., MechanicalTranslational, MechanicalTranslational, Thermal)
port_node_suffixes(::DoubleActingActuatorGIL) = ("", GAS_PORT_SUFFIXES..., "", "", "")

function composite_parts(component::DoubleActingActuatorGIL)
    sensor = ActuatorTravel{MechanicalTranslational}(component.stop.initial_position)
    return Tuple{String,Component,Tuple}[
        ("liquid", component.liquid, (1, 4, 5)),
        ("gas", component.gas, (2, 3, 4, 5, 6)),
        ("stop", component.stop, (4, 5)),
        ("position", sensor, (4, 5)),
    ]
end

register_network_component!("double_acting_actuator_g_il", DoubleActingActuatorGIL,
    (mech_orientation=:orientation, stroke=:stroke_m, x0=:initial_position_m, hardstop_model=:stop_model,
        stiff_coeff=:stiffness_N_m, damping_coeff=:damping_N_s_m, transition=:transition_m, coeff_rest=:restitution,
        v_tol=:velocity_tolerance_m_s, f_tol=:force_tolerance_N, piston_area_A=:piston_area_a_m2,
        dead_volume_A=:dead_volume_a_m3, dynamic_compressibility=:dynamic_compressibility,
        p0_A=:initial_pressure_a_Pa, p_nominal_A=:nominal_pressure_a_Pa, environment_spec_A=:environment_spec_a,
        environment_p_A=:environment_pressure_a_Pa, piston_area_B=:piston_area_b_m2, area_B=:gas_port_area_m2,
        dead_volume_B=:dead_volume_b_m3, p0_B=:initial_pressure_b_Pa, T0_B=:initial_temperature_b_K,
        environment_spec_B=:environment_spec_b, environment_p_B=:environment_pressure_b_Pa, environment_model=:environment_model);
    symbol_keywords=(:orientation, :stop_model, :environment_model, :environment_spec_a, :environment_spec_b))
