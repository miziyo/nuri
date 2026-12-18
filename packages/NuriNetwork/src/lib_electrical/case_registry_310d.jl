# 작업 310d 스테핑 전동기를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("stepper_motor", StepperMotor,
    (; R=:resistance_Ohm, L=:inductance_H, Km=:torque_constant_N_m_A, Td=:detent_torque_N_m,
        Rm=:magnetizing_resistance_Ohm, step_angle=:step_angle_deg, J=:inertia_kg_m2, B=:damping_N_m_s_rad,
        w0=:initial_speed_rad_s, theta0=:initial_angle_rad))
register_network_component!("unipolar_stepper_motor", UnipolarStepperMotor,
    (; R=:resistance_Ohm, L=:inductance_H, Km=:torque_constant_N_m_A, Td=:detent_torque_N_m,
        Rm=:magnetizing_resistance_Ohm, step_angle=:step_angle_deg, k=:coupling, J=:inertia_kg_m2,
        B=:damping_N_m_s_rad, w0=:initial_speed_rad_s, theta0=:initial_angle_rad))
