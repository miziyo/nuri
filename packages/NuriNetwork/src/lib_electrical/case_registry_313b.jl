# 작업 313b: Rotating Air Gap, Magnetic Rotor 케이스 파일 등록.
const EE_AIR_GAP_CASE_KEYS = (; rotor_pole_pairs=:rotor_pole_pairs, stator_teeth=:stator_teeth,
    remanent_flux_density_T=:remanent_flux_density_T, magnet_thickness_m=:magnet_thickness_m,
    relative_permeability=:relative_permeability, air_gap_m=:air_gap_m, rotor_radius_m=:rotor_radius_m,
    stack_length_m=:stack_length_m, initial_angle_rad=:initial_angle_rad, instrumented=:instrumented)
register_network_component!("rotating_air_gap", RotatingAirGap, (; EE_AIR_GAP_CASE_KEYS..., tooth_number=:tooth_number))
register_network_component!("magnetic_rotor", MagneticRotor, EE_AIR_GAP_CASE_KEYS)
