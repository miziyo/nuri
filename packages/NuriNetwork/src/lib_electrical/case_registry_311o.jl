# 작업 311o Battery Single Particle을 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_SINGLE_PARTICLE_KEYS = (:anode_thickness_m, :separator_thickness_m, :cathode_thickness_m,
    :anode_electrolyte_cells, :separator_electrolyte_cells, :cathode_electrolyte_cells, :electrode_area_m2,
    :anode_particle_radius_m, :cathode_particle_radius_m, :anode_shells, :cathode_shells, :anode_volume_fraction,
    :cathode_volume_fraction, :anode_max_concentration_mol_m3, :cathode_max_concentration_mol_m3,
    :anode_max_stoichiometry, :cathode_max_stoichiometry, :anode_min_stoichiometry, :cathode_min_stoichiometry,
    :anode_diffusivity_m2_s, :cathode_diffusivity_m2_s, :anode_conductivity_S_m, :cathode_conductivity_S_m,
    :current_collector_resistance_Ohm, :anode_rate_constant, :cathode_rate_constant,
    :anode_electrolyte_volume_fraction, :separator_electrolyte_volume_fraction, :cathode_electrolyte_volume_fraction,
    :bruggeman_exponent, :electrolyte_conductivity_S_m, :electrolyte_diffusivity_m2_s, :transference_number,
    :anode_diffusivity_activation_J_mol, :cathode_diffusivity_activation_J_mol, :anode_conductivity_activation_J_mol,
    :cathode_conductivity_activation_J_mol, :anode_rate_activation_J_mol, :cathode_rate_activation_J_mol,
    :electrolyte_diffusivity_activation_J_mol, :electrolyte_conductivity_activation_J_mol, :thermal_mass_J_K,
    :reference_temperature_K, :initial_temperature_K, :initial_soc, :initial_electrolyte_concentration_mol_m3,
    :ocv_axis, :anode_ocv_points, :anode_ocv_V, :cathode_ocv_points, :cathode_ocv_V, :sei, :sei_molar_volume_m3_mol,
    :sei_valence, :sei_diffusivity_m2_s, :sei_conductivity_S_m, :sei_diffusivity_activation_J_mol,
    :sei_conductivity_activation_J_mol, :initial_sei_thickness_m, :plating, :plating_exchange_current_A_m2,
    :plating_activation_J_mol, :plating_reversible_fraction)

register_network_component!("battery_single_particle", BatterySingleParticle,
    NamedTuple{EE_SINGLE_PARTICLE_KEYS}(EE_SINGLE_PARTICLE_KEYS); symbol_keywords=(:ocv_axis,))
