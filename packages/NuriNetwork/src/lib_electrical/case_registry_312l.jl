# 작업 312l 블록의 케이스 파일 등록.

register_network_component!("dc_cable", DCCable,
    (; length_km=:length_km, earth_resistivity_Ohm_m=:earth_resistivity_Ohm_m,
        core_resistivity_Ohm_m=:core_resistivity_Ohm_m, core_permeability=:core_permeability,
        insulation_permeability=:insulation_permeability, insulation_permittivity=:insulation_permittivity,
        sheath_resistivity_Ohm_m=:sheath_resistivity_Ohm_m, sheath_permeability=:sheath_permeability,
        inner_jacket_permeability=:inner_jacket_permeability, inner_jacket_permittivity=:inner_jacket_permittivity,
        armor_resistivity_Ohm_m=:armor_resistivity_Ohm_m, armor_permeability=:armor_permeability,
        serving_permeability=:serving_permeability, serving_permittivity=:serving_permittivity,
        core_thickness_m=:core_thickness_m, insulation_thickness_m=:insulation_thickness_m,
        sheath_thickness_m=:sheath_thickness_m, inner_jacket_thickness_m=:inner_jacket_thickness_m,
        armor_thickness_m=:armor_thickness_m, serving_thickness_m=:serving_thickness_m, segments=:segments,
        shell_thickness_m=:shell_thickness_m, shell_growth=:shell_growth, earth_shells=:earth_shells,
        earth_radius_m=:earth_radius_m, parasitic_series_resistance_Ohm=:parasitic_series_resistance_Ohm))
