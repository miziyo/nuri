# Simscape Fluids 열액체 회로에서 다른 이름과 단위를 쓰는 보존 포트와 초기 상태를 옮긴다.
function tl_field(netlist, block, key)
    if !haskey(block.parameters, key)
        throw(UnsupportedBlock(block.path, "$key 설정이 없음"))
    end
    return physical_value(netlist, block, block.parameters[key])
end

function tl_setting(netlist, block, key)
    field = tl_field(netlist, block, key)
    if !isa(field.value, Real) || isa(field.value, Bool) || !isfinite(field.value)
        throw(UnsupportedBlock(block.path, "$key 값을 유한한 수로 읽지 못함"))
    end
    return field
end

function tl_require(netlist, block, choices)
    for (key, wanted) in choices
        value = tl_field(netlist, block, key).value
        if isa(value, Bool) != isa(wanted, Bool) || !isequal(value, wanted)
            throw(UnsupportedBlock(block.path, "$key = $value 선택은 아직 옮기지 못함"))
        end
    end
    return nothing
end

function tl_parameters(netlist, block, type, names)
    params = Dict{String, Any}("type" => type)
    for (name, key) in pairs(names)
        params[String(name)] = tl_setting(netlist, block, key).value
    end
    return params
end

function accumulator_tl_parameters(netlist, block)
    params = tl_parameters(netlist, block, "gas_charged_accumulator_tl",
        (; capacity_m3="capacity", dead_volume_m3="dead_volume", precharge_gauge_Pa="p_precharge_gauge",
        specific_heat_ratio="k_sh", area_m2="area", stiffness_Pa_m3="stiff_coeff", damping_Pa_s_m6="damping_coeff"))
    # specify off도 라이브러리가 정한 초기 우선순위가 High이면 그 기본 목표값을 사용한다.
    volume = tl_field(netlist, block, "liquid_volume")
    pressure = tl_field(netlist, block, "p_I")
    temperature = tl_field(netlist, block, "T_I")
    mass = tl_field(netlist, block, "liquid_mass")
    if mass.priority != "None" || temperature.priority != "High"
        throw(UnsupportedBlock(block.path, "액체 질량 목표가 없고 초기 온도가 정해진 축압기만 지원함"))
    end
    if pressure.priority == "High" && volume.priority == "None"
        params["initial_pressure_Pa"] = tl_setting(netlist, block, "p_I").value
    elseif volume.priority == "High" && pressure.priority == "None"
        params["initial_liquid_volume_m3"] = tl_setting(netlist, block, "liquid_volume").value
    else
        throw(UnsupportedBlock(block.path, "축압기의 압력과 부피 중 하나만 초기 목표로 지정해야 함"))
    end
    params["initial_temperature_K"] = tl_setting(netlist, block, "T_I").value
    return params
end

function pump_tl_parameters(netlist, block)
    tl_require(netlist, block, (("loss_spec", 1), ("supplied_range_check", 0),
        ("pump_mode_check", "none"), ("pressure_check", "none")))
    return tl_parameters(netlist, block, "fixed_displacement_pump_tl",
        (; displacement_m3_rad="displacement", area_m2="area", nominal_speed_rad_s="omega_nominal",
        nominal_pressure_Pa="p_nominal", nominal_viscosity_Pa_s="mu_nominal",
        volumetric_efficiency="vol_eff_nominal", mechanical_efficiency="mech_eff_nominal",
        no_load_torque_N_m="no_load_torque", pressure_threshold_Pa="pressure_threshold",
        speed_threshold_rad_s="omega_threshold"))
end

function exchanger_tl_parameters(netlist, block)
    tl_require(netlist, block, (("hex_type", 1), ("wall_thermal_mass", false),
        ("pressure_loss_spec_1", 1), ("heat_transfer_spec_1", 1), ("dynamic_compressibility_1", 1)))
    return tl_parameters(netlist, block, "heat_exchanger_tl",
        (; area_1_m2="heat_transfer_area_1", area_2_m2="heat_transfer_area_2", fouling_1_m2K_W="fouling_factor_1",
        fouling_2_m2K_W="fouling_factor_2", wall_resistance_K_W="R_wall",
        minimum_coefficient_1_W_m2K="min_heat_coeff_1", minimum_coefficient_2_W_m2K="min_heat_coeff_2",
        side_1_volume_m3="liquid_volume_1", side_1_initial_pressure_Pa="p0_1", side_1_initial_temperature_K="T0_1",
        side_1_area_m2="min_flow_area_1", side_1_hydraulic_diameter_m="Dh_press_1",
        side_1_laminar_reynolds="Re_lam_1", side_1_turbulent_reynolds="Re_tur_1",
        side_1_loss_coefficient="pressure_loss_coeff_1", side_1_heat_coefficient_W_m2K="heat_coeff_1",
        side_1_heat_transfer_area_m2="heat_transfer_area_1"))
end


# 단면과 마찰, 벽 및 열전달 설정이 같은 단일 구간만 Foundation PipeTL과 식이 같다.
function pipe_tl_parameters(netlist, block)
    tl_require(netlist, block, (("num_segments", 1), ("dynamic_compressibility", 1), ("inertia", 0),
        ("cross_section_geometry", "Custom"), ("elevation_spec", "constant"), ("elevation_gain", 0),
        ("gravity_spec", "constant"), ("pressure_loss_spec", 1), ("local_pressure_loss_spec", "AggregateLength"),
        ("roughness_spec", "Custom"), ("wall_spec", 1), ("thermal_expansion", false), ("heat_transfer_spec", 1)))
    # 같은 회로에서도 주 배관과 각 분기관은 길이와 초기 상태가 서로 다르다.
    params = tl_parameters(netlist, block, "pipe_tl",
        (; length="pipe_length", area="area", Dh="Dh", length_add="length_add", roughness="roughness",
        Re_lam="Re_lam", Re_tur="Re_tur", shape_factor="shape_factor", Nu_lam="Nu_lam",
        p0="p0_vec", T0="T0_vec", mdot0="mdot0", p_nominal="p_nominal", T_nominal="T_nominal"))
    params["dynamic_compressibility"] = true
    params["inertia"] = false
    return params
end

const THERMAL_LIQUID_BLOCKS = Dict(
    "SimscapeFluids_lib/Thermal Liquid/Tanks & Accumulators/Gas-Charged Accumulator (TL)" => accumulator_tl_parameters,
    "SimscapeFluids_lib/Thermal Liquid/Pumps & Motors/Fixed-Displacement Pump (TL)" => pump_tl_parameters,
    "SimscapeFluids_lib/Thermal Liquid/Pipes & Fittings/Pipe (TL)" => pipe_tl_parameters,
    "SimscapeFluids_lib/Heat Exchangers/Thermal Liquid/Heat Exchanger (TL)" => exchanger_tl_parameters,
)
