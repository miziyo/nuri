# PC에서 측정한 단자 순서는 benchmarks/matlab/simscape_lib_fluid_systems_receiver_accumulator_2p.m을 따른다.
const RECEIVER_LIBRARY = "SimscapeFluids_lib/Two-Phase Fluid/Tanks & Accumulators/Receiver Accumulator (2P)"

function receiver_ports(block, shape)
    # Nuri는 AV, AL, BV, BL, H 순으로 보존 포트를 받는다. L은 액체 부피 분율이다.
    layout = Dict{String, Tuple{Symbol, Any}}("L1" => (:node, 1), "L2" => (:node, 2),
        "L3" => (:node, 5), "R1" => (:node, 3), "R2" => (:node, 4), "R3" => (:output, 1:1))
    names = first.(block.ports)
    if length(shape.ports) != 5 || length(shape.outputs) != 1 || !allunique(names) || Set(names) != keys(layout)
        throw(UnsupportedBlock(block.path, "포트 수가 다름: 2상 수액기의 유체, 열 또는 액위 포트"))
    end
    return [layout[name] for name in names]
end

function receiver_initial_energy!(params, netlist, block)
    saturated = circuit_value(netlist, block, "saturated_init").value
    if !isa(saturated, Bool)
        throw(UnsupportedBlock(block.path, "매개변수 saturated_init이 논리값이 아님"))
    end
    params["saturated_init"] = saturated
    if saturated
        return
    end
    # 포화 상태가 아니면 선택된 두 상의 초기 상태만 읽는다.
    choice = circuit_value(netlist, block, "energy_spec").value
    if choice == "SubcoolingSuperheating"
        params["energy_spec"] = "subcooling_superheating"
        params["initial_subcooling_K"] = circuit_number(netlist, block, "delta_T_sub_init")
        params["initial_superheating_K"] = circuit_number(netlist, block, "delta_T_sup_init")
    elseif choice == "Temperature"
        params["energy_spec"] = "temperature"
        params["initial_liquid_temperature_K"] = circuit_number(netlist, block, "T_liq_init")
        params["initial_vapor_temperature_K"] = circuit_number(netlist, block, "T_vap_init")
    elseif choice == "Enthalpy"
        params["energy_spec"] = "enthalpy"
        params["initial_liquid_enthalpy_J_kg"] = circuit_number(netlist, block, "h_liq_init")
        params["initial_vapor_enthalpy_J_kg"] = circuit_number(netlist, block, "h_vap_init")
    elseif choice == "InternalEnergy"
        params["energy_spec"] = "internal_energy"
        params["initial_liquid_energy_J_kg"] = circuit_number(netlist, block, "u_liq_init")
        params["initial_vapor_energy_J_kg"] = circuit_number(netlist, block, "u_vap_init")
    else
        throw(UnsupportedBlock(block.path, "매개변수 energy_spec을 해석할 수 없음"))
    end
end

function receiver_parameters(netlist, block, warnings)
    params = Dict{String, Any}("type" => "receiver_accumulator_2p")
    params["volume_m3"] = circuit_number(netlist, block, "volume")
    params["tank_area_m2"] = circuit_number(netlist, block, "tank_area")
    params["port_areas_m2"] = [circuit_number(netlist, block, key)
        for key in ("area_AV", "area_AL", "area_BV", "area_BL")]
    params["smoothing_fraction"] = circuit_number(netlist, block, "V_frac_smooth")
    params["vapor_heat_coefficient"] = circuit_number(netlist, block, "hc_vap")
    params["liquid_heat_coefficient"] = circuit_number(netlist, block, "hc_liq")
    params["phase_change_time_s"] = circuit_number(netlist, block, "tau_vap_cond")
    params["initial_pressure_Pa"] = circuit_number(netlist, block, "p_init")
    fraction = circuit_value(netlist, block, "fraction_spec").value
    if fraction == "Mass"
        params["fraction_spec"] = "mass"
        params["initial_liquid_fraction"] = circuit_number(netlist, block, "M_frac_liq_init")
    elseif fraction == "Volume"
        params["fraction_spec"] = "volume"
        params["initial_liquid_fraction"] = circuit_number(netlist, block, "V_frac_liq_init")
    else
        throw(UnsupportedBlock(block.path, "매개변수 fraction_spec을 해석할 수 없음"))
    end
    receiver_initial_energy!(params, netlist, block)
    for key in ("V_frac_liq_error", "p_crit_error")
        if haskey(block.parameters, key) && circuit_value(netlist, block, key).value != "none"
            push!(warnings, "$(block.path): 수액기의 $key 진단 설정은 따로 옮기지 않음")
        end
    end
    return params
end
