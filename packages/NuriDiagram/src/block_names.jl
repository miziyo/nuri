# 포트와 신호의 이름. 손으로 적은 표가 먼저이고, 없으면 부품의 설명글, 그다음은 분야의 보통 이름을 쓴다.

# 설명글에 포트가 적혀 있지 않거나 읽기 어려운 부품의 포트 이름. 선택지에 따라 포트가 다르면 목록이 여럿이다.
# 목록보다 포트가 많고 남은 것이 모두 열 포트면 H를 붙인다.
const PORT_NAMES = Dict{String, Vector{String}}(
    "accelerometer" => ["R,+,−"],
    "aerodynamic_propeller" => ["R,A", "R,A,C"],
    "arc_circuit_breaker" => ["1,2"],
    "battery_passive_balancing_interface" => ["PB,NB"],
    "belt_pulley" => ["S,A,B,C"],
    "bldc" => ["a,b,c,R,C,n", "a,b,c,R,C", "a1,b1,c1,a2,b2,c2,R,C"],
    "busbar_dc" => ["1+,1−", "1+,1−,2+,2−", "1+,1−,2+,2−,3+,3−", "1+,1−,2+,2−,3+,3−,4+,4−"],
    "busbar_three_phase" => ["a1,b1,c1", "a1,b1,c1,a2,b2,c2", "a1,b1,c1,a2,b2,c2,a3,b3,c3",
        "a1,b1,c1,a2,b2,c2,a3,b3,c3,a4,b4,c4"],
    "cam_and_follower_ab_pb" => ["Br,Fr,Bt,Ft"],
    "cmos_logic_gate" => ["A,J", "A,B,J"],
    "compressor_ma" => ["A,B,R,C"],
    "conductive_heat_transfer" => ["A,B"],
    "current_controlled_switch" => ["+,−,c+,c−"],
    "delta_reference" => ["V"],
    "dog_clutch" => ["H,R", "H,R,S"],
    "double_sided_synchronizer" => ["HA,R,HB,S"],
    "dpdt_switch" => ["공통 1,던짐 1a,던짐 1b,공통 2,던짐 2a,던짐 2b"],
    "electrical_reference" => ["V"],
    "electromagnetic_converter" => ["+,−,N,S"],
    "fan_ma" => ["A,B,R,C"],
    "floating_neutral" => ["a,b,c,n", "n"],
    "floating_reference" => ["V"],
    "gear_box" => ["S,O"],
    "generic_engine" => ["F,B"],
    "hall_effect_rotary_encoder" => ["R,C,yp,yn,xp,xn", "R,C"],
    "heat_exchanger_g" => ["A1,B1,H2"],
    "heat_exchanger_g_g" => ["A1,B1,A2,B2"],
    "heat_exchanger_g_tl" => ["A1,B1,A2,B2"],
    "heat_exchanger_tl" => ["A1,B1,H2"],
    "heat_exchanger_tl_tl" => ["A1,B1,A2,B2"],
    "hydraulic_flow_rate_source" => ["T,P"],
    "hydraulic_mass_flow_rate_source" => ["T,P"],
    "hydraulic_pressure_source" => ["T,P"],
    "inductive_rotor_position_sensor" => ["R,C,yp,yn,xp,xn", "R,C"],
    "inertia" => ["I"],
    "interface_h_il" => ["H,IL"],
    "leadscrew" => ["S,N"],
    "lever" => ["A,B,C"],
    "machine_inertia" => ["R"],
    "marine_propeller" => ["R,A", "R,A,C"],
    "mass" => ["M"],
    "mass_pb" => ["F", "B,F"],
    "moisture_source_ma" => ["S"],
    "n_channel_jfet" => ["G,D,S"],
    "n_channel_mosfet" => ["G,D,S"],
    "nmos_capacitor" => ["G,S"],
    "nonlinear_rotational_damper" => ["B,F"],
    "nonlinear_rotational_spring" => ["B,F"],
    "npn_bipolar_transistor" => ["B,C,E"],
    "one_quadrant_chopper" => ["1+,1−,2+,2−"],
    "p_channel_jfet" => ["G,D,S"],
    "p_channel_mosfet" => ["G,D,S"],
    "pcccs" => ["+,−,c+,c−"],
    "pcccs2" => ["+,−,c1+,c1−,c2+,c2−"],
    "pccvs" => ["+,−,c+,c−"],
    "pccvs2" => ["+,−,c1+,c1−,c2+,c2−"],
    "phase_shifting_transformer" => ["a1,b1,c1,a2,b2,c2,a3,b3,c3", "a1,b1,c1,a2,b2,c2,a3,b3,c3,a4,b4,c4",
        "a1,b1,c1,a2,b2,c2,a3,b3,c3,a4,b4,c4,a5,b5,c5"],
    "piston" => ["B,F"],
    "pmos_capacitor" => ["G,S"],
    "pmsm" => ["a,b,c,R,C,n", "a,b,c,R,C", "a1,b1,c1,a2,b2,c2,R,C"],
    "pmsm_dq0" => ["d,q,0,R,C"],
    "pmsm_five_phase" => ["a,b,c,d,e,R,C,n", "a,b,c,d,e,R,C", "a1,b1,c1,d1,e1,a2,b2,c2,d2,e2,R,C"],
    "pmsm_four_phase" => ["a,b,c,d,R,C,n", "a,b,c,d,R,C", "a1,b1,c1,d1,a2,b2,c2,d2,R,C"],
    "pnp_bipolar_transistor" => ["B,C,E"],
    "ptc_thermistor" => ["+,−,H"],
    "pvccs" => ["+,−,c+,c−"],
    "pvccs2" => ["+,−,c1+,c1−,c2+,c2−"],
    "pvcvs" => ["+,−,c+,c−"],
    "pvcvs2" => ["+,−,c1+,c1−,c2+,c2−"],
    "rack_and_pinion" => ["P,R"],
    "reluctance_force_actuator" => ["N,S,R,C"],
    "rolling_resistance" => ["H"],
    "rotational_electromechanical_converter" => ["+,−,R,C"],
    "rotational_power_sensor" => ["B,F"],
    "translational_power_sensor" => ["R,S"],
    "simple_gear" => ["B,F"],
    "simple_gear_variable_efficiency" => ["B,F"],
    "slider_crank" => ["C,S"],
    "spdt_relay" => ["코일+,코일−,공통,상시 열림,상시 닫힘"],
    "spdt_switch" => ["공통,던짐 1,던짐 2"],
    "spdt_switch_three_phase" => ["공통 a,공통 b,공통 c,던짐 1a,던짐 1b,던짐 1c,던짐 2a,던짐 2b,던짐 2c"],
    "specific_dissipation_heat_exchanger_g" => ["A1,B1,H2"],
    "specific_dissipation_heat_exchanger_g_g" => ["A1,B1,A2,B2"],
    "specific_dissipation_heat_exchanger_g_tl" => ["A1,B1,A2,B2"],
    "specific_dissipation_heat_exchanger_tl" => ["A1,B1,H2"],
    "specific_dissipation_heat_exchanger_tl_tl" => ["A1,B1,A2,B2"],
    "spice_pjfet" => ["G,D,S"],
    "spice_pmos" => ["G,D,S,B"],
    "spice_pnp" => ["B,C,E,S"],
    "spst_relay" => ["코일+,코일−,a,b"],
    "swash_plate" => ["A,P,S"],
    "switched_reluctance_machine" => ["a1,b1,c1,a2,b2,c2,R,C", "a1,b1,c1,d1,a2,b2,c2,d2,R,C",
        "a1,b1,c1,d1,e1,a2,b2,c2,d2,e2,R,C", "a1,b1,c1,d1,e1,f1,a2,b2,c2,d2,e2,f2,R,C"],
    "synchronizer" => ["H,R,S"],
    "synchronous_reluctance_machine" => ["a,b,c,R,C,n", "a,b,c,R,C", "a1,b1,c1,a2,b2,c2,R,C"],
    "system_level_heat_exchanger_g_g" => ["A1,B1,A2,B2"],
    "system_level_heat_exchanger_tl_g" => ["A1,B1,A2,B2"],
    "system_level_heat_exchanger_tl_tl" => ["A1,B1,A2,B2"],
    "tank_g_il" => ["A1,B1,A2,H1", "A1,B1,A2,B2,H1", "A1,B1,A2,B2,C2,H1"],
    "tank_g_tl" => ["A1,B1,A2,H1,H2", "A1,B1,A2,B2,H1,H2", "A1,B1,A2,B2,C2,H1,H2"],
    "thermal_resistor_electrical" => ["A,B"],
    "tire_magic_formula" => ["A,H"],
    "tire_simple" => ["A,H"],
    "thermistor" => ["+,−,H"],
    "three_axle_vehicle_body" => ["H"],
    "three_level_converter_three_phase" => ["a,b,c,+,0,−"],
    "three_phase_load" => ["a,b,c,n", "a,b,c"],
    "trace_gas_source_ma" => ["S"],
    "translational_electromechanical_converter" => ["+,−,R,C"],
    "translational_mechanical_converter_il_pb" => ["B,F,Af"],
    "variable_load_three_phase" => ["a,b,c,n", "a,b,c"],
    "variable_rotational_damper" => ["B,F"],
    "variable_rotational_spring" => ["B,F"],
    "voltage_controlled_switch" => ["+,−,c+,c−"],
    "wheel_and_axle" => ["A,P"],
    "wheel_and_axle_ab_pb" => ["Br,Fr,Rt"],
    "wind_turbine" => ["R"],
    "zigzag_delta_wye_transformer" => ["a1,b1,c1,a2,b2,c2,a3,b3,c3,n3", "a1,b1,c1,a2,b2,c2", "a1,b1,c1,a3,b3,c3,n3",
        "a1,b1,c1,a1i,b1i,c1i,a2,b2,c2,a3,b3,c3,n3", "a1,b1,c1,a1i,b1i,c1i,a2,b2,c2", "a1,b1,c1,a1i,b1i,c1i,a3,b3,c3,n3"],
)

# 상태나 물성을 적은 괄호를 포트로 잘못 읽게 되는 부품. 분야의 보통 이름을 쓴다.
const UNDOCUMENTED_PORTS = Set([
    "constant_volume_chamber_2p", "constant_volume_chamber_g", "constant_volume_chamber_ma", "constant_volume_chamber_tl",
    "custom_hydraulic_fluid", "local_restriction_g", "moisture_separator_ma", "permanent_magnet", "tank_il", "tank_tl",
    "gas_charged_accumulator_tl",
])

# 설명글에서 읽은 이름으로 믿을 수 있는 꼴: 짧은 기호만 (`A`, `a1`, `1+`, `~a`, `THRES`).
is_plain_port_name(name::String) = occursin(r"^[~!]?[A-Za-z0-9]{0,5}[+−]?[A-Za-z]?$", name) && !occursin(r"^\d*$", name)

# 부품의 종류 ⇒ 설명글에 적힌 포트 목록들. 미리 컴파일할 때 한 번 읽는다.
function read_documented_ports()
    documentation = documentation_table(NuriNetwork)
    found = Dict{String, Vector{Vector{String}}}()
    for (type, models) in NuriOperations.network_parts()
        if type in UNDOCUMENTED_PORTS
            continue
        end
        lists = Vector{String}[]
        for part in models
            append!(lists, documented_ports(component_documentation(documentation, part.constructor)))
        end
        filter!(list -> all(is_plain_port_name, list), lists)
        if !isempty(lists)
            found[type] = lists
        end
    end
    return found
end

const DOCUMENTED_PORTS = read_documented_ports()

const FLUID_DOMAINS = ("isothermal_liquid", "hydraulic", "thermal_liquid", "gas", "moist_air", "two_phase")

# 설명글에서 읽을 수 없는 차례와, 수를 고르는 포트.
# 던짐의 수를 고르는 스위치와 여러 회로를 가진 배터리 균형 블록은 수만큼 이름을 만든다.
function counted_port_names(type::String, domains::Vector{String})
    count = length(domains)
    if type in ("rotational_interface_ab", "translational_interface_pb")
        # 위치나 각도 기반 포트를 어느 쪽에 둘지 골라도 차례는 늘 B, F다.
        return ["B", "F"]
    elseif type == "spmt_switch"
        return ["공통"; ["던짐 $number" for number in 1:count - 1]]
    elseif type == "battery_passive_balancing_interface" && count > 2
        return ["$side$number" for side in ("PB", "NB") for number in 1:count ÷ 2]
    elseif type == "cable_and_connectors" && count > 2
        return ["$side$number" for side in ("In", "Out") for number in 1:count ÷ 2]
    end
    return String[]
end

"""
    port_names(type, domains) -> Vector{String}

포트마다 이름 하나. 한 블록 안에서 이름은 모두 다르다.
"""
function port_names(type::String, domains::Vector{String})
    counted = counted_port_names(type, domains)
    if !isempty(counted)
        return counted
    end
    candidates = [String.(split(list, ',')) for list in get(PORT_NAMES, type, String[])]
    append!(candidates, get(DOCUMENTED_PORTS, type, Vector{String}[]))
    for list in candidates
        if length(list) == length(domains)
            return list
        end
    end
    for list in candidates
        extra_domains = domains[min(length(list), length(domains)) + 1:end]
        if length(list) < length(domains) && all(==("thermal"), extra_domains) && !any(name -> startswith(name, 'H'), list)
            return [list; numbered_names("H", length(extra_domains))]
        end
    end
    return domain_port_names(domains)
end

# 하나면 `H`, 여럿이면 `H1`, `H2`.
numbered_names(name::String, count::Int) = count == 1 ? [name] : ["$name$i" for i in 1:count]

"분야만 보고 붙이는 보통 이름: 전기 +/−, 기계 R/C (위치·각도 기반은 B/F), 유체와 열 A/B, 자기 N/S."
function domain_port_names(domains::Vector{String})
    names = fill("", length(domains))
    for domain in unique(domains)
        positions = findall(==(domain), domains)
        is_only_domain = length(positions) == length(domains)
        names[positions] = names_in_domain(domain, length(positions), is_only_domain)
    end
    return unique_names(names)
end

function names_in_domain(domain::String, count::Int, is_only_domain::Bool)
    if domain in FLUID_DOMAINS || (domain == "thermal" && is_only_domain)
        return letter_names(count)
    elseif domain == "thermal"
        return numbered_names("H", count)
    elseif domain == "electrical"
        if count == 1
            return ["V"]
        end
        return isodd(count) ? ["$i" for i in 1:count] : sign_pairs(count ÷ 2)
    elseif domain == "magnetic" && count == 2
        return ["N", "S"]
    elseif domain in ("translational_position", "rotational_angle")
        return count == 2 ? ["B", "F"] : numbered_names("F", count)
    elseif domain in ("translational", "rotational")
        return count == 2 ? ["R", "C"] : numbered_names("R", count)
    end
    return numbered_names("S", count)
end

letter_names(count::Int) = count <= 26 ? [string('A' + i - 1) for i in 1:count] : numbered_names("P", count)
sign_pairs(count::Int) = count == 1 ? ["+", "−"] : [string(i, sign) for i in 1:count for sign in ("+", "−")]

# 같은 이름이 있으면 둘째부터 번호를 붙인다.
function unique_names(names::Vector{String})
    chosen = String[]
    for name in names
        number = 1
        candidate = name
        while candidate in chosen
            number += 1
            candidate = "$name$number"
        end
        push!(chosen, candidate)
    end
    return chosen
end

"""
    named_shape(type, kind, block, counts) -> BlockShape

포트의 분야와 신호의 수에 이름과 단위를 붙인다.
"""
function named_shape(type::String, kind::String, @nospecialize(block), counts::TerminalCounts)
    ports = [DiagramTerminal(name, domain, "") for (name, domain) in zip(port_names(type, counts.domains), counts.domains)]
    is_component = kind == "component"
    inputs = is_component ? component_input_names(type, block, counts.inputs) : signal_input_names(type, block, counts.inputs)
    outputs = is_component ? component_output_names(type, block, counts.outputs) : signal_output_names(type, block, counts.outputs)
    return BlockShape(ports, signal_terminals(inputs), signal_terminals(outputs))
end

function signal_terminals(signals::Vector{Pair{String, String}})
    names = unique_names(first.(signals))
    return [DiagramTerminal(name, "signal", last(signal)) for (name, signal) in zip(names, signals)]
end
