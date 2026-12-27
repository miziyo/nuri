# PMSM의 고저항 측정 회로에서 초기 전류를 정한다.
# 전압 센서는 전류를 흘리지 않는다. 상과 중성점 사이에 알려지지 않은 분기가 있으면 적용하지 않는다.
function meter_branch(groups, placed, parent, terminal)
    selected = nothing
    for part in placed
        if part.path == parent || part.params["type"] == "voltage_sensor"
            continue
        end
        if !any(node -> group_root(groups, node) == terminal, part.nodes)
            continue
        end
        if !isnothing(selected) || length(part.nodes) != 2
            return nothing
        end
        selected = part
    end
    if isnothing(selected)
        return nothing
    end
    first_node, last_node = group_root.(Ref(groups), selected.nodes)
    if first_node == last_node
        return nothing
    end
    target = terminal == first_node ? last_node : first_node
    direction = terminal == first_node ? 1 : -1
    return (; part=selected, target, direction)
end

function meter_phase(groups, placed, motor, terminal, neutral)
    branch = meter_branch(groups, placed, motor.path, terminal)
    if isnothing(branch)
        return nothing
    end
    common = nothing
    # 측정기 바로 앞의 동일한 교류원 세 개는 공통 모드다. 초기 전압도 0이어야 한다.
    if branch.part.params["type"] == "ac_voltage_source"
        source = branch.part
        if get(source.params, "shift", 0.0) != 0 || branch.target == neutral || branch.target == "ground"
            return nothing
        end
        common = (branch.direction, get(source.params, "amp", 1.0), get(source.params, "frequency", 60.0))
        branch = meter_branch(groups, placed, source.path, branch.target)
        if isnothing(branch)
            return nothing
        end
    end
    if branch.part.params["type"] != "resistor" || branch.target != neutral
        return nothing
    end
    resistance_Ohm = get(branch.part.params, "R", 0.0)
    if !isfinite(resistance_Ohm) || resistance_Ohm < 1e6
        return nothing
    end
    return (; resistance_Ohm, common)
end

function balanced_meter(groups, placed, motor)
    if motor.params["winding"] != "wye" || length(motor.nodes) != 6
        return nothing
    end
    terminals = group_root.(Ref(groups), motor.nodes[[1, 2, 3, 6]])
    if !allunique(terminals) || "ground" in terminals[1:3]
        return nothing
    end
    phases = [meter_phase(groups, placed, motor, node, terminals[4]) for node in terminals[1:3]]
    if any(isnothing, phases) || !allequal(phases)
        return nothing
    end
    return first(phases).resistance_Ohm
end

function initialize_motor_meter!(netlist, block, motor, groups, placed, speed_rad_s)
    if speed_rad_s == 0
        return
    end
    for key in ("i_d", "i_q")
        if !haskey(block.parameters, key) || circuit_value(netlist, block, key).target != :off
            return
        end
    end
    load_Ohm = balanced_meter(groups, placed, motor)
    if isnothing(load_Ohm)
        return
    end
    # 고정 속도에서 처음 전류 목표가 없으면 회전좌표계에서 di_d/dt = di_q/dt = 0인 해를 쓴다.
    # (R + R_s)i_d = ω_e L_q i_q, (R + R_s)i_q = −ω_e(L_d i_d + ψ_m).
    machine = NuriNetwork.lane_component_from_params(motor.params, "pmsm")
    total_Ohm = load_Ohm + machine.resistance_Ohm
    angular_rad_s = machine.pole_pairs * speed_rad_s
    ratio = angular_rad_s * machine.q_inductance_H / total_Ohm
    effective_Ohm = total_Ohm + angular_rad_s * machine.d_inductance_H * ratio
    quadrature_A = -angular_rad_s * machine.flux_linkage_Wb / effective_Ohm
    direct_A = ratio * quadrature_A
    if !isfinite(direct_A) || !isfinite(quadrature_A)
        throw(UnsupportedBlock(block.path, "측정 저항에 따른 초기 상전류가 유한하지 않음"))
    end
    motor.params["id0"] = direct_A
    motor.params["iq0"] = quadrature_A
    return nothing
end
