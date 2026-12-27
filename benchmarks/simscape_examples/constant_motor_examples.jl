# 정수로 저장된 구형 마스크와 열거형 이름을 함께 읽는다.
# PC에서 ee.enum.pmflux, statorparam, rotorangle의 값과 이름을 대조했다.
const CONSTANT_MOTOR_LIBRARY = "ee_lib/Electromechanical/Permanent Magnet/PMSM"

function constant_motor_ports(block, shape)
    # 내장 PMSM은 a, b, c, R, C 다음에 중성선을 받는다.
    layout = Dict("L1" => 1, "L2" => 2, "L3" => 3, "R1" => 4, "R2" => 5)
    if length(shape.ports) == 6
        layout["L4"] = 6
    end
    names = first.(block.ports)
    if length(names) != length(shape.ports) || !allunique(names) || Set(names) != keys(layout)
        throw(UnsupportedBlock(block.path, "포트 수가 다름: 3상 PMSM의 상, 중성선 또는 회전축"))
    end
    return [(:node, layout[name]) for name in names]
end

function constant_motor_flux!(params, netlist, block)
    # 활성화된 한 경로로만 쇄교자속을 정한다. ψ = PM, kt/N 또는 ke/N.
    source = circuit_value(netlist, block, "pmflux_param").value
    if source in (1, "fluxlinkage")
        params["flux_spec"] = "flux_linkage"
        params["PM"] = circuit_number(netlist, block, "pm_flux_linkage"; positive=true)
    elseif source in (2, "torqueconstant")
        params["flux_spec"] = "torque_constant"
        params["kt"] = circuit_number(netlist, block, "torque_constant"; positive=true)
    elseif source in (3, "backemfconstant")
        params["flux_spec"] = "back_emf"
        params["ke"] = circuit_number(netlist, block, "back_emf_constant"; positive=true)
    else
        throw(UnsupportedBlock(block.path, "매개변수 pmflux_param을 해석할 수 없음"))
    end
end

function constant_motor_coils!(params, netlist, block)
    source = circuit_value(netlist, block, "stator_param").value
    if source in (1, "LdLqL0")
        params["stator_spec"] = "dq0"
        active = ("Ld", "Lq", "L0")
    elseif source in (2, "LsLmMs")
        params["stator_spec"] = "self_mutual"
        active = ("Ls", "Lm", "Ms")
    else
        throw(UnsupportedBlock(block.path, "매개변수 stator_param을 해석할 수 없음"))
    end
    for key in active
        params[key] = circuit_number(netlist, block, key)
    end
end

function constant_motor_parameters(netlist, block, warnings)
    if circuit_value(netlist, block, "port_option").value != "expanded"
        throw(UnsupportedBlock(block.path, "이 PMSM은 세 상을 한 포트로 묶어 놓음"))
    end
    if circuit_value(netlist, block, "machine_param").value != "constant" ||
            circuit_value(netlist, block, "loss_param").value != "none"
        throw(UnsupportedBlock(block.path, "이 PMSM의 표 또는 철손을 옮기지 못함"))
    end
    winding = circuit_value(netlist, block, "winding_type").value
    sequence = circuit_value(netlist, block, "zero_sequence").value
    if winding ∉ ("wye", "delta") || sequence ∉ ("include", "exclude")
        throw(UnsupportedBlock(block.path, "이 PMSM의 권선 또는 영상분 설정을 옮기지 못함"))
    end
    params = Dict{String, Any}("type" => "pmsm", "winding" => winding, "zero_sequence" => sequence)
    pairs = circuit_number(netlist, block, "nPolePairs"; positive=true)
    if !isinteger(pairs) || pairs >= typemax(Int)
        throw(UnsupportedBlock(block.path, "매개변수 nPolePairs가 정수 범위를 벗어남"))
    end
    params["N"] = Int(pairs)
    constant_motor_flux!(params, netlist, block)
    constant_motor_coils!(params, netlist, block)
    definition = circuit_value(netlist, block, "axes_param").value
    if definition in (1, "qaxis")
        params["rotor_angle"] = "q_axis"
    elseif definition in (2, "daxis")
        params["rotor_angle"] = "d_axis"
    else
        throw(UnsupportedBlock(block.path, "매개변수 axes_param을 해석할 수 없음"))
    end
    for key in ("Rs", "J", "lam")
        params[key] = circuit_number(netlist, block, key)
    end
    params["id0"] = circuit_initial(netlist, block, "i_d")
    params["iq0"] = circuit_initial(netlist, block, "i_q")
    params["w0"] = circuit_initial(netlist, block, "angular_velocity")
    params["angle0"] = circuit_initial(netlist, block, "angular_position")
    for (key, value) in block.parameters
        if key ∉ ("i_d", "i_q", "angular_velocity", "angular_position") && contains(value, "(specify on")
            push!(warnings, "$(block.path): 켜진 초기 목표 $key 항목을 옮길 곳이 없음")
        end
    end
    return params
end

# 직결된 이상 속도원은 t = 0에서도 ωR − ωC를 고정한다.
# 축 사이에 기어, 마찰 또는 다른 부품이 있으면 그 너머의 속도를 사용하지 않는다.
function motor_shaft_speed(groups, terminals, sources, path)
    shaft = group_root.(Ref(groups), terminals)
    if first(shaft) == last(shaft)
        return nothing
    end
    speed_rad_s = nothing
    for source in sources
        speeds = get(source.params, "input_values", nothing)
        if isnothing(speeds) || length(speeds) != 1
            continue
        end
        nodes = group_root.(Ref(groups), source.nodes)
        if nodes == shaft
            prescribed = only(speeds)
        elseif nodes == reverse(shaft)
            prescribed = -only(speeds)
        else
            continue
        end
        if !isnothing(speed_rad_s) && !isapprox(speed_rad_s, prescribed; rtol=8eps(Float64), atol=0.0)
            throw(UnsupportedBlock(path, "한 축에 서로 다른 고정 각속도를 지정함"))
        end
        speed_rad_s = prescribed
    end
    return speed_rad_s
end

function set_constant_motor_speeds!(builder, groups, placed)
    motors = [part for part in placed if part.params["type"] == "pmsm"]
    if isempty(motors)
        return
    end
    sources = [part for part in placed if part.params["type"] == "controlled_angular_velocity_source"]
    for motor in motors
        block = builder.netlist.blocks[motor.path]
        if block.library != CONSTANT_MOTOR_LIBRARY
            continue
        end
        speed = motor_shaft_speed(groups, motor.nodes[4:5], sources, motor.path)
        if isnothing(speed)
            continue
        end
        if haskey(block.parameters, "angular_velocity")
            goal = circuit_value(builder.netlist, block, "angular_velocity")
            if goal.target == :on && !isapprox(motor.params["w0"], speed; rtol=8eps(Float64), atol=0.0)
                if goal.priority == "High"
                    throw(UnsupportedBlock(block.path, "높은 우선순위의 초기 각속도가 직결 속도원과 다름"))
                elseif goal.priority != "None"
                    push!(builder.warnings, "$(block.path): 초기 목표 대신 직결 속도원의 $speed rad/s를 사용함")
                end
            end
        end
        motor.params["w0"] = speed
        initialize_motor_meter!(builder.netlist, block, motor, groups, placed, speed)
    end
    return nothing
end
