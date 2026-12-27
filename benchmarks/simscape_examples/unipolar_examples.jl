# 단극 스테퍼 모터는 두 상에 중간 탭이 하나씩 있다.
const UNIPOLAR_MOTOR_LIBRARY = "ee_lib/Electromechanical/Reluctance & Stepper/Unipolar Stepper Motor"
const UNIPOLAR_DRIVER_LIBRARY = UNIPOLAR_MOTOR_LIBRARY * " Driver"

function unipolar_motor_ports(block, shape)
    # Simscape는 오른쪽 단자를 회전자, 고정자 순으로 내놓는다.
    # Nuri의 마지막 두 노드는 고정자 C와 회전자 R이다.
    layout = Dict("L1" => 1, "L2" => 2, "L3" => 3, "L4" => 4, "L5" => 5, "L6" => 6, "R1" => 8, "R2" => 7)
    names = first.(block.ports)
    if length(shape.ports) != 8 || !allunique(names) || Set(names) != keys(layout)
        throw(UnsupportedBlock(block.path, "포트 수가 다름: 단극 스테퍼 모터의 중간 탭과 회전 단자"))
    end
    return [(:node, layout[name]) for name in names]
end

function unipolar_options!(params, netlist, block)
    simulation = circuit_value(netlist, block, "step_or_av").value
    if block.library == UNIPOLAR_MOTOR_LIBRARY
        if simulation ∉ (1, "stepping")
            throw(UnsupportedBlock(block.path, "단극 모터의 평균화 토크 모델은 아직 옮기지 못함"))
        end
        return
    end
    if simulation in (1, "stepping")
        params["simulation"] = "stepping"
    elseif simulation in (2, "averaged")
        params["simulation"] = "averaged"
    else
        throw(UnsupportedBlock(block.path, "매개변수 step_or_av를 해석할 수 없음"))
    end
    mode = circuit_value(netlist, block, "half_stepping").value
    if mode in (0, "fullStep")
        params["stepping_mode"] = "full"
    elseif mode in (1, "halfStep")
        params["stepping_mode"] = "half"
    else
        throw(UnsupportedBlock(block.path, "매개변수 half_stepping을 해석할 수 없음"))
    end
    return nothing
end
