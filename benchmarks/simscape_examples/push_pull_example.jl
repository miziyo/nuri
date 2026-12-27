# 입력 X의 전압 k(X+c)를 전원 범위로 제한한 뒤 뒤집는 선형 출력단이다.
const PUSH_PULL_LIBRARY = "ee_lib/Integrated Circuits/Push-Pull Output"

function push_pull_parameters(netlist, block)
    require_choices(netlist, block, ["output_type" => 1])
    params = Dict{String, Any}("type" => "push_pull_output")
    params["input_scaling_V"] = circuit_number(netlist, block, "k")
    params["input_offset"] = circuit_number(netlist, block, "c")
    params["output_resistance_Ohm"] = circuit_number(netlist, block, "R_OUT"; positive=true)
    params["propagation_delay_s"] = circuit_number(netlist, block, "Delay"; nonnegative=true)
    params["diode_on_resistance_Ohm"] = circuit_number(netlist, block, "Ron"; positive=true)
    params["diode_forward_voltage_V"] = circuit_number(netlist, block, "Vf"; nonnegative=true)
    params["negative_rail_V"] = circuit_number(netlist, block, "V_neg")
    params["positive_rail_V"] = circuit_number(netlist, block, "V_pos")
    params["initial_output_V"] = circuit_number(netlist, block, "V0")
    if params["negative_rail_V"] >= params["positive_rail_V"]
        throw(UnsupportedBlock(block.path, "음전원이 양전원보다 낮아야 함"))
    end
    return params
end
