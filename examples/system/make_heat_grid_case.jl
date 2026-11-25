# 속도 벤치마크와 같은 2D 열 격자를 시스템 케이스 파일로 저장한다.

include(joinpath(@__DIR__, "..", "..", "benchmarks", "system_speed_models.jl"))

function grid_component_parameters(component::ThermalCapacitor)
    return (type="capacitor", C=component.capacity_J_K, T0=component.initial_temperature_K)
end

function grid_component_parameters(component::FixedTemperature)
    return (type="fixed_temperature", T=component.temperature_K)
end

function grid_component_parameters(component::ThermalResistor)
    return (type="resistor", R=component.resistance_K_W)
end

function write_heat_grid_case(path, n)
    network = heat_grid_network(n)
    open(path, "w") do file
        println(file, "[case]\nname = \"heat_grid_$(n)x$n\"\nsolver = \"system\"")
        println(file, "\n[simulation]\nmethod = \"bdf\"\nt_end = 0.1\nn_steps = 1")
        println(file, "relative_tolerance = 1e-6\nabsolute_tolerance = 1e-6")
        println(file, "\n[[block]]\nname = \"grid\"\ntype = \"thermal_network\"")
        # 벤치마크의 절점 출력과 부품 등록 순서를 그대로 쓴다.
        output_names = [network.nodes[output.node] for output in network.outputs]
        println(file, "temperature_outputs = ", repr(output_names))
        for connection in network.connections
            println(file, "\n[[block.component]]")
            println(file, "name = ", repr(connection.name))
            println(file, "nodes = ", repr(network.nodes[connection.nodes]))
            for (key, value) in pairs(grid_component_parameters(connection.component))
                println(file, key, " = ", repr(value))
            end
        end
    end
    return nothing
end

function make_heat_grid_case(arguments)
    if length(arguments) != 2
        throw(ArgumentError("usage: make_heat_grid_case.jl <n> <output.toml>"))
    end
    n = tryparse(Int, arguments[1])
    if isnothing(n) || n < 1
        throw(ArgumentError("n must be a positive integer"))
    end
    return write_heat_grid_case(arguments[2], n)
end

make_heat_grid_case(ARGS)
