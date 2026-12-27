# 독립 Simscape 바이어스 회로를 같은 SI 단위의 Nuri 회로로 다시 푼다.
using DelimitedFiles
using NuriNetwork
using NuriSystem
include("SimscapeExamples.jl")

function dc_solution(row)
    polarity, gain, base_Ohm, collector_Ohm, emitter_Ohm, voltage_V, bias_A = row[1:7]
    admittance_S, operating_A, operating_V, data_V, data_A, temperature_K = row[8:13]
    if polarity ∉ (-1.0, 1.0)
        throw(ArgumentError("극성은 1 또는 -1입니다"))
    end
    kind = polarity == 1 ? "npn_bipolar_transistor" : "pnp_bipolar_transistor"
    params = Dict{String, Any}(
        "type" => kind, "parameterization" => "datasheet", "hfe" => gain, "hoe" => admittance_S,
        "Ic" => polarity * operating_A, "Vce" => polarity * operating_V,
        "Vbe" => polarity * data_V, "Ib" => polarity * data_A, "Tm" => temperature_K,
        "RB" => base_Ohm, "RC" => collector_Ohm, "RE" => emitter_Ohm, "CBE" => 0.0, "CBC" => 0.0)
    SimscapeExamples.bipolar_equation!(params)
    component = NuriNetwork.network_component_from_params(params)
    network = PhysicalNetwork()
    add_component!(network, "supply", DCVoltageSource(; voltage_V=polarity * voltage_V), "s", "ground")
    add_component!(network, "bias", DCCurrentSource(; current_A=polarity * bias_A), "b", "ground")
    add_component!(network, "ic", CurrentSensor(), "s", "c")
    add_component!(network, "vbe", VoltageSensor(), "b", "ground")
    add_component!(network, "q", component, "b", "c", "ground")
    block = NetworkBlock(network; linear_solver=:sparse)
    output = zeros(2)
    NuriSystem.outputs!(output, block, Float64[], Float64[], 0.0)
    return output
end

function compare_dc(path)
    table = readdlm(path, ',', Float64)
    if size(table, 2) != 17 || !all(isfinite, table)
        throw(ArgumentError("기준표에는 유한한 값으로 채운 열 17개가 필요합니다"))
    end
    println("row,polarity,ic_A,vbe_V,current_error,voltage_error")
    for (i, row) in enumerate(eachrow(table))
        current_A, voltage_V = dc_solution(row)
        error_current = abs(current_A - row[15]) / abs(row[15])
        error_voltage = abs(voltage_V - row[16]) / abs(row[16])
        println(join((i, row[1], current_A, voltage_V, error_current, error_voltage), ','))
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    compare_dc(only(ARGS))
end
