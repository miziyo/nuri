# 시간 적분의 결과를 블록의 신호 출력마다 하나씩 시간 그래프로 바꾼다.

"""
    result_record(case, result::NuriSystem.SimulationResult) -> JsonRecord

`series`에 블록의 신호 출력마다 시간 이력 y(tₙ)이, `quantities`에 같은 이름의 마지막 값 y(t_end)가 있다.
이름은 `블록 id:출력 번호` (`"net/S:1"`)다. 망의 출력 번호를 부품으로 되돌릴 수 없으면 `망 이름:번호`를 쓴다.
"""
function NuriOperations.result_record(case::NuriCore.Case, result::NuriSystem.SimulationResult)
    quantities = JsonRecord[]
    series = JsonRecord[]
    outputs = named_outputs(case)
    for block_name in result.names
        values = result.outputs[block_name]
        named = get(outputs, block_name, Pair{String, String}[])
        for port in axes(values, 1)
            name, unit = length(named) == size(values, 1) ? named[port] : "$(block_name):$(port)" => ""
            history = values[port, :]
            push!(series, NuriOperations.one_series(name, unit, history; along="time", along_unit="s", along_values=result.t))
            push!(quantities, NuriOperations.quantity(name, history[end], unit))
        end
    end
    return record("quantities" => quantities, "series" => series, "warnings" => String[], "decisions" => JsonRecord[],
                  "summary" => NuriCore.result_summary(case, result))
end

# [[block]]의 이름 ⇒ 출력마다 (그래프 이름 ⇒ 단위).
function named_outputs(case::NuriCore.Case)
    model = diagram_model(case.params)
    outputs = Dict{String, Vector{Pair{String, String}}}()
    named(block) = Pair{String, String}["$(block.id):$(index)" => output.unit for (index, output) in enumerate(block.shape.outputs)]
    for block in model.blocks
        if block.kind == "block"
            outputs[block.name] = named(block)
        end
    end
    for network in model.networks
        outputs[network.name] = reduce(vcat, named.(network.blocks); init=Pair{String, String}[])
    end
    return outputs
end
