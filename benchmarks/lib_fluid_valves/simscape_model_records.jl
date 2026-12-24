# 작업 400~406 시험 모델의 Simscape 기록 (PC, 작업 175)을 읽고 망 출력과의 오차를 잰다.
module SimscapeModelRecords

using DelimitedFiles: readdlm

export SIMSCAPE_LIMIT, simscape_model_error, simscape_model_file

# 작업 175의 판정 한계: 열마다 기록의 최대 크기로 나눈 오차 (docs/problems/175-pc-valve-comparison.md).
const SIMSCAPE_LIMIT = 1e-5

"""
    simscape_model_file(model)

`model`의 기록 CSV 경로.
"""
simscape_model_file(model) = joinpath(@__DIR__, "..", "data", "simscape_lib_fluid_valves_$model.csv")

"""
    simscape_model_error(model, outputs)

`model` (예: "orifices_400_V1")의 기록과 망 출력 `outputs` (행 = 출력, 열 = 시각)의 가장 큰 상대 오차.
"""
function simscape_model_error(model, outputs)
    table = readdlm(simscape_model_file(model), ',', Float64; skipstart=1)
    recorded = permutedims(table[:, 2:end])
    if size(recorded) != size(outputs)
        throw(DimensionMismatch("record $model has size $(size(recorded)), outputs have $(size(outputs))"))
    end
    return maximum(maximum(abs, output .- expected) / maximum(abs, expected)
        for (output, expected) in zip(eachrow(outputs), eachrow(recorded)))
end

end
