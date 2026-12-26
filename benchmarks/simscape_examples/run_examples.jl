# 예제를 풀고 한 줄씩 요약한다.
# 사용: julia --project=packages/NuriDiagram benchmarks/simscape_examples/run_examples.jl [--inline-signals] <예제 모음 폴더> [모델 이름...]
include("SimscapeExamples.jl")
using .SimscapeExamples: run_example, relative, smooth_relative

function main(arguments)
    inline_signals = !isempty(arguments) && first(arguments) == "--inline-signals"
    if inline_signals
        arguments = arguments[2:end]
        if isempty(get(ENV, "SIMSCAPE_LIBRARY", ""))
            throw(ArgumentError("신호를 회로와 함께 풀려면 SIMSCAPE_LIBRARY에 .ssc 폴더를 지정하십시오."))
        end
    end
    if isempty(arguments)
        throw(ArgumentError("사용법: run_examples.jl [--inline-signals] <예제 모음 폴더> [모델 이름...]"))
    end
    root = arguments[1]
    models = length(arguments) > 1 ? arguments[2:end] : sort!(readdir(root))
    for model in models
        folder = joinpath(root, model)
        if !isfile(joinpath(folder, "$model.ref.csv"))
            continue
        end
        try
            example = mktempdir() do destination
                run_example(folder; inline_signals, case_path=joinpath(destination, "example.toml"))
            end
            println("== $model  열 $(length(example.errors))/$(example.columns)  $(round(example.seconds; digits=2)) s")
            for error in first(example.errors, 4)
                println("   ", round(smooth_relative(error); sigdigits=3), "  ", error.name,
                    error.events == 0 ? "" : "  (사건 $(error.events)점 뺌, 빼지 않으면 $(round(relative(error); sigdigits=3)))")
            end
            foreach(warning -> println("   경고 ", warning), first(example.warnings, 6))
        catch error
            println("!! $model  ", first(replace(sprint(showerror, error), '\n' => ' '), 400))
        end
        flush(stdout)
    end
end

main(ARGS)
