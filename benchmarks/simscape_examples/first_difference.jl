# 예제 하나를 풀어 Simscape와 처음 갈라지는 시각과 그때의 열을 적는다. 원인 블록을 찾는 데 쓴다.
#   julia --project=. benchmarks/simscape_examples/first_difference.jl <예제 폴더> [열 이름의 정규식]
# 앞이 1e-8로 같다가 어느 순간 갈라지면 그 순간에 바뀌는 블록 하나가 틀린 것이다.

include("SimscapeExamples.jl")
using .SimscapeExamples: read_netlist, read_reference, build_case, column_scales, run_example,
    JOINT_SIGNAL_EXAMPLES, FIXED_INPUT_EXAMPLES, FIRST_MOTION_EXAMPLES

const DIFFERENCE_LIMITS = (1e-6, 1e-4)
const PRINTED_COLUMNS = 8

# 견줄 수 있는 열마다 (이름, Nuri 값, Simscape 값, 차이를 나누는 크기)를 모은다.
function compared_columns(folder, result)
    netlist = read_netlist(folder)
    reference = read_reference(joinpath(folder, "$(netlist.model).ref.csv"))
    builder = build_case(netlist, reference.names, reference.values[1, :];
        inline_signals=netlist.model in JOINT_SIGNAL_EXAMPLES, fixed_inputs=netlist.model in FIXED_INPUT_EXAMPLES,
        first_motions=netlist.model in FIRST_MOTION_EXAMPLES)
    scales = column_scales(reference)
    columns = NamedTuple[]
    for (j, name) in enumerate(reference.names)
        source = haskey(builder.probes, name) ? only(builder.probes[name]) : ""
        colon = findlast(':', source)
        block = isnothing(colon) ? "" : source[1:prevind(source, colon)]
        if haskey(result.outputs, block)
            values = result.outputs[block][parse(Int, source[colon+1:end]), :]
            push!(columns, (; name, values, expected=reference.values[:, j], scale=scales[j]))
        end
    end
    return reference.times, columns
end

function print_first_differences(folder, pattern)
    example = run_example(folder)
    foreach(warning -> println("경고: ", warning), example.warnings)
    times, columns = compared_columns(folder, example.result)
    first_index = nothing
    for limit in DIFFERENCE_LIMITS
        crossings = Tuple{Int, String}[]
        for column in columns
            index = findfirst(>(limit * column.scale), abs.(column.values .- column.expected))
            if !isnothing(index)
                push!(crossings, (index, column.name))
            end
        end
        println("차이가 $limit 보다 큰 열: ", length(crossings))
        for (index, name) in first(sort(crossings), PRINTED_COLUMNS)
            println("   ", times[index], "  ", name)
        end
        first_index = isempty(crossings) ? nothing : minimum(first, crossings)
    end
    center = something(first_index, 1)
    shown = sort(unique([max(1, center - 2):min(length(times), center + 2); round.(Int, range(1, length(times); length=8))]))
    for column in filter(column -> contains(column.name, pattern), columns)
        println(column.name)
        println("   t        ", times[shown])
        println("   Nuri     ", round.(column.values[shown]; sigdigits=7))
        println("   Simscape ", round.(column.expected[shown]; sigdigits=7))
    end
    return nothing
end

print_first_differences(ARGS[1], length(ARGS) > 1 ? Regex(ARGS[2]) : r"^$")
