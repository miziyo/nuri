# 블록별 편미분 구조를 연결을 따라 전체 상태 번호로 옮긴다.

"""
    system_jacobian_pattern(system, groups, ranges, input_sources)

`dX/dt = F(X,t)`의 야코비안 ∂F/∂X에서 0이 아닐 수 있는 위치를 1.0으로 저장한다.
출력의 지역 상태 열을 전체 번호로 바꾸고, 각 입력 열을 연결된 원천 출력의
상태 열로 치환한다. 실행 순서대로 출력을 처리하므로 원천 집합은 이미 구해져 있다.
대수 루프에서는 모든 출력이 묶음 전체의 상태와 외부 입력의 원천 상태에
의존한다고 보수적으로 본다. 미분 행에도 같은 치환을 적용한다.
"""
function system_jacobian_pattern(system, groups, ranges, input_sources)
    N = sum(length, ranges; init=0)
    output_columns = Vector{Vector{Vector{Int}}}(undef, length(system.blocks))
    seen = zeros(Int, N)
    mark = 0
    for group in groups
        mark = propagate_output_columns!(output_columns, seen, mark, system,
            group, ranges, input_sources)
    end

    # 각 행의 전체 열 번호를 한 번씩만 삼중항 목록에 넣는다.
    fill!(seen, 0)
    rows = Int[]
    columns = Int[]
    row_columns = Int[]
    for i in eachindex(system.blocks)
        if isempty(ranges[i])
            continue
        end
        # 함수 장벽: 의존 목록의 형이 정해진 내부 함수에서 행을 추가한다.
        state_rows, input_rows = derivative_dependencies(system.blocks[i])
        append_derivative_entries!(rows, columns, row_columns, seen, ranges[i],
            state_rows, input_rows, input_sources[i], output_columns)
    end
    return sparse(rows, columns, ones(length(rows)), N, N)
end

function append_derivative_entries!(rows, columns, row_columns, seen, state_range,
                                    state_rows, input_rows, input_sources, output_columns)
    for (local_row, row) in enumerate(state_range)
        empty!(row_columns)
        append_dependency_columns!(row_columns, seen, row, state_range,
            state_rows[local_row], input_rows[local_row], input_sources, output_columns)
        for column in row_columns
            push!(rows, row)
            push!(columns, column)
        end
    end
    return nothing
end

function append_column!(columns, seen, mark, column)
    # 마지막으로 열을 넣은 행 번호를 기록해 중복을 막는다.
    if seen[column] != mark
        push!(columns, column)
        seen[column] = mark
    end
    return nothing
end

function append_dependency_columns!(columns, seen, mark, state_range,
                                    state_columns, input_columns, input_sources, output_columns)
    for state_column in state_columns
        append_column!(columns, seen, mark, state_range[state_column])
    end
    for port in input_columns
        source_index, source_port = input_sources[port]
        for column in output_columns[source_index][source_port]
            append_column!(columns, seen, mark, column)
        end
    end
    return nothing
end

function propagate_output_columns!(output_columns, seen, mark, system, i::Int, ranges, input_sources)
    # system.blocks의 원소형은 추상형 Block이라 컴파일러가 의존 목록의 형을 모른다.
    # 함수 장벽: 목록을 받은 뒤의 반복문은 형이 정해진 내부 함수에서 실행한다.
    state_rows, input_rows = output_dependencies(system.blocks[i])
    return block_output_columns!(output_columns, seen, mark, i, state_rows, input_rows,
        ranges, input_sources)::Int
end

function block_output_columns!(output_columns, seen, mark, i, state_rows, input_rows,
                               ranges, input_sources)
    ports = Vector{Vector{Int}}(undef, length(state_rows))
    for port in eachindex(ports)
        state_columns = state_rows[port]
        input_columns = input_rows[port]
        if isempty(input_columns) && (isempty(state_columns) || first(ranges[i]) == 1)
            # 지역 번호가 이미 전체 번호이거나 빈 목록이면 그대로 공유한다.
            ports[port] = state_columns
        elseif isempty(state_columns) && length(input_columns) == 1
            # 이 출력의 의존 구조가 원천 하나와 같으면 읽기 전용으로 공유한다.
            source_index, source_port = input_sources[i][only(input_columns)]
            ports[port] = output_columns[source_index][source_port]
        else
            mark += 1
            columns = Int[]
            append_dependency_columns!(columns, seen, mark, ranges[i],
                state_columns, input_columns, input_sources[i], output_columns)
            ports[port] = columns
        end
    end
    output_columns[i] = ports
    return mark
end

# 상태만으로 정해지는 출력은 그 블록의 상태에만 의존한다. 블록을 평가하는 차례가 오면 모든 포트의 목록을 다시 쓴다.
function propagate_output_columns!(output_columns, seen, mark, system, step::StateOutputs, ranges, input_sources)
    output_columns[step.block] = fill(collect(ranges[step.block]), n_outputs(system.blocks[step.block]))
    return mark
end

function propagate_output_columns!(output_columns, seen, mark, system,
                                   loop::AlgebraicLoop, ranges, input_sources)
    mark += 1
    columns = Int[]
    # 루프의 모든 출력이 같은 상태 집합에 의존한다고 본다.
    for i in loop.blocks
        for column in ranges[i]
            append_column!(columns, seen, mark, column)
        end
    end
    for (i, port) in loop.external_inputs
        source_index, source_port = input_sources[i][port]
        for column in output_columns[source_index][source_port]
            append_column!(columns, seen, mark, column)
        end
    end
    for i in loop.blocks
        output_columns[i] = fill(columns, n_outputs(system.blocks[i]))
    end
    return mark
end
