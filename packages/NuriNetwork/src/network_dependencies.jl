# BLT 순서로 대수 해 z(x,u,t)가 참조할 상태와 입력 열을 전파한다.

const NetworkDependencyRows = Tuple{Vector{Vector{Int}}, Vector{Vector{Int}}}

struct NetworkDependencies
    derivatives::NetworkDependencyRows
    outputs::NetworkDependencyRows
end

# 회로망의 방정식은 풀이 경로와 관계없이 같으므로 조밀 경로에서도 같은 분석을 쓴다.
# 분석이 없으면 입력이 하나라도 있는 회로망의 출력이 모두 그 입력에 바로 의존한다고 보고, 제어기와 이을 때 가짜 대수 고리를 만든다.
function network_dependencies(block)
    if !block.linear || !isempty(block.owners)
        return nothing
    end
    residual = zeros(block.unknowns)
    modes = block.initial_modes
    matrix = record_network_pattern(block, modes, residual)
    point = NetworkPoint(zeros(block.unknowns), block.initial, zeros(block.input_count), 0.0)
    writer = SparseJacobianWriter(matrix, false)
    assemble_network!(residual, writer, block, point, modes)
    if writer.outside
        matrix = record_network_pattern(block, modes, residual, matrix, point)
        writer = SparseJacobianWriter(matrix, false)
        assemble_network!(residual, writer, block, point, modes)
    end
    factorization = symbolic_network_factorization(matrix)
    if factorization === nothing || !NuriCore.factorize_block_triangular!(factorization, matrix)
        return nothing
    end
    return propagate_network_dependencies(block, matrix, factorization)
end

function propagate_network_dependencies(block, matrix, factorization)
    N = block.unknowns
    views = block.views
    row_components = [Int[] for _ in 1:N]
    for (i, view) in enumerate(views)
        if isempty(view.states) && isempty(view.inputs)
            continue
        end
        for node in view.nodes
            if node != 0
                push!(row_components[node], i)
            end
        end
        for row in view.internals
            push!(row_components[row], i)
        end
    end

    row_pattern = copy(transpose(matrix))
    column_states = Vector{Vector{Int}}(undef, N)
    column_inputs = Vector{Vector{Int}}(undef, N)
    column_block = zeros(Int, N)
    for (number, columns) in enumerate(factorization.blocks)
        for column in columns
            column_block[column] = number
        end
        states = Set{Int}()
        inputs = Set{Int}()
        for column in columns
            row = factorization.column_match[column]
            for i in row_components[row]
                union!(states, views[i].states)
                union!(inputs, views[i].inputs)
            end
            for position in nzrange(row_pattern, row)
                dependency = rowvals(row_pattern)[position]
                if column_block[dependency] != number
                    union!(states, column_states[dependency])
                    union!(inputs, column_inputs[dependency])
                end
            end
        end
        sorted_states = sort!(collect(states))
        sorted_inputs = sort!(collect(inputs))
        for column in columns
            column_states[column] = sorted_states
            column_inputs[column] = sorted_inputs
        end
    end

    derivative_states = [Int[] for _ in block.initial]
    derivative_inputs = [Int[] for _ in block.initial]
    output_states = [Int[] for _ in 1:block.output_count]
    output_inputs = [Int[] for _ in 1:block.output_count]
    for view in views
        if isempty(view.states) && isempty(view.outputs)
            continue
        end
        states = Set(view.states)
        inputs = Set(view.inputs)
        for node in view.nodes
            if node != 0
                union!(states, column_states[node])
                union!(inputs, column_inputs[node])
            end
        end
        for column in view.internals
            union!(states, column_states[column])
            union!(inputs, column_inputs[column])
        end
        sorted_states = sort!(collect(states))
        sorted_inputs = sort!(collect(inputs))
        for row in view.states
            derivative_states[row] = sorted_states
            derivative_inputs[row] = sorted_inputs
        end
        for row in view.outputs
            output_states[row] = sorted_states
            output_inputs[row] = sorted_inputs
        end
    end
    return NetworkDependencies((derivative_states, derivative_inputs), (output_states, output_inputs))
end
