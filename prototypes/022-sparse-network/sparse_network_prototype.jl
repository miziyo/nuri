# 시제품 022: 희소 회로망 코어 (BLT 분해 + 블록별 LU)의 정확도와 속도를 잰다.
# 1. 비영 위치를 기록해 J의 구조를 얻는다 (값이 0인 도장은 버린다).
# 2. 최대 매칭(MC21)과 Tarjan SCC로 J를 블록 하삼각(BLT)으로 바꾼다.
# 3. 블록마다 스칼라, 조밀 LU, RCM + 띠 LU 중 하나로 분해한다.
# 4. BLT 순서로 상태와 입력의 의존 구조를 전파해 derivative_dependencies를 만든다.
# 사용: julia --project=. prototypes/022-sparse-network/sparse_network_prototype.jl
using NuriCore, NuriSystem, NuriNetwork, NuriODE
using SparseArrays, Printf, LinearAlgebra
import NuriNetwork: add_jacobian!

# ---------- J 받개 세 종류 ----------
struct PatternRecorder
    rows::Vector{Int}
    columns::Vector{Int}
end

@inline function NuriNetwork.add_jacobian!(J::PatternRecorder, row, column, value)
    if row != 0 && column != 0 && value != 0
        push!(J.rows, row)
        push!(J.columns, column)
    end
    return nothing
end

struct NoJacobian end

@inline NuriNetwork.add_jacobian!(::NoJacobian, row, column, value) = nothing

mutable struct SparseWriter
    matrix::SparseMatrixCSC{Float64, Int}
    outside::Bool
end

@inline function NuriNetwork.add_jacobian!(J::SparseWriter, row, column, value)
    if row == 0 || column == 0
        return nothing
    end
    matrix = J.matrix
    rows = rowvals(matrix)
    low = matrix.colptr[column]
    high = matrix.colptr[column + 1] - 1
    while low <= high
        middle = (low + high) >>> 1
        if rows[middle] < row
            low = middle + 1
        elseif rows[middle] > row
            high = middle - 1
        else
            nonzeros(matrix)[middle] += value
            return nothing
        end
    end
    if value != 0
        J.outside = true
    end
    return nothing
end

function assemble!(F, J, block, point, modes)
    fill!(F, 0.0)
    if J isa SparseWriter
        fill!(nonzeros(J.matrix), 0.0)
    end
    NuriNetwork.visit_groups!(NuriNetwork.evaluate!, (F, J), block.groups, point, modes)
    return nothing
end

function record_pattern(block)
    N = block.unknowns
    recorder = PatternRecorder(Int[], Int[])
    F = zeros(N)
    x = block.initial .+ 1.0
    u = ones(block.input_count)
    # 우연한 0을 피하려고 서로 다른 일반점 두 곳에서 기록한다.
    for shift in (0.0, 0.37)
        z = [1.0 + shift + 0.1 * sin(k) for k in 1:N]
        assemble!(F, recorder, block, NetworkPoint(z, x .+ shift, u, 0.3 + shift), block.initial_modes)
    end
    return sparse(recorder.rows, recorder.columns, ones(length(recorder.rows)), N, N, (a, b) -> 1.0)
end

# ---------- 최대 매칭 (MC21, 반복 DFS) ----------
function maximum_matching(A::SparseMatrixCSC)
    N = size(A, 2)
    rows = rowvals(A)
    row_match = zeros(Int, size(A, 1))
    column_match = zeros(Int, N)
    for column in 1:N
        for index in nzrange(A, column)
            row = rows[index]
            if row_match[row] == 0
                row_match[row] = column
                column_match[column] = row
                break
            end
        end
    end
    visited = zeros(Int, size(A, 1))
    stack_columns = Int[]
    stack_positions = Int[]
    stack_rows = Int[]
    for root in 1:N
        if column_match[root] != 0
            continue
        end
        empty!(stack_columns)
        empty!(stack_positions)
        empty!(stack_rows)
        push!(stack_columns, root)
        push!(stack_positions, A.colptr[root])
        found = false
        while !isempty(stack_columns)
            column = stack_columns[end]
            position = stack_positions[end]
            last_position = A.colptr[column + 1] - 1
            advanced = false
            while position <= last_position
                row = rows[position]
                position += 1
                if visited[row] == root
                    continue
                end
                visited[row] = root
                stack_positions[end] = position
                push!(stack_rows, row)
                if row_match[row] == 0
                    found = true
                else
                    next_column = row_match[row]
                    push!(stack_columns, next_column)
                    push!(stack_positions, A.colptr[next_column])
                    advanced = true
                end
                break
            end
            if found
                break
            end
            if !advanced
                # 이 열에서 더 갈 곳이 없다. 이 열로 들어온 행도 경로에서 뺀다.
                level = length(stack_columns)
                pop!(stack_columns)
                pop!(stack_positions)
                if level > 1
                    pop!(stack_rows)
                end
            end
        end
        if !found
            return nothing
        end
        for level in eachindex(stack_columns)
            row_match[stack_rows[level]] = stack_columns[level]
            column_match[stack_columns[level]] = stack_rows[level]
        end
    end
    return column_match
end

# ---------- Tarjan SCC (반복) ----------
function tarjan_blocks(row_major::SparseMatrixCSC, column_match)
    N = length(column_match)
    order = zeros(Int, N)
    low = zeros(Int, N)
    on_stack = falses(N)
    stack = Int[]
    blocks = Vector{Vector{Int}}()
    counter = 0
    call_nodes = Int[]
    call_positions = Int[]
    neighbors = rowvals(row_major)
    for start in 1:N
        if order[start] != 0
            continue
        end
        counter += 1
        order[start] = counter
        low[start] = counter
        push!(stack, start)
        on_stack[start] = true
        push!(call_nodes, start)
        push!(call_positions, row_major.colptr[column_match[start]])
        while !isempty(call_nodes)
            node = call_nodes[end]
            position = call_positions[end]
            row = column_match[node]
            if position < row_major.colptr[row + 1]
                call_positions[end] = position + 1
                neighbor = neighbors[position]
                if order[neighbor] == 0
                    counter += 1
                    order[neighbor] = counter
                    low[neighbor] = counter
                    push!(stack, neighbor)
                    on_stack[neighbor] = true
                    push!(call_nodes, neighbor)
                    push!(call_positions, row_major.colptr[column_match[neighbor]])
                elseif on_stack[neighbor]
                    low[node] = min(low[node], order[neighbor])
                end
            else
                pop!(call_nodes)
                pop!(call_positions)
                if !isempty(call_nodes)
                    parent = call_nodes[end]
                    low[parent] = min(low[parent], low[node])
                end
                if low[node] == order[node]
                    block = Int[]
                    while true
                        member = pop!(stack)
                        on_stack[member] = false
                        push!(block, member)
                        if member == node
                            break
                        end
                    end
                    push!(blocks, block)
                end
            end
        end
    end
    return blocks
end

# ---------- 블록별 분해와 풀이 ----------
mutable struct BLTBlock
    columns::Vector{Int}
    rows::Vector{Int}
    kind::Symbol
    pivot::Float64
    dense::Union{Nothing, NuriCore.LUFactorization}
    banded::Union{Nothing, NuriCore.BandedLUFactorization}
    permutation::Vector{Int}
    rhs::Vector{Float64}
    solution::Vector{Float64}
end

struct BLTSolver
    blocks::Vector{BLTBlock}
    matrix::SparseMatrixCSC{Float64, Int}
end

function blt_solver(pattern)
    column_match = maximum_matching(pattern)
    if column_match === nothing
        return nothing
    end
    row_major = copy(transpose(pattern))
    blocks = BLTBlock[]
    for columns in tarjan_blocks(row_major, column_match)
        rows = [column_match[c] for c in columns]
        k = length(columns)
        push!(blocks, BLTBlock(columns, rows, k == 1 ? :scalar : :dense, 0.0, nothing, nothing,
            collect(1:k), zeros(k), zeros(k)))
    end
    matrix = SparseMatrixCSC(size(pattern)..., copy(pattern.colptr), copy(rowvals(pattern)), zeros(nnz(pattern)))
    return BLTSolver(blocks, matrix)
end

function factorize_blocks!(solver::BLTSolver; banded_minimum=64)
    A = solver.matrix
    for block in solver.blocks
        if length(block.columns) == 1
            block.pivot = A[block.rows[1], block.columns[1]]
            if block.pivot == 0
                throw(ArgumentError("singular 1x1 block"))
            end
            continue
        end
        sub = A[block.rows, block.columns]
        k = size(sub, 1)
        if k >= banded_minimum
            pattern = sub .!= 0
            permutation = NuriCore.reverse_cuthill_mckee(SparseMatrixCSC{Float64, Int}(pattern))
            kl, ku = NuriCore.matrix_bandwidths(SparseMatrixCSC{Float64, Int}(pattern), permutation)
            if 2 * kl + ku + 1 < k ÷ 2
                block.kind = :banded
                block.permutation = permutation
                block.banded = NuriCore.banded_lu_factorize(sub[permutation, permutation], kl, ku)
                continue
            end
        end
        block.kind = :dense
        block.dense = NuriCore.lu_factorize(Matrix(sub))
    end
    return solver
end

function blt_solve!(step, residual, solver::BLTSolver, F)
    copyto!(residual, F)
    A = solver.matrix
    rows = rowvals(A)
    values = nonzeros(A)
    for block in solver.blocks
        if block.kind == :scalar
            column = block.columns[1]
            step[column] = residual[block.rows[1]] / block.pivot
        elseif block.kind == :dense
            for i in eachindex(block.rows)
                block.rhs[i] = residual[block.rows[i]]
            end
            NuriCore.lu_solve!(block.solution, block.dense, block.rhs)
            for i in eachindex(block.columns)
                step[block.columns[i]] = block.solution[i]
            end
        else
            permutation = block.permutation
            for i in eachindex(permutation)
                block.rhs[i] = residual[block.rows[permutation[i]]]
            end
            NuriCore.banded_lu_solve!(block.solution, block.banded, block.rhs)
            for i in eachindex(permutation)
                step[block.columns[permutation[i]]] = block.solution[i]
            end
        end
        # 이미 구한 미지수의 기여를 아직 풀지 않은 행의 잔차에서 뺀다.
        for column in block.columns
            delta = step[column]
            for index in nzrange(A, column)
                residual[rows[index]] -= values[index] * delta
            end
        end
    end
    return nothing
end

# ---------- 의존 구조 전파 ----------
function network_dependencies(block, pattern, solver)
    N = block.unknowns
    views = block.views
    row_components = [Int[] for row in 1:N]
    for (i, view) in enumerate(views)
        for node in view.nodes
            if node != 0
                push!(row_components[node], i)
            end
        end
        for k in view.internals
            push!(row_components[k], i)
        end
    end
    row_major = copy(transpose(pattern))
    z_states = Vector{Vector{Int}}(undef, N)
    z_inputs = Vector{Vector{Int}}(undef, N)
    in_block = zeros(Int, N)
    for (number, blt_block) in enumerate(solver.blocks)
        for column in blt_block.columns
            in_block[column] = number
        end
        states = Set{Int}()
        inputs = Set{Int}()
        for row in blt_block.rows
            for component in row_components[row]
                union!(states, views[component].states)
                union!(inputs, views[component].inputs)
            end
            for index in nzrange(row_major, row)
                column = rowvals(row_major)[index]
                if in_block[column] != number
                    union!(states, z_states[column])
                    union!(inputs, z_inputs[column])
                end
            end
        end
        sorted_states = sort!(collect(states))
        sorted_inputs = sort!(collect(inputs))
        for column in blt_block.columns
            z_states[column] = sorted_states
            z_inputs[column] = sorted_inputs
        end
    end
    state_rows = [Int[] for s in 1:length(block.initial)]
    input_rows = [Int[] for s in 1:length(block.initial)]
    output_states = [Int[] for y in 1:block.output_count]
    output_inputs = [Int[] for y in 1:block.output_count]
    for view in views
        if isempty(view.states) && isempty(view.outputs)
            continue
        end
        states = Set{Int}(view.states)
        inputs = Set{Int}(view.inputs)
        for node in view.nodes
            if node != 0
                union!(states, z_states[node])
                union!(inputs, z_inputs[node])
            end
        end
        for k in view.internals
            union!(states, z_states[k])
            union!(inputs, z_inputs[k])
        end
        sorted_states = sort!(collect(states))
        sorted_inputs = sort!(collect(inputs))
        for s in view.states
            state_rows[s] = sorted_states
            input_rows[s] = sorted_inputs
        end
        for y in view.outputs
            output_states[y] = sorted_states
            output_inputs[y] = sorted_inputs
        end
    end
    return state_rows, input_rows, output_states, output_inputs
end

# ---------- 시제품 블록 ----------
struct SparseNetworkBlock{B} <: NuriSystem.Block
    network::B
    solver::BLTSolver
    dependencies::Tuple
end

struct SparseWork
    z::Vector{Float64}
    F::Vector{Float64}
    residual::Vector{Float64}
    step::Vector{Float64}
end

function SparseNetworkBlock(network::PhysicalNetwork; banded_minimum=64)
    block = NetworkBlock(network)
    pattern = record_pattern(block)
    solver = blt_solver(pattern)
    writer = SparseWriter(solver.matrix, false)
    N = block.unknowns
    # 선형 회로망의 J는 상수다. 한 번 조립하고 분해한다.
    assemble!(zeros(N), writer, block, NetworkPoint(zeros(N), block.initial, zeros(block.input_count), 0.0), block.initial_modes)
    factorize_blocks!(solver; banded_minimum)
    return SparseNetworkBlock(block, solver, network_dependencies(block, pattern, solver))
end

NuriSystem.n_inputs(b::SparseNetworkBlock) = b.network.input_count
NuriSystem.n_outputs(b::SparseNetworkBlock) = b.network.output_count
NuriSystem.n_states(b::SparseNetworkBlock) = length(b.network.initial)
NuriSystem.initial_state(b::SparseNetworkBlock) = copy(b.network.initial)
NuriSystem.has_direct_feedthrough(b::SparseNetworkBlock) = b.network.input_count > 0
NuriSystem.derivative_dependencies(b::SparseNetworkBlock) = (b.dependencies[1], b.dependencies[2])
NuriSystem.output_dependencies(b::SparseNetworkBlock) = (b.dependencies[3], b.dependencies[4])

function NuriSystem.simulation_internal_state(b::SparseNetworkBlock)
    N = b.network.unknowns
    return SparseWork(zeros(N), zeros(N), zeros(N), zeros(N))
end

function sparse_solve!(work, b, x, u, t)
    fill!(work.z, 0.0)
    assemble!(work.F, NoJacobian(), b.network, NetworkPoint(work.z, x, u, t), b.network.initial_modes)
    blt_solve!(work.step, work.residual, b.solver, work.F)
    work.z .= .-work.step
    return nothing
end

function NuriSystem.simulation_derivatives!(dx, b::SparseNetworkBlock, x, u, t, work::SparseWork, workspace)
    sparse_solve!(work, b, x, u, t)
    NuriNetwork.visit_groups!(NuriNetwork.state_derivatives!, (dx,), b.network.groups, NetworkPoint(work.z, x, u, t), b.network.initial_modes)
    return nothing
end

function NuriSystem.simulation_output!(y, b::SparseNetworkBlock, x, u, t, work::SparseWork, workspace)
    sparse_solve!(work, b, x, u, t)
    NuriNetwork.visit_groups!(NuriNetwork.component_outputs!, (y,), b.network.groups, NetworkPoint(work.z, x, u, t), b.network.initial_modes)
    return nothing
end

function NuriSystem.derivatives!(dx, b::SparseNetworkBlock, x, u, t)
    return NuriSystem.simulation_derivatives!(dx, b, x, u, t, NuriSystem.simulation_internal_state(b), nothing)
end

function NuriSystem.outputs!(y, b::SparseNetworkBlock, x, u, t)
    return NuriSystem.simulation_output!(y, b, x, u, t, NuriSystem.simulation_internal_state(b), nothing)
end

# ---------- 시험 회로: 전기 RC 격자 (013 열 격자와 같은 식) ----------
# 절점 n×n, h = 1/(n+1), C = 1 F, 이웃·경계 저항 R = h² Ω, 경계는 접지 (0 V).
# v_ij(0) = 100 sin(π i h) sin(π j h) → v_ij(t) = v_ij(0) exp(−λ t).
# ambient_V = 300이면 경계를 300 V 직류 전원 절점 amb에 잇는다 (013 열 격자의 300 K와 같은 수).
function rc_grid_network(n; series_resistance_Ohm=0.0, ambient_V=0.0)
    h = 1 / (n + 1)
    resistance = h^2
    network = PhysicalNetwork()
    node(i, j) = "n$(i)_$(j)"
    boundary = ambient_V == 0 ? "ground" : "amb"
    if ambient_V != 0
        add_component!(network, "ambient", DCVoltageSource(ambient_V), "amb", "ground")
    end
    for j in 1:n, i in 1:n
        capacitor = Capacitor(; capacitance_F=1.0, series_resistance_Ohm,
            initial_voltage_V=ambient_V + 100 * sin(pi * i * h) * sin(pi * j * h))
        add_component!(network, "C$(i)_$(j)", capacitor, node(i, j), "ground")
    end
    for j in 1:n, i in 1:n
        if i < n
            add_component!(network, "Rx$(i)_$(j)", Resistor(resistance), node(i, j), node(i + 1, j))
        end
        if j < n
            add_component!(network, "Ry$(i)_$(j)", Resistor(resistance), node(i, j), node(i, j + 1))
        end
        if i == 1
            add_component!(network, "Bw$(j)", Resistor(resistance), node(i, j), boundary)
        end
        if i == n
            add_component!(network, "Be$(j)", Resistor(resistance), node(i, j), boundary)
        end
        if j == 1
            add_component!(network, "Bs$(i)", Resistor(resistance), node(i, j), boundary)
        end
        if j == n
            add_component!(network, "Bn$(i)", Resistor(resistance), node(i, j), boundary)
        end
    end
    for j in 1:n, i in 1:n
        add_component!(network, "V$(i)_$(j)", VoltageSensor(), node(i, j), "ground")
    end
    return network
end

# ESR r가 있으면 같은 고유벡터의 감쇠율이 μ/(1 + r μ)가 된다 (e = x + r q, q = C dx/dt, R = h², C = 1).
# 센서는 절점 전압 e = x/(1 + r μ)를 읽는다.
function rc_grid_scd(result, name, n; t_end_s=0.1, series_resistance_Ohm=0.0, ambient_V=0.0)
    h = 1 / (n + 1)
    mu = (8 / h^2) * sin(pi * h / 2)^2
    decay = exp(-mu / (1 + series_resistance_Ohm * mu) * t_end_s)
    final = result.outputs[name][:, end]
    worst = 0.0
    for j in 1:n, i in 1:n
        exact = 100 * sin(pi * i * h) * sin(pi * j * h) * decay / (1 + series_resistance_Ohm * mu)
        worst = max(worst, abs(final[i + (j - 1) * n] - ambient_V - exact) / abs(exact))
    end
    return -log10(worst)
end

if abspath(PROGRAM_FILE) == @__FILE__
    include(joinpath(@__DIR__, "..", "..", "benchmarks", "system_speed_models.jl"))
    # 1. 작은 회로: 조밀 경로와 같은 답인지 본다.
    for n in (3, 5)
        network = rc_grid_network(n; series_resistance_Ohm=0.01)
        dense = NetworkBlock(network)
        sparse_block = SparseNetworkBlock(network; banded_minimum=4)
        x = dense.initial .+ 0.1
        dx_dense = zeros(length(x))
        dx_sparse = zeros(length(x))
        NuriSystem.derivatives!(dx_dense, dense, x, Float64[], 0.0)
        NuriSystem.derivatives!(dx_sparse, sparse_block, x, Float64[], 0.0)
        kinds = [b.kind for b in sparse_block.solver.blocks]
        @printf("check n=%d ESR=0.01: max|dx diff|/max|dx| = %.2e, blocks=%d, largest=%d, kinds=%s\n", n,
            maximum(abs, dx_dense - dx_sparse) / maximum(abs, dx_dense), length(kinds),
            maximum(length(b.columns) for b in sparse_block.solver.blocks), unique(kinds))
    end
    # 2. 의존 구조: 5×5 격자의 구조 원소 수 (열 격자는 105).
    system = BlockSystem()
    add_block!(system, "grid", SparseNetworkBlock(rc_grid_network(5)))
    states, _ = NuriSystem.derivative_dependencies(system.blocks[1])
    println("pattern nnz 5x5 = ", sum(length, states))
    # 3. 속도: 같은 허용 오차의 BDF 풀이 시간 (RC 격자 희소 코어 ↔ 013 열 격자).
    sizes = isempty(ARGS) ? [10, 30] : parse.(Int, ARGS)
    for n in sizes
        for esr in (n > 10 ? (0.0,) : (0.0, 1e-3))
            build_s = @elapsed (net_system = BlockSystem(); add_block!(net_system, "grid", SparseNetworkBlock(rc_grid_network(n; series_resistance_Ohm=esr, ambient_V=300.0))))
            block = net_system.blocks[1]
            block_sizes = [length(b.columns) for b in block.solver.blocks]
            println("  kinds: ", unique(b.kind for b in block.solver.blocks)); flush(stdout)
            heat = heat_grid_system(n)
            for tolerance in (1e-4, 1e-6, 1e-8)
                method = BDF(; relative_tolerance=tolerance, absolute_tolerance=tolerance)
                simulate(net_system, method; t_end=0.1, n_steps=1)
                simulate(heat, method; t_end=0.1, n_steps=1)
                net_s = minimum(@elapsed(simulate(net_system, method; t_end=0.1, n_steps=1)) for k in 1:3)
                heat_s = minimum(@elapsed(simulate(heat, method; t_end=0.1, n_steps=1)) for k in 1:3)
                net_scd = rc_grid_scd(simulate(net_system, method; t_end=0.1, n_steps=1), "grid", n; series_resistance_Ohm=esr, ambient_V=300.0)
                heat_scd = heat_grid_scd(simulate(heat, method; t_end=0.1, n_steps=1), n)
                @printf("n=%3d ESR=%.0e tol=%.0e build=%.3fs largest block=%5d | net %.5fs scd %.2f | heat %.5fs scd %.2f | ratio %.2f\n",
                    n, esr, tolerance, build_s, maximum(block_sizes), net_s, net_scd, heat_s, heat_scd, net_s / heat_s)
                flush(stdout)
            end
        end
    end
end
