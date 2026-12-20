# 옥트리 격자의 압력 방정식 ∇·(μ₀ ∇φ) = ∇·u: 희소 행렬 조립과 집합 다중격자 전처리 켤레 기울기법 (작업 107).
#
# 칸 c의 이산식 (칸 부피로 적분한 꼴):
#   Σ_f w_f (φ_n − φ_c) = Σ_f s_f u_f A_f,   w_f = μ₀_f A_f / d_f
# A_f는 면 넓이, d_f는 두 칸 중심의 축 방향 거리, s_f는 칸 c에서 본 바깥 법선 부호다.
# 굵은 칸과 가는 칸 사이 면도 같은 식을 쓴다 (가는 칸 면마다 한 항). 행렬이 대칭이라 켤레 기울기법을 쓸 수 있다.
# 영역 경계 면은 ∂φ/∂n = 0 (항 없음).

"""
    assemble_octree_laplacian(mesh, face_fraction; pressure_scheme=:two_point) -> SparseMatrixCSC

옥트리 칸 사이 대칭 행렬 A: A[c, n] = w_f, A[c, c] = −Σ w_f, w_f = μ₀_f A_f / d_f.
`:grouped` 실험에서는 개방 전환면의 네 가는 칸을 묶어 A = −4w bbᵀ 블록을 더한다. b는 굵은 칸 1, 가는 칸 각각 −1/4이다.
`:paired`는 마주 보는 두 면씩 −2w bbᵀ를 더한다. 두 가는 칸 계수는 각각 −1/2이다.
수정 면 질량의 역을 압력 차에 적용한 뒤 발산을 취한 식이다 (docs/reports/stable3d.md).
`face_fraction`은 면마다 μ₀ (몸 안 0, 유체 1)다.
"""
function assemble_octree_laplacian(mesh::OctreeFlowMesh, face_fraction::Vector{Float64}; pressure_scheme::Symbol=:two_point)
    groups = transition_faces(mesh,face_fraction,pressure_scheme)
    pressure_matrix(mesh,face_fraction,groups)
end

function pressure_matrix(mesh,face_fraction,groups)
    rows = Int[]
    columns = Int[]
    values = Float64[]
    count = cell_count(mesh)
    diagonal = zeros(count)
    for f in 1:face_count(mesh)
        lower = mesh.face_lower[f]
        upper = mesh.face_upper[f]
        if lower == 0 || upper == 0
            continue
        end
        weight = face_fraction[f] * mesh.face_area[f] / mesh.face_distance[f]
        if weight == 0
            continue
        end
        push!(rows, lower)
        push!(columns, upper)
        push!(values, weight)
        push!(rows, upper)
        push!(columns, lower)
        push!(values, weight)
        diagonal[lower] -= weight
        diagonal[upper] -= weight
        if groups!==nothing && haskey(groups,f)
            # 가는 칸의 -w φᵢ를 -w Σφⱼ/k로 바꾼다. 굵은 칸 행은 그대로다.
            # 이 묶음의 -A 에너지는 kw(φ굵음−가는칸평균)²이다. k는 4 또는 2다.
            fine = mesh.sizes[lower]<mesh.sizes[upper] ? lower : upper
            diagonal[fine] += weight
            fine_cells = groups[f]
            for neighbor in fine_cells
                push!(rows,fine)
                push!(columns,neighbor)
                push!(values,-weight/length(fine_cells))
            end
        end
    end
    for c in 1:count
        push!(rows, c)
        push!(columns, c)
        push!(values, diagonal[c])
    end
    return sparse(rows, columns, values, count, count)
end

"""
    AggregationLevel

집합 다중격자 한 층: 행렬 `matrix`, 대각 `diagonal`, 아래 (가는) 층에서 이 층으로 묶는 번호 `aggregate`
(가는 칸 i → 이 층 칸 aggregate[i]), 풀이·오른쪽·잔차 배열.
"""
struct AggregationLevel
    matrix::SparseMatrixCSC{Float64, Int}
    diagonal::Vector{Float64}
    aggregate::Vector{Int}
    solution::Vector{Float64}
    source::Vector{Float64}
    residual::Vector{Float64}
end

"""
    OctreePoisson

옥트리 압력 풀이기: 가는 층 행렬과 집합 다중격자 층, 가장 거친 층의 밀집 분해, 켤레 기울기법 작업 배열.
`active[c]`는 칸 c가 다른 칸과 이어졌는지 (몸 안에 갇힌 칸은 거짓)다.
"""
struct OctreePoisson
    levels::Vector{AggregationLevel}
    coarsest_factor::Any
    active::BitVector
    smoothing::Int
    scratch::NTuple{4,Vector{Float64}}
    transitions::Union{Nothing,TransitionFaces,PairedFaces}
end

"""
    OctreePoisson(mesh, face_fraction; smoothing=2, coarsest_size=400, pressure_scheme=:two_point) -> OctreePoisson

집합 다중격자 (aggregation multigrid)를 만든다. 묶음 규칙은 옥트리 구조를 따른다:
지금 층에서 가장 깊은 단계 m의 칸을 부모 (단계 m − 1)끼리 묶고, 나머지 칸은 그대로 둔다.
거친 층 행렬은 A_c = ½ Pᵀ A P이다 (P는 묶음 행렬). ½은 칸 크기가 두 배가 될 때 면 전도도 A/d가 두 배가
되는 것을 맞춘다 (균일 격자의 거친 층 계수 L_c = ½ Σ L과 같다).
뿌리 단계 아래로는 뿌리 칸을 2 × 2 × 2씩 묶는다 (단계 −1, −2, …).
칸 수가 `coarsest_size` 이하가 되거나 더 묶이지 않으면 멈추고, 가장 거친 층은 밀집 분해로 푼다.
"""
function OctreePoisson(mesh::OctreeFlowMesh, face_fraction::Vector{Float64}; smoothing::Integer=2, coarsest_size::Integer=400,
                       pressure_scheme::Symbol=:two_point)
    groups = transition_faces(mesh,face_fraction,pressure_scheme)
    matrix = pressure_matrix(mesh,face_fraction,groups)
    diagonal = Vector(diag(matrix))
    active = BitVector(abs.(diagonal) .> 1e-14)
    count = cell_count(mesh)
    levels = [AggregationLevel(matrix, diagonal, collect(1:count), zeros(count), zeros(count), zeros(count))]
    node_keys = copy(mesh.keys)
    while length(node_keys) > coarsest_size
        # 뿌리 단계 (0) 아래로도 묶는다: 단계 −1, −2, …는 뿌리 칸 2 × 2 × 2 묶음이다.
        deepest = maximum(key.level for key in node_keys)
        coarse_index = Dict{OctreeKey, Int}()
        coarse_keys = OctreeKey[]
        aggregate = zeros(Int, length(node_keys))
        for (i, key) in enumerate(node_keys)
            parent = key.level == deepest ? OctreeKey(key.level - 1, key.i >> 1, key.j >> 1, key.k >> 1) : key
            found = get(coarse_index, parent, 0)
            if found == 0
                push!(coarse_keys, parent)
                found = length(coarse_keys)
                coarse_index[parent] = found
            end
            aggregate[i] = found
        end
        fine = levels[end].matrix
        prolongation = sparse(collect(1:length(node_keys)), aggregate, ones(length(node_keys)), length(node_keys), length(coarse_keys))
        coarse = 0.5 * (transpose(prolongation) * fine * prolongation)
        coarse_count = length(coarse_keys)
        push!(levels, AggregationLevel(coarse, Vector(diag(coarse)), aggregate, zeros(coarse_count), zeros(coarse_count), zeros(coarse_count)))
        if length(coarse_keys) == length(node_keys)
            break
        end
        node_keys = coarse_keys
    end
    coarsest = levels[end].matrix
    # 가장 거친 층: −A는 양의 준정부호 (상수가 영공간). 몸 안에 갇힌 칸 (대각 0)은 단위 행으로 두고,
    # 작은 이동으로 정칙으로 만들어 분해한다. 풀 때 오른쪽과 해의 평균을 빼서 영공간 성분이 커지지 않게 한다.
    scale = maximum(abs, levels[end].diagonal)
    dense = -Matrix(coarsest)
    for i in 1:size(dense, 1)
        if abs(dense[i, i]) < 1e-14 * scale
            dense[i, i] = scale
        end
    end
    dense += (1e-8 * scale) * I
    factor = cholesky(Symmetric(dense); check=false)
    if !issuccess(factor)
        factor = lu(dense)
    end
    return OctreePoisson(levels, factor, active, Int(smoothing), ntuple(i -> zeros(length(active)),4),groups)
end

# 대칭 Gauss–Seidel 한 번 (앞으로 또는 뒤로). 행렬이 대칭이라 열 c를 행 c로 읽는다.
function gauss_seidel_sweep!(level::AggregationLevel, forward::Bool)
    matrix = level.matrix
    values = nonzeros(matrix)
    row_index = rowvals(matrix)
    order = forward ? (1:size(matrix, 2)) : (size(matrix, 2):-1:1)
    for c in order
        diagonal = level.diagonal[c]
        if abs(diagonal) < 1e-14
            continue
        end
        off_diagonal = 0.0
        for position in nzrange(matrix, c)
            row = row_index[position]
            if row != c
                off_diagonal += values[position] * level.solution[row]
            end
        end
        level.solution[c] = (level.source[c] - off_diagonal) / diagonal
    end
    return level
end

# V 순환 (층 번호 number에서): 앞 Gauss–Seidel, 잔차 모으기, 거친 층 보정, 뒤 Gauss–Seidel.
function octree_v_cycle!(poisson::OctreePoisson, number::Integer)
    level = poisson.levels[number]
    if number == length(poisson.levels)
        # A x = b ⇔ (−A) x = −b. 활성 칸 (대각 ≠ 0)의 오른쪽 평균을 빼고 풀고, 해의 평균도 뺀다.
        active = abs.(level.diagonal) .> 1e-14 * maximum(abs, level.diagonal)
        source_mean = sum(level.source[active]) / max(count(active), 1)
        right = [active[i] ? source_mean - level.source[i] : 0.0 for i in eachindex(level.source)]
        level.solution .= poisson.coarsest_factor \ right
        solution_mean = sum(level.solution[active]) / max(count(active), 1)
        for i in eachindex(level.solution)
            level.solution[i] = active[i] ? level.solution[i] - solution_mean : 0.0
        end
        return level
    end
    for _ in 1:poisson.smoothing
        gauss_seidel_sweep!(level, true)
    end
    mul!(level.residual, level.matrix, level.solution)
    level.residual .= level.source .- level.residual
    coarse = poisson.levels[number + 1]
    coarse.source .= 0.0
    for i in eachindex(coarse.aggregate)
        coarse.source[coarse.aggregate[i]] += level.residual[i]
    end
    coarse.solution .= 0.0
    octree_v_cycle!(poisson, number + 1)
    for i in eachindex(coarse.aggregate)
        level.solution[i] += coarse.solution[coarse.aggregate[i]]
    end
    for _ in 1:poisson.smoothing
        gauss_seidel_sweep!(level, false)
    end
    return level
end

function octree_precondition!(poisson::OctreePoisson, output, input)
    finest = poisson.levels[1]
    finest.source .= input
    finest.solution .= 0.0
    octree_v_cycle!(poisson, 1)
    output .= finest.solution
    for c in eachindex(output)
        if !poisson.active[c]
            output[c] = 0.0
        end
    end
    return output
end

"""
    solve_octree_poisson!(poisson, solution, source; tolerance, max_iterations=300) -> (iterations, residual)

전처리 켤레 기울기법 (전처리 = 집합 다중격자 V 순환 한 번). 모든 경계가 Neumann이므로 활성 칸의 오른쪽 평균을 뺀다.
잔차 max |b − Aφ| ≤ `tolerance`에서 멈춘다. `solution`은 초기 추정값이며 결과로 덮어쓴다.
"""
function solve_octree_poisson!(poisson::OctreePoisson, solution, source; tolerance::Real, max_iterations::Integer=300)
    matrix = poisson.levels[1].matrix
    active = poisson.active
    # 영공간 제거: 활성 칸의 오른쪽 합 = 0 (부피 가중이 아니라 칸 단위 합: 행렬의 열 합이 0이므로)
    total = 0.0
    active_count = 0
    for c in eachindex(source)
        if active[c]
            total += source[c]
            active_count += 1
        end
    end
    mean = active_count > 0 ? total / active_count : 0.0
    for c in eachindex(source)
        source[c] = active[c] ? source[c] - mean : 0.0
    end
    # PCG의 네 작업 배열을 같은 압력 연산자에서 반복 사용한다.
    residual, preconditioned, direction, product = poisson.scratch
    mul!(product, matrix, solution)
    residual .= source .- product
    residual_norm = maximum(abs, residual)
    if residual_norm <= tolerance
        return (0, residual_norm)
    end
    octree_precondition!(poisson, preconditioned, residual)
    direction .= preconditioned
    rho = dot(residual, preconditioned)
    for iteration in 1:max_iterations
        mul!(product, matrix, direction)
        curvature = dot(direction, product)
        if curvature == 0
            return (iteration, residual_norm)
        end
        alpha = rho / curvature
        solution .+= alpha .* direction
        residual .-= alpha .* product
        residual_norm = maximum(abs, residual)
        if residual_norm <= tolerance
            return (iteration, residual_norm)
        end
        octree_precondition!(poisson, preconditioned, residual)
        rho_next = dot(residual, preconditioned)
        beta = rho_next / rho
        rho = rho_next
        direction .= preconditioned .+ beta .* direction
    end
    return (max_iterations, residual_norm)
end
