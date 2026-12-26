# 숨은 상태 제약 Wᵀ b = 0을 찾아 시간 미분한 식으로 대수 행을 바꾼다.

"""
    StructuralCheckCache(left_null, N)

Wᵀ J = 0 검사에서 W의 지지 행 S와 마지막 전체 검사의 J[S, :]를 보관한다.
처음에는 N열의 저장 공간을 0으로 채우고 검사 건너뛰기를 허용하지 않는다.
"""
struct StructuralCheckCache
    support_rows::Vector{Int}
    checked_support_jacobian::Matrix{Float64}
    skip_allowed::Base.RefValue{Bool}
end

function StructuralCheckCache(left_null, N)
    support_rows = structural_support(left_null)
    return StructuralCheckCache(support_rows, zeros(length(support_rows), N), Ref(false))
end

"""
    DependentStateReduction

줄인 식에 필요한 값을 모드를 준비할 때 한 번 구해 보관한다.

- `left_null`: 미분한 제약에 쓰는 상태 제약 조합 W_s (N × (k − m)). 겹친 제약이 없으면 W 전체다.
- `full_left_null`: J의 왼쪽 영공간 바탕 W 전체 (N × k). 비선형 회로망에서 Wᵀ J(z) = 0 검사에 쓴다.
- `identity_rows`: 겹친 제약 m개가 정하지 못하는 방향 V의 전치 Vᵀ (m × N). 행 Vᵀ z = 0을 더한다.
- `keep_rows`: 지우지 않고 남기는 J의 행 번호 (N − k개).
- `constraint_rows`: 미분한 제약의 행 W_sᵀ B_x D ((k − m) × N). D가 바뀔 때만 다시 곱한다.
- `structural_cache`: 비선형 회로망에서 Wᵀ J(z) = 0의 전체 검사 결과를 재사용하는 기억이다.
"""
struct DependentStateReduction
    left_null::Matrix{Float64}
    full_left_null::Matrix{Float64}
    identity_rows::Matrix{Float64}
    keep_rows::Vector{Int}
    state_matrix::Matrix{Float64}
    constraint_states::Matrix{Float64}
    derivative_matrix::Matrix{Float64}
    constraint_rows::Matrix{Float64}
    zero_z::Vector{Float64}
    offset_derivative::Vector{Float64}
    derivative_sample::Vector{Float64}
    constraint_rate::Vector{Float64}
    newton_step::Vector{Float64}
    structural_cache::StructuralCheckCache
end

# 가짜 영공간 벡터가 보이면 차례로 쓰는 QR 상대 허용 오차다 (첫 시도는 null_space 기본값 1e-10).
const DEPENDENT_STATE_RETRY_TOLERANCES = (1e-12, 1e-14)

"""
    null_vectors_cancel(scaled, basis)

영공간 바탕의 각 벡터 w가 척도를 맞춘 행렬 Ĵ의 모든 열 j에서 상쇄되는지 검사한다.

    |Σᵢ wᵢ Ĵᵢⱼ| ≤ 1e-9 Σᵢ |wᵢ Ĵᵢⱼ| + 1e-15

진짜 제약 (병렬 커패시터, 잠긴 클러치)은 크기가 비슷한 항들이 서로 지워진다. 허용 오차 때문에 생긴 가짜 벡터는
작은 항 하나 (예: 큰 저항의 전도도 1/R)가 홀로 남아 이 검사를 통과하지 못한다. 이 판정은 행·열 척도와 관계없다.
"""
function null_vectors_cancel(scaled, basis)
    for vector in axes(basis, 2), column in axes(scaled, 2)
        total = 0.0
        magnitude = 0.0
        for row in axes(scaled, 1)
            contribution = basis[row, vector] * scaled[row, column]
            total += contribution
            magnitude += abs(contribution)
        end
        if abs(total) > 1e-9 * magnitude + 1e-15
            return false
        end
    end
    return true
end

"""
    maximum_scaled(jacobian) -> (scaled, row_divisors)

행을 그 행의 최대 절댓값으로 나누고, 이어서 열을 그 열의 최대 절댓값으로 나눈 Ĵ와 행 제수를 돌려준다.
0인 행과 열은 그대로 둔다.
"""
function maximum_scaled(jacobian)
    scaled = copy(jacobian)
    row_divisors = ones(size(scaled, 1))
    for row in axes(scaled, 1)
        row_scale = 0.0
        for column in axes(scaled, 2)
            row_scale = max(row_scale, abs(scaled[row, column]))
        end
        if row_scale != 0.0
            row_divisors[row] = row_scale
            for column in axes(scaled, 2)
                scaled[row, column] /= row_scale
            end
        end
    end
    for column in axes(scaled, 2)
        column_scale = 0.0
        for row in axes(scaled, 1)
            column_scale = max(column_scale, abs(scaled[row, column]))
        end
        if column_scale != 0.0
            for row in axes(scaled, 1)
                scaled[row, column] /= column_scale
            end
        end
    end
    return scaled, row_divisors
end

"""
    matching_scaled(jacobian) -> (scaled, row_divisors)

최대곱 매칭 척도 (`NuriCore.matching_scaling`)로 Ĵ = diag(r) J diag(c)를 만든다.
모든 항이 1 이하이고 매칭된 항은 1이다. 행 제수는 1/rᵢ다.
"""
function matching_scaled(jacobian)
    row_scales, column_scales = NuriCore.matching_scaling(jacobian)
    scaled = similar(jacobian)
    for column in axes(jacobian, 2), row in axes(jacobian, 1)
        scaled[row, column] = row_scales[row] * jacobian[row, column] * column_scales[column]
    end
    return scaled, 1 ./ row_scales
end

"""
    structurally_nonsingular(jacobian)

0이 아닌 항을 간선으로 본 이분 그래프에 완전 매칭이 있는지 검사한다 (`NuriCore.maximum_matching`).
"""
function structurally_nonsingular(jacobian)
    column_match = NuriCore.maximum_matching(sparse(jacobian))
    return all(>(0), column_match)
end

# 영공간 벡터에서 가장 큰 성분의 이 배보다 작은 성분은 제약에 속하지 않는 식일 수 있다.
const FOREIGN_COMPONENT_RATIO = 1e-4

"""
    drop_foreign_components(scaled, basis)

제약과 관계없는 식의 작은 성분을 0으로 바꾼 바탕을 돌려준다. 영공간이 아닌데도 특이값이 1e-11쯤인 방향이 있으면
(유량이 0인 2상 유체 관) QR의 반올림 때문에 그 방향이 영공간 벡터에 1e-6쯤 섞인다. 그러면 관계없는 입력이 제약을
움직이는 것으로 보인다. 지운 뒤에도 `null_vectors_cancel`을 통과할 때만 바꾼다. 진짜 제약에 필요한 작은 성분을
지우면 어떤 열이 상쇄되지 않아 통과하지 못한다.
"""
function drop_foreign_components(scaled, basis)
    cleaned = copy(basis)
    for vector in axes(basis, 2)
        largest = 0.0
        for row in axes(basis, 1)
            largest = max(largest, abs(basis[row, vector]))
        end
        for row in axes(basis, 1)
            if abs(basis[row, vector]) < FOREIGN_COMPONENT_RATIO * largest
                cleaned[row, vector] = 0.0
            end
        end
    end
    if null_vectors_cancel(scaled, cleaned)
        return cleaned
    end
    return basis
end

"""
    left_null_space(jacobian)

J의 왼쪽 영공간 바탕 W (Wᵀ J = 0)를 구한다. 척도를 맞춘 Ĵ = R J C에서 QR 열 피벗 (상대 허용 오차 1e-10)으로
Ĵᵀ의 영공간 W₀를 구하고 W = R W₀로 되돌린다.

1. 먼저 행·열 최대 절댓값 맞춤 (`maximum_scaled`)을 쓴다.
2. 이 맞춤은 작은 항이 매칭에 꼭 필요할 때 그 항을 키우지 못한다. 예: 유량 센서 (계수 1)와 큰 저항 (전도도 1/R)이
   같은 행·열에 있으면 1/R이 1e-10보다 작아져 가짜 벡터가 생긴다. 그래서 영공간이 비어 있지 않고 J가 구조적으로
   정칙이면 최대곱 매칭 척도 (`matching_scaled`)로 다시 구한다. 이 척도에서 위 예의 조건수는 R과 관계없다.
   구조적으로 정칙인 진짜 제약 (땅과 떨어진 병렬 커패시터)은 수치적으로 특이하므로 이 척도에서도 남는다.
3. 그래도 통과하지 못하면 (구조적 특이와 작은 항이 함께 있을 때) 허용 오차를 1e-12, 1e-14로 낮춰 다시 구한다.
   진짜 제약은 반올림 크기 (≈1e-16)의 피벗을 가지므로 남는다. 모두 실패하면 마지막 (1e-14) 바탕을 쓴다.
4. 바탕에 섞인 작은 성분을 지운다 (`drop_foreign_components`).
"""
function left_null_space(jacobian)
    scaled, row_divisors = maximum_scaled(jacobian)
    left_null = NuriCore.null_space(transpose(scaled))
    if size(left_null, 2) > 0
        if structurally_nonsingular(jacobian)
            scaled, row_divisors = matching_scaled(jacobian)
            left_null = NuriCore.null_space(transpose(scaled))
        end
    end
    for tolerance in DEPENDENT_STATE_RETRY_TOLERANCES
        if null_vectors_cancel(scaled, left_null)
            break
        end
        left_null = NuriCore.null_space(transpose(scaled); relative_tolerance=tolerance)
    end
    left_null = drop_foreign_components(scaled, left_null)
    # Ĵ = R J C의 영공간 바탕 W₀를 원래 식의 바탕 W = R W₀로 되돌린다.
    for column in axes(left_null, 2), row in axes(left_null, 1)
        left_null[row, column] /= row_divisors[row]
    end
    return left_null
end

function residual_partial!(matrix, sample, scratch_jacobian, offset_residual, block, modes, point, perturbed;
        step=1.0)
    for column in axes(matrix, 2)
        original = perturbed[column]
        perturbed[column] += step
        assemble_network!(sample, scratch_jacobian, block, point, modes)
        for row in axes(matrix, 1)
            # 섭동 크기로 나눠 편미분의 근삿값을 얻는다.
            matrix[row, column] = (sample[row] - offset_residual[row]) / step
        end
        perturbed[column] = original
    end
    return nothing
end

function derivative_partial!(matrix, sample, offset, block, modes, point)
    for column in axes(matrix, 2)
        original = point.z[column]
        point.z[column] = original + 1.0
        fill!(sample, 0.0)
        visit_groups!(state_derivatives!, (sample,), block.groups, point, modes)
        for row in axes(matrix, 1)
            matrix[row, column] = sample[row] - offset[row]
        end
        point.z[column] = original
    end
    return nothing
end

function input_constraint_message(block)
    message = "dependent states driven by inputs are not supported (input derivatives are unknown)"
    if any(component -> component isa MultibodyInterface, block.components)
        return message * "; set velocity_filter_s on the multibody interface (for example 1e-3 s)"
    end
    return message * "; set input_filter on the component that receives the signal (for example 1e-3 s)"
end

function check_input_constraints(left_null, input_matrix, block)
    tolerance = 1e-12 * max(1.0, maximum(abs, left_null; init=0.0) * maximum(abs, input_matrix; init=0.0))
    for column in axes(input_matrix, 2), constraint in axes(left_null, 2)
        value = 0.0
        for row in axes(left_null, 1)
            value += left_null[row, constraint] * input_matrix[row, column]
        end
        if abs(value) > tolerance
            throw(ArgumentError(input_constraint_message(block)))
        end
    end
    return nothing
end

# 다른 툴의 결과에서 옮긴 시작값이나 정상 상태 찾기의 걸음 (차분한 야코비안)은 구속에서 이만큼 벗어날 수 있다.
const CONSTRAINT_TOLERANCE = 1e-7

function check_state_constraints(left_null, offset_residual, t)
    for constraint in axes(left_null, 2)
        value = 0.0
        scale = 0.0
        for row in axes(left_null, 1)
            contribution = left_null[row, constraint] * offset_residual[row]
            value += contribution
            scale += abs(contribution)
        end
        if abs(value) > CONSTRAINT_TOLERANCE * max(1.0, scale)
            throw(ArgumentError("inconsistent dependent states at t = $t"))
        end
    end
    return nothing
end

function constraint_state_coefficients(left_null, state_matrix)
    constraint_states = zeros(size(left_null, 2), size(state_matrix, 2))
    for state_index in axes(state_matrix, 2), constraint in axes(left_null, 2)
        for row in axes(left_null, 1)
            constraint_states[constraint, state_index] += left_null[row, constraint] * state_matrix[row, state_index]
        end
    end
    return constraint_states
end

# 미분한 제약의 행 W_sᵀ B_x D를 다시 곱한다. 모드 준비와 D 갱신 때만 부른다.
function update_constraint_rows!(reduction)
    constraint_states = reduction.constraint_states
    derivative_matrix = reduction.derivative_matrix
    constraint_rows = reduction.constraint_rows
    for column in axes(constraint_rows, 2), constraint in axes(constraint_states, 1)
        value = 0.0
        for state_index in axes(derivative_matrix, 1)
            value += constraint_states[constraint, state_index] * derivative_matrix[state_index, column]
        end
        constraint_rows[constraint, column] = value
    end
    return nothing
end

function reduced_coefficients!(coefficients, jacobian, reduction)
    keep_rows = reduction.keep_rows
    constraint_rows = reduction.constraint_rows
    for column in axes(jacobian, 2), row in eachindex(keep_rows)
        coefficients[row, column] = jacobian[keep_rows[row], column]
    end
    # 미리 곱해 둔 제약 행 W_sᵀ B_x D를 옮긴다.
    for column in axes(jacobian, 2), constraint in axes(constraint_rows, 1)
        coefficients[length(keep_rows) + constraint, column] = constraint_rows[constraint, column]
    end
    # 겹친 제약의 행: Vᵀ z = 0. 정해지지 않는 방향의 성분을 0으로 둔다.
    first_identity_row = length(keep_rows) + size(constraint_rows, 1)
    identity_rows = reduction.identity_rows
    for column in axes(jacobian, 2), identity in axes(identity_rows, 1)
        coefficients[first_identity_row + identity, column] = identity_rows[identity, column]
    end
    return nothing
end

"""
    refresh_dependent_coefficients!(work, block, zero_point, reduction)

숨은 제약 Wᵀ b(x) = 0이 x에 대해 일차라고 가정한다.
모드 준비 때의 Wᵀ B_x에 현재 상태의 D = ∂ẋ/∂z를 곱해 제약 행을 다시 만들고 분해한다.
일관성은 모드를 준비할 때 검사한다.
"""
function refresh_dependent_coefficients!(work, block, zero_point, reduction)
    # 갱신 중 오류가 나면 다음 호출에서 모드를 다시 준비한다.
    work.factorized = false
    derivative_partial!(reduction.derivative_matrix, reduction.derivative_sample,
        reduction.offset_derivative, block, work.modes, zero_point)
    update_constraint_rows!(reduction)
    reduced_coefficients!(work.factorization.coefficients, work.jacobian, reduction)
    factorize_network_coefficients!(work, block, zero_point.t)
    copyto!(work.reduction_x, zero_point.x)
    work.factorization_count += 1
    work.factorized = true
    return nothing
end

# 겹친 제약을 찾는 상대 허용 오차. 첫 값으로 줄인 식이 특이할 때만 다음 값을 쓴다.
const OVERLAP_RETRY_TOLERANCES = (1e-10, 1e-8, 1e-6)

# 허용 오차 tolerance로 겹친 조합 α (Cᵀ α = 0)를 찾고 줄인 식의 자료를 만든다.
function overlap_reduction(work, block, point, left_null, keep_rows, all_constraint_states, state_matrix,
        derivative_matrix, zero_z, offset_derivative, derivative_sample, sample, N, tolerance)
    overlap_combinations = NuriCore.null_space(transpose(all_constraint_states); relative_tolerance=tolerance)
    overlap_count = size(overlap_combinations, 2)
    state_left_null = left_null
    if overlap_count > 0
        # 미분한 제약에는 α와 직교하는 조합 W_s = W · null(αᵀ)만 쓴다.
        state_combinations = NuriCore.null_space(transpose(overlap_combinations))
        state_left_null = left_null * state_combinations
    end
    constraint_states = constraint_state_coefficients(state_left_null, state_matrix)
    constraint_rows = zeros(size(constraint_states, 1), N)
    reduction = DependentStateReduction(state_left_null, left_null, zeros(0, N), keep_rows, state_matrix,
        constraint_states, derivative_matrix, constraint_rows, zero_z, offset_derivative, derivative_sample, sample, zeros(N),
        StructuralCheckCache(left_null, N))
    update_constraint_rows!(reduction)
    if overlap_count > 0
        reduction = add_overlap_rows(reduction, work, block, point, overlap_count)
    end
    return reduction
end

"""
    prepare_dependent_states(work, block, point, left_null)

J의 왼쪽 영공간 W (`left_null`, Wᵀ J = 0)로 숨은 제약을 찾아 시간 미분한 식으로 대수 행을 바꾼다.

    F(z; x, u, t) = 0,   Wᵀ F = Wᵀ b(x, u, t) = 0   →   Wᵀ (B_x ẋ(z) + b_t) = 0

W의 독립 열에 해당하는 J의 행 k개를 지우고 미분한 제약 k개를 넣는다.

비선형 회로망에서도 W 안의 제약 Wᵀ b가 상태에 대해 일차이면 준비할 수 있다. 일차성은 Wᵀ B_x를
두 섭동 크기 (1과 1e-3)로 구해 비교한다. 다르면 제약을 매번 다시 미분하는 풀이 (`VaryingConstraintReduction`)로 넘긴다.

겹친 제약: 병렬로 잠긴 클러치 둘은 같은 제약 ω_a − ω_b = 0을 두 번 준다. W의 어떤 조합 α는
상태 계수가 0이라 (Cᵀ α = 0, C = Wᵀ B_x) Wᵀ F ≡ 0이고, 미분해도 새 식이 생기지 않는다. 이 조합이 m개이면
미분한 제약은 W_s = W · null(αᵀ) (k − m개)만 쓰고, 줄인 행렬 [J_keep; W_sᵀ B_x D]의 오른쪽 영공간 V (N × m)가
정하지 못하는 방향이다. 행 Vᵀ z = 0을 더해 그 방향의 성분을 0으로 둔다. 병렬 클러치 둘의 토크 차가 0이 되어
토크를 똑같이 나눈다. Simscape도 같다. V에 절점 성분이 있으면 (땅에 연결되지 않은 섬)
`singular_network` 오류다. 내부 미지수 (토크, 반력)만 정해지지 않을 때 허용한다.
"""
@noinline function prepare_dependent_states(work, block, point, left_null)
    constraint_count = size(left_null, 2)
    N = length(work.z)
    zero_z = zeros(N)
    x = collect(point.x)
    u = collect(point.u)
    zero_point = NetworkPoint(zero_z, x, u, point.t)
    scratch_jacobian = similar(work.jacobian)
    offset_residual = zeros(N)
    sample = similar(offset_residual)
    assemble_network!(offset_residual, scratch_jacobian, block, zero_point, work.modes)
    if !block.linear && !all(isfinite, offset_residual)
        # 2상 유체처럼 압력 0에서 값이 없는 식이 있으면 지금의 대수 미지수에서 편미분을 구한다.
        copyto!(zero_z, work.z)
        assemble_network!(offset_residual, scratch_jacobian, block, zero_point, work.modes)
    end
    # 선형 식의 편미분은 대수 미지수 0에서 단위 차분으로 구한다.
    state_matrix = zeros(N, length(x))
    residual_partial!(state_matrix, sample, scratch_jacobian, offset_residual, block, work.modes, zero_point, x)
    offset_derivative = zeros(length(x))
    visit_groups!(state_derivatives!, (offset_derivative,), block.groups, zero_point, work.modes)
    derivative_matrix = zeros(length(x), N)
    derivative_sample = similar(offset_derivative)
    derivative_partial!(derivative_matrix, derivative_sample, offset_derivative, block, work.modes, zero_point)
    input_matrix = zeros(N, length(u))
    residual_partial!(input_matrix, sample, scratch_jacobian, offset_residual, block, work.modes, zero_point, u)
    check_input_constraints(left_null, input_matrix, block)

    # Wᵀ의 독립 열에 해당하는 J의 행을 지운다.
    pivots, _ = NuriCore.qr_column_pivoted!(Matrix(transpose(left_null)), 0.0)
    keep_rows = setdiff(1:N, pivots[1:constraint_count])
    all_constraint_states = constraint_state_coefficients(left_null, state_matrix)
    if !block.linear
        is_linear_constraint = is_constraint_linear(all_constraint_states, left_null, sample, scratch_jacobian,
            offset_residual, block, work.modes, zero_point, x)
        if !is_linear_constraint || !is_combination_steady(work, block, point, left_null)
            return prepare_varying_constraints(work, block, point, left_null, state_matrix)
        end
    end

    # 겹친 제약: 상태 계수가 0인 조합 α (Cᵀ α = 0)를 찾는다. 없으면 (m = 0) W 전체를 그대로 쓴다.
    # 줄인 식이 특이하면 더 느슨한 허용 오차로 α를 다시 찾는다. W는 수치 영공간이라 C에 반올림보다 큰
    # 오차 (예: 클러치 셋이 잠긴 변속기에서 상대 7e-10)가 남아 겹친 조합을 놓칠 수 있다.
    reduction = nothing
    for (attempt, tolerance) in enumerate(OVERLAP_RETRY_TOLERANCES)
        reduction = overlap_reduction(work, block, point, left_null, keep_rows, all_constraint_states, state_matrix,
            derivative_matrix, zero_z, offset_derivative, derivative_sample, sample, N, tolerance)
        reduced_coefficients!(work.factorization.coefficients, work.jacobian, reduction)
        try
            factorize_network_coefficients!(work, block, point.t)
            break
        catch error
            if error isa ArgumentError && attempt < length(OVERLAP_RETRY_TOLERANCES)
                continue
            end
            rethrow()
        end
    end
    check_state_constraints(left_null, offset_residual, point.t)
    if block.state_dependent_coefficients
        work.reduction_x = x
    end
    return reduction
end

function solve_dependent_states!(work, block, point, reduction)
    offset_residual = work.residual
    zero_point = NetworkPoint(reduction.zero_z, point.x, point.u, point.t)
    assemble_network!(offset_residual, work.jacobian, block, zero_point, work.modes)
    offset = reduction.offset_derivative
    fill!(offset, 0.0)
    visit_groups!(state_derivatives!, (offset,), block.groups, zero_point, work.modes)
    if block.state_dependent_coefficients && point.x != work.reduction_x
        refresh_dependent_coefficients!(work, block, zero_point, reduction)
    end
    rate = reduction.constraint_rate
    fill!(rate, 0.0)
    visit_groups!(time_derivative!, (rate,), block.groups, zero_point, work.modes)

    # B_x d + b_t를 만든 뒤 Wᵀ를 곱해 미분한 제약의 우변을 얻는다.
    for state_index in eachindex(offset), row in eachindex(rate)
        rate[row] += reduction.state_matrix[row, state_index] * offset[state_index]
    end
    rhs = work.step
    keep_rows = reduction.keep_rows
    for row in eachindex(keep_rows)
        rhs[row] = -offset_residual[keep_rows[row]]
    end
    left_null = reduction.left_null
    for constraint in axes(left_null, 2)
        value = 0.0
        for row in eachindex(rate)
            value += left_null[row, constraint] * rate[row]
        end
        rhs[length(keep_rows) + constraint] = -value
    end
    # 겹친 제약의 행 Vᵀ z = 0의 오른쪽 변은 0이다.
    first_overlap_row = length(keep_rows) + size(left_null, 2)
    for overlap in axes(reduction.identity_rows, 1)
        rhs[first_overlap_row + overlap] = 0.0
    end
    NuriCore.lu_solve!(work.z, work.factorization, rhs)
    return nothing
end

# 행과 열의 크기를 맞춘 Â = R A C에서 오른쪽 영공간 V₀를 구하고 V = C V₀로 되돌린다. 멈춤 장치의 감쇠 1e6과 차축의 힘 1이
# 함께 있으면 맞추지 않은 A의 작은 특이값 (2e-13배)을 영공간으로 잘못 센다.
function scaled_right_null_space(matrix)
    scaled, row_divisors = maximum_scaled(matrix)
    basis = NuriCore.null_space(scaled)
    for column in axes(matrix, 2)
        divisor = maximum(row -> abs(matrix[row, column] / row_divisors[row]), axes(matrix, 1); init=0.0)
        if divisor != 0.0
            for vector in axes(basis, 2)
                basis[column, vector] /= divisor
            end
        end
    end
    for vector in axes(basis, 2)
        size = sqrt(sum(abs2, view(basis, :, vector)))
        for column in axes(basis, 1)
            basis[column, vector] /= size
        end
    end
    return basis
end

# 겹친 제약 m개가 있으면 줄인 행렬 [J_keep; W_sᵀ B_x D] ((N − m) × N)의 오른쪽 영공간 V (N × m)를 구해
# 행 Vᵀ z = 0을 더한 새 줄이기를 돌려준다.
# 병렬로 잠긴 클러치 둘이면 V는 두 토크를 반대로 바꾸는 방향이고, Vᵀ z = 0은 토크를 똑같이 나눈다 (Simscape와 같다).
function add_overlap_rows(reduction, work, block, point, overlap_count)
    N = length(work.z)
    partial = zeros(N - overlap_count, N)
    keep_rows = reduction.keep_rows
    for column in 1:N, row in eachindex(keep_rows)
        partial[row, column] = work.jacobian[keep_rows[row], column]
    end
    constraint_states = reduction.constraint_states
    derivative_matrix = reduction.derivative_matrix
    for column in 1:N, constraint in axes(constraint_states, 1)
        value = 0.0
        for state_index in axes(derivative_matrix, 1)
            value += constraint_states[constraint, state_index] * derivative_matrix[state_index, column]
        end
        partial[length(keep_rows) + constraint, column] = value
    end
    right_null = scaled_right_null_space(partial)
    if size(right_null, 2) != overlap_count
        singular_network(block, work.modes, point.t)
    end

    # 정해지지 않는 방향은 내부 미지수 (토크, 반력)만 가져야 한다.
    # 절점 성분이 있으면 땅에 연결되지 않은 섬이라 전위가 정해지지 않는다.
    node_count = 0
    for view in block.views
        node_count = max(node_count, maximum(view.nodes; init=0))
    end
    largest_component = maximum(abs, right_null; init=0.0)
    for column in axes(right_null, 2), row in 1:node_count
        if abs(right_null[row, column]) > 1e-9 * largest_component
            singular_network(block, work.modes, point.t)
        end
    end
    return DependentStateReduction(reduction.left_null, reduction.full_left_null, Matrix(transpose(right_null)),
        keep_rows, reduction.state_matrix, constraint_states, derivative_matrix, reduction.constraint_rows, reduction.zero_z,
        reduction.offset_derivative, reduction.derivative_sample, reduction.constraint_rate, reduction.newton_step,
        reduction.structural_cache)
end

# 비선형 회로망: 숨은 제약 Wᵀ b(x)가 x에 대해 일차인지 확인한다.
# Wᵀ B_x를 섭동 크기 1과 1e-3으로 구해 (둘 다 섭동 크기로 나눈 값) 최대 차이가 1e-6 max|Wᵀ B_x|를 넘으면 `false`다.
function is_constraint_linear(constraint_states, left_null, sample, scratch_jacobian, offset_residual,
        block, modes, zero_point, x)
    small_matrix = zeros(length(offset_residual), length(x))
    residual_partial!(small_matrix, sample, scratch_jacobian, offset_residual, block, modes, zero_point, x;
        step=1e-3)
    small_constraint_states = constraint_state_coefficients(left_null, small_matrix)
    largest = maximum(abs, constraint_states; init=0.0)
    for index in eachindex(constraint_states)
        if abs(constraint_states[index] - small_constraint_states[index]) > 1e-6 * largest
            return false
        end
    end
    return true
end

# 상태를 조금 (1 + |x|의 1e-3배) 옮겨도 W가 J의 왼쪽 영공간인지 본다. 캠의 계수 Y′(θ)처럼 J가 상태에 따라 바뀌면
# W도 바뀐다. 대수 미지수 0에서 보는 `is_constraint_linear`는 이것을 놓친다 (Y′(θ) ω는 ω = 0에서 늘 0이다).
function is_combination_steady(work, block, point, left_null)
    shifted_x = [value + 1e-3 * (1.0 + abs(value)) for value in point.x]
    jacobian = similar(work.jacobian)
    assemble_network!(similar(work.residual), jacobian, block, NetworkPoint(point.z, shifted_x, point.u, point.t), work.modes)
    return !all(isfinite, jacobian) || is_structural_null(left_null, jacobian)
end

"""
    structural_support(left_null) -> Vector{Int}

어느 열 c에서 |W[r,c]| > 1e-12 maxᵣ′ |W[r′,c]|인 행 r을 오름차순으로 반환한다.
모든 원소가 0인 열은 지지 행을 더하지 않는다.
"""
function structural_support(left_null)
    supported_rows = falses(size(left_null, 1))
    for constraint in axes(left_null, 2)
        weight = maximum(abs, view(left_null, :, constraint); init=0.0)
        threshold = 1e-12 * weight
        for row in axes(left_null, 1)
            if abs(left_null[row, constraint]) > threshold
                supported_rows[row] = true
            end
        end
    end
    return findall(supported_rows)
end

"""
    structural_check_needed(cache, jacobian) -> Bool

지난 전체 검사가 여유 있게 통과했고 모든 지지 행에서 J[r,j] = J_checked[r,j]이면
검사를 건너뛸 수 있으므로 `false`를 반환한다.
"""
function structural_check_needed(cache, jacobian)
    if !cache.skip_allowed[]
        return true
    end
    for column in axes(jacobian, 2)
        for (support_index, row) in enumerate(cache.support_rows)
            if cache.checked_support_jacobian[support_index, column] != jacobian[row, column]
                return true
            end
        end
    end
    return false
end

function structural_margin_holds(left_null, support_rows, jacobian)
    row_count = size(jacobian, 1)
    margin = 1e-9 - 2e-12 * row_count
    if margin <= 0.0
        return false
    end
    for constraint in axes(left_null, 2)
        weight = maximum(abs, view(left_null, :, constraint); init=0.0)
        for column in axes(jacobian, 2)
            product = 0.0
            largest = 0.0
            for row in support_rows
                product += left_null[row, constraint] * jacobian[row, column]
                largest = max(largest, abs(jacobian[row, column]))
            end
            if abs(product) <= margin * weight * largest
                continue
            end
            return false
        end
    end
    return true
end

"""
    check_structural_null_with_skip!(cache, left_null, jacobian, block, modes, t)

시각 t [s]의 전체 검사에서 |P_cj| > 1e-9 w_c L_j이면 실패한다.
여기서 P = Wᵀ J, w_c = maxᵣ |W[r,c]|, L_j = maxᵣ |J[r,j]|다.
지지 행 S의 부분합 P^S와 열 최대 L^S가 |P^S_cj| ≤ (1e-9 − 2e-12 n) w_c L^S_j를
만족하면 검사 결과를 재사용한다. n은 J의 행 수이며 여유 계수가 양수일 때만 허용한다.

지지 밖에서는 |W[r,c]| ≤ 1e-12 w_c이므로 |P^N_cj| ≤ n · 1e-12 w_c L_j다.
S의 J 값이 같으면 P^S와 L^S가 같고 L_j ≥ L^S_j다. 따라서
|P_cj| ≤ (1e-9 − 2e-12 n + 1e-12 n) w_c L_j ≤ 1e-9 w_c L_j다.
남은 1e-12 n의 여유가 부동소수점 반올림을 덮는다.
"""
function check_structural_null_with_skip!(cache, left_null, jacobian, block, modes, t)
    if !structural_null_holds!(cache, left_null, jacobian)
        throw_structural_null(block, modes, t)
    end
    return nothing
end

# 위 검사를 하고 결과를 `cache`에 적는다.
function structural_null_holds!(cache, left_null, jacobian)
    if !structural_check_needed(cache, jacobian)
        return true
    end
    cache.skip_allowed[] = false
    if !is_structural_null(left_null, jacobian)
        return false
    end
    for column in axes(jacobian, 2)
        for (support_index, row) in enumerate(cache.support_rows)
            cache.checked_support_jacobian[support_index, column] = jacobian[row, column]
        end
    end
    cache.skip_allowed[] = structural_margin_holds(left_null, cache.support_rows, jacobian)
    return true
end

"""
    check_structural_null(left_null, jacobian, block, modes, t)

비선형 회로망에서 숨은 제약 Wᵀ F가 대수 미지수 z에 기대지 않는지 확인한다.

    Wᵀ J(z) = 0   (열마다 |Σᵣ W_rc J_r,col| ≤ 1e-9 max|W_c| max|J_col|)

W는 모드를 준비할 때 구한 왼쪽 영공간이고 J는 현재 z의 Jacobian이다. 어긋나면
제약이 대수 미지수에 기대는 것이라 미분한 제약이 틀리므로 `ArgumentError`를 던진다.
"""
function check_structural_null(left_null, jacobian, block, modes, t)
    if !is_structural_null(left_null, jacobian)
        throw_structural_null(block, modes, t)
    end
    return nothing
end

@noinline function throw_structural_null(block, modes, t)
    throw(ArgumentError("dependent states whose constraint depends on algebraic unknowns are not supported " *
        "(t = $t): $(network_mode_labels(block, modes))"))
end

function is_structural_null(left_null, jacobian)
    for constraint in axes(left_null, 2)
        weight = maximum(abs, view(left_null, :, constraint); init=0.0)
        for column in axes(jacobian, 2)
            # 열 하나씩 합산해 작업 벡터를 없애고, 곱은 기존과 같은 행 순서로 더한다.
            product = 0.0
            largest = 0.0
            for row in axes(jacobian, 1)
                value = jacobian[row, column]
                largest = max(largest, abs(value))
                coefficient = left_null[row, constraint]
                if coefficient != 0.0
                    product += coefficient * value
                end
            end
            if abs(product) > 1e-9 * weight * largest
                return false
            end
        end
    end
    return true
end

"""
    solve_nonlinear_dependent_states!(work, block, point, reduction)

비선형 회로망에서 줄인 식

    F_keep(z) = 0,   W_sᵀ (B_x ẋ(z) + b_t) = 0,   Vᵀ z = 0

을 Newton 반복으로 푼다 (최대 200번). 마지막 식은 겹친 제약이 있을 때만 있다.
Jacobian은 [J_keep(z); W_sᵀ B_x D; Vᵀ]이고 (D = ∂ẋ/∂z, 준비할 때의 값) 반복마다 다시 분해한다.
첫 반복의 J(z)에 대해 Wᵀ J(z) = 0을 확인하며 지지 행이 같으면 여유 있는 검사 결과를 재사용한다.
어긋나면 W를 매번 다시 구하는 풀이 (`VaryingConstraintReduction`)로 바꾼다.
걸음 비율이 1이고 max|Δz| ≤ 1e-12 max(1, max|z|)이면 수렴이다. 200번 안에 수렴하지 않으면
`ConvergenceError`를 던진다.
"""
function solve_nonlinear_dependent_states!(work, block, point, reduction)
    zero_point = NetworkPoint(reduction.zero_z, point.x, point.u, point.t)
    # 시간에 직접 달린 항 b_t를 대수 미지수 0에서 구한다.
    time_rate = reduction.constraint_rate
    fill!(time_rate, 0.0)
    visit_groups!(time_derivative!, (time_rate,), block.groups, zero_point, work.modes)
    left_null = reduction.left_null
    keep_rows = reduction.keep_rows
    constraint_states = reduction.constraint_states
    identity_rows = reduction.identity_rows
    state_rate = reduction.offset_derivative
    step = reduction.newton_step
    first_overlap_row = length(keep_rows) + size(left_null, 2)
    last_step = Inf
    for iteration in 1:200
        assemble_network!(work.residual, work.jacobian, block, point, work.modes)
        if iteration == 1
            if !structural_null_holds!(reduction.structural_cache, reduction.full_left_null, work.jacobian)
                # W가 상태에 따라 바뀐다. 이 모드에서는 제약을 매번 다시 구해 푼다.
                left_null = left_null_space(work.jacobian)
                work.reduction = Base.invokelatest(prepare_varying_constraints, work, block, point, left_null, reduction.state_matrix)
                Base.invokelatest(solve_varying_constraints!, work, block, point, work.reduction)
                return nothing
            end
        end
        # 현재 z에서 상태 미분 ẋ(z)를 구한다.
        fill!(state_rate, 0.0)
        visit_groups!(state_derivatives!, (state_rate,), block.groups, point, work.modes)

        # 줄인 식의 잔차: 남긴 행의 F, 미분한 제약 Wᵀ_s (B_x ẋ + b_t), 겹친 제약 Vᵀ z.
        residual = work.step
        for row in eachindex(keep_rows)
            residual[row] = work.residual[keep_rows[row]]
        end
        for constraint in axes(left_null, 2)
            value = 0.0
            for row in eachindex(time_rate)
                value += left_null[row, constraint] * time_rate[row]
            end
            for state_index in eachindex(state_rate)
                value += constraint_states[constraint, state_index] * state_rate[state_index]
            end
            residual[length(keep_rows) + constraint] = value
        end
        for overlap in axes(identity_rows, 1)
            value = 0.0
            for column in axes(identity_rows, 2)
                value += identity_rows[overlap, column] * work.z[column]
            end
            residual[first_overlap_row + overlap] = value
        end

        # Jacobian [J_keep(z); W_sᵀ B_x D; Vᵀ]를 만들어 다시 분해하고 Δz를 구한다.
        reduced_coefficients!(work.factorization.coefficients, work.jacobian, reduction)
        factorize_network_coefficients!(work, block, point.t)
        NuriCore.lu_solve!(step, work.factorization, residual)
        # 독립 상태의 풀이와 같이 부품이 정한 한도로 보정량 항목을 먼저 줄인다.
        group_limit_step!(block.groups, point, step)
        scale = group_step_scale(block.groups, point, step) *
            cycle_step_scale!(work.previous_step, step, iteration)
        work.z .-= scale .* step
        if is_newton_finished(work.z, step, scale, last_step) || is_newton_stalled(work.z, step, iteration)
            return nothing
        end
        last_step = scale == 1.0 ? maximum(abs, step; init=0.0) : Inf
    end
    throw(NuriCore.ConvergenceError("network Newton iteration did not converge at t = $(point.t)"))
end
