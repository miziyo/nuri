# 잔차를 좌표별로 교란하여 야코비안의 각 열을 근사한다.

"""
    finite_difference_jacobian(residual, x, residual_at_x; floor=1.0) -> Matrix{Float64}

전진 차분으로 잔차의 야코비안을 구한다.

    hⱼ = √eps(Float64) · max(|xⱼ|, floorⱼ)
    J[:, j] = (residual(x + hⱼ eⱼ) - residual_at_x) / hⱼ

`residual_at_x`는 호출자가 계산한 `residual(x)`다. 입력 `x`는 보존한다.
`floor`는 스칼라 또는 `x`와 길이가 같은 벡터다.
각 원소의 단위는 잔차 성분의 SI 단위를 미지수 성분의 SI 단위로 나눈 것이다.
"""
function finite_difference_jacobian(residual, x, residual_at_x; floor=1.0)
    jacobian = Matrix{Float64}(undef, length(residual_at_x), length(x))
    trial = Vector{Float64}(undef, length(x))
    evaluate(trial) = residual(trial)
    return finite_difference_jacobian(evaluate, jacobian, trial, x, residual_at_x; floor)
end

perturbation_floor(floor::Real, column) = floor
perturbation_floor(floor::AbstractVector, column) = floor[column]

# 작업 벡터와 야코비안 저장소를 호출자가 다시 사용할 수 있다.
function finite_difference_jacobian(evaluate, jacobian, trial, x, residual_at_x; floor)
    if floor isa AbstractVector && length(floor) != length(x)
        throw(ArgumentError("floor length must match x"))
    end
    copyto!(trial, x)
    # 간격 h가 크면 절단 오차 O(h)가, 작으면 반올림 오차 O(eps/h)가 커진다.
    # 두 오차가 비슷해지는 상대 간격은 약 sqrt(eps)다.
    # ROBER의 약 10⁻¹³인 성분에 기본 간격 약 1.5×10⁻⁸을 쓰면 교란이 더 크다.
    # 검수 시제품의 ROBER 실패는 ode15s처럼 절대 허용 오차를 하한으로 쓰자 해결되었다.
    step_scale = sqrt(eps(Float64))
    for column in eachindex(trial)
        original_value = trial[column]
        step = step_scale * max(abs(original_value), perturbation_floor(floor, column))
        trial[column] = original_value + step
        perturbed_residual = evaluate(trial)
        for row in eachindex(residual_at_x)
            jacobian[row, column] = (perturbed_residual[row] - residual_at_x[row]) / step
        end
        trial[column] = original_value
    end
    return jacobian
end

struct ColoredDifferenceWork
    groups::Vector{Vector{Int}}
    trial::Vector{Float64}
    steps::Vector{Float64}
end

function ColoredDifferenceWork(jacobian, colors)
    if length(colors) != size(jacobian, 2)
        throw(ArgumentError("colors length must match the number of columns"))
    end
    groups = Vector{Int}[]
    group_indices = Dict{Int, Int}()
    for column in axes(jacobian, 2)
        color = colors[column]
        if !isa(color, Integer) || color <= 0
            throw(ArgumentError("colors must be positive integers"))
        end
        group = get(group_indices, color, 0)
        if group == 0
            push!(groups, Int[])
            group = length(groups)
            group_indices[color] = group
        end
        push!(groups[group], column)
    end
    # 각 행을 마지막으로 사용한 묶음 번호를 표시해 충돌을 검사한다.
    last_used = zeros(Int, size(jacobian, 1))
    for (group, columns) in enumerate(groups)
        for column in columns
            for index in nzrange(jacobian, column)
                row = rowvals(jacobian)[index]
                if last_used[row] == group
                    throw(ArgumentError("columns of the same color must not share a row"))
                end
                last_used[row] = group
            end
        end
    end
    return ColoredDifferenceWork(groups, zeros(length(colors)), zeros(length(colors)))
end

"""
    finite_difference_jacobian!(jacobian::SparseMatrixCSC, residual, x, residual_at_x, colors; floor=1.0)

같은 색의 열을 동시에 교란한다. 구조의 (i,j)에서
J[i,j] = (residual(x_교란)[i] − residual_at_x[i]) / hⱼ이고
hⱼ = √eps(Float64) · max(|xⱼ|, floorⱼ)이다.
`floor`는 스칼라 또는 상태 크기의 벡터다. 입력 상태와 희소 구조를
보존한다. 같은 행을 공유하는 열의 색이 같으면 `ArgumentError`를 던진다.
"""
function finite_difference_jacobian!(jacobian::SparseMatrixCSC, residual, x, residual_at_x,
        colors; floor=1.0)
    work = ColoredDifferenceWork(jacobian, colors)
    return colored_difference!(jacobian, residual, x, residual_at_x, work; floor)
end

# 색 검증과 작업 벡터 준비는 적분을 시작할 때 한 번 한다.
function colored_difference!(jacobian, evaluate, x, residual_at_x, work; floor)
    if size(jacobian) != (length(residual_at_x), length(x))
        throw(ArgumentError("jacobian dimensions must match residual and x"))
    end
    if floor isa AbstractVector && length(floor) != length(x)
        throw(ArgumentError("floor length must match x"))
    end
    trial = work.trial
    copyto!(trial, x)
    step_scale = sqrt(eps(Float64))
    rows = rowvals(jacobian)
    values = nonzeros(jacobian)
    for columns in work.groups
        for column in columns
            original_value = trial[column]
            step = step_scale * max(abs(original_value), perturbation_floor(floor, column))
            work.steps[column] = step
            trial[column] = original_value + step
        end
        perturbed_residual = evaluate(trial)
        for column in columns
            step = work.steps[column]
            for index in nzrange(jacobian, column)
                row = rows[index]
                values[index] = (perturbed_residual[row] - residual_at_x[row]) / step
            end
            trial[column] = x[column]
        end
    end
    return jacobian
end
