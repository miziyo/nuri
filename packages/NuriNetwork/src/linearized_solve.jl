# 적분기가 야코비안을 차분하는 동안 대수식 F(z;x,u,t) = 0을 기준점에서 선형으로 바꾸어 푼다.
#
# 차분은 상태를 약 1e-8배 바꾼다. 압력 1e5 Pa는 약 1e-3 Pa 바뀐다. 두 체적의 압력 차가 이보다 작으면
# 비선형 식을 다시 풀 때 흐름의 방향이 뒤집힌다. 그러면 차분이 기준점의 기울기와 전혀 다르고 적분기의 걸음이 작아진다.
# 선형으로 바꾼 식에서는 방향이 뒤집히지 않는다. 식을 한 번만 풀기 때문에 더 빠르기도 하다.

"""
    solve_linearized_network!(work, block, x, u, t)

기준점 (z₀, x₀, u₀)의 야코비안 J = ∂F/∂z로 z = z₀ − s J⁻¹ (F(z₀;x,u,t) − F(z₀;x₀,u₀,t))를 구한다. s는 보통 1이다.

보정량이 부품의 한도 (`limit_newton_step!`)를 넘으면 한도 안에 들도록 s < 1로 줄인다. 예를 들어 멈춘 유체의 온도는 압력이
1e-3 Pa만 바뀌어도 직선 위에서 수천 K 움직이고, 음의 온도에서는 물성을 계산할 수 없다. s는 `work.linearization.ratio`에 남고,
부품의 식은 `visit_linearized!`로 계산한다.
"""
function solve_linearized_network!(work, block, x, u, t)
    base = work.linearization
    work.cached = false
    assemble_network!(work.residual, NoJacobian(), block, NetworkPoint(base.z, x, u, t), work.modes)
    work.residual .-= base.residual
    solve_linear_step!(work)
    limited_step = work.previous_step
    copyto!(limited_step, work.step)
    group_limit_step!(block.groups, NetworkPoint(base.z, x, u, t), limited_step)
    base.ratio = 1.0
    for index in eachindex(limited_step)
        limited, wanted = abs(limited_step[index]), abs(work.step[index])
        # 부품이 보정량을 z − (z − Δz)로 다시 계산하면 z의 반올림만큼 달라진다. 이것은 한도가 아니다.
        rounding = 8 * eps(abs(base.z[index]) + wanted)
        if 0.0 < limited < wanted - rounding
            base.ratio = min(base.ratio, limited / wanted)
        end
    end
    work.z .= base.z .- base.ratio .* work.step
    remember_solution!(work, x, u, t)
    return nothing
end

# `values`와 같은 꼴 (배열 또는 배열의 구간)로 저장소를 보여 준다. 꼴이 같아야 부품의 식을 다시 번역하지 않는다.
same_form(storage, ::Vector{Float64}) = storage
same_form(storage, ::SubArray) = view(storage, 1:length(storage))

"""
    visit_linearized!(callback, values, work, block, x, u, t)

선형으로 바꾼 식의 해에서 부품의 식 f(z, x, u) (상태의 미분이나 출력)를 구한다. 변화를 s배로 줄였으면 s배만 움직인 점에서 구한 값을

    f ≈ f₀ + (f(z₀ + s Δz, x₀ + s Δx, u₀ + s Δu) − f₀)/s

로 되돌린다. 차분에 필요한 것은 기울기이므로 줄여서 구해도 된다.
"""
function visit_linearized!(callback::F, values, work, block, x, u, t) where {F}
    base = work.linearization
    ratio = base.ratio
    base.short_x .= base.x .+ ratio .* (x .- base.x)
    base.short_u .= base.u .+ ratio .* (u .- base.u)
    base_values = same_form(zeros(length(values)), values)
    copyto!(base_values, values)
    visit_network!(callback, base_values, block, NetworkPoint(base.z, same_form(base.x, x), base.u, t), work.modes)
    visit_network!(callback, values, block, NetworkPoint(work.z, same_form(base.short_x, x), base.short_u, t), work.modes)
    # 부품이 쓰지 않는 자리는 처음 값 그대로 남는다.
    for index in eachindex(values)
        values[index] = base_values[index] + (values[index] - base_values[index]) / ratio
    end
    return nothing
end

@noinline function visit_network!(callback::F, values, block, point, modes) where {F}
    return visit_groups!(callback, (values,), block.groups, point, modes)
end

solve_linear_step!(work::NetworkWorkspace) = NuriCore.lu_solve!(work.step, work.factorization, work.residual)

function solve_linear_step!(work::SparseNetworkWorkspace)
    return NuriCore.block_triangular_solve!(work.step, work.factorization, work.residual)
end

function remember_solution!(work, x, u, t)
    work.cache_time_s = t
    copyto!(work.cache_x, x)
    copyto!(work.cache_u, u)
    copyto!(work.cache_modes, work.modes)
    work.cached = true
    return nothing
end

# 기준점의 J를 다시 조립하고 분해한다. 종속 상태가 있거나 J가 특이하면 `false`이고, 그때는 비선형 식을 그대로 푼다.
function factorize_base_jacobian!(work::NetworkWorkspace, block, point)
    if work.reduction !== nothing || work.factorization_count == 0
        return false
    end
    assemble_network!(work.residual, work.jacobian, block, point, work.modes)
    copyto!(work.factorization.coefficients, work.jacobian)
    try
        NuriCore.factorize_lu!(work.factorization)
    catch exception
        exception isa ArgumentError || rethrow()
        return false
    end
    return true
end

function factorize_base_jacobian!(work::SparseNetworkWorkspace, block, point)
    if work.using_dense || work.writer === nothing || work.factorization === nothing || work.modes != work.prepared_modes
        return false
    end
    assemble_network!(work.residual, work.writer, block, point, work.modes)
    if work.writer.outside
        return false
    end
    return NuriCore.factorize_block_triangular!(work.factorization, work.writer.matrix;
        pivot_tolerance=work.pivot_tolerance)
end

function NuriSystem.start_block_linearization!(work::Union{NetworkWorkspace, SparseNetworkWorkspace}, block::NetworkBlock)
    # 선형 회로망은 이미 한 번에 풀린다. 마지막 해가 없으면 기준점도 없다.
    if block.linear || !work.cached || work.modes != work.cache_modes
        return nothing
    end
    base = work.linearization
    copyto!(base.z, work.z)
    copyto!(base.x, work.cache_x)
    copyto!(base.u, work.cache_u)
    base.time_s = work.cache_time_s
    if factorize_base_jacobian!(work, block, NetworkPoint(base.z, base.x, base.u, base.time_s))
        copyto!(base.residual, work.residual)
        base.active = true
        base.ratio = 1.0
    end
    return nothing
end

function NuriSystem.finish_block_linearization!(work::Union{NetworkWorkspace, SparseNetworkWorkspace})
    base = work.linearization
    if base.active
        # 다음 풀이는 기준점의 해에서 시작한다.
        base.active = false
        base.ratio = 1.0
        copyto!(work.z, base.z)
        remember_solution!(work, base.x, base.u, base.time_s)
    end
    return nothing
end
