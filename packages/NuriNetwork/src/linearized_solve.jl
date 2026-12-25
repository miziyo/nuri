# 적분기가 야코비안을 차분하는 동안 대수식 F(z;x,u,t) = 0을 기준점에서 선형으로 바꾸어 푼다.
#
# 차분은 상태를 약 1e-8배 바꾼다. 압력 1e5 Pa는 약 1e-3 Pa 바뀐다. 두 체적의 압력 차가 이보다 작으면
# 비선형 식을 다시 풀 때 흐름의 방향이 뒤집힌다. 그러면 차분이 기준점의 기울기와 전혀 다르고 적분기의 걸음이 작아진다.
# 선형으로 바꾼 식에서는 방향이 뒤집히지 않는다. 식을 한 번만 풀기 때문에 더 빠르기도 하다.

"""
    solve_linearized_network!(work, block, x, u, t)

기준점 (z₀, x₀, u₀)의 야코비안 J = ∂F/∂z로 z = z₀ − J⁻¹ (F(z₀;x,u,t) − F(z₀;x₀,u₀,t))를 구하고 `true`를 반환한다.

보정량이 부품의 한도 (`limit_newton_step!`)를 넘으면 직선으로 이은 식이 맞는 범위를 벗어난 것이다. 예를 들어 멈춘 유체의
온도는 압력이 1e-3 Pa만 바뀌어도 직선 위에서 수천 K 움직이고, 음의 온도에서는 물성을 계산할 수 없다. 이때는 선형 풀이를 끄고
`false`를 반환한다. 이 야코비안의 나머지 열은 원래의 비선형 식으로 차분한다.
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
    if limited_step != work.step
        base.active = false
        copyto!(work.z, base.z)
        return false
    end
    work.z .= base.z .- work.step
    remember_solution!(work, x, u, t)
    return true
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
    end
    return nothing
end

function NuriSystem.finish_block_linearization!(work::Union{NetworkWorkspace, SparseNetworkWorkspace})
    base = work.linearization
    if base.active
        # 다음 풀이는 기준점의 해에서 시작한다.
        base.active = false
        copyto!(work.z, base.z)
        remember_solution!(work, base.x, base.u, base.time_s)
    end
    return nothing
end
