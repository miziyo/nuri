# 시제품 017b: NetworkBlock의 핵심 경로(우변, 출력, 감시 함수)를 타입 안정으로 바꾼 판.
# 부품을 구체 타입이 드러나는 튜플로 두고 재귀로 돈다. 명세 7절의 성능 요구가 속도 판정을 넘을 수 있는지 확인한다.
# 모드 맞추기(refresh_mode!, start_mode!)는 드물게 불리므로 network_block.jl의 느린 판을 그대로 쓴다.

include(joinpath(@__DIR__, "network_block.jl"))

struct FastNetworkBlock{C <: Tuple, V <: Tuple} <: NuriSystem.Block
    slow::NetworkBlock
    components::C
    views::V
    linear::Bool
end

function FastNetworkBlock(network::Network)
    slow = NetworkBlock(network)
    return FastNetworkBlock(slow, Tuple(network.components), Tuple(network.views), all(is_linear, network.components))
end

NuriSystem.n_inputs(block::FastNetworkBlock) = NuriSystem.n_inputs(block.slow)
NuriSystem.n_outputs(block::FastNetworkBlock) = NuriSystem.n_outputs(block.slow)
NuriSystem.n_states(block::FastNetworkBlock) = NuriSystem.n_states(block.slow)
NuriSystem.initial_state(block::FastNetworkBlock) = NuriSystem.initial_state(block.slow)
NuriSystem.has_direct_feedthrough(block::FastNetworkBlock) = NuriSystem.has_direct_feedthrough(block.slow)
NuriSystem.n_events(block::FastNetworkBlock) = NuriSystem.n_events(block.slow)
NuriSystem.event_directions(block::FastNetworkBlock) = NuriSystem.event_directions(block.slow)
NuriSystem.event_terminal(block::FastNetworkBlock) = NuriSystem.event_terminal(block.slow)
NuriSystem.simulation_internal_state(block::FastNetworkBlock) = NuriSystem.simulation_internal_state(block.slow)
NuriSystem.apply_event!(x, block::FastNetworkBlock, u, t, index, mode::NetworkMode) = NuriSystem.apply_event!(x, block.slow, u, t, index, mode)
NuriSystem.refresh_mode!(mode::NetworkMode, block::FastNetworkBlock, x, u, t) = NuriSystem.refresh_mode!(mode, block.slow, x, u, t)
start_mode!(mode::NetworkMode, block::FastNetworkBlock, x, u, t, xp, up, tp) = start_mode!(mode, block.slow, x, u, t, xp, up, tp)

# ------------------------------------------------------------ 튜플 재귀
assemble_all!(F, J, ::Tuple{}, ::Tuple{}, p, modes, k) = nothing
@inline function assemble_all!(F, J, components::Tuple, views::Tuple, p, modes, k)
    evaluate!(F, J, first(components), first(views), p, modes[k])
    return assemble_all!(F, J, Base.tail(components), Base.tail(views), p, modes, k + 1)
end

derivatives_all!(dx, ::Tuple{}, ::Tuple{}, p, modes, k) = nothing
@inline function derivatives_all!(dx, components::Tuple, views::Tuple, p, modes, k)
    state_derivatives!(dx, first(components), first(views), p, modes[k])
    return derivatives_all!(dx, Base.tail(components), Base.tail(views), p, modes, k + 1)
end

outputs_all!(y, ::Tuple{}, ::Tuple{}, p, modes, k) = nothing
@inline function outputs_all!(y, components::Tuple, views::Tuple, p, modes, k)
    outputs!(y, first(components), first(views), p, modes[k])
    return outputs_all!(y, Base.tail(components), Base.tail(views), p, modes, k + 1)
end

guards_all!(g, ::Tuple{}, ::Tuple{}, p, modes, k) = nothing
@inline function guards_all!(g, components::Tuple, views::Tuple, p, modes, k)
    guards!(g, first(components), first(views), p, modes[k])
    return guards_all!(g, Base.tail(components), Base.tail(views), p, modes, k + 1)
end

step_scale_all(::Tuple{}, ::Tuple{}, p, step) = 1.0
@inline function step_scale_all(components::Tuple, views::Tuple, p, step)
    return min(newton_step_scale(first(components), first(views), p, step),
        step_scale_all(Base.tail(components), Base.tail(views), p, step))
end

const FACTORIZATION_COUNT = Ref(0)

function solve_fast!(mode::NetworkMode, block::FastNetworkBlock, x, u, t)
    if mode.cached && t == mode.cache_t && x == mode.cache_x && u == mode.cache_u && mode.modes == mode.cache_modes
        return nothing
    end
    p = NetworkPoint(mode.z, x, u, t)
    converged = false
    for iteration in 1:200
        fill!(mode.F, 0.0)
        fill!(mode.J, 0.0)
        assemble_all!(mode.F, mode.J, block.components, block.views, p, mode.modes, 1)
        if !(block.linear && mode.factorized && mode.modes == mode.factorized_modes)
            copyto!(mode.factorization.coefficients, mode.J)
            NuriCore.factorize_lu!(mode.factorization)
            FACTORIZATION_COUNT[] += 1
            mode.factorized = block.linear
            copyto!(mode.factorized_modes, mode.modes)
        end
        NuriCore.lu_solve!(mode.step, mode.factorization, mode.F)
        if block.linear
            mode.z .-= mode.step
            converged = true
            break
        end
        scale = step_scale_all(block.components, block.views, p, mode.step)
        mode.z .-= scale .* mode.step
        if scale == 1.0 && maximum(abs, mode.step; init=0.0) <= 1e-12 * max(1.0, maximum(abs, mode.z; init=0.0))
            converged = true
            break
        end
    end
    if !converged
        throw(ErrorException("network Newton iteration did not converge at t = $t"))
    end
    mode.cached = true
    mode.cache_t = t
    copyto!(mode.cache_x, x)
    copyto!(mode.cache_u, u)
    copyto!(mode.cache_modes, mode.modes)
    return nothing
end

function NuriSystem.simulation_derivatives!(dx, block::FastNetworkBlock, x, u, t, mode::NetworkMode, workspace)
    solve_fast!(mode, block, x, u, t)
    derivatives_all!(dx, block.components, block.views, NetworkPoint(mode.z, x, u, t), mode.modes, 1)
    return nothing
end

function NuriSystem.simulation_output!(y, block::FastNetworkBlock, x, u, t, mode::NetworkMode, workspace)
    solve_fast!(mode, block, x, u, t)
    outputs_all!(y, block.components, block.views, NetworkPoint(mode.z, x, u, t), mode.modes, 1)
    return nothing
end

function NuriSystem.event_values!(g, block::FastNetworkBlock, x, u, t, mode::NetworkMode)
    solve_fast!(mode, block, x, u, t)
    guards_all!(g, block.components, block.views, NetworkPoint(mode.z, x, u, t), mode.modes, 1)
    return nothing
end
