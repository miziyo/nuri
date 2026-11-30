# 시제품 029: Simscape Foundation Slider-Crank와 Free End를 017b 부품 인터페이스로 짧게 구현하고,
# 모델 SC1, SC2를 손 미분식 기준해(benchmarks/matlab/slider_crank_reference.m)와 Simscape CSV에 비교한다.
# 사용 (저장소 최상위): julia --project=. prototypes/029-slider-crank/slider_crank_prototype.jl
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_states, component_internals, initial_states, evaluate!, state_derivatives!
using NuriNetwork: port_node, add_jacobian!

include(joinpath(@__DIR__, "..", "..", "benchmarks", "dependent_state_fixtures.jl"))
using .DependentStateFixtures: TracedNetwork, dependent_count

# Slider-Crank (slider_crank.ssc와 같은 식). 포트 C (회전), S (직선).
#   ratio(θ) = −r sinθ − r² sinθ cosθ / √(L² − r² sin²θ)
#   상태: θ [rad], ω [rad/s], x_int [m] (기구학 위치), x [m] (S 포트 위치)
#   내부 미지수 q: C 포트에서 부품으로 들어가는 토크 [N·m]
#   식: ω_C − ω = 0,  f = −b (ratio ω − v_S) − k (x_int − x)  (S에서 부품으로 들어가는 힘 [N])
#   dθ/dt = ω,  dω/dt = (q + ratio f)/J,  dx_int/dt = ratio ω,  dx/dt = v_S
struct SliderCrankP <: Component
    crank_m::Float64
    rod_m::Float64
    inertia_kg_m2::Float64
    stiffness_N_m::Float64
    damping_N_s_m::Float64
    initial_angle_rad::Float64
    initial_velocity_rad_s::Float64
end
port_domains(::SliderCrankP) = (MechanicalRotational, MechanicalTranslational)
component_states(::SliderCrankP) = 4
component_internals(::SliderCrankP) = 1
initial_states(c::SliderCrankP) = [c.initial_angle_rad, c.initial_velocity_rad_s, 0.0, 0.0]

function crank_ratio(c::SliderCrankP, theta)
    r = c.crank_m
    L = c.rod_m
    s = sin(theta)
    return -r * s - r^2 * s * cos(theta) / sqrt(L^2 - r^2 * s^2)
end

function slider_force(c::SliderCrankP, view, p)
    theta = state(p, view, 1)
    omega = state(p, view, 2)
    x_int = state(p, view, 3)
    x = state(p, view, 4)
    v = across(p, view, 2)
    ratio = crank_ratio(c, theta)
    return -c.damping_N_s_m * (ratio * omega - v) - c.stiffness_N_m * (x_int - x), ratio
end

function evaluate!(F, J, c::SliderCrankP, view, p, mode)
    q = internal(p, view, 1)
    row = view.internals[1]
    crank_node = port_node(view, 1)
    slider_node = port_node(view, 2)
    f, _ = slider_force(c, view, p)
    add_flow!(F, view, 1, q)
    add_jacobian!(J, crank_node, row, 1.0)
    add_flow!(F, view, 2, f)
    add_jacobian!(J, slider_node, slider_node, c.damping_N_s_m)
    add_equation!(F, view, 1, across(p, view, 1) - state(p, view, 2))
    add_jacobian!(J, row, crank_node, 1.0)
    return nothing
end

function state_derivatives!(dx, c::SliderCrankP, view, p, mode)
    q = internal(p, view, 1)
    omega = state(p, view, 2)
    f, ratio = slider_force(c, view, p)
    dx[view.states[1]] = omega
    dx[view.states[2]] = (q + ratio * f) / c.inertia_kg_m2
    dx[view.states[3]] = ratio * omega
    dx[view.states[4]] = across(p, view, 2)
    return nothing
end

# 종속 상태 줄이기의 수정 (패키지 작업의 시제품): 019는 줄이기 행렬 (∂ẋ/∂z, Wᵀ ∂F/∂x)을 모드마다 한 번 만든다.
# Slider-Crank의 ∂ẋ/∂z (ratio(θ) b/J)는 상태에 따라 바뀌므로, 줄이기가 있고 상태 의존 계수 부품이 있으면
# x가 바뀔 때마다 D = ∂ẋ/∂z만 다시 구한다. W, 남길 행, 제약의 상태 계수 C = Wᵀ B_x는 모드 준비 때 값을 쓴다
# (선형 부품의 ∂F/∂z는 일정하고, 숨은 제약 (여기서는 ω_sc − ω_J = 0)은 x에 대해 일차라는 가정).
# 상태 일관성 검사는 모드 준비 때만 한다 (BDF의 차분 야코비안은 상태 하나만 흔들어 일부러 제약을 어긴다).
mutable struct RefreshCache
    prepared_x::Vector{Float64}
    point::NetworkPoint{Vector{Float64}, Vector{Float64}, Vector{Float64}}
    constraint_states::Matrix{Float64}
    offset::Vector{Float64}
    sample::Vector{Float64}
    reduction::Any
end
const REFRESH = IdDict{Any, RefreshCache}()
has_state_dependent_coefficients(block) = any(c -> c isa SliderCrankP, block.components)

function refresh_cache(work, x, u, t)
    reduction = work.reduction
    cache = get(REFRESH, work, nothing)
    if cache !== nothing && cache.reduction === reduction
        return cache
    end
    # 모드 준비 (prepare_dependent_states)가 새 줄이기를 만들면 C = Wᵀ B_x를 그 값으로 다시 구한다.
    constraint_states = transpose(reduction.left_null) * reduction.state_matrix
    point = NetworkPoint(reduction.zero_z, collect(Float64, x), collect(Float64, u), Float64(t))
    cache = RefreshCache(collect(Float64, x), point, constraint_states, zeros(length(x)), zeros(length(x)), reduction)
    REFRESH[work] = cache
    return cache
end

function refresh_reduction!(work, block, cache, x, u, t)
    reduction = work.reduction
    point = NetworkPoint(reduction.zero_z, copyto!(cache.point.x, x), copyto!(cache.point.u, u), t)
    fill!(cache.offset, 0.0)
    NuriNetwork.visit_groups!(NuriNetwork.state_derivatives!, (cache.offset,), block.groups, point, work.modes)
    D = reduction.derivative_matrix
    NuriNetwork.derivative_partial!(D, cache.sample, cache.offset, block, work.modes, point)
    coefficients = work.factorization.coefficients
    keep_rows = reduction.keep_rows
    C = cache.constraint_states
    for column in axes(coefficients, 2)
        for row in eachindex(keep_rows)
            coefficients[row, column] = work.jacobian[keep_rows[row], column]
        end
        for constraint in axes(C, 1)
            value = 0.0
            for state_index in axes(C, 2)
                value += C[constraint, state_index] * D[state_index, column]
            end
            coefficients[length(keep_rows) + constraint, column] = value
        end
    end
    NuriNetwork.factorize_network_coefficients!(work, block, t)
    copyto!(cache.prepared_x, x)
    return nothing
end

function NuriNetwork.solve_network!(work::NuriNetwork.NetworkWorkspace, block::NetworkBlock, x, u, t)
    if work.reduction !== nothing && has_state_dependent_coefficients(block)
        cache = refresh_cache(work, x, u, t)
        if cache.prepared_x != x
            refresh_reduction!(work, block, cache, x, u, t)
        end
    end
    invoke(NuriNetwork.solve_network!, Tuple{NuriNetwork.NetworkWorkspace, Any, Any, Any, Any}, work, block, x, u, t)
    return nothing
end

# Free End: 흐름량 0, 식 없음.
struct FreeEndP{D} <: Component end
port_domains(::FreeEndP{D}) where {D} = (D,)
evaluate!(F, J, ::FreeEndP, view, p, mode) = nothing

const Rot = MechanicalRotational
const Tr = MechanicalTranslational

function build(name)
    net = PhysicalNetwork()
    add_component!(net, "sensR", RotationalMotionSensor(), "c", "ground")
    add_component!(net, "sensT", TranslationalMotionSensor(), "s", "ground")
    add_component!(net, "sc", SliderCrankP(0.1, 0.25, 0.01, 1e4, 100.0, pi / 2, 0.0), "c", "s")
    add_component!(net, "tau", ControlledTorqueSource(), "c", "ground")
    add_component!(net, "dr", RotationalDamper(; damping_N_m_s_rad=0.01), "c", "ground")
    if name == "SC1"
        add_component!(net, "m", Mass(; mass_kg=0.5), "s")
        add_component!(net, "dt", TranslationalDamper(; damping_N_s_m=2.0), "s", "ground")
    else
        add_component!(net, "J", Inertia(; inertia_kg_m2=0.02), "c")
        add_component!(net, "m", Mass(; mass_kg=0.3), "s")
        add_component!(net, "k", TranslationalSpring(; stiffness_N_m=200.0), "s", "ground")
        add_component!(net, "freeR", FreeEndP{Rot}(), "c")
        add_component!(net, "freeT", FreeEndP{Tr}(), "s")
    end
    trace = TracedNetwork(NetworkBlock(net), Ref{NuriNetwork.NetworkWorkspace}())
    system = BlockSystem()
    # SC1의 토크는 t = 0에서 0이다 (Simscape 초기화 문제 1.2를 피한다).
    phase_rad = name == "SC1" ? -pi / 6 : 0.0
    add_block!(system, "tau", SineWave(; amplitude=0.1, bias=0.05, frequency_Hz=1.0, phase_rad))
    add_block!(system, "net", trace)
    connect!(system, ("tau", 1), ("net", 1))
    return system, trace
end

function read_csv(path)
    rows = [parse.(Float64, split(line, ",")) for line in readlines(path)[2:end]]
    return reduce(hcat, [row[2:5] for row in rows])
end

function relative_errors(outputs, reference)
    return [maximum(abs.(outputs[k, :] .- reference[k, :])) / maximum(abs, reference[k, :]) for k in 1:4]
end

function main()
    data = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for name in ("SC1", "SC2")
        reference = read_csv(joinpath(data, "slider_crank_reference_$name.csv"))
        simscape = read_csv(joinpath(data, "simscape_slider_crank_$name.csv"))
        @printf("%s Simscape vs 기준해 %s\n", name, join([@sprintf("%.2e", e) for e in relative_errors(simscape, reference)], " "))
        system, trace = build(name)
        for (label, kind) in methods
            for rtol in (1e-6, 1e-8, 1e-10)
                method = kind(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                seconds = @elapsed result = simulate(system, method; t_end=2.0, n_steps=100)
                outputs = result.outputs["net"][(end - 3):end, :]
                @printf("%s %-6s rtol %.0e 기준해 %s  Simscape %s  종속 %d  %.3f s\n", name, label, rtol,
                    join([@sprintf("%.1e", e) for e in relative_errors(outputs, reference)], " "),
                    join([@sprintf("%.1e", e) for e in relative_errors(outputs, simscape)], " "),
                    dependent_count(trace), seconds)
            end
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    main()
end
