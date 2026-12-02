# 시제품 038: Simscape Driveline Dog Clutch, Two-mode (암호화 소스, 검은 상자 시험으로 정한 법칙, notes.md).
# 포트 H (1), R (2), 입력 S, 출력 X. 내부 미지수 τ (H에 주는 토크, R에는 −τ).
# 모드: 1 잠김 (ω_H − ω_R = 0), 2 풂 (τ = 0), 3 충격량 시험 (되맞춤 계산에서만, τ = −1).
# 결합 E: 논리 S == 1 (PS: z ≥ gap + overlap) 이고 |ω_H − ω_R| < w_thr. 결합할 때 운동량 보존 충격으로 Δω = 0.
# 풂: 논리 S == 0 (PS: z < gap).
# 감시 함수 3개 (방향 +1): 풂 모드 g1 = w − Δω (위에서 띠로 들어옴), g2 = w + Δω (아래에서 들어옴), Δω = ω_H − ω_R.
#   논리: S == 1이 아니면 −1. PS: min(·, z − gap − overlap). |Δω|에 대한 V 모양 감시 함수는 한 걸음이 띠를
#   건너뛰면 교차를 놓쳐서 (시험 A) 단조로운 두 함수로 나눈다. 실제 결합 여부 (|Δω| ≤ w, E)는 사건에서 확인한다.
#   잠김 모드 g3 = 논리: S == 0이면 1, 아니면 −1 / PS: gap − z.
# 모드 정리 패치: 시작과 사건 뒤 모드 정리에서도 되맞춤 (velocity_reset → impulse_reset!)을 부른다 (부품이 고른다).
# 사용 (저장소 최상위): julia --project=. prototypes/038-dog-clutch/dog_prototype.jl
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_inputs, component_outputs, component_internals, component_guards,
    guard_directions, is_linear, evaluate!, guards!, next_mode, velocity_reset, reset_free_mode, reset_probe_mode,
    initial_mode, component_outputs!
using NuriNetwork: across, internal, input, add_flow!, add_equation!, add_jacobian!, NetworkPoint

const DOG_LOCKED = 1
const DOG_FREE = 2
const DOG_PROBE = 3

struct DogClutchP <: Component
    position_linkage::Bool   # false: 논리 S, true: PS 위치 z [m]
    threshold::Float64       # w_thr [rad/s]
    gap::Float64             # [m]
    overlap::Float64         # [m]
    height::Float64          # [m]
end
DogClutchP(; position_linkage=false, threshold=5 * 2pi / 60, gap=0.003, overlap=0.003, height=0.01) =
    DogClutchP(position_linkage, threshold, gap, overlap, height)

port_domains(::DogClutchP) = (MechanicalRotational, MechanicalRotational)
component_inputs(::DogClutchP) = 1
component_outputs(::DogClutchP) = 1
component_internals(::DogClutchP) = 1
component_guards(::DogClutchP) = 3
guard_directions(::DogClutchP) = (1, 1, 1)
is_linear(::DogClutchP) = true
initial_mode(::DogClutchP) = DOG_FREE
reset_free_mode(::DogClutchP, mode) = DOG_FREE
reset_probe_mode(::DogClutchP, mode) = DOG_PROBE

function evaluate!(residual, jacobian, c::DogClutchP, view, point, mode)
    torque = internal(point, view, 1)
    row = view.internals[1]
    # H → R 흐름 = −τ (H에 τ, R에 −τ).
    add_flow!(residual, view, 1, -torque)
    add_flow!(residual, view, 2, torque)
    NuriNetwork.stamp_internal_flow!(jacobian, view, 1, 2, 1, -1.0)
    if mode == DOG_LOCKED
        add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 2))
        NuriNetwork.stamp_across_difference!(jacobian, view, 1, 1, 2)
        return nothing
    end
    target = mode == DOG_PROBE ? -1.0 : 0.0
    add_equation!(residual, view, 1, torque - target)
    add_jacobian!(jacobian, row, row, 1.0)
    return nothing
end

relative_speed(point, view) = across(point, view, 1) - across(point, view, 2)

function engage_enabled(c::DogClutchP, signal)
    if c.position_linkage
        return signal >= c.gap + c.overlap
    end
    return signal == 1
end

can_engage(c::DogClutchP, view, point) =
    engage_enabled(c, input(point, view, 1)) && abs(relative_speed(point, view)) <= c.threshold

function guards!(g, c::DogClutchP, view, point, mode)
    signal = input(point, view, 1)
    slip = relative_speed(point, view)
    if mode == DOG_LOCKED
        g[view.guards[1]] = -1.0
        g[view.guards[2]] = -1.0
        if c.position_linkage
            g[view.guards[3]] = c.gap - signal
        else
            g[view.guards[3]] = signal == 0 ? 1.0 : -1.0
        end
        return nothing
    end
    upper = c.threshold - slip
    lower = c.threshold + slip
    if c.position_linkage
        margin = signal - c.gap - c.overlap
        g[view.guards[1]] = min(upper, margin)
        g[view.guards[2]] = min(lower, margin)
    elseif signal == 1
        g[view.guards[1]] = upper
        g[view.guards[2]] = lower
    else
        g[view.guards[1]] = -1.0
        g[view.guards[2]] = -1.0
    end
    g[view.guards[3]] = -1.0
    return nothing
end

function next_mode(c::DogClutchP, mode, guard, view, point)
    if mode == DOG_FREE && guard <= 2 && can_engage(c, view, point)
        return DOG_LOCKED
    elseif mode == DOG_LOCKED && guard == 3
        return DOG_FREE
    end
    return mode
end

function velocity_reset(c::DogClutchP, mode, guard, view, point)
    if mode == DOG_FREE && guard <= 2 && can_engage(c, view, point)
        return (DOG_LOCKED, 0.0, nothing)
    end
    return nothing
end

function component_outputs!(y, c::DogClutchP, view, point, mode)
    if !c.position_linkage
        y[view.outputs[1]] = mode == DOG_LOCKED ? 1.0 : 0.0
        return nothing
    end
    position = max(input(point, view, 1), 0.0)
    limit = mode == DOG_LOCKED ? c.gap + c.height : c.gap + c.overlap
    y[view.outputs[1]] = min(position, limit)
    return nothing
end

# ---------------------------------------------------------------------------------------------
# 모드 정리 패치: 부품이 resets_while_settling = true이면 시작과 사건 뒤 모드 정리에서도 되맞춤을 부른다.
# derivatives!/outputs! 감싸개의 모드 정리는 상태를 바꾸지 않는다 (되맞춤 끔).
@eval NuriNetwork begin
    resets_while_settling(::Component) = false

    function settle_network_modes!(work, block, x, u, t, probe=nothing; reset=false)
        p = NetworkPoint(work.z, x, u, t)
        saved_guards = probe === nothing ? nothing : similar(work.guard_values)
        saved_z = probe === nothing ? nothing : similar(work.z)
        try
            for round in 1:(2 * length(block.components) + 2)
                solve_network!(work, block, x, u, t)
                visit_groups!(guards!, (work.guard_values,), block.groups, p, work.modes)
                changed = settle_one_mode!(work, block, p, probe, saved_guards, saved_z, reset)
                if !changed
                    return nothing
                end
            end
            throw(ArgumentError("network modes did not settle at t = $t"))
        finally
            fill!(work.frozen, false)
        end
    end

    function settle_one_mode!(work, block, p, probe, saved_guards, saved_z, reset=false)
        probe_point = nothing
        for i in eachindex(block.components)
            view = block.views[i]
            if work.frozen[i] || isempty(view.guards)
                continue
            end
            component = block.components[i]
            mode = work.modes[i]
            for (local_guard, guard) in enumerate(view.guards)
                guard_value = work.guard_values[guard]
                use_probe = guard_value == 0 && probe !== nothing
                if use_probe && probe_point === nothing
                    probe_point = solve_mode_probe!(saved_guards, saved_z, work, block, p, probe)
                end
                point = use_probe ? probe_point : p
                if block.directions[guard] == 0
                    candidate = settled_mode(component, view, point, mode)
                else
                    value = use_probe ? saved_guards[guard] : guard_value
                    if value > 0 && resets_while_settling(component)
                        solve_network!(work, block, p.x, p.u, p.t)
                        request = velocity_reset(component, mode, local_guard, view, NetworkPoint(work.z, p.x, p.u, p.t))
                        if request !== nothing
                            if !reset
                                # 되맞춤이 필요한 모드 바뀜은 되맞춤을 할 수 있는 정리 (시작, 사건 뒤)에서만 한다.
                                continue
                            end
                            impulse_reset!(p.x, block, p.u, p.t, work, i, component, view, request)
                            return true
                        end
                    end
                    candidate = value > 0 ? next_mode(component, mode, local_guard, view, point) : mode
                end
                if candidate != mode
                    work.modes[i] = candidate
                    return true
                end
            end
        end
        return false
    end

    function NuriSystem.refresh_mode!(work::Union{NetworkWorkspace, SparseNetworkWorkspace}, block::NetworkBlock, x, u, t)
        return settle_network_modes!(work, block, x, u, t; reset=true)
    end

    function NuriSystem.start_mode!(work::Union{NetworkWorkspace, SparseNetworkWorkspace},
            block::NetworkBlock, x, u, t, x_probe, u_probe, t_probe)
        return settle_network_modes!(work, block, x, u, t, (x_probe, u_probe, t_probe); reset=true)
    end

    function NuriSystem.derivatives!(dx, block::NetworkBlock, x, u, t)
        work = NuriSystem.simulation_internal_state(block)
        settle_network_modes!(work, block, x, u, t)
        return NuriSystem.simulation_derivatives!(dx, block, x, u, t, work, nothing)
    end

    function NuriSystem.outputs!(y, block::NetworkBlock, x, u, t)
        work = NuriSystem.simulation_internal_state(block)
        settle_network_modes!(work, block, x, u, t)
        return NuriSystem.simulation_output!(y, block, x, u, t, work, nothing)
    end
end
NuriNetwork.resets_while_settling(::DogClutchP) = true

# ---------------------------------------------------------------------------------------------
# 시험 모델 (Simscape 검은 상자 시험과 같은 구성). 출력: 회로망 [ω_JH, θ_JH, ω_JR, θ_JR, X].
# steps = [(t, Δ), ...] S 계단의 합 (zero_crossing), ramp = (기울기, 꼭짓점) 삼각형 S.
function build(; jh=1.0, wh=0.4, jr=1.0, wr=0.0, steps=[(1.0, 1.0)], ramp=nothing, tau=(100.0, 0.0),
        clutch=DogClutchP(), topology=:plain)
    net = PhysicalNetwork()
    if topology == :source
        add_component!(net, "src_h", ControlledAngularVelocitySource(), "h", "ground")
    else
        add_component!(net, "JH", Inertia(; inertia_kg_m2=jh, initial_velocity_rad_s=wh), "h")
    end
    add_component!(net, "sensH", RotationalMotionSensor(), "h", "ground")
    add_component!(net, "JR", Inertia(; inertia_kg_m2=jr, initial_velocity_rad_s=wr), "j")
    add_component!(net, "sensR", RotationalMotionSensor(), "j", "ground")
    if topology == :gear
        add_component!(net, "dog", clutch, "h", "r")
        add_component!(net, "gear", SimpleGear(; ratio=2.0), "r", "j")
    else
        add_component!(net, "dog", clutch, "h", "j")
    end
    add_component!(net, "src", ControlledTorqueSource(), "j", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    port = 1
    if topology == :source
        add_block!(system, "w", Constant(wh))
        connect!(system, ("w", 1), ("net", port))
        port += 1
    end
    if ramp === nothing
        names = String[]
        for (k, (time, delta)) in enumerate(steps)
            add_block!(system, "s$k", NuriSystem.Step(time, 0.0, delta; zero_crossing=true))
            push!(names, "s$k")
        end
        if length(names) == 1
            connect!(system, (names[1], 1), ("net", port))
        else
            add_block!(system, "sum", NuriSystem.Sum(fill(1.0, length(names))))
            for (k, name) in enumerate(names)
                connect!(system, (name, 1), ("sum", k))
            end
            connect!(system, ("sum", 1), ("net", port))
        end
    else
        slope, peak = ramp
        add_block!(system, "r1", NuriSystem.Ramp(; slope=slope, start_time_s=0.0))
        add_block!(system, "r2", NuriSystem.Ramp(; slope=2 * slope, start_time_s=peak))
        add_block!(system, "sum", NuriSystem.Sum([1.0, -1.0]))
        connect!(system, ("r1", 1), ("sum", 1))
        connect!(system, ("r2", 1), ("sum", 2))
        connect!(system, ("sum", 1), ("net", port))
    end
    port += 1
    add_block!(system, "tau", NuriSystem.Step(tau[1], 0.0, tau[2]; zero_crossing=true))
    connect!(system, ("tau", 1), ("net", port))
    return system
end

const PS = DogClutchP(; position_linkage=true)
const CASES = Dict(
    "B" => (kw=(jh=1.0, wh=1.0, jr=2.0, wr=0.8, steps=[(1.0, 1.0)]), t_end=3.0),
    "A" => (kw=(wh=10.0, steps=[(0.5, 1.0)], tau=(0.0, 2.0)), t_end=8.0),
    "E" => (kw=(wh=0.4, steps=[(1.0, 1.0)]), t_end=3.0),
    "F" => (kw=(wh=0.6, steps=[(1.0, 1.0)]), t_end=3.0),
    "Q2" => (kw=(wh=1.0, steps=[(0.5, 0.01)], tau=(0.0, 0.5), clutch=PS), t_end=2.0),
    "Q3" => (kw=(wh=1.0, wr=0.8, steps=[(0.0, 1.0)]), t_end=1.0),
    "Q5" => (kw=(wh=0.4, steps=[(0.0, 1.0)]), t_end=1.0),
    "Q6" => (kw=(wh=0.4, steps=[(1.0, 1.0), (2.0, -1.0), (2.5, 1.0)], tau=(1.5, 0.1)), t_end=3.0),
    "P1" => (kw=(wh=0.4, ramp=(0.01, 2.0), tau=(2.5, 0.1), clutch=PS), t_end=4.0),
    "T3" => (kw=(wh=0.4, topology=:gear), t_end=2.0),
)

if abspath(PROGRAM_FILE) == @__FILE__
    folder = get(ENV, "DOG_BB", "")
    for name in sort(collect(keys(CASES)))
        case = CASES[name]
        result = simulate(build(; case.kw...), DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
            t_end=case.t_end, n_steps=4000)
        y = result.outputs["net"]
        line = @sprintf("%-3s 사건 %2d  끝 [JH %.9g JR %.9g X %g]", name, length(result.events), y[1, end], y[3, end], y[5, end])
        path = joinpath(folder, "dog_$name.csv")
        if isfile(path)
            rows = [parse.(Float64, split(l, ",")) for l in readlines(path)]
            m = reduce(hcat, rows)
            # Simscape 열: [t, ω_JH, ω_JR, X, ...] (T 시험은 [t, JH, JR, X, S, H, R]).
            difference = maximum(abs.(m[2, :] .- y[1, :])) + maximum(abs.(m[3, :] .- y[3, :]))
            line *= @sprintf("  Simscape 차이 %.2e  X 차이 %.2e", difference, maximum(abs.(m[4, :] .- y[5, :])))
        end
        println(line)
    end
end
