# 시제품 025: Simscape Foundation Reluctance Force Actuator를 회로망 부품으로 짧게 구현하고, 솔레노이드 모델
# A1(접촉 없음), A2(접촉)를 독립 기준해와 Simscape CSV(benchmarks/matlab/simscape_actuator.m)에 비교한다.
# 기준해: 축소 상미분 방정식(상태: 고리 자속 Φ, 전기자 위치 p, 속도 v)을 BigFloat 고정 간격 RK4로 풀고,
# 접촉 사건(x = xmin)은 걸음 안에서 이분법으로 찾는다. 간격 h와 h/2의 차이로 오차를 확인한다.
# 사용 (저장소 최상위): julia --project=. prototypes/025-actuator/actuator_prototype.jl [기준 CSV 출력 폴더]
#   julia --project=. prototypes/025-actuator/actuator_prototype.jl checks  -> 단위 테스트 값 (정적 값, 튀어 나옴 R1)
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_states, component_internals, is_linear, initial_states, evaluate!,
    state_derivatives!, component_guards, guard_directions, guards!, next_mode, initial_mode, settled_mode,
    component_internals
using NuriNetwork: port_node, add_jacobian!, add_flow!, across, state, internal, stamp_internal_flow!, add_equation!,
    stamp_across_difference!

const MU0 = 4pi * 1e-7

# 구동기 (N, S 자기; R, C 직선). 상태 x (간격), 내부 미지수 φ (N → S 자속). 모드 0 = 열림 (x > xmin), 1 = 접촉.
#   Δmmf = R φ. 모드 0: R = x/(μ0 μr A), 모드 1: R = xmin/(μ0 μr A).
#   Simscape는 R = max(x, xmin)/(μ0 μr A)이다. 참 궤적에서 모드 0은 x > xmin이라서 같다. 모드마다 매끄러운 식을 쓰면
#   접촉을 건너는 걸음의 시험 단계가 xmin 아래로 내려가도 꺾인 점을 밟지 않는다 (문제 기록 025).
#   힘 f (C → R 흐름) = −φ²/(2 μ0 μr A) [+ K (xmin − x) − D u, 접촉], u = v_R − v_C = dx/dt.
struct ActuatorP <: Component
    x0::Float64
    xmin::Float64
    permeance_scale::Float64   # μ0 μr A
    contact_stiffness::Float64
    contact_damping::Float64
end
port_domains(::ActuatorP) = (Magnetic, Magnetic, MechanicalTranslational, MechanicalTranslational)
component_states(::ActuatorP) = 1
component_internals(::ActuatorP) = 1
initial_states(c::ActuatorP) = [c.x0]
is_linear(::ActuatorP) = false
component_guards(::ActuatorP) = 1
guard_directions(::ActuatorP) = (1,)
next_mode(::ActuatorP, mode, guard) = 1 - mode
initial_mode(c::ActuatorP) = c.x0 > c.xmin ? 0 : 1
function guards!(g, c::ActuatorP, view, p, mode)
    x = state(p, view, 1)
    g[view.guards[1]] = mode == 0 ? c.xmin - x : x - c.xmin
end
function evaluate!(F, J, c::ActuatorP, view, p, mode)
    x = state(p, view, 1)
    phi = internal(p, view, 1)
    reluctance = (mode == 0 ? x : c.xmin) / c.permeance_scale
    # 자속은 N으로 들어가 S로 나온다. 내부 식: Δmmf − R φ = 0.
    add_flow!(F, view, 1, phi)
    add_flow!(F, view, 2, -phi)
    stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    add_equation!(F, view, 1, across(p, view, 1) - across(p, view, 2) - reluctance * phi)
    stamp_across_difference!(J, view, 1, 1, 2)
    add_jacobian!(J, view.internals[1], view.internals[1], -reluctance)
    # 힘: f = −φ²/(2 μ0 μr A), ∂f/∂φ = −φ/(μ0 μr A).
    force = -phi^2 / (2 * c.permeance_scale)
    dforce = -phi / c.permeance_scale
    damping = 0.0
    if mode == 1
        u = across(p, view, 3) - across(p, view, 4)
        force += c.contact_stiffness * (c.xmin - x) - c.contact_damping * u
        damping = c.contact_damping
    end
    # 흐름 f는 C로 들어가 R로 나온다.
    r = port_node(view, 3); cc = port_node(view, 4); k = view.internals[1]
    add_flow!(F, view, 4, force)
    add_flow!(F, view, 3, -force)
    add_jacobian!(J, cc, k, dforce); add_jacobian!(J, r, k, -dforce)
    add_jacobian!(J, cc, r, -damping); add_jacobian!(J, cc, cc, damping)
    add_jacobian!(J, r, r, damping); add_jacobian!(J, r, cc, -damping)
end
function state_derivatives!(dx, c::ActuatorP, view, p, mode)
    dx[view.states[1]] = across(p, view, 3) - across(p, view, 4)
end

const SPRING = Dict("A1" => 5e4, "A2" => 2e3)
const DAMPER = Dict("A1" => 50.0, "A2" => 5.0)
const STOP_S = Dict("A1" => 5e-3, "A2" => 1e-2)

function build(name; linear_solver=:sparse)
    net = PhysicalNetwork()
    add_component!(net, "I", CurrentSensor(), "e2", "e3")
    add_component!(net, "Flux", FluxSensor(), "m1", "m2")
    add_component!(net, "Motion", TranslationalMotionSensor(), "a", "ground")
    add_component!(net, "V", DCVoltageSource(12.0), "e1", "ground")
    add_component!(net, "R", Resistor(5.0), "e1", "e2")
    add_component!(net, "Coil", ElectromagneticConverter(; turns=200), "e3", "ground", "m1", "ground")
    add_component!(net, "Act", ActuatorP(2e-3, 1e-7, MU0 * 1e-4, 1e6, 500.0), "m2", "m3", "a", "ground")
    add_component!(net, "Core", FundamentalReluctance(; reluctance_1_H=1e5), "m3", "ground")
    add_component!(net, "Mass", Mass(; mass_kg=0.01), "a")
    add_component!(net, "Spring", TranslationalSpring(; stiffness_N_m=SPRING[name]), "a", "ground")
    add_component!(net, "Damper", TranslationalDamper(; damping_N_s_m=DAMPER[name]), "a", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    return system
end

# ---------- 독립 기준해 (BigFloat RK4 + 사건 이분법) ----------
setprecision(BigFloat, 128)
struct Params
    k::BigFloat
    d::BigFloat
end
const BIG = (V=big(12), Re=big(5), N=big(200), Rcore=big(10)^5, x0=parse(BigFloat, "2e-3"), xmin=parse(BigFloat, "1e-7"),
    scale=4 * big(pi) * parse(BigFloat, "1e-7") * parse(BigFloat, "1e-4"), K=big(10)^6, D=big(500), m=parse(BigFloat, "0.01"))

function rhs(z, mode, par)
    Phi, pos, v = z
    x = BIG.x0 + pos
    Rtot = BIG.Rcore + (mode == 0 ? x : BIG.xmin) / BIG.scale
    i = Phi * Rtot / BIG.N
    dPhi = (BIG.V - BIG.Re * i) / BIG.N
    force = -Phi^2 / (2 * BIG.scale)
    if mode == 1
        force += BIG.K * (BIG.xmin - x) - BIG.D * v
    end
    dv = (force - par.k * pos - par.d * v) / BIG.m
    return [dPhi, v, dv]
end
current(z, mode) = z[1] * (BIG.Rcore + (mode == 0 ? BIG.x0 + z[2] : BIG.xmin) / BIG.scale) / BIG.N

function rk4(z, mode, par, h)
    k1 = rhs(z, mode, par)
    k2 = rhs(z .+ h / 2 .* k1, mode, par)
    k3 = rhs(z .+ h / 2 .* k2, mode, par)
    k4 = rhs(z .+ h .* k3, mode, par)
    return z .+ h / 6 .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
end
guard(z, mode) = mode == 0 ? BIG.xmin - (BIG.x0 + z[2]) : (BIG.x0 + z[2]) - BIG.xmin

function reference_solution(name, steps_per_record)
    par = Params(big(SPRING[name]), big(DAMPER[name]))
    t_end = big(STOP_S[name])
    record_dt = t_end / 100
    h = record_dt / steps_per_record
    z = [big(0), big(0), big(0)]
    mode = 0
    records = Vector{Vector{BigFloat}}()
    events = BigFloat[]
    push!(records, [current(z, mode), z[1], z[2]])
    t = big(0)
    for record in 1:100
        target = record * record_dt
        while t < target - h / 2
            znew = rk4(z, mode, par, h)
            if guard(znew, mode) > 0
                # 이분법: 걸음 안의 사건 시각 τ를 찾는다 (rk4를 짧은 간격으로 다시 쓴다).
                low = big(0); high = h
                for iteration in 1:100
                    middle = (low + high) / 2
                    if guard(rk4(z, mode, par, middle), mode) > 0
                        high = middle
                    else
                        low = middle
                    end
                end
                z = rk4(z, mode, par, high)
                mode = 1 - mode
                push!(events, t + high)
                z = rk4(z, mode, par, h - high)
            else
                z = znew
            end
            t += h
        end
        push!(records, [current(z, mode), z[1], z[2]])
    end
    return reduce(vcat, [Float64.(r)' for r in records]), events
end

function relative_error(outputs, ref)
    worst = 0.0
    for (column, row) in zip(1:3, (1, 2, 4))
        scale = maximum(abs, ref[:, column])
        worst = max(worst, maximum(abs, outputs[row, :] .- ref[:, column]) / scale)
    end
    return worst
end


# ---------- 단위 테스트용 값 ----------
# 정적: m1에 MMF 원천 100 A (N = m1), m1 − 자속 센서 − m2 − 구동기 (N = m2, S = ground, R = a, C = ground),
# a − 힘 센서 − ground (R = a, C = ground). 출력 [자속, 힘]. 상태 x를 주고 출력만 계산한다.
function static_values(x0, x)
    net = PhysicalNetwork()
    add_component!(net, "Flux", FluxSensor(), "m1", "m2")
    add_component!(net, "Force", ForceSensor(), "a", "ground")
    add_component!(net, "Source", MMFSource(; mmf_A=100), "m1", "ground")
    add_component!(net, "Act", ActuatorP(x0, 1e-7, MU0 * 1e-4, 1e6, 500.0), "m2", "ground", "a", "ground")
    block = NetworkBlock(net)
    y = zeros(2)
    NuriSystem.outputs!(y, block, [x], Float64[], 0.0)
    return y
end

# 튀어 나옴 R1: 자기 쪽은 m1 − 구동기 (N = m1, S = ground) 와 m1 − 기본 릴럭턴스 1e5 − ground (자속 0).
# 기계: a에 질량 0.01 kg (처음 속도 −1 m/s), 구동기 R = a, C = ground (x0 1 mm, xmin 1e-7, K 1e6, D 20), 운동 센서.
# 닫힌 해: 접촉 t₁ = (x0 − xmin)/1, 접촉 중 y = xmin − x는 m y'' + D y' + K y = 0, y(0) = 0, y'(0) = 1
# → y = e^{−ζωₙ τ} sin(ω_d τ)/ω_d, 떨어짐 t₂ = t₁ + π/ω_d, 그 뒤 속도 e^{−ζωₙ π/ω_d}로 등속.
function rebound_system()
    net = PhysicalNetwork()
    add_component!(net, "Motion", TranslationalMotionSensor(), "a", "ground")
    add_component!(net, "Act", ActuatorP(1e-3, 1e-7, MU0 * 1e-4, 1e6, 20.0), "m1", "ground", "a", "ground")
    add_component!(net, "Core", FundamentalReluctance(; reluctance_1_H=1e5), "m1", "ground")
    add_component!(net, "Mass", Mass(; mass_kg=0.01, initial_velocity_m_s=-1.0), "a")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    return system
end
function rebound_closed_form(t)
    omega_n = sqrt(1e6 / 0.01)
    zeta = 20.0 / (2 * 0.01 * omega_n)
    omega_d = omega_n * sqrt(1 - zeta^2)
    t1 = (1e-3 - 1e-7) / 1.0
    t2 = t1 + pi / omega_d
    if t <= t1
        return -t, -1.0
    elseif t <= t2
        tau = t - t1
        decay = exp(-zeta * omega_n * tau)
        penetration = decay * sin(omega_d * tau) / omega_d
        penetration_rate = decay * (omega_d * cos(omega_d * tau) - zeta * omega_n * sin(omega_d * tau)) / omega_d
        return (1e-7 - penetration) - 1e-3, -penetration_rate
    else
        exit_velocity = exp(-zeta * omega_n * pi / omega_d)
        return (1e-7 + exit_velocity * (t - t2)) - 1e-3, exit_velocity
    end
end
function rebound_check()
    omega_n = sqrt(1e6 / 0.01); zeta = 20.0 / (2 * 0.01 * omega_n); omega_d = omega_n * sqrt(1 - zeta^2)
    t1 = 1e-3 - 1e-7; t2 = t1 + pi / omega_d
    system = rebound_system()
    for rtol in (1e-8, 1e-10)
        result = simulate(system, DormandPrince(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol); t_end=2e-3, n_steps=100)
        y = result.outputs["net"]
        position_error = maximum(abs(y[2, k] - rebound_closed_form(result.t[k])[1]) for k in eachindex(result.t)) / 1e-3
        velocity_error = maximum(abs(y[1, k] - rebound_closed_form(result.t[k])[2]) for k in eachindex(result.t))
        times = [e.time_s for e in result.events]
        @printf("R1 DOPRI5 %.0e: events %s (t1 %.15e, t2 %.15e), position error %.2e (of 1 mm), velocity error %.2e m/s\n",
            rtol, join([@sprintf("%.15e", t) for t in times], ", "), t1, t2, position_error, velocity_error)
    end
end

function read_simscape(name)
    path = joinpath(@__DIR__, "..", "..", "benchmarks", "data", "simscape_actuator_$name.csv")
    rows = readlines(path)[2:end]
    return reduce(vcat, [parse.(Float64, split(r, ','))' for r in rows])
end

if abspath(PROGRAM_FILE) == (@__FILE__) && ARGS == ["checks"]
    println("static open x=1e-3: ", static_values(2e-3, 1e-3))
    println("static contact x=5e-8: ", static_values(1e-7, 5e-8))
    rebound_check()
elseif abspath(PROGRAM_FILE) == (@__FILE__)
    references = Dict{String, Matrix{Float64}}()
    for name in ("A1", "A2")
        coarse, events_coarse = reference_solution(name, 500)
        fine, events_fine = reference_solution(name, 1000)
        references[name] = fine
        scale = maximum(abs, fine; dims=1)
        @printf("%s reference h vs h/2: %.2e, events %s\n", name, maximum(abs.(coarse .- fine) ./ scale),
            join([@sprintf("%.12e", Float64(e)) for e in events_fine], ", "))
        simscape = read_simscape(name)
        @printf("%s Simscape vs reference: %.2e\n", name, maximum(abs.(simscape[:, 2:4] .- fine) ./ scale))
    end
    if !isempty(ARGS)
        for name in ("A1", "A2")
            open(joinpath(ARGS[1], "actuator_reference_$name.csv"), "w") do io
                println(io, "t_s,current,flux,position")
                for (i, t) in enumerate(range(0, STOP_S[name]; length=101))
                    println(io, join([@sprintf("%.17e", v) for v in vcat(t, references[name][i, :])], ","))
                end
            end
        end
    end
    for name in ("A1", "A2")
        system = build(name)
        line = name
        for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            for rtol in (1e-6, 1e-8, 1e-10)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=STOP_S[name], n_steps=100)
                line *= @sprintf(" %s %.0e %.2e", label, rtol, relative_error(result.outputs["net"], references[name]))
                if rtol == 1e-10
                    line *= @sprintf(" [sim %.1e ev %d]", relative_error(result.outputs["net"], read_simscape(name)[:, 2:4]), length(result.events))
                end
            end
        end
        println(line)
        flush(stdout)
    end
end
