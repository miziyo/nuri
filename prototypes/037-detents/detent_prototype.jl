# 시제품 037: Simscape Driveline Rotational / Translational Detent (암호화 소스, 검은 상자 시험으로 정한 법칙, notes.md).
# R에서 C로 전달하는 토크·힘 q = q_d(φ) + μ_visc v + r_f q_peak tanh(4 v/v_thr), φ = 상대 위치 (상태), v = e_R − e_C.
# q_d: "점마다 감은 표 하나". 노치 중심 c_k마다 표 점 (x_j, y_j)를 옮겨 X = wrap(c_k + x_j), Y = y_j로 모은 뒤 X로 정렬한다.
#      q_d(φ) = 표 보간 (linear 또는 makima), 입력 wrap(φ), 범위 밖은 끝 값. wrap(a) = mod(a + π, 2π) − π (회전만).
#      peak/width 방식의 표 점: x = KNOT_X · W/2, y = KNOT_Y · q_peak (13점, linear).
# 사용 (저장소 최상위): julia --project=. prototypes/037-detents/detent_prototype.jl [N1 N2 N3]
#      환경 변수 DETENT_MODES = 1이면 표 구간 모드 판 (꺾임 감시 함수)을 쓴다.
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_states, initial_states, evaluate!, state_derivatives!, is_linear
import NuriNetwork: component_guards, guard_directions, initial_mode, next_mode, guards!
using NuriNetwork: state, across_difference, evaluate_dissipator!

const KNOT_X = [-1, -5 / 6, -2 / 3, -1 / 2, -1 / 3, -1 / 6, 0, 1 / 6, 1 / 3, 1 / 2, 2 / 3, 5 / 6, 1]
const KNOT_Y = [0, -0.25, -0.75, -1, -0.75, -0.25, 0, 0.25, 0.75, 1, 0.75, 0.25, 0]

wrap_angle(a) = mod(a + pi, 2pi) - pi

struct DetentP <: Component
    rotational::Bool
    xs::Vector{Float64}      # 합친 표의 위치 점 (정렬, 회전은 감음) [rad 또는 m]
    ys::Vector{Float64}      # 표 값 [N·m 또는 N]
    slopes::Vector{Float64}  # makima 기울기 (linear면 빈 벡터)
    wrap::Bool
    viscous::Float64
    kinetic::Float64         # r_f q_peak
    threshold::Float64       # v_thr
    x0::Float64
end

function makima_slopes(x, y)
    n = length(x)
    delta = [(y[i + 1] - y[i]) / (x[i + 1] - x[i]) for i in 1:(n - 1)]
    # 양 끝에 두 개씩 늘인다 (MATLAB makima).
    d = vcat(3 * delta[1] - 2 * delta[2], 2 * delta[1] - delta[2], delta, 2 * delta[end] - delta[end - 1],
        3 * delta[end] - 2 * delta[end - 1])
    s = zeros(n)
    for i in 1:n
        dm2, dm1, d0, dp1 = d[i], d[i + 1], d[i + 2], d[i + 3]
        w1 = abs(dp1 - d0) + abs(dp1 + d0) / 2
        w2 = abs(dm1 - dm2) + abs(dm1 + dm2) / 2
        s[i] = w1 + w2 == 0 ? 0.0 : (w1 * dm1 + w2 * d0) / (w1 + w2)
    end
    return s
end

# 표 구간 i (X_i ≤ d ≤ X_{i+1})의 보간 값. i = 0은 첫 점 아래, i = n은 끝 점 위 (끝 값).
function interval_value(c::DetentP, d, i)
    xs = c.xs
    if i <= 0
        return c.ys[1]
    elseif i >= length(xs)
        return c.ys[end]
    end
    h = xs[i + 1] - xs[i]
    t = (d - xs[i]) / h
    if isempty(c.slopes)
        return c.ys[i] + t * (c.ys[i + 1] - c.ys[i])
    end
    h00 = 2t^3 - 3t^2 + 1; h10 = t^3 - 2t^2 + t; h01 = -2t^3 + 3t^2; h11 = t^3 - t^2
    return h00 * c.ys[i] + h10 * h * c.slopes[i] + h01 * c.ys[i + 1] + h11 * h * c.slopes[i + 1]
end

profile_value(c::DetentP, d) = interval_value(c, d, searchsortedlast(c.xs, d))
detent_force(c::DetentP, phi) = profile_value(c, c.wrap ? wrap_angle(phi) : phi)

function DetentP(; rotational=true, parameterization=:peak, peak=0.25, width=5 * pi / 180, xs=Float64[], ys=Float64[],
        interp=:linear, centers=[0.0], wrap=true, viscous=0.1, ratio=0.01, threshold=10 * 2pi / 60, x0=0.0)
    if parameterization == :peak
        px = KNOT_X .* (width / 2); py = KNOT_Y .* peak; qpeak = peak; interp = :linear
    else
        px = collect(Float64, xs); py = collect(Float64, ys); qpeak = maximum(abs, py)
    end
    wrapped = rotational && wrap
    X = Float64[]; Y = Float64[]
    for center in centers
        shifted = center .+ px
        append!(X, wrapped ? wrap_angle.(shifted) : shifted)
        append!(Y, py)
    end
    order = sortperm(X)
    X = X[order]; Y = Y[order]
    slopes = interp == :makima ? makima_slopes(X, Y) : Float64[]
    return DetentP(rotational, X, Y, slopes, wrapped, viscous, ratio * qpeak, threshold, x0)
end

port_domains(c::DetentP) = c.rotational ? (MechanicalRotational, MechanicalRotational) : (MechanicalTranslational, MechanicalTranslational)
component_states(::DetentP) = 1
initial_states(c::DetentP) = [c.x0]
is_linear(::DetentP) = false

function detent_evaluate!(F, J, c::DetentP, view, p, detent_part)
    v = across_difference(p, view)
    factor = tanh(4 * v / c.threshold)
    offset = detent_part + c.kinetic * factor
    # q = offset(φ, v) + μ_visc v. 기울기 G = μ_visc + q_k (4/v_thr)(1 − tanh²). offset의 v 부분은 G v로 바꿔 쓴다.
    conductance = c.viscous + c.kinetic * (4 / c.threshold) * (1 - factor^2)
    return evaluate_dissipator!(F, J, view, p, conductance, offset + (c.viscous - conductance) * v)
end

evaluate!(F, J, c::DetentP, view, p, mode) = detent_evaluate!(F, J, c, view, p, detent_force(c, state(p, view, 1)))

function state_derivatives!(dx, ::DetentP, view, p, mode)
    dx[view.states[1]] = across_difference(p, view)
    return nothing
end

# ---------------------------------------------------------------------------------------------
# 표 구간 모드 판. 꺾이는 점 = 합친 표의 X (회전은 ±π도 경계). 구간 s = 1..S, 경계 [P_s, P_{s+1}].
# 모드 = s. 감시 함수 2개 (구간 아래 끝, 위 끝을 지남). 노치 수와 무관하다.
# 회전은 구간 가운데를 기준으로 감는다: d = mod(φ − 가운데 + π, 2π) − π + 가운데. 구간 안에서 연속이다.
struct DetentModeP <: Component
    base::DetentP
    bounds::Vector{Float64}   # P_1 < ... < P_{S+1}
    intervals::Vector{Int}    # 구간 s의 표 구간 번호 i
end

function DetentModeP(base::DetentP)
    inner = unique(base.wrap ? filter(x -> -pi < x < pi, base.xs) : base.xs)
    bounds = base.wrap ? vcat(-pi, inner, pi) : vcat(-Inf, inner, Inf)
    intervals = Int[]
    for s in 1:(length(bounds) - 1)
        lower = bounds[s]; upper = bounds[s + 1]
        probe = isfinite(lower) ? (isfinite(upper) ? (lower + upper) / 2 : lower + 1.0) : upper - 1.0
        push!(intervals, searchsortedlast(base.xs, probe))
    end
    return DetentModeP(base, bounds, intervals)
end

segment_count(c::DetentModeP) = length(c.bounds) - 1
port_domains(c::DetentModeP) = port_domains(c.base)
component_states(::DetentModeP) = 1
initial_states(c::DetentModeP) = [c.base.x0]
is_linear(::DetentModeP) = false
component_guards(::DetentModeP) = 2
guard_directions(::DetentModeP) = (1, 1)

function segment_position(c::DetentModeP, phi, s)
    if !c.base.wrap
        return phi
    end
    middle = (c.bounds[s] + c.bounds[s + 1]) / 2
    # 2π의 정수배만 뺀다 (mod 식은 φ = 경계에서 반올림 오차 ±2e-16을 만들어 이웃 구간이 서로 넘긴다).
    turns = round((phi - middle) / (2pi))
    return phi - turns * 2pi
end

function initial_mode(c::DetentModeP)
    d = c.base.wrap ? wrap_angle(c.base.x0) : c.base.x0
    return clamp(searchsortedlast(c.bounds, d), 1, segment_count(c))
end

function evaluate!(F, J, c::DetentModeP, view, p, mode)
    d = segment_position(c, state(p, view, 1), mode)
    return detent_evaluate!(F, J, c.base, view, p, interval_value(c.base, d, c.intervals[mode]))
end

function state_derivatives!(dx, ::DetentModeP, view, p, mode)
    dx[view.states[1]] = across_difference(p, view)
    return nothing
end

function guards!(g, c::DetentModeP, view, p, mode)
    d = segment_position(c, state(p, view, 1), mode)
    lower = c.bounds[mode]; upper = c.bounds[mode + 1]
    g[view.guards[1]] = isfinite(lower) ? lower - d : -1.0
    g[view.guards[2]] = isfinite(upper) ? d - upper : -1.0
    return nothing
end

function next_mode(c::DetentModeP, mode, guard)
    count = segment_count(c)
    if guard == 1
        return mode == 1 ? count : mode - 1
    end
    return mode == count ? 1 : mode + 1
end

add_detent!(net, detent, ports...) = add_component!(net, "detent", get(ENV, "DETENT_MODES", "0") == "1" ? DetentModeP(detent) : detent, ports...)

const STOP_S = Dict("N1" => 5.0, "N2" => 5.0, "N3" => 5.0)

# N1: 관성 0.001 (R, 처음 3 rad/s), Rotational Detent (R − 기준; peak 0.05, W 20°, 노치 3개 같은 간격, μ_visc 0.0005,
#     r_f 0.05, ω_thr 10 rpm, φ0 0), 5 s. 노치를 여러 번 지나며 감기다가 한 노치에 갇힌다.
# N2: 관성 0.002 (R), Rotational Detent (표 [−5 −4 −3 −1 1 3 4 5]°, [0 0 −.25 −.1 .1 .25 0 0] N·m, makima,
#     중심 [−40, 0, 30, 85]°, μ_visc 0.01, r_f 0.02, ω_thr 10 rpm, φ0 0), 비틀림 스프링 0.3 (R − 기준), 토크 0.4 sin 2t (R), 5 s.
# N3: 질량 0.2 (R), Translational Detent (R − 기준; peak 10 N, W 30 mm, μ_visc 0.1, r_f 0.01, v_thr 0.05, x0 −20 mm),
#     직선 스프링 100 N/m (R − 기준), 힘 12 sin 2t (R), 5 s.
function build(name; linear_solver=:auto)
    net = PhysicalNetwork()
    sources = Pair{String, Any}[]
    if name == "N1"
        add_component!(net, "sens", RotationalMotionSensor(), "r", "ground")
        add_component!(net, "J", Inertia(; inertia_kg_m2=0.001, initial_velocity_rad_s=3.0), "r")
        add_detent!(net, DetentP(; peak=0.05, width=20 * pi / 180, centers=[0.0, 2pi / 3, 4pi / 3],
            viscous=0.0005, ratio=0.05), "r", "ground")
    elseif name == "N2"
        add_component!(net, "sens", RotationalMotionSensor(), "r", "ground")
        add_component!(net, "J", Inertia(; inertia_kg_m2=0.002), "r")
        add_detent!(net, DetentP(; parameterization=:table, xs=[-5, -4, -3, -1, 1, 3, 4, 5] .* (pi / 180),
            ys=[0, 0, -0.25, -0.1, 0.1, 0.25, 0, 0], interp=:makima, centers=[-40, 0, 30, 85] .* (pi / 180),
            viscous=0.01, ratio=0.02), "r", "ground")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=0.3), "r", "ground")
        add_component!(net, "src", ControlledTorqueSource(), "r", "ground")
        push!(sources, "tau" => SineWave(; amplitude=0.4, angular_frequency_rad_s=2.0))
    else
        add_component!(net, "sens", TranslationalMotionSensor(), "r", "ground")
        add_component!(net, "M", Mass(; mass_kg=0.2), "r")
        add_detent!(net, DetentP(; rotational=false, peak=10.0, width=0.03, viscous=0.1, ratio=0.01,
            threshold=0.05, x0=-0.02), "r", "ground")
        add_component!(net, "k", TranslationalSpring(; stiffness_N_m=100.0), "r", "ground")
        add_component!(net, "src", ControlledForceSource(), "r", "ground")
        push!(sources, "F" => SineWave(; amplitude=12.0, angular_frequency_rad_s=2.0))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net; linear_solver))
    for (port, (label, block)) in enumerate(sources)
        add_block!(system, label, block)
        connect!(system, (label, 1), ("net", port))
    end
    return system
end

# 출력: 센서 [속도, 위치] (위치는 센서 변위, φ0 = 0이라 N1, N2는 φ와 같다. N3은 x − x0).
model_outputs(result, name) = result.outputs["net"][[1, 2], :]

function main(names)
    for name in names
        fine = simulate(build(name), DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15); t_end=STOP_S[name], n_steps=100)
        reference = model_outputs(fine, name)
        @printf("%s: 사건 %d개, 출력 끝 %s\n", name, length(fine.events), string(round.(reference[:, end]; sigdigits=6)))
        for (label, kind) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            for rtol in (1e-6, 1e-9)
                result = nothing
                seconds = @elapsed result = simulate(build(name), kind(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol);
                    t_end=STOP_S[name], n_steps=100)
                outputs = model_outputs(result, name)
                error = maximum(maximum(abs.(outputs[k, :] .- reference[k, :])) / maximum(abs, reference[k, :]) for k in axes(reference, 1))
                @printf("   %-6s rtol %.0e  오차 %.1e  %.3f s\n", label, rtol, error, seconds)
            end
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    main(isempty(ARGS) ? ["N1", "N2", "N3"] : ARGS)
end
