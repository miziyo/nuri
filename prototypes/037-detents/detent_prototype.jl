# 시제품 037: Simscape Driveline Rotational / Translational Detent (암호화 소스, 검은 상자 시험으로 정한 법칙, notes.md).
# R에서 C로 전달하는 토크·힘 q = q_d(φ) + μ_visc v + r_f q_peak tanh(4 v/v_thr), φ = 상대 위치 (상태), v = e_R − e_C.
# q_d: 노치마다 d = (감기) φ − 중심, 곡선 g(d)의 합. g는 조각 직선 (peak/width) 또는 표 (linear, makima, 범위 밖은 끝 값).
# 사용 (저장소 최상위): julia --project=. prototypes/037-detents/detent_prototype.jl [N1 N2 N3]
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_states, initial_states, evaluate!, state_derivatives!, is_linear
using NuriNetwork: state, across_difference, evaluate_dissipator!

const KNOT_X = [-1, -5 / 6, -2 / 3, -1 / 2, -1 / 3, -1 / 6, 0, 1 / 6, 1 / 3, 1 / 2, 2 / 3, 5 / 6, 1]
const KNOT_Y = [0, -0.25, -0.75, -1, -0.75, -0.25, 0, 0.25, 0.75, 1, 0.75, 0.25, 0]

struct DetentP <: Component
    rotational::Bool
    xs::Vector{Float64}      # 곡선의 위치 점 [rad 또는 m] (peak/width는 KNOT_X · W/2)
    ys::Vector{Float64}      # 곡선 값 [N·m 또는 N]
    slopes::Vector{Float64}  # makima 기울기 (linear면 빈 벡터)
    outside_zero::Bool       # peak/width는 범위 밖 0, 표는 끝 값
    centers::Vector{Float64}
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

function profile_value(c::DetentP, d)
    xs = c.xs
    if d <= xs[1]
        return c.outside_zero ? 0.0 : c.ys[1]
    elseif d >= xs[end]
        return c.outside_zero ? 0.0 : c.ys[end]
    end
    i = searchsortedlast(xs, d)
    h = xs[i + 1] - xs[i]
    t = (d - xs[i]) / h
    if isempty(c.slopes)
        return c.ys[i] + t * (c.ys[i + 1] - c.ys[i])
    end
    h00 = 2t^3 - 3t^2 + 1; h10 = t^3 - 2t^2 + t; h01 = -2t^3 + 3t^2; h11 = t^3 - t^2
    return h00 * c.ys[i] + h10 * h * c.slopes[i] + h01 * c.ys[i + 1] + h11 * h * c.slopes[i + 1]
end

function detent_force(c::DetentP, phi)
    total = 0.0
    for center in c.centers
        d = phi - center
        if c.wrap
            d = mod(d + pi, 2pi) - pi
        end
        total += profile_value(c, d)
    end
    return total
end

function DetentP(; rotational=true, parameterization=:peak, peak=0.25, width=5 * pi / 180, xs=Float64[], ys=Float64[],
        interp=:linear, centers=[0.0], wrap=true, viscous=0.1, ratio=0.01, threshold=10 * 2pi / 60, x0=0.0)
    if parameterization == :peak
        px = KNOT_X .* (width / 2); py = KNOT_Y .* peak; slopes = Float64[]; zero_out = true; qpeak = peak
    else
        px = collect(Float64, xs); py = collect(Float64, ys); zero_out = false; qpeak = maximum(abs, py)
        slopes = interp == :makima ? makima_slopes(px, py) : Float64[]
    end
    return DetentP(rotational, px, py, slopes, zero_out, collect(Float64, centers), rotational && wrap, viscous, ratio * qpeak, threshold, x0)
end

port_domains(c::DetentP) = c.rotational ? (MechanicalRotational, MechanicalRotational) : (MechanicalTranslational, MechanicalTranslational)
component_states(::DetentP) = 1
initial_states(c::DetentP) = [c.x0]
is_linear(::DetentP) = false

function evaluate!(F, J, c::DetentP, view, p, mode)
    v = across_difference(p, view)
    factor = tanh(4 * v / c.threshold)
    offset = detent_force(c, state(p, view, 1)) + c.kinetic * factor
    # q = offset(φ, v) + μ_visc v. 기울기 G = μ_visc + q_k (4/v_thr)(1 − tanh²). offset의 v 부분은 G v로 바꿔 쓴다.
    conductance = c.viscous + c.kinetic * (4 / c.threshold) * (1 - factor^2)
    return evaluate_dissipator!(F, J, view, p, conductance, offset + (c.viscous - conductance) * v)
end

function state_derivatives!(dx, ::DetentP, view, p, mode)
    dx[view.states[1]] = across_difference(p, view)
    return nothing
end

# 환경 변수 DETENT_MODES = 1이면 구간 모드 판 (꺾임 감시 함수)을 쓴다.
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
        @printf("%s: 출력 끝 %s\n", name, string(round.(reference[:, end]; sigdigits=6)))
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


# ---------------------------------------------------------------------------------------------
# 구간 모드 판 (꺾임 감시 함수). 노치 k마다 곡선 구간 s ∈ 0..n (n = 점 수, 0은 첫 점 아래, n은 끝 점 위)를 모드로 둔다.
# 모드 = Σ s_k B^(k−1), B = n + 1. 감시 함수는 노치마다 둘 (구간 아래 끝, 위 끝을 지남).
# 감기 (회전)는 구간 가운데를 기준으로 한다: d = mod(φ − 중심 − 가운데 + π, 2π) − π + 가운데. 구간 안에서 연속이다.
import NuriNetwork: component_guards, guard_directions, initial_mode, next_mode, guards!

struct DetentModeP <: Component
    base::DetentP
end
segment_count(c::DetentModeP) = length(c.base.xs) + 1
port_domains(c::DetentModeP) = port_domains(c.base)
component_states(::DetentModeP) = 1
initial_states(c::DetentModeP) = [c.base.x0]
is_linear(::DetentModeP) = false
component_guards(c::DetentModeP) = 2 * length(c.base.centers)
guard_directions(c::DetentModeP) = Tuple(ones(Int, 2 * length(c.base.centers)))

function segment_bounds(c::DetentModeP, s)
    xs = c.base.xs; n = length(xs)
    lower = s == 0 ? (c.base.wrap ? -pi : -Inf) : xs[s]
    upper = s == n ? (c.base.wrap ? pi : Inf) : xs[s + 1]
    return lower, upper
end
segment_of(c::DetentModeP, mode, k) = div(mode, segment_count(c)^(k - 1)) % segment_count(c)

function segment_distance(c::DetentModeP, phi, k, s)
    d = phi - c.base.centers[k]
    if c.base.wrap
        lower, upper = segment_bounds(c, s)
        middle = (lower + upper) / 2
        d = mod(d - middle + pi, 2pi) - pi + middle
    end
    return d
end

function segment_value(c::DetentModeP, d, s)
    b = c.base; xs = b.xs; n = length(xs)
    if s == 0
        return b.outside_zero ? 0.0 : b.ys[1]
    elseif s == n
        return b.outside_zero ? 0.0 : b.ys[end]
    end
    h = xs[s + 1] - xs[s]; t = (d - xs[s]) / h
    if isempty(b.slopes)
        return b.ys[s] + t * (b.ys[s + 1] - b.ys[s])
    end
    h00 = 2t^3 - 3t^2 + 1; h10 = t^3 - 2t^2 + t; h01 = -2t^3 + 3t^2; h11 = t^3 - t^2
    return h00 * b.ys[s] + h10 * h * b.slopes[s] + h01 * b.ys[s + 1] + h11 * h * b.slopes[s + 1]
end

function initial_mode(c::DetentModeP)
    mode = 0
    for k in eachindex(c.base.centers)
        d = c.base.x0 - c.base.centers[k]
        if c.base.wrap
            d = mod(d + pi, 2pi) - pi
        end
        s = searchsortedlast(c.base.xs, d)
        mode += s * segment_count(c)^(k - 1)
    end
    return mode
end

function evaluate!(F, J, c::DetentModeP, view, p, mode)
    b = c.base
    phi = state(p, view, 1)
    total = 0.0
    for k in eachindex(b.centers)
        s = segment_of(c, mode, k)
        total += segment_value(c, segment_distance(c, phi, k, s), s)
    end
    v = across_difference(p, view)
    factor = tanh(4 * v / b.threshold)
    conductance = b.viscous + b.kinetic * (4 / b.threshold) * (1 - factor^2)
    return evaluate_dissipator!(F, J, view, p, conductance, total + b.kinetic * factor + (b.viscous - conductance) * v)
end

function state_derivatives!(dx, ::DetentModeP, view, p, mode)
    dx[view.states[1]] = across_difference(p, view)
    return nothing
end

function guards!(g, c::DetentModeP, view, p, mode)
    phi = state(p, view, 1)
    for k in eachindex(c.base.centers)
        s = segment_of(c, mode, k)
        lower, upper = segment_bounds(c, s)
        d = segment_distance(c, phi, k, s)
        g[view.guards[2k - 1]] = isfinite(lower) ? lower - d : -1.0
        g[view.guards[2k]] = isfinite(upper) ? d - upper : -1.0
    end
    return nothing
end

function next_mode(c::DetentModeP, mode, guard)
    k = div(guard + 1, 2)
    s = segment_of(c, mode, k)
    n = segment_count(c) - 1
    if isodd(guard)
        new_s = s == 0 ? n : s - 1
    else
        new_s = s == n ? 0 : s + 1
    end
    return mode + (new_s - s) * segment_count(c)^(k - 1)
end

if abspath(PROGRAM_FILE) == @__FILE__
    main(isempty(ARGS) ? ["N1", "N2", "N3"] : ARGS)
end
