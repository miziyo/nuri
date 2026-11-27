# 시제품 020: 기계 직선·회전 부품을 017b 부품 인터페이스로 짧게 구현하고, 모델 M1~M7, R1~R3을
# 닫힌 해(analytic_check.jl과 같은 행렬 지수)와 Simscape CSV에 비교한다. 명세 B1 한계(측정의 3배)를 정하는 데 쓴다.
# 패키지 구현은 분야를 타입 매개변수로 두지 않고 부품을 분야마다 따로 정의한다 (명세). 이 시제품은 짧게 쓰려고 매개변수를 쓴다.
# 사용 (저장소 최상위): julia --project=. prototypes/020-mechanical/mechanical_prototype.jl <Simscape CSV 폴더>
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using LinearAlgebra
using Printf
import NuriNetwork: port_domains, component_states, component_internals, component_inputs, component_outputs,
    initial_states, evaluate!, state_derivatives!, component_outputs!
using NuriNetwork: evaluate_across_store!, evaluate_dissipator!, evaluate_through_source!, evaluate_across_source!,
    across_difference

struct Translational <: Domain end
struct Rotational <: Domain end

# 질량·관성: q = m de/dt, 포트 1개 (다른 쪽은 기준). 위치량 저장형, 직렬 저항 0.
struct Mass{D} <: Component
    mass::Float64
    initial_velocity::Float64
end
port_domains(::Mass{D}) where {D} = (D,)
component_states(::Mass) = 1
component_internals(::Mass) = 1
initial_states(c::Mass) = [c.initial_velocity]
evaluate!(F, J, c::Mass, view, p, mode) = evaluate_across_store!(F, J, view, p, 0.0)
function state_derivatives!(dx, c::Mass, view, p, mode)
    dx[view.states[1]] = internal(p, view, 1) / c.mass
    return nothing
end

# 스프링: q = k x, dx/dt = e_R − e_C.
struct Spring{D} <: Component
    stiffness::Float64
    initial_deformation::Float64
end
port_domains(::Spring{D}) where {D} = (D, D)
component_states(::Spring) = 1
initial_states(c::Spring) = [c.initial_deformation]
evaluate!(F, J, c::Spring, view, p, mode) = evaluate_dissipator!(F, J, view, p, 0.0, c.stiffness * state(p, view, 1))
function state_derivatives!(dx, c::Spring, view, p, mode)
    dx[view.states[1]] = across_difference(p, view)
    return nothing
end

# 감쇠기: q = D (e_R − e_C).
struct Damper{D} <: Component
    damping::Float64
end
port_domains(::Damper{D}) where {D} = (D, D)
evaluate!(F, J, c::Damper, view, p, mode) = evaluate_dissipator!(F, J, view, p, c.damping)

# 관성기: q = B dw/dt, w = e_R − e_C.
struct Inerter{D} <: Component
    inertance::Float64
end
port_domains(::Inerter{D}) where {D} = (D, D)
component_states(::Inerter) = 1
component_internals(::Inerter) = 1
initial_states(::Inerter) = [0.0]
evaluate!(F, J, c::Inerter, view, p, mode) = evaluate_across_store!(F, J, view, p, 0.0)
function state_derivatives!(dx, c::Inerter, view, p, mode)
    dx[view.states[1]] = internal(p, view, 1) / c.inertance
    return nothing
end

# 힘·토크 원천: q = −u.
struct FlowSource{D} <: Component end
port_domains(::FlowSource{D}) where {D} = (D, D)
component_inputs(::FlowSource) = 1
evaluate!(F, J, c::FlowSource, view, p, mode) = evaluate_through_source!(F, view, -input(p, view, 1))

# 속도·각속도 원천: e_R − e_C = u.
struct AcrossSource{D} <: Component end
port_domains(::AcrossSource{D}) where {D} = (D, D)
component_internals(::AcrossSource) = 1
component_inputs(::AcrossSource) = 1
evaluate!(F, J, c::AcrossSource, view, p, mode) = evaluate_across_source!(F, J, view, p, input(p, view, 1))

# 운동 센서: q = 0, dp/dt = e_R − e_C, 출력 [속도, 위치].
struct MotionSensor{D} <: Component end
port_domains(::MotionSensor{D}) where {D} = (D, D)
component_states(::MotionSensor) = 1
component_outputs(::MotionSensor) = 2
initial_states(::MotionSensor) = [0.0]
evaluate!(F, J, c::MotionSensor, view, p, mode) = nothing
function state_derivatives!(dx, c::MotionSensor, view, p, mode)
    dx[view.states[1]] = across_difference(p, view)
    return nothing
end
function component_outputs!(y, c::MotionSensor, view, p, mode)
    y[view.outputs[1]] = across_difference(p, view)
    y[view.outputs[2]] = state(p, view, 1)
    return nothing
end

# 힘·토크 센서: e_R = e_C, 출력 [흐름량].
struct FlowSensor{D} <: Component end
port_domains(::FlowSensor{D}) where {D} = (D, D)
component_internals(::FlowSensor) = 1
component_outputs(::FlowSensor) = 1
evaluate!(F, J, c::FlowSensor, view, p, mode) = evaluate_across_source!(F, J, view, p, 0.0)
function component_outputs!(y, c::FlowSensor, view, p, mode)
    y[view.outputs[1]] = internal(p, view, 1)
    return nothing
end

# 모델: simscape_mechanical.m과 같은 연결. 운동 센서는 절점 "m"과 기준 사이에 있다.
function build(name)
    D = name[1] == 'R' ? Rotational : Translational
    net = PhysicalNetwork()
    add_component!(net, "sensor", MotionSensor{D}(), "m", "ground")
    force = 0.0
    sensor = false
    if name == "M1"
        add_component!(net, "mass", Mass{D}(1.0, 0.0), "m")
        force = 1.0
    elseif name == "M2"
        add_component!(net, "mass", Mass{D}(2.0, 0.0), "m")
        add_component!(net, "fs", FlowSensor{D}(), "m", "fc")
        add_component!(net, "k", Spring{D}(800.0, 0.0), "fc", "ground")
        add_component!(net, "d", Damper{D}(8.0), "m", "ground")
        force = 10.0
        sensor = true
    elseif name == "M3"
        add_component!(net, "mass", Mass{D}(1.0, 0.0), "m")
        add_component!(net, "k", Spring{D}(1e4, 0.01), "m", "ground")
        add_component!(net, "d", Damper{D}(10.0), "m", "ground")
    elseif name == "M4"
        add_component!(net, "m1", Mass{D}(1.0, 0.0), "m")
        add_component!(net, "m2", Mass{D}(3.0, 0.0), "m")
        add_component!(net, "k", Spring{D}(400.0, 0.0), "m", "ground")
        add_component!(net, "d", Damper{D}(4.0), "m", "ground")
        force = 2.0
    elseif name == "M5"
        add_component!(net, "mass", Mass{D}(1.0, 0.0), "m")
        add_component!(net, "fs", FlowSensor{D}(), "fr", "ground")
        add_component!(net, "k1", Spring{D}(300.0, 0.0), "fr", "n")
        add_component!(net, "k2", Spring{D}(600.0, 0.0), "m", "n")
        add_component!(net, "d", Damper{D}(2.0), "m", "ground")
        force = 1.0
        sensor = true
    elseif name == "M6"
        add_component!(net, "mass", Mass{D}(1.0, 0.0), "m")
        add_component!(net, "b", Inerter{D}(0.5), "m", "ground")
        add_component!(net, "k", Spring{D}(100.0, 0.0), "m", "ground")
        force = 1.0
    elseif name == "R1"
        add_component!(net, "J", Mass{D}(0.02, 0.0), "m")
        add_component!(net, "fs", FlowSensor{D}(), "m", "fc")
        add_component!(net, "k", Spring{D}(5.0, 0.0), "fc", "ground")
        add_component!(net, "d", Damper{D}(0.01), "m", "ground")
        force = 0.1
        sensor = true
    elseif name == "R2"
        add_component!(net, "J2", Mass{D}(0.03, 0.0), "m")
        add_component!(net, "J1", Mass{D}(0.01, 0.0), "j1")
        add_component!(net, "fs", FlowSensor{D}(), "j1", "fc")
        add_component!(net, "k", Spring{D}(2.0, 0.0), "fc", "m")
        add_component!(net, "d", Damper{D}(0.005), "j1", "m")
        force = 0.05
        sensor = true
    elseif name == "M7"
        add_component!(net, "mass", Mass{D}(1.0, 0.0), "m")
        add_component!(net, "d", Damper{D}(5.0), "a", "m")
        add_component!(net, "fs", FlowSensor{D}(), "a", "fc")
        add_component!(net, "k", Spring{D}(200.0, 0.0), "fc", "m")
        force = 0.5
        sensor = true
    elseif name == "R3"
        add_component!(net, "J", Mass{D}(0.01, 0.0), "m")
        add_component!(net, "b", Inerter{D}(0.02), "m", "ground")
        add_component!(net, "d", Damper{D}(0.01), "m", "ground")
        add_component!(net, "fs", FlowSensor{D}(), "a", "fc")
        add_component!(net, "k", Spring{D}(1.0, 0.0), "fc", "m")
        force = 2.0
        sensor = true
    end
    if name == "M7" || name == "R3"
        add_component!(net, "source", AcrossSource{D}(), "a", "ground")
    else
        source_node = name == "R2" ? "j1" : "m"
        add_component!(net, "source", FlowSource{D}(), source_node, "ground")
    end
    system = BlockSystem()
    add_block!(system, "force", Constant(force))
    add_block!(system, "net", NetworkBlock(net))
    connect!(system, ("force", 1), ("net", 1))
    return system, sensor
end

# 닫힌 해 (analytic_check.jl과 같다).
second_order(m, d, k, f, p0=0.0) = ([0.0 1.0; -k/m -d/m], [0.0, f / m], [p0, 0.0])
function closed_form(A, b, z0, t)
    n = length(z0)
    M = zeros(n + 1, n + 1)
    M[1:n, 1:n] = A
    M[1:n, n + 1] = b
    return (exp(M * t) * vcat(z0, 1.0))[1:n]
end
const MODELS = Dict(
    "M1" => (second_order(1.0, 0.0, 0.0, 1.0)..., 2, 1, z -> 0.0, 1.0),
    "M2" => (second_order(2.0, 8.0, 800.0, 10.0)..., 2, 1, z -> 800 * z[1], 1.0),
    "M3" => (second_order(1.0, 10.0, 1e4, -1e4 * 0.01)..., 2, 1, z -> 0.0, 0.2),
    "M4" => (second_order(4.0, 4.0, 400.0, 2.0)..., 2, 1, z -> 0.0, 1.0),
    "M5" => (second_order(1.0, 2.0, 200.0, 1.0)..., 2, 1, z -> 200 * z[1], 1.0),
    "M6" => (second_order(1.5, 0.0, 100.0, 1.0)..., 2, 1, z -> 0.0, 1.0),
    "R1" => (second_order(0.02, 0.01, 5.0, 0.1)..., 2, 1, z -> 5 * z[1], 2.0),
)
# 원천 위치 x_a = u t를 상태로 더한다: z = [p, v, x_a].
let m = 1.0, k = 200.0, d = 5.0, u = 0.5
    A = [0 1 0; -k/m -d/m k/m; 0 0 0]
    MODELS["M7"] = (Float64.(A), [0.0, d * u / m, u], zeros(3), 2, 1, z -> k * (z[3] - z[1]), 1.0)
end
let J = 0.03, k = 1.0, d = 0.01, u = 2.0
    A = [0 1 0; -k/J -d/J k/J; 0 0 0]
    MODELS["R3"] = (Float64.(A), [0.0, 0.0, u], zeros(3), 2, 1, z -> k * (z[3] - z[1]), 2.0)
end
let J1 = 0.01, J2 = 0.03, k = 2.0, d = 0.005, T = 0.05
    A = [0 1 0 0; -k/J1 -d/J1 k/J1 d/J1; 0 0 0 1; k/J2 d/J2 -k/J2 -d/J2]
    MODELS["R2"] = (Float64.(A), [0.0, T / J1, 0.0, 0.0], zeros(4), 4, 3, z -> k * (z[1] - z[3]), 2.0)
end

# 상대 오차: 출력마다 (기록 101개의 최대 절대 오차 / 기준 최대 크기), 세 출력 중 최대.
function relative_error(outputs, reference, has_sensor)
    worst = 0.0
    count = has_sensor ? 3 : 2
    for k in 1:count
        scale = maximum(abs, reference[k, :])
        worst = max(worst, maximum(abs.(outputs[k, :] .- reference[k, :])) / scale)
    end
    return worst
end

function main(folder)
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    tolerances = (1e-6, 1e-8, 1e-10)
    table = Dict{Tuple{String, String}, Vector{Float64}}()
    for name in ("M1", "M2", "M3", "M4", "M5", "M6", "M7", "R1", "R2", "R3")
        A, b, z0, iv, ip, sensor_of, t_end = MODELS[name]
        times = range(0.0, t_end; length=101)
        reference = zeros(3, 101)
        for (i, t) in enumerate(times)
            z = closed_form(A, b, z0, t)
            reference[:, i] = [z[iv], z[ip], sensor_of(z)]
        end
        system, has_sensor = build(name)
        rows = [parse.(Float64, split(line, ",")) for line in readlines(joinpath(folder, "simscape_mechanical_$name.csv"))[2:end]]
        simscape = reduce(hcat, [row[2:4] for row in rows])
        for (label, kind) in methods
            errors = Float64[]
            for rtol in tolerances
                method = kind(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end, n_steps=100)
                outputs = result.outputs["net"]
                push!(errors, relative_error(outputs, reference, has_sensor))
                if rtol == 1e-10
                    @printf("%s %-6s Simscape 상대 차이 %.2e\n", name, label, relative_error(outputs, simscape, has_sensor))
                end
            end
            table[(name, label)] = errors
            @printf("%s %-6s 닫힌 해 상대 오차 %s\n", name, label, join([@sprintf("%.2e", e) for e in errors], " "))
        end
    end
    println("\nB1 한계 (측정의 3배, 유효 숫자 1개로 올림):")
    for name in ("M1", "M2", "M3", "M4", "M5", "M6", "M7", "R1", "R2", "R3")
        cells = String[]
        for (label, _) in methods
            limits = [3 * e for e in table[(name, label)]]
            rounded = [begin
                exponent = floor(log10(l))
                ceil(l / 10^exponent) * 10^exponent
            end for l in limits]
            push!(cells, join([@sprintf("%.0e", r) for r in rounded], ", "))
        end
        println("| $name | ", join(cells, " | "), " |")
    end
end

main(ARGS[1])
