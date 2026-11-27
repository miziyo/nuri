# 시제품 021: 선형 기구 부품을 017b 부품 인터페이스로 짧게 구현하고, 모델 G1, L1, W1, W2, S1, S2, P1, P2를
# 닫힌 해(analytic_check.jl)와 Simscape CSV에 비교한다. 명세 B1 한계(측정의 3배)와 B3 종속 수를 정하는 데 쓴다.
# 짧게 쓰려고 두 포트 기구(기어 상자, 바퀴-축, Simple Gear, Rack & Pinion)를 결합기 하나로 쓴다:
#   e₁ = c e₂, 포트 1 흐름량 q + μ₁ e₁, 포트 2 흐름량 −c q + μ₂ e₂ (q는 내부 미지수, 두 포트 모두 기준에 대한 흐름).
# 패키지 구현은 명세의 부품 표대로 부품마다 따로 정의한다.
# 사용 (저장소 최상위): julia --project=. prototypes/021-mechanisms/mechanisms_prototype.jl <Simscape CSV 폴더>
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_internals, evaluate!
using NuriNetwork: port_node, add_jacobian!

include(joinpath(@__DIR__, "analytic_check.jl"))
include(joinpath(@__DIR__, "..", "..", "benchmarks", "dependent_state_fixtures.jl"))
using .DependentStateFixtures: TracedNetwork, dependent_count

struct Coupler{D1, D2} <: Component
    factor::Float64
    damping_1::Float64
    damping_2::Float64
end
port_domains(::Coupler{D1, D2}) where {D1, D2} = (D1, D2)
component_internals(::Coupler) = 1
function evaluate!(F, J, c::Coupler, view, p, mode)
    q = internal(p, view, 1)
    e1 = across(p, view, 1)
    e2 = across(p, view, 2)
    n1 = port_node(view, 1)
    n2 = port_node(view, 2)
    row = view.internals[1]
    add_flow!(F, view, 1, q + c.damping_1 * e1)
    add_flow!(F, view, 2, -c.factor * q + c.damping_2 * e2)
    add_jacobian!(J, n1, row, 1.0)
    add_jacobian!(J, n2, row, -c.factor)
    add_jacobian!(J, n1, n1, c.damping_1)
    add_jacobian!(J, n2, n2, c.damping_2)
    add_equation!(F, view, 1, e1 - c.factor * e2)
    add_jacobian!(J, row, n1, 1.0)
    add_jacobian!(J, row, n2, -c.factor)
    return nothing
end

# 패키지 포트 순서의 결합기 (바퀴-축 (A, P), Rack & Pinion (P, R)): e₂ = c e₁, 포트 2 흐름량 q + μ₂ e₂,
# 포트 1 흐름량 −c q + μ₁ e₁. 내부 미지수 q는 포트 2(직선 쪽)의 흐름량이다.
struct OutputCoupler{D1, D2} <: Component
    factor::Float64
    damping_1::Float64
    damping_2::Float64
end
port_domains(::OutputCoupler{D1, D2}) where {D1, D2} = (D1, D2)
component_internals(::OutputCoupler) = 1
function evaluate!(F, J, c::OutputCoupler, view, p, mode)
    q = internal(p, view, 1)
    e1 = across(p, view, 1)
    e2 = across(p, view, 2)
    n1 = port_node(view, 1)
    n2 = port_node(view, 2)
    row = view.internals[1]
    add_flow!(F, view, 1, -c.factor * q + c.damping_1 * e1)
    add_flow!(F, view, 2, q + c.damping_2 * e2)
    add_jacobian!(J, n1, row, -c.factor)
    add_jacobian!(J, n2, row, 1.0)
    add_jacobian!(J, n1, n1, c.damping_1)
    add_jacobian!(J, n2, n2, c.damping_2)
    add_equation!(F, view, 1, e2 - c.factor * e1)
    add_jacobian!(J, row, n2, 1.0)
    add_jacobian!(J, row, n1, -c.factor)
    return nothing
end

# 지렛대: e_C = a e_A + b e_B, q_A = −a q_C, q_B = −b q_C. a = arm_BC/(arm_AC+arm_BC), b = arm_AC/(arm_AC+arm_BC).
struct Lever <: Component
    a::Float64
    b::Float64
end
lever_from_arms(arm_AC, arm_BC) = Lever(arm_BC / (arm_AC + arm_BC), arm_AC / (arm_AC + arm_BC))
port_domains(::Lever) = (MechanicalTranslational, MechanicalTranslational, MechanicalTranslational)
component_internals(::Lever) = 1
function evaluate!(F, J, c::Lever, view, p, mode)
    q = internal(p, view, 1)
    row = view.internals[1]
    add_flow!(F, view, 1, -c.a * q)
    add_flow!(F, view, 2, -c.b * q)
    add_flow!(F, view, 3, q)
    add_jacobian!(J, port_node(view, 1), row, -c.a)
    add_jacobian!(J, port_node(view, 2), row, -c.b)
    add_jacobian!(J, port_node(view, 3), row, 1.0)
    add_equation!(F, view, 1, across(p, view, 3) - c.a * across(p, view, 1) - c.b * across(p, view, 2))
    add_jacobian!(J, row, port_node(view, 3), 1.0)
    add_jacobian!(J, row, port_node(view, 1), -c.a)
    add_jacobian!(J, row, port_node(view, 2), -c.b)
    return nothing
end

const Rot = MechanicalRotational
const Tr = MechanicalTranslational

# 모델: simscape_mechanisms.m과 같은 연결. 부품 순서: 운동 센서, 기구, 원천 쪽 물체, 원천, 흐름량 센서, 출력 쪽 물체.
function build(name)
    net = PhysicalNetwork()
    rotational_output = name in ("G1", "S1", "S2")
    if rotational_output
        add_component!(net, "sensor", RotationalMotionSensor(), "out", "ground")
    else
        add_component!(net, "sensor", TranslationalMotionSensor(), "out", "ground")
    end
    value = 0.0
    if name == "G1"
        add_component!(net, "gear", Coupler{Rot, Rot}(5.0, 0.0, 0.0), "gs", "out")
        add_component!(net, "JS", Inertia(; inertia_kg_m2=0.01), "js")
        add_component!(net, "src", ControlledTorqueSource(), "js", "ground")
        add_component!(net, "ts", TorqueSensor(), "js", "gs")
        add_component!(net, "JO", Inertia(; inertia_kg_m2=0.2), "out")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=2.0), "out", "ground")
        add_component!(net, "d", RotationalDamper(; damping_N_m_s_rad=0.05), "out", "ground")
        value = 0.1
    elseif name == "L1"
        add_component!(net, "lever", lever_from_arms(0.1, 0.3), "a", "b", "lc")
        add_component!(net, "mA", Mass(; mass_kg=1.0), "a")
        add_component!(net, "src", ControlledForceSource(), "a", "ground")
        add_component!(net, "mB", Mass(; mass_kg=2.0), "b")
        add_component!(net, "k", TranslationalSpring(; stiffness_N_m=100.0), "b", "ground")
        add_component!(net, "fs", ForceSensor(), "lc", "out")
        add_component!(net, "mC", Mass(; mass_kg=0.5), "out")
        add_component!(net, "d", TranslationalDamper(; damping_N_s_m=3.0), "out", "ground")
        value = 1.0
    elseif name in ("W1", "W2")
        orientation = name == "W1" ? 1.0 : -1.0
        add_component!(net, "wheel", OutputCoupler{Rot, Tr}(orientation * 0.05, 0.0, 0.0), "j", "wp")
        add_component!(net, "J", Inertia(; inertia_kg_m2=0.001), "j")
        add_component!(net, "src", ControlledTorqueSource(), "j", "ground")
        add_component!(net, "fs", ForceSensor(), "wp", "out")
        add_component!(net, "m", Mass(; mass_kg=2.0), "out")
        add_component!(net, "d", TranslationalDamper(; damping_N_s_m=4.0), "out", "ground")
        add_component!(net, "k", TranslationalSpring(; stiffness_N_m=30.0), "out", "ground")
        value = 0.2
    elseif name in ("S1", "S2")
        s = name == "S1" ? -1.0 : 1.0
        muB = name == "S1" ? 0.002 : 0.0
        muF = name == "S1" ? 0.003 : 0.0
        add_component!(net, "gear", Coupler{Rot, Rot}(s * 2.0, muB, muF), "jb", "gf")
        add_component!(net, "JB", Inertia(; inertia_kg_m2=0.01), "jb")
        add_component!(net, "src", ControlledTorqueSource(), "jb", "ground")
        add_component!(net, "ts", TorqueSensor(), "gf", "out")
        add_component!(net, "JF", Inertia(; inertia_kg_m2=0.05), "out")
        add_component!(net, "k", RotationalSpring(; stiffness_N_m_rad=1.0), "out", "ground")
        value = 0.1
    elseif name in ("P1", "P2")
        beta = name == "P1" ? 1.0 : -1.0
        r = name == "P1" ? 0.05 : 20 * 0.005 / (2pi)
        muP = name == "P1" ? 0.001 : 0.0
        muR = name == "P1" ? 0.5 : 0.0
        add_component!(net, "rack", OutputCoupler{Rot, Tr}(beta * r, muP, muR), "j", "rr")
        add_component!(net, "J", Inertia(; inertia_kg_m2=0.001), "j")
        add_component!(net, "src", ControlledTorqueSource(), "j", "ground")
        add_component!(net, "fs", ForceSensor(), "rr", "out")
        add_component!(net, "m", Mass(; mass_kg=1.0), "out")
        add_component!(net, "k", TranslationalSpring(; stiffness_N_m=50.0), "out", "ground")
        value = 0.2
    end
    trace = TracedNetwork(NetworkBlock(net), Ref{NuriNetwork.NetworkWorkspace}())
    system = BlockSystem()
    add_block!(system, "value", Constant(value))
    add_block!(system, "net", trace)
    connect!(system, ("value", 1), ("net", 1))
    return system, trace
end

function relative_error(outputs, reference)
    worst = 0.0
    for k in 1:3
        scale = maximum(abs, reference[k, :])
        worst = max(worst, maximum(abs.(outputs[k, :] .- reference[k, :])) / scale)
    end
    return worst
end

function main(folder)
    names = ("G1", "L1", "W1", "W2", "S1", "S2", "P1", "P2")
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    tolerances = (1e-6, 1e-8, 1e-10)
    table = Dict{Tuple{String, String}, Vector{Float64}}()
    for name in names
        A, b, z0, output, t_end = models[name]
        times = range(0.0, t_end; length=101)
        reference = zeros(3, 101)
        for (i, t) in enumerate(times)
            z = solution(A, b, z0, t)
            reference[:, i] = output(z, A * z + b)
        end
        system, trace = build(name)
        rows = [parse.(Float64, split(line, ",")) for line in readlines(joinpath(folder, "simscape_mechanisms_$name.csv"))[2:end]]
        simscape = reduce(hcat, [row[2:4] for row in rows])
        for (label, kind) in methods
            errors = Float64[]
            for rtol in tolerances
                method = kind(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end, n_steps=100)
                # TracedNetwork는 상태를 출력 앞에 붙인다. 센서 출력은 상태 뒤의 3개다.
                outputs = result.outputs["net"][(end - 2):end, :]
                push!(errors, relative_error(outputs, reference))
                if rtol == 1e-10
                    @printf("%s %-6s Simscape 상대 차이 %.2e, 종속 수 %d\n", name, label,
                        relative_error(outputs, simscape), dependent_count(trace))
                end
            end
            table[(name, label)] = errors
            @printf("%s %-6s 닫힌 해 상대 오차 %s\n", name, label, join([@sprintf("%.2e", e) for e in errors], " "))
        end
    end
    println("\nB1 한계 (측정의 3배, 유효 숫자 1개로 올림):")
    for name in names
        cells = String[]
        for (label, _) in methods
            rounded = [begin
                l = 3 * e
                exponent = floor(log10(l))
                ceil(l / 10^exponent) * 10^exponent
            end for e in table[(name, label)]]
            push!(cells, join([@sprintf("%.0e", r) for r in rounded], ", "))
        end
        println("| $name | ", join(cells, " | "), " |")
    end
end

main(ARGS[1])
