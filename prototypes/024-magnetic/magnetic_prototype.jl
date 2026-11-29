# 시제품 024: Simscape Foundation 자기 블록(릴럭턴스 힘 구동기 제외)을 회로망 부품 인터페이스로 짧게 구현하고,
# 모델 K1~K4를 닫힌 해(BigFloat)와 Simscape CSV(benchmarks/matlab/simscape_magnetic.m)에 비교한다.
# 자기 분야: 위치량 mmf [A], 흐름량 자속 φ [Wb]. "N → S 자속"은 포트 N으로 들어가 S로 나오는 자속이다.
# 사용 (저장소 최상위): julia --project=. prototypes/024-magnetic/magnetic_prototype.jl [기준 CSV 출력 폴더]
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_states, component_internals, component_inputs, component_outputs,
    is_linear, initial_states, evaluate!, state_derivatives!, component_outputs!
using NuriNetwork: port_node, add_jacobian!, add_flow!, add_equation!, across, internal, state, input

setprecision(BigFloat, 256)

struct MagneticP <: NuriNetwork.Domain end
const MU0 = 4pi * 1e-7

# 릴럭턴스: mmf = R φ. R > 0이면 φ = mmf / R (컨덕턴스 1/R).
struct ReluctanceP <: Component
    reluctance::Float64
end
port_domains(::ReluctanceP) = (MagneticP, MagneticP)
evaluate!(F, J, c::ReluctanceP, view, p, mode) = NuriNetwork.evaluate_dissipator!(F, J, view, p, 1 / c.reluctance)

# 영구 자석: φ = a B0 + (a μ / l) mmf (N → S).
struct MagnetP <: Component
    offset::Float64
    conductance::Float64
end
function magnet(area, length, B0, mu)
    return MagnetP(area * B0, area * mu / length)
end
port_domains(::MagnetP) = (MagneticP, MagneticP)
evaluate!(F, J, c::MagnetP, view, p, mode) = NuriNetwork.evaluate_dissipator!(F, J, view, p, c.conductance, c.offset)

# 가변 릴럭턴스: mmf = R φ, R = max(X, X_min) / (μ0 μr A). 내부 자속 φ (R = 0도 풀린다).
struct VariableReluctanceP <: Component
    minimum::Float64
    scale::Float64
end
port_domains(::VariableReluctanceP) = (MagneticP, MagneticP)
component_internals(::VariableReluctanceP) = 1
component_inputs(::VariableReluctanceP) = 1
is_linear(::VariableReluctanceP) = false
function evaluate!(F, J, c::VariableReluctanceP, view, p, mode)
    R = max(input(p, view, 1), c.minimum) / c.scale
    phi = internal(p, view, 1)
    NuriNetwork.evaluate_through_source!(F, view, phi)
    NuriNetwork.stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    add_equation!(F, view, 1, NuriNetwork.across_difference(p, view) - R * phi)
    NuriNetwork.stamp_across_difference!(J, view, 1, 1, 2)
    add_jacobian!(J, view.internals[1], view.internals[1], -R)
end

# 전자기 변환기 (p, n 전기; N, S 자기): 상태 φ (N → S 자속), 내부 i (p → n 전류).
# mmf_N − mmf_S = Nw i, dφ/dt = −(v_p − v_n) / Nw.
struct ConverterP <: Component
    turns::Float64
end
port_domains(::ConverterP) = (NuriNetwork.Electrical, NuriNetwork.Electrical, MagneticP, MagneticP)
component_states(::ConverterP) = 1
component_internals(::ConverterP) = 1
initial_states(::ConverterP) = [0.0]
function evaluate!(F, J, c::ConverterP, view, p, mode)
    current = internal(p, view, 1)
    flux = state(p, view, 1)
    add_flow!(F, view, 1, current)
    add_flow!(F, view, 2, -current)
    add_flow!(F, view, 3, flux)
    add_flow!(F, view, 4, -flux)
    column = view.internals[1]
    add_jacobian!(J, port_node(view, 1), column, 1.0)
    add_jacobian!(J, port_node(view, 2), column, -1.0)
    row = view.internals[1]
    add_equation!(F, view, 1, across(p, view, 3) - across(p, view, 4) - c.turns * current)
    add_jacobian!(J, row, port_node(view, 3), 1.0)
    add_jacobian!(J, row, port_node(view, 4), -1.0)
    add_jacobian!(J, row, column, -c.turns)
end
function state_derivatives!(dx, c::ConverterP, view, p, mode)
    dx[view.states[1]] = -(across(p, view, 1) - across(p, view, 2)) / c.turns
end

# 원천: MMF mmf_N − mmf_S = 값. 자속 원천은 N → S 자속 = −값 (N 절점이 자속을 받는다).
struct MMFSourceP <: Component
    value::Float64
end
port_domains(::MMFSourceP) = (MagneticP, MagneticP)
component_internals(::MMFSourceP) = 1
evaluate!(F, J, c::MMFSourceP, view, p, mode) = NuriNetwork.evaluate_across_source!(F, J, view, p, c.value)

struct ControlledMMFSourceP <: Component end
port_domains(::ControlledMMFSourceP) = (MagneticP, MagneticP)
component_internals(::ControlledMMFSourceP) = 1
component_inputs(::ControlledMMFSourceP) = 1
evaluate!(F, J, c::ControlledMMFSourceP, view, p, mode) = NuriNetwork.evaluate_across_source!(F, J, view, p, input(p, view, 1))

struct FluxSourceP <: Component
    value::Float64
end
port_domains(::FluxSourceP) = (MagneticP, MagneticP)
evaluate!(F, J, c::FluxSourceP, view, p, mode) = NuriNetwork.evaluate_through_source!(F, view, -c.value)

struct ControlledFluxSourceP <: Component end
port_domains(::ControlledFluxSourceP) = (MagneticP, MagneticP)
component_inputs(::ControlledFluxSourceP) = 1
evaluate!(F, J, c::ControlledFluxSourceP, view, p, mode) = NuriNetwork.evaluate_through_source!(F, view, -input(p, view, 1))

# 센서: 자속 센서는 mmf_N = mmf_S, 출력 = N → S 자속. MMF 센서는 출력 = mmf_N − mmf_S.
struct FluxSensorP <: Component end
port_domains(::FluxSensorP) = (MagneticP, MagneticP)
component_internals(::FluxSensorP) = 1
component_outputs(::FluxSensorP) = 1
evaluate!(F, J, c::FluxSensorP, view, p, mode) = NuriNetwork.evaluate_across_source!(F, J, view, p, 0.0)
component_outputs!(y, c::FluxSensorP, view, p, mode) = (y[view.outputs[1]] = internal(p, view, 1))

struct MMFSensorP <: Component end
port_domains(::MMFSensorP) = (MagneticP, MagneticP)
component_outputs(::MMFSensorP) = 1
evaluate!(F, J, c::MMFSensorP, view, p, mode) = nothing
component_outputs!(y, c::MMFSensorP, view, p, mode) = (y[view.outputs[1]] = NuriNetwork.across_difference(p, view))

gap_reluctance(g, area, relative) = g / (MU0 * relative * area)

# ---------- 모델 (센서를 먼저 더해 출력 순서를 맞춘다) ----------
function signal!(system, name, initial, slope)
    if slope == 0
        add_block!(system, name, Constant(initial))
    else
        add_block!(system, name * "_slope", Constant(slope))
        add_block!(system, name, Integrator(initial))
        connect!(system, (name * "_slope", 1), (name, 1))
    end
end

function build(name)
    net = PhysicalNetwork()
    system = BlockSystem()
    inputs = String[]
    if name == "K1"
        add_component!(net, "I", CurrentSensor(), "e2", "e3")
        add_component!(net, "Flux", FluxSensorP(), "m1", "m2")
        add_component!(net, "MMF", MMFSensorP(), "m2", "m3")
        add_component!(net, "V", DCVoltageSource(1.0), "e1", "ground")
        add_component!(net, "R", Resistor(10.0), "e1", "e2")
        add_component!(net, "Coil", ConverterP(100.0), "e3", "ground", "m1", "ground")
        add_component!(net, "Gap", ReluctanceP(gap_reluctance(1e-3, 1e-4, 1.0)), "m2", "m3")
        add_component!(net, "Core", ReluctanceP(2e6), "m3", "ground")
    elseif name == "K2" || name == "K3"
        add_component!(net, "Flux", FluxSensorP(), "m1", "m2")
        add_component!(net, "MMF1", MMFSensorP(), "m1", "ground")
        add_component!(net, "MMF2", MMFSensorP(), "m3", "ground")
        if name == "K2"
            add_component!(net, "PM", magnet(25e-6, 0.02, 1.2, 1.05 * MU0), "m1", "ground")
            add_component!(net, "VarRel", VariableReluctanceP(0.0, MU0 * 1.0 * 1e-4), "m2", "m3")
            add_component!(net, "Core", ReluctanceP(1e6), "m3", "ground")
            signal!(system, "X_in", 1e-3, 2e-3)
            push!(inputs, "X_in")
        else
            add_component!(net, "PM", magnet(25e-6, 0.02, 1.2, 1.2 / 9e5), "m1", "ground")
            add_component!(net, "Src", ControlledMMFSourceP(), "m3", "m2")
            add_component!(net, "Core", ReluctanceP(2e6), "m3", "ground")
            signal!(system, "mmf_in", 100.0, 200.0)
            push!(inputs, "mmf_in")
        end
    elseif name == "K4"
        add_component!(net, "Flux", FluxSensorP(), "m1", "m2")
        add_component!(net, "MMF1", MMFSensorP(), "m1", "ground")
        add_component!(net, "Flux2", FluxSensorP(), "m5", "m6")
        add_component!(net, "FS", FluxSourceP(5e-6), "m1", "ground")
        add_component!(net, "CFS", ControlledFluxSourceP(), "m1", "ground")
        mu = 1.1 * MU0
        add_component!(net, "PM", magnet(25e-6, 0.02, mu * 8e5, mu), "m1", "ground")
        add_component!(net, "Core", ReluctanceP(1e6), "m2", "ground")
        add_component!(net, "MMFSrc", MMFSourceP(50.0), "m5", "ground")
        add_component!(net, "Core2", ReluctanceP(1e6), "m6", "ground")
        signal!(system, "phi_in", 0.0, 5e-6)
        push!(inputs, "phi_in")
    end
    add_block!(system, "net", NetworkBlock(net))
    for (port, source) in enumerate(inputs)
        connect!(system, (source, 1), ("net", port))
    end
    return system
end

const STOP_S = Dict("K1" => 5e-4, "K2" => 1.0, "K3" => 1.0, "K4" => 1.0)

# ---------- 닫힌 해 (BigFloat) ----------
bf(x) = parse(BigFloat, x)
function reference(name, t_float)
    t = big(t_float)
    mu0 = 4 * big(pi) * bf("1e-7")
    if name == "K1"
        Rg = bf("1e-3") / (mu0 * bf("1e-4"))
        Rm = Rg + 2 * big(10)^6
        L = big(100)^2 / Rm
        tau = L / 10
        i = (1 - exp(-t / tau)) / 10
        phi = 100 * i / Rm
        return [i, phi, Rg * phi]
    elseif name == "K2"
        a = bf("25e-6")
        G = a * bf("1.05") * mu0 / bf("0.02")
        R = (bf("1e-3") + bf("2e-3") * t) / (mu0 * bf("1e-4")) + big(10)^6
        phi = a * bf("1.2") / (1 + G * R)
        return [-phi, -R * phi, -big(10)^6 * phi]
    elseif name == "K3"
        a = bf("25e-6")
        G = a * (bf("1.2") / bf("9e5")) / bf("0.02")
        R = 2 * big(10)^6
        u = 100 + 200 * t
        phi = (a * bf("1.2") - G * u) / (1 + G * R)
        return [-phi, -R * phi - u, -R * phi]
    elseif name == "K4"
        a = bf("25e-6")
        mu = bf("1.1") * mu0
        G = a * mu / bf("0.02")
        R = big(10)^6
        mmf = (bf("5e-6") + bf("5e-6") * t - a * mu * bf("8e5")) / (G + 1 / R)
        return [mmf / R, mmf, 50 / R]
    end
end

function relative_error(outputs, ref)
    worst = 0.0
    for column in 1:3
        scale = maximum(abs, ref[:, column])
        worst = max(worst, maximum(abs, outputs[column, :] .- ref[:, column]) / scale)
    end
    return worst
end

function read_simscape(name)
    path = joinpath(@__DIR__, "..", "..", "benchmarks", "data", "simscape_magnetic_$name.csv")
    rows = readlines(path)[2:end]
    return reduce(vcat, [parse.(Float64, split(r, ','))' for r in rows])
end

if abspath(PROGRAM_FILE) == @__FILE__
    names = ["K1", "K2", "K3", "K4"]
    references = Dict{String, Matrix{Float64}}()
    for name in names
        times = range(0, STOP_S[name]; length=101)
        references[name] = reduce(vcat, [Float64.(reference(name, t))' for t in times])
        simscape = read_simscape(name)
        @printf("%s Simscape vs closed form: %.2e\n", name, relative_error(permutedims(simscape[:, 2:4]), references[name]))
    end
    if !isempty(ARGS)
        for name in names
            open(joinpath(ARGS[1], "magnetic_reference_$name.csv"), "w") do io
                println(io, "t_s,output1,output2,output3")
                for (i, t) in enumerate(range(0, STOP_S[name]; length=101))
                    println(io, join([@sprintf("%.17e", v) for v in vcat(t, references[name][i, :])], ","))
                end
            end
        end
    end
    for name in names
        system = build(name)
        line = name
        for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            for rtol in (1e-6, 1e-8, 1e-10)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=STOP_S[name], n_steps=100)
                line *= @sprintf(" %s %.0e %.2e", label, rtol, relative_error(result.outputs["net"], references[name]))
                if rtol == 1e-10
                    line *= @sprintf(" [sim %.1e]", relative_error(result.outputs["net"], read_simscape(name)[:, 2:4]))
                end
            end
        end
        println(line)
        flush(stdout)
    end
end
