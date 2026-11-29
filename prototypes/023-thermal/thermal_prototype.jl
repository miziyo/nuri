# 시제품 023: Simscape Foundation 열 블록을 회로망 부품 인터페이스로 짧게 구현하고, 모델 H1~H6을
# 닫힌 해(BigFloat)와 Simscape CSV(benchmarks/matlab/simscape_thermal.m)에 비교한다.
# 명세의 B1 한계(측정의 3배)와 B2(Simscape 차이)를 정하고, 속도 비교용 기준 CSV를 쓴다.
# 사용 (저장소 최상위): julia --project=. prototypes/023-thermal/thermal_prototype.jl [기준 CSV 출력 폴더]
using NuriNetwork
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF
using Printf
import NuriNetwork: port_domains, component_states, component_internals, component_inputs, component_outputs,
    is_linear, initial_states, evaluate!, state_derivatives!, component_outputs!
using NuriNetwork: port_node, add_jacobian!, add_flow!, add_equation!, across, internal, state, input

setprecision(BigFloat, 256)

struct ThermalP <: NuriNetwork.Domain end

# ---------- 부품 ----------
# 열용량: T = x (상태), 흐름량 q가 질량으로 들어간다. C dT/dt = q.
struct MassP <: Component
    capacity::Float64
    initial::Float64
end
port_domains(::MassP) = (ThermalP,)
component_states(::MassP) = 1
component_internals(::MassP) = 1
initial_states(c::MassP) = [c.initial]
evaluate!(F, J, c::MassP, view, p, mode) = NuriNetwork.evaluate_across_store!(F, J, view, p, 0.0)
function state_derivatives!(dx, c::MassP, view, p, mode)
    dx[view.states[1]] = internal(p, view, 1) / c.capacity
end

# 상수 컨덕턴스 Q = G (T_A − T_B): 열저항 (G = 1/R), 대류 (G = A h), 전도 (G = A k / d 또는 2π L k / ln(d_o/d_i)).
struct ConductanceP <: Component
    conductance::Float64
end
port_domains(::ConductanceP) = (ThermalP, ThermalP)
evaluate!(F, J, c::ConductanceP, view, p, mode) = NuriNetwork.evaluate_dissipator!(F, J, view, p, c.conductance)

# 열저항 0: T_A = T_B (내부 흐름량). 무한 열저항과 완전 단열은 식이 없다.
struct ShortP <: Component end
port_domains(::ShortP) = (ThermalP, ThermalP)
component_internals(::ShortP) = 1
evaluate!(F, J, c::ShortP, view, p, mode) = NuriNetwork.evaluate_across_source!(F, J, view, p, 0.0)

struct OpenP <: Component end
port_domains(::OpenP) = (ThermalP, ThermalP)
evaluate!(F, J, c::OpenP, view, p, mode) = nothing

struct InsulatorP <: Component end
port_domains(::InsulatorP) = (ThermalP,)
evaluate!(F, J, c::InsulatorP, view, p, mode) = nothing

# 가변 컨덕턴스: G = scale · max(u, minimum). 대류 (scale = A), 전도 (scale = A/d).
struct VariableConductanceP <: Component
    scale::Float64
    minimum::Float64
end
port_domains(::VariableConductanceP) = (ThermalP, ThermalP)
component_inputs(::VariableConductanceP) = 1
is_linear(::VariableConductanceP) = false
function evaluate!(F, J, c::VariableConductanceP, view, p, mode)
    G = c.scale * max(input(p, view, 1), c.minimum)
    return NuriNetwork.evaluate_dissipator!(F, J, view, p, G)
end

# 가변 열저항: T_A − T_B = R q, R = max(u, R_min). 내부 흐름량 q (R = 0도 풀린다).
struct VariableResistance2P <: Component
    minimum::Float64
end
port_domains(::VariableResistance2P) = (ThermalP, ThermalP)
component_internals(::VariableResistance2P) = 1
component_inputs(::VariableResistance2P) = 1
is_linear(::VariableResistance2P) = false
function evaluate!(F, J, c::VariableResistance2P, view, p, mode)
    R = max(input(p, view, 1), c.minimum)
    q = internal(p, view, 1)
    NuriNetwork.evaluate_through_source!(F, view, q)
    NuriNetwork.stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    add_equation!(F, view, 1, NuriNetwork.across_difference(p, view) - R * q)
    NuriNetwork.stamp_across_difference!(J, view, 1, 1, 2)
    add_jacobian!(J, view.internals[1], view.internals[1], -R)
end

# 표 전도: k(T_avg) 선형 보간, 끝은 가장 가까운 값. T_avg = f (T_A − T_B) + T_B. Q = scale k (T_A − T_B).
struct TabulatedConductionP <: Component
    scale::Float64
    temperatures::Vector{Float64}
    conductivities::Vector{Float64}
    average_factor::Float64
end
port_domains(::TabulatedConductionP) = (ThermalP, ThermalP)
is_linear(::TabulatedConductionP) = false
function table_value(c::TabulatedConductionP, x)
    t = c.temperatures
    k = c.conductivities
    if x <= t[1]
        return k[1], 0.0
    elseif x >= t[end]
        return k[end], 0.0
    end
    i = searchsortedlast(t, x)
    slope = (k[i + 1] - k[i]) / (t[i + 1] - t[i])
    return k[i] + slope * (x - t[i]), slope
end
function evaluate!(F, J, c::TabulatedConductionP, view, p, mode)
    TA = across(p, view, 1)
    TB = across(p, view, 2)
    d = TA - TB
    k, slope = table_value(c, c.average_factor * d + TB)
    Q = c.scale * k * d
    NuriNetwork.evaluate_through_source!(F, view, Q)
    dA = c.scale * (k + d * slope * c.average_factor)
    dB = c.scale * (-k + d * slope * (1 - c.average_factor))
    a = port_node(view, 1)
    b = port_node(view, 2)
    add_jacobian!(J, a, a, dA)
    add_jacobian!(J, a, b, dB)
    add_jacobian!(J, b, a, -dA)
    add_jacobian!(J, b, b, -dB)
end

# 복사: Q = c (T_A² + T_B²) |T_A + T_B| (T_A − T_B).
struct RadiationP <: Component
    coefficient::Float64
end
port_domains(::RadiationP) = (ThermalP, ThermalP)
is_linear(::RadiationP) = false
function evaluate!(F, J, c::RadiationP, view, p, mode)
    TA = across(p, view, 1)
    TB = across(p, view, 2)
    s = TA + TB
    d = TA - TB
    w = TA^2 + TB^2
    Q = c.coefficient * w * abs(s) * d
    NuriNetwork.evaluate_through_source!(F, view, Q)
    dA = c.coefficient * (2 * TA * abs(s) * d + w * sign(s) * d + w * abs(s))
    dB = c.coefficient * (2 * TB * abs(s) * d + w * sign(s) * d - w * abs(s))
    a = port_node(view, 1)
    b = port_node(view, 2)
    add_jacobian!(J, a, a, dA)
    add_jacobian!(J, a, b, dB)
    add_jacobian!(J, b, a, -dA)
    add_jacobian!(J, b, b, -dB)
end

# 열유량 원천: 양의 Q는 A에서 원천을 지나 B로 흐른다 (B 절점이 받는다). 포트 A로 들어가는 흐름량 = Q.
struct HeatFlowSourceP <: Component
    value::Float64
end
port_domains(::HeatFlowSourceP) = (ThermalP, ThermalP)
evaluate!(F, J, c::HeatFlowSourceP, view, p, mode) = NuriNetwork.evaluate_through_source!(F, view, c.value)

struct ControlledHeatFlowSourceP <: Component end
port_domains(::ControlledHeatFlowSourceP) = (ThermalP, ThermalP)
component_inputs(::ControlledHeatFlowSourceP) = 1
evaluate!(F, J, c::ControlledHeatFlowSourceP, view, p, mode) = NuriNetwork.evaluate_through_source!(F, view, input(p, view, 1))

# 온도 원천 (한 포트): T_A = 값 (기준 0 K에 대한 위치량 원천).
struct TemperatureSourceP <: Component
    value::Float64
end
port_domains(::TemperatureSourceP) = (ThermalP,)
component_internals(::TemperatureSourceP) = 1
evaluate!(F, J, c::TemperatureSourceP, view, p, mode) = NuriNetwork.evaluate_across_source!(F, J, view, p, c.value)

# 제어 온도 원천: T_B − T_A = u. 내부 흐름량 q는 B에서 원천을 지나 A로 흐른다.
struct ControlledTemperatureSourceP <: Component end
port_domains(::ControlledTemperatureSourceP) = (ThermalP, ThermalP)
component_internals(::ControlledTemperatureSourceP) = 1
component_inputs(::ControlledTemperatureSourceP) = 1
function evaluate!(F, J, c::ControlledTemperatureSourceP, view, p, mode)
    q = internal(p, view, 1)
    NuriNetwork.evaluate_through_source!(F, view, -q)
    NuriNetwork.stamp_internal_flow!(J, view, 1, 2, 1, -1.0)
    add_equation!(F, view, 1, across(p, view, 2) - across(p, view, 1) - input(p, view, 1))
    NuriNetwork.stamp_across_difference!(J, view, 1, 2, 1)
end

# 열유량 센서: T_A = T_B, 출력 = A에서 B로 흐르는 열유량. 온도 센서: 출력 = T_A − T_B.
struct HeatFlowSensorP <: Component end
port_domains(::HeatFlowSensorP) = (ThermalP, ThermalP)
component_internals(::HeatFlowSensorP) = 1
component_outputs(::HeatFlowSensorP) = 1
evaluate!(F, J, c::HeatFlowSensorP, view, p, mode) = NuriNetwork.evaluate_across_source!(F, J, view, p, 0.0)
component_outputs!(y, c::HeatFlowSensorP, view, p, mode) = (y[view.outputs[1]] = internal(p, view, 1))

struct TemperatureSensorP <: Component end
port_domains(::TemperatureSensorP) = (ThermalP, ThermalP)
component_outputs(::TemperatureSensorP) = 1
evaluate!(F, J, c::TemperatureSensorP, view, p, mode) = nothing
component_outputs!(y, c::TemperatureSensorP, view, p, mode) = (y[view.outputs[1]] = NuriNetwork.across_difference(p, view))

const SIMSCAPE_TABLE_K = [200.0, 273, 400, 600, 800, 1000, 1200]
const SIMSCAPE_TABLE_W_MK = [413.0, 401, 392, 383, 371, 357, 342]

# ---------- 모델 ----------
# 센서를 먼저 더해 출력 순서를 [질량 절대 온도, 열유량 센서, 보조]로 맞춘다.
function sensors!(net, mass_node, flow_a, flow_b, aux_a, aux_b)
    add_component!(net, "TempSensor", TemperatureSensorP(), mass_node, "ground")
    add_component!(net, "HeatFlowSensor", HeatFlowSensorP(), flow_a, flow_b)
    add_component!(net, "Aux", TemperatureSensorP(), aux_a, aux_b)
end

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
    if name == "H1"
        sensors!(net, "m", "m", "c", "m", "amb")
        add_component!(net, "M", MassP(1000.0, 400.0), "m")
        add_component!(net, "Amb", TemperatureSourceP(300.0), "amb")
        add_component!(net, "Heater", HeatFlowSourceP(500.0), "ground", "m")
        add_component!(net, "Conv", ConductanceP(0.5 * 20), "c", "amb")
    elseif name == "H2"
        sensors!(net, "m1", "m1", "c", "m2", "ground")
        add_component!(net, "M1", MassP(900.0, 350.0), "m1")
        add_component!(net, "M2", MassP(1200.0, 300.0), "m2")
        add_component!(net, "Amb", TemperatureSourceP(290.0), "amb")
        add_component!(net, "Cond", ConductanceP(200 * 1e-3 / 0.02), "c", "m2")
        add_component!(net, "Res", ConductanceP(1 / 0.2), "m2", "amb")
        add_component!(net, "Inf", OpenP(), "m1", "m2")
        add_component!(net, "Ins", InsulatorP(), "m2")
        add_component!(net, "Heater", ControlledHeatFlowSourceP(), "ground", "m1")
        signal!(system, "Q_in", 100.0, 0.0)
        push!(inputs, "Q_in")
    elseif name == "H3"
        sensors!(net, "m", "c", "m", "src", "m")
        add_component!(net, "M", MassP(500.0, 300.0), "m")
        add_component!(net, "Src", ControlledTemperatureSourceP(), "ground", "src")
        add_component!(net, "Cond", ConductanceP(2pi * 1 * 0.5 / log(0.1 / 0.05)), "src", "c")
        signal!(system, "T_in", 300.0, 0.5)
        push!(inputs, "T_in")
    elseif name == "H4"
        sensors!(net, "m", "m", "r", "m", "amb")
        add_component!(net, "M", MassP(500.0, 800.0), "m")
        add_component!(net, "Amb", TemperatureSourceP(300.0), "amb")
        add_component!(net, "Rad", RadiationP(0.1 * 4.536e-8), "r", "amb")
    elseif name == "H5"
        sensors!(net, "m", "m", "j0", "m", "amb")
        add_component!(net, "M", MassP(1000.0, 500.0), "m")
        add_component!(net, "Amb", TemperatureSourceP(300.0), "amb")
        add_component!(net, "Join", ShortP(), "j0", "j")
        add_component!(net, "VarRes", VariableResistance2P(0.0), "j", "amb")
        add_component!(net, "VarConv", VariableConductanceP(0.2, 1e-3), "j", "amb")
        add_component!(net, "VarCond", VariableConductanceP(0.01 / 0.05, 10.0), "j", "amb")
        signal!(system, "R_in", 0.5, 0.01)
        signal!(system, "h_in", 10.0, 0.1)
        signal!(system, "k_in", 50.0, 0.5)
        append!(inputs, ["R_in", "h_in", "k_in"])
    elseif name == "H6"
        sensors!(net, "m", "m", "c", "m", "amb")
        add_component!(net, "M", MassP(200.0, 1100.0), "m")
        add_component!(net, "Amb", TemperatureSourceP(300.0), "amb")
        add_component!(net, "Cond", TabulatedConductionP(0.01 / 0.05, SIMSCAPE_TABLE_K, SIMSCAPE_TABLE_W_MK, 0.5), "c", "amb")
    end
    add_block!(system, "net", NetworkBlock(net))
    for (port, source) in enumerate(inputs)
        connect!(system, (source, 1), ("net", port))
    end
    return system
end

const STOP_S = Dict("H1" => 300.0, "H2" => 600.0, "H3" => 300.0, "H4" => 600.0, "H5" => 200.0, "H6" => 10.0)

# ---------- 닫힌 해 (BigFloat) ----------
function exp_big(M::Matrix{BigFloat})
    squarings = max(0, ceil(Int, log2(Float64(maximum(sum(abs, M; dims=1))) + 1)) + 4)
    S = M / big(2)^squarings
    result = Matrix{BigFloat}(I_big(size(M, 1)))
    term = copy(result)
    for n in 1:80
        term = term * S / n
        result += term
    end
    for _ in 1:squarings
        result = result * result
    end
    return result
end
I_big(n) = [i == j ? big(1) : big(0) for i in 1:n, j in 1:n]

function reference(name, t_float)
    t = big(t_float)
    if name == "H1"
        T = 350 + 50 * exp(-t / 100)
        return [T, 10 * (T - 300), T - 300]
    elseif name == "H2"
        C1 = big(900); C2 = big(1200); G = big(10); Gr = big(5)
        A = [-G/C1 G/C1; G/C2 -(G + Gr)/C2]
        b = [big(100) / C1, Gr * 290 / C2]
        M = zeros(BigFloat, 3, 3)
        M[1:2, 1:2] = A
        M[1:2, 3] = b
        z = (exp_big(M * t) * [big(350), big(300), big(1)])[1:2]
        return [z[1], G * (z[1] - z[2]), z[2]]
    elseif name == "H3"
        G = 2 * big(pi) * parse(BigFloat, "0.5") / log(big(2))
        tau = 500 / G
        D = parse(BigFloat, "0.5") * tau * (1 - exp(-t / tau))
        return [300 + t / 2 - D, G * D, D]
    elseif name == "H4"
        c = parse(BigFloat, "0.1") * parse(BigFloat, "4.536e-8")
        a = big(300)
        F(x) = (log((x - a) / (x + a)) - 2 * atan(x / a)) / (4 * a^3)
        target = F(big(800)) - c / 500 * t
        # F는 (a, ∞)에서 증가한다. 이분법으로 F(T) = target을 푼다.
        low = a + big(10)^-40
        high = big(800)
        for iteration in 1:300
            middle = (low + high) / 2
            if F(middle) > target
                high = middle
            else
                low = middle
            end
        end
        T = (low + high) / 2
        return [T, c * (T^4 - a^4), T - a]
    elseif name == "H5"
        integral = 100 * log(1 + t / 50) + 12 * t + parse(BigFloat, "0.06") * t^2
        T = 300 + 200 * exp(-integral / 1000)
        G = 1 / (parse(BigFloat, "0.5") + t / 100) + 12 + parse(BigFloat, "0.12") * t
        return [T, G * (T - 300), T - 300]
    elseif name == "H6"
        T = h6_temperature(t)
        k = h6_conductivity(T / 2 + 150)
        G = k / 5
        return [T, G * (T - 300), T - 300]
    end
end

function h6_conductivity(x)
    t = big.(SIMSCAPE_TABLE_K)
    k = big.(SIMSCAPE_TABLE_W_MK)
    if x <= t[1]
        return k[1]
    elseif x >= t[end]
        return k[end]
    end
    i = searchsortedlast(t, x)
    return k[i] + (k[i + 1] - k[i]) / (t[i + 1] - t[i]) * (x - t[i])
end

# H6: dT/dt = −ε (α + β T)(T − 300) in each table segment, ε = 0.2 / 200.
# 적분: t = (1/(ε (α + 300 β))) [ln((T0 − 300)/(α + β T0)) − ln((T − 300)/(α + β T))].
function h6_time(T)
    epsilon = parse(BigFloat, "0.2") / 200
    breaks = [2 * (big(x) - 150) for x in SIMSCAPE_TABLE_K]
    t = big(0)
    current = big(1100)
    while current > T
        below = filter(b -> b < current, breaks)
        lower = isempty(below) ? T : max(T, maximum(below))
        middle = (current + lower) / 2
        # 이 구간에서 k(T) = α + β T (표 보간이 T에 대해 선형).
        beta = (h6_conductivity(lower / 2 + 150) - h6_conductivity(current / 2 + 150)) / (lower - current)
        alpha = h6_conductivity(middle / 2 + 150) - beta * middle
        g(x) = log((x - 300) / (alpha + beta * x)) / (alpha + 300 * beta)
        t += (g(current) - g(lower)) / epsilon
        current = lower
    end
    return t
end

function h6_temperature(t)
    low = big(300) + big(10)^-30
    high = big(1100)
    for iteration in 1:400
        middle = (low + high) / 2
        if h6_time(middle) > t
            low = middle
        else
            high = middle
        end
    end
    return (low + high) / 2
end

# ---------- 측정 ----------
function relative_error(outputs, ref)
    worst = 0.0
    for column in 1:3
        scale = maximum(abs, ref[:, column])
        worst = max(worst, maximum(abs, outputs[column, :] .- ref[:, column]) / scale)
    end
    return worst
end

function read_simscape(name)
    path = joinpath(@__DIR__, "..", "..", "benchmarks", "data", "simscape_thermal_$name.csv")
    rows = readlines(path)[2:end]
    return reduce(vcat, [parse.(Float64, split(r, ','))' for r in rows])
end

if abspath(PROGRAM_FILE) == @__FILE__
    names = ["H1", "H2", "H3", "H4", "H5", "H6"]
    references = Dict{String, Matrix{Float64}}()
    for name in names
        times = range(0, STOP_S[name]; length=101)
        references[name] = reduce(vcat, [Float64.(reference(name, t))' for t in times])
        simscape = read_simscape(name)
        difference = relative_error(permutedims(simscape[:, 2:4]), references[name])
        @printf("%s Simscape vs closed form: %.2e\n", name, difference)
    end
    if !isempty(ARGS)
        for name in names
            open(joinpath(ARGS[1], "thermal_reference_$name.csv"), "w") do io
                println(io, "t_s,temperature,heat_flow,aux")
                times = range(0, STOP_S[name]; length=101)
                for (i, t) in enumerate(times)
                    println(io, join([@sprintf("%.17e", v) for v in vcat(t, references[name][i, :])], ","))
                end
            end
        end
    end
    methods = [("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF)]
    for name in names
        system = build(name)
        line = name
        for (label, method_type) in methods
            for rtol in (1e-6, 1e-8, 1e-10)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=STOP_S[name], n_steps=100)
                error = relative_error(result.outputs["net"], references[name])
                line *= @sprintf(" %s %.0e %.2e", label, rtol, error)
                if rtol == 1e-10 && label == "BDF"
                    simscape = read_simscape(name)
                    line *= @sprintf(" [simscape %.2e]", relative_error(result.outputs["net"], simscape[:, 2:4]))
                end
            end
        end
        println(line)
        flush(stdout)
    end
end
