# 시제품 017: 전기 회로망을 수정 절점 해석(MNA)으로 조립하고 015의 사건 적분기로 푼다.
#
# 상태 x: 커패시터 전압 v_C [V] (부품 순서), 인덕터 전류 i_L [A] (부품 순서).
# 상태와 시각이 주어지면 대수 미지수 z = [절점 전위 e (접지 제외), 전압형 가지 전류 I]를 푼다.
#   저항 R (a,b):        a에서 b로 (e_a − e_b)/R
#   커패시터 C (a,b):    전압형 가지. e_a − e_b = v_C, 가지 전류 I (a→b). C dv_C/dt = I
#   인덕터 L (a,b):      전류원. a→b로 i_L.   L di_L/dt = e_a − e_b
#   전압원 V (a,b):      전압형 가지. e_a − e_b = V(t)
#   이상 다이오드 (a,b): 미지수 s 하나 (Modelica DIsc1과 같은 생각). 양극 a, 음극 b.
#       꺼짐: e_a − e_b = s, 전류 0.   켜짐: e_a − e_b = 0, 전류 s (a→b).
#       감시 함수 (위로 0을 지나면 모드 전환): 꺼짐 g = s (= u_D), 켜짐 g = −s (= −j_D)
#   Shockley 다이오드 (a,b): 전류 j(v) = I_S (exp(v/U_T) − 1), v = e_a − e_b. 차단형은 v ≤ 0에서 j = 0.
#       KCL이 비선형이 되므로 Newton 법으로 푼다. 차단형은 v = 0에서 기울기가 꺾이므로
#       감시 함수 g = v (양쪽 방향)로 그 점에서 적분을 나눈다 (상태는 바꾸지 않음).
#
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/electrical_mna.jl

using LinearAlgebra
using Printf
using NuriODE: ODEProblem, StateEvents, EventProblem, EventIntegrator, advance_events_to!, DormandPrince, BDF

abstract type Element end
struct Resistor <: Element
    a::Int
    b::Int
    resistance::Float64
end
struct Capacitor <: Element
    a::Int
    b::Int
    capacitance::Float64
end
struct Inductor <: Element
    a::Int
    b::Int
    inductance::Float64
end
struct VoltageSource{F} <: Element
    a::Int
    b::Int
    voltage::F
end
struct IdealDiode <: Element
    a::Int
    b::Int
end
struct ShockleyDiode <: Element
    a::Int
    b::Int
    saturation_current::Float64
    thermal_voltage::Float64
    reverse_cutoff::Bool
end

# ------------------------------------------------------------ 조립
struct Network
    n_nodes::Int
    elements::Vector{Element}
    capacitors::Vector{Int}
    inductors::Vector{Int}
    branch_of::Dict{Int, Int}      # 전압형 가지(커패시터, 전압원, 이상 다이오드) → 미지수 번호
    ideal_diodes::Vector{Int}
    shockley_diodes::Vector{Int}
end

function Network(n_nodes, elements)
    capacitors = [k for (k, e) in enumerate(elements) if e isa Capacitor]
    inductors = [k for (k, e) in enumerate(elements) if e isa Inductor]
    branch_of = Dict{Int, Int}()
    for (k, e) in enumerate(elements)
        if e isa Capacitor || e isa VoltageSource || e isa IdealDiode
            branch_of[k] = n_nodes + length(branch_of) + 1
        end
    end
    ideal_diodes = [k for (k, e) in enumerate(elements) if e isa IdealDiode]
    shockley_diodes = [k for (k, e) in enumerate(elements) if e isa ShockleyDiode]
    return Network(n_nodes, elements, capacitors, inductors, branch_of, ideal_diodes, shockley_diodes)
end

n_unknowns(network) = network.n_nodes + length(network.branch_of)

# 절점 번호 0은 접지다. 행렬 첨자에서 빼고 쓴다.
function add_entry!(A, row, column, value)
    if row > 0 && column > 0
        A[row, column] += value
    end
    return nothing
end

potential(z, node) = node == 0 ? 0.0 : z[node]

# 선형 부분 A z = r를 조립한다. Shockley 다이오드는 Newton 단계에서 따로 더한다.
function assemble_linear!(A, r, network, x, t, conducting)
    fill!(A, 0.0)
    fill!(r, 0.0)
    n_capacitors = length(network.capacitors)
    for (k, e) in enumerate(network.elements)
        if e isa Resistor
            conductance = 1 / e.resistance
            add_entry!(A, e.a, e.a, conductance)
            add_entry!(A, e.b, e.b, conductance)
            add_entry!(A, e.a, e.b, -conductance)
            add_entry!(A, e.b, e.a, -conductance)
        elseif e isa Inductor
            # KCL: 절점 a에서 i_L이 나가고 b로 들어온다. 알려진 값이므로 우변으로 옮긴다.
            current = x[n_capacitors + findfirst(==(k), network.inductors)]
            if e.a > 0
                r[e.a] -= current
            end
            if e.b > 0
                r[e.b] += current
            end
        elseif e isa Capacitor || e isa VoltageSource
            row = network.branch_of[k]
            # 가지 전류 I (a→b)가 KCL에 들어간다.
            add_entry!(A, e.a, row, 1.0)
            add_entry!(A, e.b, row, -1.0)
            # 가지 식: e_a − e_b = 정해진 전압
            add_entry!(A, row, e.a, 1.0)
            add_entry!(A, row, e.b, -1.0)
            if e isa Capacitor
                r[row] = x[findfirst(==(k), network.capacitors)]
            else
                r[row] = e.voltage(t)
            end
        elseif e isa IdealDiode
            row = network.branch_of[k]
            add_entry!(A, row, e.a, 1.0)
            add_entry!(A, row, e.b, -1.0)
            if conducting[findfirst(==(k), network.ideal_diodes)]
                # 켜짐: s가 전류. e_a − e_b = 0
                add_entry!(A, e.a, row, 1.0)
                add_entry!(A, e.b, row, -1.0)
            else
                # 꺼짐: s가 전압. e_a − e_b − s = 0
                A[row, row] -= 1.0
            end
        end
    end
    return nothing
end

function shockley_current(d::ShockleyDiode, v)
    if d.reverse_cutoff && v <= 0
        return 0.0, 0.0
    end
    exponential = exp(v / d.thermal_voltage)
    return d.saturation_current * (exponential - 1), d.saturation_current * exponential / d.thermal_voltage
end

# 대수 미지수 z를 푼다. Shockley 다이오드가 있으면 Newton 법: (A + G_d) Δz = −(A z − r + j(z)).
function solve_algebraic!(z, work, network, x, t, conducting)
    A, r, J, residual = work
    assemble_linear!(A, r, network, x, t, conducting)
    if isempty(network.shockley_diodes)
        z .= A \ r
        return z
    end
    for iteration in 1:50
        mul!(residual, A, z)
        residual .-= r
        copyto!(J, A)
        for k in network.shockley_diodes
            d = network.elements[k]
            v = potential(z, d.a) - potential(z, d.b)
            current, conductance = shockley_current(d, v)
            if d.a > 0
                residual[d.a] += current
            end
            if d.b > 0
                residual[d.b] -= current
            end
            add_entry!(J, d.a, d.a, conductance)
            add_entry!(J, d.b, d.b, conductance)
            add_entry!(J, d.a, d.b, -conductance)
            add_entry!(J, d.b, d.a, -conductance)
        end
        step = J \ residual
        z .-= step
        if maximum(abs, step) <= 1e-15 * max(1.0, maximum(abs, z))
            break
        end
    end
    return z
end

function make_work(network)
    n = n_unknowns(network)
    return (zeros(n, n), zeros(n), zeros(n, n), zeros(n))
end

function derivatives!(dx, z, network)
    n_capacitors = length(network.capacitors)
    for (position, k) in enumerate(network.capacitors)
        e = network.elements[k]
        dx[position] = z[network.branch_of[k]] / e.capacitance
    end
    for (position, k) in enumerate(network.inductors)
        e = network.elements[k]
        dx[n_capacitors + position] = (potential(z, e.a) - potential(z, e.b)) / e.inductance
    end
    return dx
end

function event_problem(network, x0, t_span)
    conducting = fill(false, length(network.ideal_diodes))
    z = zeros(n_unknowns(network))
    work = make_work(network)
    function rhs!(dx, x, t)
        solve_algebraic!(z, work, network, x, t, conducting)
        derivatives!(dx, z, network)
        return nothing
    end
    n_ideal = length(network.ideal_diodes)
    cutoff_diodes = [k for k in network.shockley_diodes if network.elements[k].reverse_cutoff]
    function guards!(g, x, t)
        solve_algebraic!(z, work, network, x, t, conducting)
        for (position, k) in enumerate(network.ideal_diodes)
            s = z[network.branch_of[k]]
            g[position] = conducting[position] ? -s : s
        end
        for (position, k) in enumerate(cutoff_diodes)
            d = network.elements[k]
            g[n_ideal + position] = potential(z, d.a) - potential(z, d.b)
        end
        return nothing
    end
    function affect!(x, t, indices)
        for index in indices
            if index <= n_ideal
                conducting[index] = !conducting[index]
            end
        end
        return nothing
    end
    directions = vcat(fill(1, n_ideal), fill(0, length(cutoff_diodes)))
    problem = ODEProblem(rhs!, x0, t_span)
    if isempty(directions)
        return EventProblem(problem, StateEvents((g, x, t) -> (g[1] = 1.0; nothing), [1]; terminal=[false])), conducting
    end
    return EventProblem(problem, StateEvents(guards!, directions; affect!)), conducting
end

# ------------------------------------------------------------ C21 회로
const C21_OMEGA = 2pi * 0.15e6
c21_source(t) = -sin(C21_OMEGA * t)

# 절점: 1 = 원천 +, 2 = R1과 L 사이, 3 = 마디 A (다이오드 양극), 4 = R2와 C 사이, 0 = 접지
function c21_network(diode)
    elements = Element[VoltageSource(1, 0, c21_source), Resistor(1, 2, 1e3), Inductor(2, 3, 25.3e-6),
        Resistor(3, 4, 20.0), Capacitor(4, 0, 100e-9), diode]
    return Network(4, elements)
end

function read_reference(file)
    lines = readlines(joinpath(@__DIR__, "results", file))[2:end]
    return [parse.(Float64, split(line, ",")) for line in lines]
end

function compare(network, reference, method; label)
    problem, conducting = event_problem(network, [0.0, 0.0], (0.0, 500e-6))
    integrator = EventIntegrator(problem, method)
    max_error_i = 0.0
    max_error_u = 0.0
    elapsed_s = @elapsed for row in reference[2:end]
        x = advance_events_to!(integrator, row[1])
        max_error_u = max(max_error_u, abs(x[1] - row[3]))
        max_error_i = max(max_error_i, abs(x[2] - row[2]))
    end
    scale_i = maximum(abs(row[2]) for row in reference)
    scale_u = maximum(abs(row[3]) for row in reference)
    s = integrator.statistics
    @printf("  %-34s rel err i %.2e  uC %.2e  | steps %d  rhs %d  events %d  %.3f s\n", label,
        max_error_i / scale_i, max_error_u / scale_u, s.steps, s.rhs_evaluations, length(integrator.events), elapsed_s)
    return nothing
end

if abspath(PROGRAM_FILE) == @__FILE__
    references = [("이상", IdealDiode(3, 0), "c21_diode_ideal_samples.csv"),
        ("Shockley 전체", ShockleyDiode(3, 0, 1e-8, 26e-3, false), "c21_diode_shockley_full_samples.csv"),
        ("Shockley 차단형", ShockleyDiode(3, 0, 1e-8, 26e-3, true), "c21_diode_shockley_cutoff_samples.csv")]
    for (name, diode, file) in references
        if !isfile(joinpath(@__DIR__, "results", file))
            println("$name: 기준해 파일이 아직 없음 ($file)")
            continue
        end
        reference = read_reference(file)
        println(name)
        for tolerance in [1e-6, 1e-8, 1e-10]
            compare(c21_network(diode), reference, DormandPrince(; relative_tolerance=tolerance, absolute_tolerance=tolerance * 1e-3);
                label="DOPRI5 tol $tolerance")
            compare(c21_network(diode), reference, BDF(; relative_tolerance=tolerance, absolute_tolerance=tolerance * 1e-3);
                label="BDF tol $tolerance")
        end
    end
end
