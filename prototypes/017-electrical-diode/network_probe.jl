# 시제품 017: 공통 회로망 핵심이 C21 밖의 회로에서도 맞는지 시험한다.
#   (A) 종속 상태: 병렬 커패시터, 커패시터-전압원, 한 절점의 두 질량, 직렬 인덕터, 켜진 이상 다이오드-커패시터
#   (B) t = 0부터 순방향인 다이오드 (이상, 지수): 처음부터 켜져야 한다
#   (C) 동시 전환: 같은 구간 선형 다이오드 2개를 직렬로 = 2배 값의 다이오드 1개와 같아야 한다
#   (D) 신호 입력·출력: 제어 전압원 + 전류 센서 + 전압 센서 (RC 해석해), 전류원 (RC 해석해)
#   (E) 정류기: 5 V 사인 + 지수 다이오드(N = 1.8) + 부하 R‖C. DOPRI5와 BDF가 서로 맞는지, Simscape와 비교는 별도
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/network_probe.jl

using Printf
using NuriODE: EventIntegrator, advance_events_to!, DormandPrince, BDF
include(joinpath(@__DIR__, "network_core.jl"))
include(joinpath(@__DIR__, "network_components.jl"))

function electrical_nodes(network, n)
    return [add_node!(network, Electrical, "n$k") for k in 1:n]
end

function try_build(label, build)
    try
        network = finalize!(build())
        problem, work = network_event_problem(network, (0.0, 1e-3))
        integrator = EventIntegrator(problem, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11))
        advance_events_to!(integrator, 1e-3)
        println("  $label: 오류 없이 풀림")
    catch err
        message = sprint(showerror, err)
        println("  $label: ", first(message, 160))
    end
end

println("(A) 종속 상태")
try_build("병렬 커패시터", () -> begin
    network = Network(); n = electrical_nodes(network, 2)
    add_component!(network, "V", VoltageSource(t -> 1.0), n[1], 0)
    add_component!(network, "R", Resistor(1.0), n[1], n[2])
    add_component!(network, "C1", Capacitor(1e-6), n[2], 0)
    add_component!(network, "C2", Capacitor(2e-6), n[2], 0)
    network
end)
try_build("커패시터-전압원", () -> begin
    network = Network(); n = electrical_nodes(network, 1)
    add_component!(network, "V", VoltageSource(t -> 1.0), n[1], 0)
    add_component!(network, "C", Capacitor(1e-6), n[1], 0)
    network
end)
try_build("한 절점의 두 질량", () -> begin
    network = Network(); body = add_node!(network, Translational, "body")
    add_component!(network, "m1", Mass(1.0, 0.0), body)
    add_component!(network, "m2", Mass(2.0, 0.0), body)
    add_component!(network, "k", TranslationalSpring(10.0, 0.0), body, 0)
    network
end)
try_build("직렬 인덕터 (중간 절점에 다른 것 없음)", () -> begin
    network = Network(); n = electrical_nodes(network, 3)
    add_component!(network, "V", VoltageSource(t -> 1.0), n[1], 0)
    add_component!(network, "L1", Inductor(1e-3), n[1], n[2])
    add_component!(network, "L2", Inductor(2e-3), n[2], n[3])
    add_component!(network, "R", Resistor(1.0), n[3], 0)
    network
end)
try_build("켜진 이상 다이오드 + 커패시터", () -> begin
    network = Network(); n = electrical_nodes(network, 2)
    add_component!(network, "V", VoltageSource(t -> 1.0), n[1], 0)
    add_component!(network, "R", Resistor(1.0), n[1], n[2])
    add_component!(network, "D", IdealDiode(), n[2], 0)
    add_component!(network, "C", Capacitor(1e-6), n[2], 0)
    network
end)

println("(B) t = 0부터 순방향인 다이오드: 5 V - 1 kΩ - 다이오드, 전류 센서")
for (label, diode, expected) in [("이상", IdealDiode(), 5e-3), ("지수 (I_S 1e-12 A, N 1.8)", ExponentialDiode(1e-12, 0.025693; emission_coefficient=1.8), NaN)]
    network = Network(); n = electrical_nodes(network, 3)
    add_component!(network, "V", VoltageSource(t -> 5.0), n[1], 0)
    add_component!(network, "R", Resistor(1e3), n[1], n[2])
    add_component!(network, "A", CurrentSensor(), n[2], n[3])
    add_component!(network, "D", diode, n[3], 0)
    finalize!(network)
    problem, work = network_event_problem(network, (0.0, 1e-3))
    y = zeros(network.n_outputs)
    network_outputs!(y, work, network, Float64[], Float64[], 0.0)
    voltage = work.z[n[3]]
    @printf("  %-26s 다이오드 모드 %s, 전류 %.6e A, 다이오드 전압 %.6f V", label, string(work.modes[end]), y[1], voltage)
    if isnan(expected)
        # 검산: 저항의 전류 = 다이오드 식의 전류
        diode_current = 1e-12 * (exp(voltage / (1.8 * 0.025693)) - 1)
        @printf(", 다이오드 식 전류와 차이 %.1e A\n", abs(diode_current - y[1]))
    else
        @printf(", 기댓값 %.6e A\n", expected)
    end
end

println("(C) 동시 전환: 같은 다이오드 2개 직렬 = 2배 다이오드 1개 (V_f 0.3 V, R_on 1 Ω, G_off 1 µS)")
function series_circuit(diodes)
    network = Network(); n = electrical_nodes(network, 1 + length(diodes))
    add_component!(network, "V", VoltageSource(t -> 5 * sin(2pi * 1e3 * t)), n[1], 0)
    add_component!(network, "R", Resistor(100.0), n[1], n[2])
    for (k, d) in enumerate(diodes)
        last_node = k == length(diodes) ? 0 : n[2 + k]
        add_component!(network, "D$k", d, n[1 + k], last_node)
    end
    add_component!(network, "L", Inductor(10e-3), n[2], 0)   # 상태 하나 (적분기가 일하게)
    return finalize!(network)
end
two = series_circuit([PiecewiseLinearDiode(0.3, 1.0, 1e-6), PiecewiseLinearDiode(0.3, 1.0, 1e-6)])
one = series_circuit([PiecewiseLinearDiode(0.6, 2.0, 0.5e-6)])
results = []
for network in [two, one]
    problem, work = network_event_problem(network, (0.0, 3e-3))
    integrator = EventIntegrator(problem, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-14))
    values = [advance_events_to!(integrator, t)[1] for t in 1e-5:1e-5:3e-3]
    push!(results, (values, length(integrator.events)))
end
scale = maximum(abs, results[2][1])
@printf("  인덕터 전류 최대 차이 (최대값으로 나눔) %.2e, 사건 수 2개 직렬 %d, 1개 %d\n",
    maximum(abs.(results[1][1] .- results[2][1])) / scale, results[1][2], results[2][2])

println("(D) 신호 입력·출력")
let
    R, C = 1e3, 1e-6
    network = Network(); n = electrical_nodes(network, 3)
    add_component!(network, "Vc", ControlledVoltageSource(), n[1], 0)
    add_component!(network, "A", CurrentSensor(), n[1], n[2])
    add_component!(network, "R", Resistor(R), n[2], n[3])
    add_component!(network, "C", Capacitor(C), n[3], 0)
    add_component!(network, "Vm", VoltageSensor(), n[3], 0)
    finalize!(network)
    problem, work = network_event_problem(network, (0.0, 5e-3); inputs=t -> [2.0])
    integrator = EventIntegrator(problem, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13))
    y = zeros(network.n_outputs)
    error_current = 0.0
    error_voltage = 0.0
    for t in 1e-4:1e-4:5e-3
        x = advance_events_to!(integrator, t)
        solve_algebraic!(work, network, x, [2.0], t)
        network_outputs!(y, work, network, x, [2.0], t)
        error_current = max(error_current, abs(y[1] - 2.0 / R * exp(-t / (R * C))))
        error_voltage = max(error_voltage, abs(y[2] - 2.0 * (1 - exp(-t / (R * C)))))
    end
    @printf("  제어 전압원 2 V 계단 → RC: 전류 센서 오차 %.2e A (최대 2e-3), 전압 센서 오차 %.2e V\n", error_current, error_voltage)
end
let
    R, C, I0 = 500.0, 2e-6, 3e-3
    network = Network(); n = electrical_nodes(network, 1)
    add_component!(network, "I", CurrentSource(t -> I0), 0, n[1])
    add_component!(network, "R", Resistor(R), n[1], 0)
    add_component!(network, "C", Capacitor(C), n[1], 0)
    finalize!(network)
    problem, work = network_event_problem(network, (0.0, 5e-3))
    integrator = EventIntegrator(problem, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13))
    error_voltage = maximum(abs(advance_events_to!(integrator, t)[1] - I0 * R * (1 - exp(-t / (R * C)))) for t in 1e-4:1e-4:5e-3)
    @printf("  전류원 3 mA → R‖C: 전압 오차 %.2e V (정상 %.2f V)\n", error_voltage, I0 * R)
end

# U_T = k T / q, T = 298.15 K (Simscape 기본 25 °C). 반올림한 25.693 mV를 쓰면 다이오드 전압이 약 1.6e-5 V 달라진다.
const THERMAL_VOLTAGE_25C = 1.380649e-23 * 298.15 / 1.602176634e-19
println("(E) 반파 정류기: 5 V 50 Hz 사인 - 지수 다이오드 (I_S 1e-12 A, N 1.8, 25 °C) - 1 kΩ ‖ 10 µF, 40 ms")
function rectifier()
    network = Network(); n = electrical_nodes(network, 2)
    add_component!(network, "V", VoltageSource(t -> 5 * sin(2pi * 50 * t)), n[1], 0)
    add_component!(network, "D", ExponentialDiode(1e-12, THERMAL_VOLTAGE_25C; emission_coefficient=1.8), n[1], n[2])
    add_component!(network, "R", Resistor(1e3), n[2], 0)
    add_component!(network, "C", Capacitor(10e-6), n[2], 0)
    return finalize!(network)
end
rectifier_times = collect(0.0:1e-5:40e-3)
rectifier_runs = Dict{String, Vector{Float64}}()
for (name, method) in [("DOPRI5 1e-10", DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)),
                       ("BDF 1e-10", BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)),
                       ("BDF 1e-6", BDF(; relative_tolerance=1e-6, absolute_tolerance=1e-9))]
    problem, work = network_event_problem(rectifier(), (0.0, 40e-3))
    integrator = EventIntegrator(problem, method)
    elapsed_s = @elapsed values = [advance_events_to!(integrator, t)[1] for t in rectifier_times[2:end]]
    rectifier_runs[name] = values
    s = integrator.statistics
    @printf("  %-13s 걸음 %6d (실패 %d), 우변 %7d, %.3f s, 최대 uC %.6f V\n", name, s.steps, s.failed_steps, s.rhs_evaluations, elapsed_s, maximum(values))
end
@printf("  DOPRI5 1e-10 대 BDF 1e-10 최대 차이 %.2e V, BDF 1e-6 대 DOPRI5 1e-10 %.2e V\n",
    maximum(abs.(rectifier_runs["DOPRI5 1e-10"] .- rectifier_runs["BDF 1e-10"])),
    maximum(abs.(rectifier_runs["BDF 1e-6"] .- rectifier_runs["DOPRI5 1e-10"])))
open(joinpath(@__DIR__, "results", "rectifier_nuri_dopri5_1e-10.csv"), "w") do io
    println(io, "t_s,uC_V")
    for (t, v) in zip(rectifier_times[2:end], rectifier_runs["DOPRI5 1e-10"])
        println(io, t, ",", v)
    end
end
for file in ["rectifier_simscape_tol1e-06.csv", "rectifier_simscape_tol1e-09.csv"]
    rows = [parse.(Float64, split(line, ",")) for line in readlines(joinpath(@__DIR__, "results", file))]
    # Simscape 출력 간격 1e-5 s = Nuri 기록 간격. 첫 행(t = 0)은 Nuri 기록에 없다.
    difference = maximum(abs(rows[k][2] - rectifier_runs["DOPRI5 1e-10"][k - 1]) for k in 2:length(rows))
    @printf("  Nuri DOPRI5 1e-10 대 Simscape %s: 최대 차이 %.2e V
", file, difference)
end
