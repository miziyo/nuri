# 시제품 017: 공통 회로망 핵심 확인.
#   (1) C21 다이오드 회로: 이상, Shockley 전체 곡선, C21 차단형을 기준해와 비교 (전기 회로망 시제품과 같은 결과여야 함)
#   (2) 구간 선형 다이오드 (V_f 10 mV, R_on 5 Ω, G_off 1 µS): Simscape 같은 블록, 같은 값과 비교
#   (3) 기계 직선: 질량-스프링-댐퍼 + 계단 힘. 해석해와 비교
#   (4) 열: 열용량 + 열저항 + 고정 온도. 해석해와 비교
#   (5) 분야가 다른 절점에 이으면 오류
#   (6) 고정 간격 되돌리기 사건 처리 (fixed_step_events.jl)도 같은 문제를 푼다: 관측 차수
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/network_core_check.jl

using Printf
using NuriODE: EventIntegrator, advance_events_to!, DormandPrince, BDF
include(joinpath(@__DIR__, "network_core.jl"))
include(joinpath(@__DIR__, "network_components.jl"))
include(joinpath(@__DIR__, "fixed_step_events.jl"))

const C21_OMEGA = 2pi * 0.15e6
c21_source(t) = -sin(C21_OMEGA * t)

# 절점: 1 = 원천 +, 2 = R1과 L 사이, 3 = 마디 A (다이오드 양극), 4 = R2와 C 사이, 0 = 접지
# 상태 순서: 인덕터 전류 i (부품 3번), 커패시터 전압 uC (부품 5번)
function c21_network(diode)
    network = Network()
    nodes = [add_node!(network, Electrical, name) for name in ["source", "between R1 and L", "A", "between R2 and C"]]
    add_component!(network, "u0", VoltageSource(c21_source), nodes[1], 0)
    add_component!(network, "R1", Resistor(1e3), nodes[1], nodes[2])
    add_component!(network, "L", Inductor(25.3e-6), nodes[2], nodes[3])
    add_component!(network, "R2", Resistor(20.0), nodes[3], nodes[4])
    add_component!(network, "C", Capacitor(100e-9), nodes[4], 0)
    add_component!(network, "D", diode, nodes[3], 0)
    return finalize!(network)
end

function read_rows(file)
    lines = readlines(file)
    start = occursin(r"[a-zA-Z]", lines[1]) ? 2 : 1
    return [parse.(Float64, split(line, ",")) for line in lines[start:end]]
end

# 기준 표의 각 시각에서 (i, uC)의 최대 오차를 최대값으로 나눈 값
function c21_error(diode, reference, method)
    problem, work = network_event_problem(c21_network(diode), (0.0, 500e-6))
    integrator = EventIntegrator(problem, method)
    error_i = 0.0
    error_u = 0.0
    elapsed_s = @elapsed for row in reference[2:end]
        x = advance_events_to!(integrator, row[1])
        error_i = max(error_i, abs(x[1] - row[2]))
        error_u = max(error_u, abs(x[2] - row[3]))
    end
    scale_i = maximum(abs(row[2]) for row in reference)
    scale_u = maximum(abs(row[3]) for row in reference)
    return error_i / scale_i, error_u / scale_u, length(integrator.events), elapsed_s
end

function report_c21(label, diode, reference)
    println(label)
    for tolerance in [1e-6, 1e-8, 1e-10]
        for (name, method) in [("DOPRI5", DormandPrince(; relative_tolerance=tolerance, absolute_tolerance=tolerance * 1e-3)),
                               ("BDF", BDF(; relative_tolerance=tolerance, absolute_tolerance=tolerance * 1e-3))]
            error_i, error_u, n_events, elapsed_s = c21_error(diode, reference, method)
            @printf("  %-6s tol %.0e: rel err i %.2e  uC %.2e  events %3d  %.3f s\n", name, tolerance, error_i, error_u, n_events, elapsed_s)
        end
    end
end

results = joinpath(@__DIR__, "results")

# ------------------------------------------------------------ (1), (2)
report_c21("(1) 이상 다이오드 (구간 선형 0, 0, 0)", IdealDiode(), read_rows(joinpath(results, "c21_diode_ideal_samples.csv")))
report_c21("(1) Shockley 전체 곡선", ExponentialDiode(1e-8, 26e-3), read_rows(joinpath(results, "c21_diode_shockley_full_samples.csv")))
report_c21("(1) Shockley C21 차단형", ExponentialDiode(1e-8, 26e-3; reverse_cutoff=true), read_rows(joinpath(results, "c21_diode_shockley_cutoff_samples.csv")))

pwl = PiecewiseLinearDiode(0.01, 5.0, 1e-6)
pwl_reference = read_rows(joinpath(results, "c21_diode_pwl_samples.csv"))
report_c21("(2) 구간 선형 대 자체 기준해 (reference_pwl.py)", pwl, pwl_reference)
pwl_scale_i = maximum(abs(row[2]) for row in pwl_reference)
pwl_scale_u = maximum(abs(row[3]) for row in pwl_reference)
for file in ["simscape_pwl_tol1e-06.csv", "simscape_pwl_tol1e-09.csv"]
    simscape = read_rows(joinpath(results, file))
    error_i = maximum(abs(simscape[k][2] - pwl_reference[k][2]) for k in eachindex(simscape)) / pwl_scale_i
    error_u = maximum(abs(simscape[k][3] - pwl_reference[k][3]) for k in eachindex(simscape)) / pwl_scale_u
    @printf("  Simscape %s 대 자체 기준해: rel err i %.2e  uC %.2e
", file, error_i, error_u)
end

# ------------------------------------------------------------ (3) 질량-스프링-댐퍼
# m x'' + b x' + k x = F0, x(0) = x'(0) = 0. 부족 감쇠: ω_d = √(k/m − (b/2m)²)
mass_kg, stiffness, damping, force_N = 2.0, 50.0, 3.0, 4.0
mechanical = Network()
body = add_node!(mechanical, Translational, "body")
add_component!(mechanical, "mass", Mass(mass_kg, 0.0), body)
add_component!(mechanical, "spring", TranslationalSpring(stiffness, 0.0), body, 0)
add_component!(mechanical, "damper", TranslationalDamper(damping), body, 0)
add_component!(mechanical, "force", ForceSource(t -> force_N), 0, body)
finalize!(mechanical)
decay = damping / (2 * mass_kg)
omega_d = sqrt(stiffness / mass_kg - decay^2)
displacement(t) = force_N / stiffness * (1 - exp(-decay * t) * (cos(omega_d * t) + decay / omega_d * sin(omega_d * t)))
velocity(t) = force_N / stiffness * exp(-decay * t) * (decay^2 / omega_d + omega_d) * sin(omega_d * t)
problem, work = network_event_problem(mechanical, (0.0, 5.0))
integrator = EventIntegrator(problem, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13))
error_v = 0.0
error_x = 0.0
for t in 0.05:0.05:5.0
    x = advance_events_to!(integrator, t)
    global error_v = max(error_v, abs(x[1] - velocity(t)))
    global error_x = max(error_x, abs(x[2] / stiffness - displacement(t)))   # 스프링 힘 / k = 변위
end
@printf("(3) 질량-스프링-댐퍼 (DOPRI5 1e-10): 속도 최대 오차 %.2e m/s, 변위 최대 오차 %.2e m (정상 변위 %.3f m)\n",
    error_v, error_x, force_N / stiffness)

# ------------------------------------------------------------ (4) 열용량 + 열저항 + 고정 온도
capacity, resistance, start_K, ambient_K = 500.0, 0.2, 350.0, 290.0
thermal = Network()
block = add_node!(thermal, Thermal, "block")
ambient = add_node!(thermal, Thermal, "ambient")
add_component!(thermal, "mass", ThermalMass(capacity, start_K), block)
add_component!(thermal, "resistance", ThermalResistance(resistance), block, ambient)
add_component!(thermal, "ambient", TemperatureSource(t -> ambient_K), ambient, 0)
finalize!(thermal)
problem, work = network_event_problem(thermal, (0.0, 500.0))
integrator = EventIntegrator(problem, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-10))
error_T = 0.0
for t in 10.0:10.0:500.0
    x = advance_events_to!(integrator, t)
    exact = ambient_K + (start_K - ambient_K) * exp(-t / (resistance * capacity))
    global error_T = max(error_T, abs(x[1] - exact))
end
@printf("(4) 열 RC (BDF 1e-10): 온도 최대 오차 %.2e K\n", error_T)

# ------------------------------------------------------------ (5) 분야 검사
try
    wrong = Network()
    hot = add_node!(wrong, Thermal, "hot")
    add_component!(wrong, "R", Resistor(1.0), hot, 0)
    println("(5) 분야 검사: 오류가 나지 않음 (틀림)")
catch err
    println("(5) 분야 검사: ", sprint(showerror, err))
end

# ------------------------------------------------------------ (6) 고정 간격 되돌리기
ideal_reference = read_rows(joinpath(results, "c21_diode_ideal_samples.csv"))
times = [row[1] for row in ideal_reference]
println("(6) 이상 다이오드, 고정 간격 되돌리기, i의 최대 오차 (1 mA로 나눔)")
for method in [:euler, :heun, :rk4]
    steps = [2e-8, 1e-8, 5e-9, 2.5e-9]
    errors = Float64[]
    for h in steps
        local fixed_problem, fixed_work = network_event_problem(c21_network(IdealDiode()), (0.0, 500e-6))
        local x, event_log, records = solve_fixed(fixed_problem, method, h; strategy=:rollback, record_times=times[2:end])
        push!(errors, maximum(abs(records[k][1] - ideal_reference[k + 1][2]) for k in eachindex(records)) / 1e-3)
    end
    report("rollback $method", steps, errors)
end
