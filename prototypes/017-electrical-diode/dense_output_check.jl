# 시제품 017: 출력 시각에서 걸음을 자르는 방식(015 advance_events_to!)과 밀집 출력 방식 비교 (문제 기록 1.22, 1.23).
#   자름:   출력 시각마다 advance_events_to!(integrator, t). 걸음이 출력 시각에서 끝난다.
#   밀집:   걸음은 끝 시각까지 자유롭게 간다. 걸음 [t_l, t_r] 안의 출력 시각은 그 걸음의 보간식으로 계산한다.
#           종료 사건이 있으면 integrator.solver는 재시작 전까지 사건 전 걸음을 가지고 있다.
#           그래서 사건 시각 t* 앞의 출력도 그 걸음의 보간식으로 계산할 수 있다. t*와 같은 출력은 사건 뒤 상태다.
# 비교: C21 네 다이오드 모델 (자체 기준해 5001점), 정류기 (자체 기준해 4001점).
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/dense_output_check.jl

using Printf
import NuriODE
using NuriODE: EventIntegrator, advance_events_to!, DormandPrince, BDF
include(joinpath(@__DIR__, "network_core.jl"))
include(joinpath(@__DIR__, "network_components.jl"))

const C21_OMEGA = 2pi * 0.15e6
const THERMAL_VOLTAGE_25C = 1.380649e-23 * 298.15 / 1.602176634e-19

function c21_network(diode)
    network = Network()
    nodes = [add_node!(network, Electrical, name) for name in ["source", "between R1 and L", "A", "between R2 and C"]]
    add_component!(network, "u0", VoltageSource(t -> -sin(C21_OMEGA * t)), nodes[1], 0)
    add_component!(network, "R1", Resistor(1e3), nodes[1], nodes[2])
    add_component!(network, "L", Inductor(25.3e-6), nodes[2], nodes[3])
    add_component!(network, "R2", Resistor(20.0), nodes[3], nodes[4])
    add_component!(network, "C", Capacitor(100e-9), nodes[4], 0)
    add_component!(network, "D", diode, nodes[3], 0)
    return finalize!(network)
end

function rectifier_network()
    network = Network()
    a = add_node!(network, Electrical, "source")
    b = add_node!(network, Electrical, "out")
    add_component!(network, "V", VoltageSource(t -> 5 * sin(2pi * 50 * t)), a, 0)
    add_component!(network, "D", ExponentialDiode(1e-12, THERMAL_VOLTAGE_25C; emission_coefficient=1.8), a, b)
    add_component!(network, "R", Resistor(1e3), b, 0)
    add_component!(network, "C", Capacitor(10e-6), b, 0)
    return finalize!(network)
end

function read_rows(file)
    lines = readlines(file)
    return [parse.(Float64, split(line, ",")) for line in lines[2:end]]
end

function clipped_run(problem, method, times)
    integrator = EventIntegrator(problem, method)
    states = [copy(advance_events_to!(integrator, t)) for t in times[2:end]]
    return states, integrator.statistics, length(integrator.events)
end

function dense_run(problem, method, times)
    t_end = last(times)
    integrator = EventIntegrator(problem, method)
    states = Vector{Vector{Float64}}()
    buffer = zeros(length(problem.problem.x0))
    k = 2
    while k <= length(times)
        NuriODE.advance_event_step!(integrator, t_end)
        right_s = integrator.time_s
        while k <= length(times) && times[k] <= right_s
            if times[k] == right_s
                push!(states, copy(integrator.state))
            else
                NuriODE.interpolate_event!(buffer, integrator.solver, times[k])
                push!(states, copy(buffer))
            end
            k += 1
        end
    end
    NuriODE.update_event_statistics!(integrator)
    return states, integrator.statistics, length(integrator.events)
end

# 상태 성분마다 (최대 절대 오차 / 기준 최대 크기)의 최댓값
function relative_error(states, reference, columns)
    worst = 0.0
    for (state_index, column) in enumerate(columns)
        scale = maximum(abs(row[column]) for row in reference)
        error = maximum(abs(states[k][state_index] - reference[k + 1][column]) for k in eachindex(states))
        worst = max(worst, error / scale)
    end
    return worst
end

function compare(label, build, reference, columns, t_end)
    times = [row[1] for row in reference]
    times[end] = t_end
    println(label, "  (출력 ", length(times) - 1, "개)")
    for tolerance in [1e-6, 1e-8, 1e-10]
        for (name, make) in [("DOPRI5", tol -> DormandPrince(; relative_tolerance=tol, absolute_tolerance=tol * 1e-3)),
                             ("BDF", tol -> BDF(; relative_tolerance=tol, absolute_tolerance=tol * 1e-3))]
            for (mode, run) in [("자름", clipped_run), ("밀집", dense_run)]
                problem, work = network_event_problem(build(), (0.0, t_end))
                run(problem, make(tolerance), times)   # 컴파일
                problem, work = network_event_problem(build(), (0.0, t_end))
                NEWTON_FAILURES[] = 0
                elapsed_s = @elapsed states, statistics, n_events = run(problem, make(tolerance), times)
                error = relative_error(states, reference, columns)
                @printf("  %-6s %.0e %s: 상대 오차 %.2e  걸음 %6d (실패 %4d)  우변 %7d  사건 %3d  Newton 실패 %d  %.4f s\n",
                    name, tolerance, mode, error, statistics.steps, statistics.failed_steps,
                    statistics.rhs_evaluations, n_events, NEWTON_FAILURES[], elapsed_s)
            end
        end
    end
end

results = joinpath(@__DIR__, "results")
compare("C21 이상", () -> c21_network(IdealDiode()), read_rows(joinpath(results, "c21_diode_ideal_samples.csv")), [2, 3], 500e-6)
compare("C21 구간 선형", () -> c21_network(PiecewiseLinearDiode(0.01, 5.0, 1e-6)), read_rows(joinpath(results, "c21_diode_pwl_samples.csv")), [2, 3], 500e-6)
compare("C21 Shockley 전체", () -> c21_network(ExponentialDiode(1e-8, 26e-3)), read_rows(joinpath(results, "c21_diode_shockley_full_samples.csv")), [2, 3], 500e-6)
compare("C21 Shockley 차단형", () -> c21_network(ExponentialDiode(1e-8, 26e-3; reverse_cutoff=true)), read_rows(joinpath(results, "c21_diode_shockley_cutoff_samples.csv")), [2, 3], 500e-6)
compare("정류기 (uC)", rectifier_network, read_rows(joinpath(results, "rectifier_reference.csv")), [2], 40e-3)
