# NuriSystem의 시스템 준비와 이벤트 적분 시간을 Simulink 실행 기록과 비교한다.

using NuriSystem: simulate

include("events_work_precision.jl")

function c21_system_measurement(name, method, reference)
    case = c21_system_case(name)
    system = case.system
    t_end = case.t_end
    n_steps = case.n_steps
    result, elapsed_s = measure_c21(() -> simulate(system, method; t_end, n_steps))
    # 공개 결과의 출력과 사건으로 정확도를 계산하고, 같은 경로에서 풀이 통계를 읽는다.
    _, statistics = NuriSystem.simulate_events(system, method; t_end, n_steps)
    if name == "bounce_drag"
        error_s = c21_bounce_error(event_times(result, "ball"), reference.drag_times_s)
        return -log10(error_s), statistics, elapsed_s
    end
    heights_m, depressions_m = c21_system_extrema(result)
    error = c21_contact_error(heights_m, depressions_m, reference)
    return -log10(error), statistics, elapsed_s
end

if length(ARGS) != 1
    throw(ArgumentError("usage: events_system_work_precision.jl <output.csv>"))
end
c21_work_precision(only(ARGS), c21_system_measurement, "c21_simulink_events.csv", "NuriSystem ÷ Simulink")
