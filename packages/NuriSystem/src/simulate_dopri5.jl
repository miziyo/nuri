# Dormand–Prince 적분기를 준비하고 연동 구간 경계까지 전진시킨다.

using NuriODE: DormandPrince

function simulation_integrator(method::DormandPrince, rhs, x, times)
    problem = NuriODE.ODEProblem(rhs, x, (first(times), last(times)))
    # 시작 간격의 Euler 시험점도 첫 기록 구간 안에 둔다.
    return NuriODE.DormandPrinceIntegrator(problem, method, times[2])
end

function advance_simulation!(integrator::NuriODE.DormandPrinceIntegrator, rhs, x, t, dt, stop_s)
    # 매크로 경계에서 연동 출력이 갱신되면 이전 구간의 끝 기울기는 새 구간에 쓸 수 없다.
    if integrator.steps > 0 && any(block -> block isa CoSimulationBlock, rhs.system.blocks)
        NuriODE.restart_dopri5_slope!(integrator)
    end
    return NuriODE.advance_dopri5_to!(integrator, stop_s)
end
