# 중앙 BDF·NDF 적분기는 매크로 구간 사이에 과거 상태와 분해를 이어서 쓴다.

import NuriODE
using NuriODE: BDF, NDF, before_crossing

function simulation_integrator(method::Union{BDF, NDF}, rhs, x, times)
    pattern = system_jacobian_pattern(rhs.system, rhs.groups, rhs.ranges, rhs.input_sources)
    problem = NuriODE.ODEProblem(rhs, x, (first(times), last(times));
        jacobian_pattern=pattern, state_constraints=SystemStateConstraints(rhs))
    # 시작 간격을 고르는 시험점도 첫 연동 구간을 넘지 않게 한다.
    return NuriODE.BDFIntegrator(problem, method, times[2])
end

function advance_simulation!(integrator::NuriODE.BDFIntegrator, rhs, x, t, dt, stop_s)
    return NuriODE.advance_bdf_to!(integrator, stop_s)
end
