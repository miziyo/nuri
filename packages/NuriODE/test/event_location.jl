# 사건 시각을 찾는 되풀이의 횟수와 정확도, 재시작에서 이어 쓰는 희소 구조를 검증한다.

using NuriODE
using SparseArrays
using Test

# dx/dt = 1을 [0, 1]에서 풀며 g(x) = 0을 한 번 찾는다.
function locate_once(guard, method)
    function rhs!(dx, x, t)
        dx[1] = 1.0
        return nothing
    end
    function guards!(g, x, t)
        g[1] = guard(x[1])
        return nothing
    end
    problem = ODEProblem(rhs!, [0.0], (0.0, 1.0))
    affect!(x, t, indices) = nothing
    return solve_events(EventProblem(problem, StateEvents(guards!, [1]; affect!)), method)
end

# dx/dt = −x를 [0, 100]에서 풀며 g(t) = t − root_s = 0을 한 번 찾는다.
function locate_in_time(root_s, method)
    function rhs!(dx, x, t)
        dx[1] = -x[1]
        return nothing
    end
    function guards!(g, x, t)
        g[1] = t - root_s
        return nothing
    end
    affect!(x, t, indices) = nothing
    return solve_events(EventProblem(ODEProblem(rhs!, [1.0], (0.0, 100.0)), StateEvents(guards!, [1]; affect!)), method)
end

@testset "사건 시각을 적은 횟수로 찾는다" begin
    for method in (DormandPrince(), BDF())
        # 시각에 비례하는 감시 함수는 할선 한 번에 근에 닿는다. 반대쪽 끝을 이분법으로 좁히면 50번쯤 더 든다.
        for root_s in (0.3, 0.7, 17.3)
            linear = locate_in_time(root_s, method)
            @test only(linear.events).time_s ≈ root_s atol = 4 * eps(root_s)
            @test linear.guard_evaluations - linear.statistics.steps < 15
        end
        # 굽은 감시 함수
        curved = locate_once(x -> x^3 - 0.2, method)
        @test only(curved.events).time_s ≈ cbrt(0.2) atol = 1e-15
        # 뛰는 감시 함수: 할선이 늘 가운데이므로 이분법과 같다.
        jump = locate_once(x -> x < 0.3 ? -1.0 : 1.0, method)
        @test only(jump.events).time_s ≈ 0.3 atol = 1e-15
        # 0 (교차 전으로 표시한 값)에 머물다가 커지는 감시 함수: 할선이 늘 왼쪽 끝을 가리킨다. 끝을 따라 기지 않고 커지는 자리를 찾아야 한다.
        flat = locate_once(x -> x > 0.3 ? x - 0.3 : NuriODE.before_crossing(0.0, 1), method)
        @test only(flat.events).time_s ≈ 0.3 atol = 1e-15
        # 근을 지난 뒤 걸음 끝에서 정확히 0이 되는 감시 함수 (접촉이 끝난 뒤의 힘): 걸음 끝이 아니라 처음 교차를 찾아야 한다.
        returns_to_zero = locate_once(x -> x < 0.9 ? x - 0.3 : 0.0, method)
        @test first(returns_to_zero.events).time_s ≈ 0.3 atol = 1e-15
        stops_at_zero = locate_once(x -> min(x - 0.3, 0.0), method)
        @test only(stops_at_zero.events).time_s ≈ 0.3 atol = 1e-15
        # 올라가며 0을 그냥 지나가는 감시 함수: 정확히 0인 시각 (0.5)은 아직 교차 전이다. 사건은 그 바로 뒤에 놓인다.
        passes_zero = locate_in_time(0.5, method)
        @test 0.5 < only(passes_zero.events).time_s < 0.5 + 1e-13
    end
end

@testset "재시작은 희소 구조를 이어 쓰고 답은 같다" begin
    count = 12
    pattern = spdiagm(-1 => ones(count - 1), 0 => ones(count), 1 => ones(count - 1))
    function rhs!(dx, x, t)
        for i in 1:count
            left = i == 1 ? 1.0 : x[i - 1]
            right = i == count ? 0.0 : x[i + 1]
            dx[i] = 50 * (left - 2 * x[i] + right)
        end
        return nothing
    end
    function guards!(g, x, t)
        g[1] = x[count] - 0.02
        return nothing
    end
    function affect!(x, t, indices)
        x[count] = 0.0
        return nothing
    end
    events = StateEvents(guards!, [1]; affect!)
    solve_with(jacobian_pattern) = solve_events(EventProblem(ODEProblem(rhs!, zeros(count), (0.0, 1.0); jacobian_pattern), events), BDF())
    sparse_result, dense_result = solve_with(pattern), solve_with(nothing)
    @test sparse_result.restarts == dense_result.restarts > 3
    @test sparse_result.x[:, end] ≈ dense_result.x[:, end] rtol = 1e-6
end
