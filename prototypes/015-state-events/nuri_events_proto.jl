# 시제품: NuriODE DOPRI5 위의 이벤트 구동 처리 (순간 충돌 튀는 공).
# 걸음마다 감시 함수 x의 부호를 보고, 바뀌면 밀집 출력에서 Illinois 법으로 시각을 찾는다.
# 튀면 v ← −μ v, x ← 0으로 바꾸고 새 적분기로 다시 출발한다 (시작 간격도 다시 계산).

using NuriODE
using Printf

const NO = NuriODE

function read_reference(path)
    lines = readlines(path)[2:end]
    return [parse(Float64, split(line, ",")[2]) for line in lines]
end

# 밀집 출력 위에서 g(t) = x(t)의 근을 Illinois 법으로 찾는다. g(left) > 0, g(right) ≤ 0.
function locate_event(integrator, buffer, left, right)
    g(t) = (NO.dense_output!(buffer, integrator, t); buffer[1])
    gl = g(left)
    gr = g(right)
    side = 0
    for iteration in 1:200
        if right - left <= 4 * eps(right)
            break
        end
        t = right - gr * (right - left) / (gr - gl)
        if !(left < t < right)
            t = (left + right) / 2
        end
        gt = g(t)
        if gt > 0
            left, gl = t, gt
            if side == 1
                gr /= 2
            end
            side = 1
        else
            right, gr = t, gt
            if side == -1
                gl /= 2
            end
            side = -1
        end
    end
    return right
end

function bounce_run(drag, tolerance; v_rest=1e-10, end_time=30.0, x0=10.0, v0=0.0)
    gravity = 9.81
    restitution = 0.9
    calls = Ref(0)
    function rhs!(dy, y, t)
        calls[] += 1
        dy[1] = y[2]
        dy[2] = -gravity - drag * y[2] * abs(y[2])
        return nothing
    end
    method = NO.DormandPrince(; relative_tolerance=tolerance, absolute_tolerance=tolerance)
    state = [x0, v0]
    time_s = 0.0
    bounces = Float64[]
    buffer = zeros(2)
    steps = 0
    while time_s < end_time
        problem = NO.ODEProblem(rhs!, copy(state), (time_s, end_time))
        integrator = NO.DormandPrinceIntegrator(problem, method)
        found = false
        while integrator.time_s < end_time
            left = integrator.time_s
            x_left = integrator.state[1]
            v_left = integrator.state[2]
            NO.advance_dopri5_step!(integrator, end_time)
            right = integrator.time_s
            x_right = integrator.state[1]
            # 튐 직후에는 x = 0에서 위로 출발하므로 v > 0이면 양수 쪽에 있다고 본다.
            starts_above = x_left > 0 || (x_left == 0 && v_left > 0)
            if starts_above && x_right <= 0
                if x_left == 0
                    # 걸음 안에서 올라갔다 내려온 경우: 안쪽의 양수 점을 찾아 구간을 좁힌다.
                    for k in 1:64
                        t = left + (right - left) * k / 65
                        NO.dense_output!(buffer, integrator, t)
                        if buffer[1] > 0
                            left = t
                        end
                    end
                end
                event_time = locate_event(integrator, buffer, left, right)
                NO.dense_output!(buffer, integrator, event_time)
                push!(bounces, event_time)
                time_s = event_time
                state = [0.0, -restitution * buffer[2]]
                found = true
                break
            end
        end
        steps += integrator.steps + integrator.failed_steps
        if !found
            time_s = end_time
            break
        end
        if state[2] < v_rest
            break
        end
    end
    return (; bounces, calls=calls[], steps)
end

function sweep(drag, reference, analytic_limit)
    @printf("%-10s %12s %12s %12s %8s %10s\n", "tol", "max|dt|100", "last err", "limit err", "count", "calls")
    for m in 0:2:24
        tolerance = 10.0^(-(4 + m / 4))
        result = bounce_run(drag, tolerance)
        n = min(100, length(result.bounces))
        worst = maximum(abs.(result.bounces[1:n] .- reference[1:n]))
        last_error = result.bounces[end] - reference[end]
        limit_error = result.bounces[end] - analytic_limit
        @printf("%-10.3e %12.3e %12.3e %12.3e %8d %10d\n", tolerance, worst, last_error, limit_error,
            length(result.bounces), result.calls)
    end
end

linear_reference = read_reference(joinpath(@__DIR__, "bounces_linear.csv"))
drag_reference = read_reference(joinpath(@__DIR__, "bounces_drag.csv"))
println("== 저항 없음 (해석해 27.129019335614225) ==")
sweep(0.0, linear_reference, 27.129019335614225)
println("== 저항 있음 (기준해 25.589457570117118) ==")
sweep(0.002, drag_reference, 25.589457570117118)
