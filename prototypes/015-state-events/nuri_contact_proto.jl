# 시제품: NuriODE DOPRI5 위의 일반 이벤트 처리로 연속 접촉 튀는 공을 푼다.
# 감시 함수 여러 개(방향, 종료 여부)를 걸음마다 검사하고, 가장 이른 사건을 밀집 출력에서 찾는다.

using NuriODE
using Printf

const NO = NuriODE

const GRAVITY = 9.81
const DRAG = 0.002
const STIFFNESS = 1e6
const DAMPING = 500.0

# 모드 0 = 비행, 1 = 접촉. 상태 [x, v, w].
function contact_rhs!(dy, y, mode)
    if mode == 0
        dy[1] = y[2]
        dy[2] = -GRAVITY - DRAG * y[2] * abs(y[2])
        dy[3] = -(STIFFNESS / DAMPING) * y[3]
    else
        dy[1] = y[2]
        dy[2] = -GRAVITY - STIFFNESS * y[1] - DAMPING * y[2]
        dy[3] = -y[2]
    end
    return nothing
end

# 감시 함수: 1번은 구간 전환(종료), 2번은 v = 0 (기록만).
function guard_values(y, mode)
    if mode == 0
        return (y[1] + y[3], y[2])
    end
    return (-STIFFNESS * y[1] - DAMPING * y[2], y[2])
end

# 방향: -1 = 아래로 지날 때만, 0 = 양쪽.
guard_directions(mode) = mode == 0 ? (-1, -1) : (-1, 0)

crosses(left, right, direction) =
    (direction <= 0 && left > 0 && right <= 0) || (direction >= 0 && left < 0 && right >= 0)

function locate(integrator, buffer, mode, index, left, right)
    g(t) = (NO.dense_output!(buffer, integrator, t); guard_values(buffer, mode)[index])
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
        if (gt > 0) == (gl > 0)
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

function contact_run(tolerance; end_time=30.0)
    calls = Ref(0)
    mode = Ref(0)
    function rhs!(dy, y, t)
        calls[] += 1
        contact_rhs!(dy, y, mode[])
        return nothing
    end
    method = NO.DormandPrince(; relative_tolerance=tolerance, absolute_tolerance=tolerance * 1e-3)
    state = [10.0, 0.0, 0.0]
    time_s = 0.0
    heights = [10.0]
    depressions = Float64[]
    buffer = zeros(3)
    while time_s < end_time
        problem = NO.ODEProblem(rhs!, copy(state), (time_s, end_time))
        integrator = NO.DormandPrinceIntegrator(problem, method)
        switched = false
        while integrator.time_s < end_time
            left = integrator.time_s
            g_left = guard_values(integrator.state, mode[])
            NO.advance_dopri5_step!(integrator, end_time)
            right = integrator.time_s
            g_right = guard_values(integrator.state, mode[])
            directions = guard_directions(mode[])
            # v = 0 기록 사건 (같은 걸음 안의 구간 전환보다 앞선 것만 쓴다).
            switch_time = Inf
            if crosses(g_left[1], g_right[1], directions[1])
                switch_time = locate(integrator, buffer, mode[], 1, left, right)
            end
            if crosses(g_left[2], g_right[2], directions[2])
                apex_time = locate(integrator, buffer, mode[], 2, left, right)
                if apex_time < switch_time
                    NO.dense_output!(buffer, integrator, apex_time)
                    contact_rhs!(buffer, copy(buffer), mode[])
                    acceleration = buffer[2]
                    NO.dense_output!(buffer, integrator, apex_time)
                    if acceleration < 0
                        push!(heights, buffer[1])
                    elseif mode[] == 1
                        push!(depressions, buffer[3])
                    end
                end
            end
            if switch_time < Inf
                NO.dense_output!(buffer, integrator, switch_time)
                time_s = switch_time
                state = copy(buffer)
                mode[] = 1 - mode[]
                if mode[] == 0
                    state[3] = -state[1]
                end
                switched = true
                break
            end
        end
        if !switched
            break
        end
    end
    return (; heights, depressions, calls=calls[])
end

function read_continuous(path)
    heights = Float64[]
    depressions = Float64[]
    for line in readlines(path)[2:end]
        parts = split(line, ",")
        if parts[1] == "apex"
            push!(heights, parse(Float64, parts[3]))
        elseif parts[1] == "deepest"
            push!(depressions, parse(Float64, parts[3]))
        end
    end
    return heights, depressions
end

h_ref, w_ref = read_continuous(joinpath(@__DIR__, "continuous_reference.csv"))
contact_run(1e-6)
@printf("%-10s %10s %10s %8s %10s\n", "tol", "h relerr", "w relerr", "calls", "time_s")
for m in 0:2:24
    tolerance = 10.0^(-(4 + m / 4))
    result = contact_run(tolerance)
    h_error = maximum(abs.(result.heights[2:10] .- h_ref[2:10]) ./ abs.(h_ref[2:10]))
    w_error = maximum(abs.(result.depressions[1:10] .- w_ref[1:10]) ./ abs.(w_ref[1:10]))
    elapsed = minimum(@elapsed(contact_run(tolerance)) for repeat in 1:5)
    @printf("%-10.3e %10.3e %10.3e %8d %10.4e\n", tolerance, h_error, w_error, result.calls, elapsed)
end
