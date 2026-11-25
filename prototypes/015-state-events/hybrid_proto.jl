# 시제품: 풀이기와 무관한 이벤트 구동 드라이버 (DOPRI5, BDF, NDF).
# 걸음 양 끝에서 감시 함수의 부호를 보고, 바뀌면 걸음 안의 보간식에서 Illinois 법으로 시각을 찾는다.
#   DOPRI5: 4차 밀집 출력 (014).
#   BDF/NDF: 기록에 저장된 같은 간격의 과거 상태 q+1개를 지나는 q차 라그랑주 다항식.
# 재시작 직후 감시 함수가 0이면, 걸음 안의 보간값을 표본으로 훑어 안쪽 교차를 찾는다 (문제 기록 1.8).

using NuriODE
using Printf

const NO = NuriODE

# ---------------------------------------------------------------- 풀이기 어댑터

make_integrator(method::NO.DormandPrince, problem) = NO.DormandPrinceIntegrator(problem, method)
make_integrator(method::Union{NO.BDF, NO.NDF}, problem) = NO.BDFIntegrator(problem, method)

step!(integrator::NO.DormandPrinceIntegrator, stop_s) = NO.advance_dopri5_step!(integrator, stop_s)
step!(integrator::NO.BDFIntegrator, stop_s) = NO.advance_bdf_step!(integrator, stop_s)

current_state(integrator::NO.DormandPrinceIntegrator) = integrator.state
current_state(integrator::NO.BDFIntegrator) = view(integrator.history, :, 1)

interpolate!(y, integrator::NO.DormandPrinceIntegrator, t) = NO.dense_output!(y, integrator, t)

# BDF 걸음의 양 끝 상태와 기울기로 만든 3차 Hermite 보간 (이벤트 전용).
mutable struct HermiteStep
    left::Float64
    right::Float64
    x_left::Vector{Float64}
    x_right::Vector{Float64}
    f_left::Vector{Float64}
    f_right::Vector{Float64}
    active::Bool
end

const HERMITE = Ref{Union{Nothing, HermiteStep}}(nothing)
const HERMITE_ON = Ref(false)

function hermite!(y, step::HermiteStep, t)
    h = step.right - step.left
    s = (t - step.left) / h
    h00 = 2 * s^3 - 3 * s^2 + 1
    h10 = s^3 - 2 * s^2 + s
    h01 = -2 * s^3 + 3 * s^2
    h11 = s^3 - s^2
    for i in eachindex(y)
        y[i] = h00 * step.x_left[i] + h10 * h * step.f_left[i] + h01 * step.x_right[i] + h11 * h * step.f_right[i]
    end
    return y
end

function interpolate!(y, integrator::NO.BDFIntegrator, t)
    if HERMITE[] !== nothing && HERMITE[].active
        return hermite!(y, HERMITE[], t)
    end
    count = min(integrator.q + 1, integrator.history_count)
    s = (t - integrator.time_s) / integrator.step_s
    fill!(y, 0.0)
    for source in 1:count
        weight = 1.0
        for other in 1:count
            if other != source
                weight *= (s + (other - 1)) / (other - source)
            end
        end
        for i in eachindex(y)
            y[i] += weight * integrator.history[i, source]
        end
    end
    return y
end

counted_calls(integrator::NO.DormandPrinceIntegrator, calls) = calls
counted_calls(integrator::NO.BDFIntegrator, calls) = calls

# ---------------------------------------------------------------- 사건 찾기

crosses(left, right, direction) =
    (direction <= 0 && left > 0 && right <= 0) || (direction >= 0 && left < 0 && right >= 0)

function locate(guard, integrator, buffer, left, right)
    g(t) = guard(interpolate!(buffer, integrator, t))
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

# 감시 함수 하나가 걸음 [left, right]에서 지정 방향으로 0을 지나는 가장 이른 시각. 없으면 Inf.
# 왼쪽 값이 0이면(재시작 직후) 걸음 안을 64개 표본으로 훑어 안쪽 교차를 찾는다.
function crossing_time(guard, direction, integrator, buffer, left, right, g_left, g_right)
    if g_left != 0
        if crosses(g_left, g_right, direction)
            return locate(guard, integrator, buffer, left, right)
        end
        return Inf
    end
    # 재시작 직후: 왼쪽 끝 바로 뒤(δ)의 부호로 감시 함수가 어느 쪽으로 출발하는지 정한다 (SUNDIALS 방식).
    # δ가 너무 작아 값이 0이면 δ를 10배씩 키운다.
    inner = Inf
    inner_g = 0.0
    delta = max(100 * eps(right), (right - left) * 1e-9)
    while delta < right - left
        t = left + delta
        value = guard(interpolate!(buffer, integrator, t))
        if value != 0
            inner, inner_g = t, value
            break
        end
        delta *= 10
    end
    if inner == Inf
        return Inf
    end
    # 안쪽 점과 오른쪽 끝 사이를 64개로 나누어 첫 교차를 찾는다.
    previous_t = inner
    previous_g = inner_g
    for k in 1:64
        t = inner + (right - inner) * k / 64
        value = guard(interpolate!(buffer, integrator, t))
        if crosses(previous_g, value, direction)
            return locate(guard, integrator, buffer, previous_t, t)
        end
        previous_t, previous_g = t, value
    end
    return Inf
end

# ---------------------------------------------------------------- 혼성 시뮬레이션

# model은 (rhs!(dy, y, mode), guards(mode) -> [(함수, 방향, 종료?)...], on_event!(state, mode, index) -> 새 모드,
#          record!(log, state, mode, index))를 가진다. 종료 사건이 생기면 적분기를 새로 만든다.
function simulate(model, method, x0, end_time; mode0=0)
    calls = Ref(0)
    mode = Ref(mode0)
    function rhs!(dy, y, t)
        calls[] += 1
        model.rhs!(dy, y, mode[])
        return nothing
    end
    state = copy(x0)
    time_s = 0.0
    log = Dict{Symbol, Vector{Float64}}()
    buffer = similar(x0)
    rest = false
    while time_s < end_time && !rest
        problem = NO.ODEProblem(rhs!, copy(state), (time_s, end_time))
        integrator = make_integrator(method, problem)
        switched = false
        while integrator.time_s < end_time
            left = integrator.time_s
            x_left = copy(current_state(integrator))
            step!(integrator, end_time)
            right = integrator.time_s
            x_right = current_state(integrator)
            if integrator isa NO.BDFIntegrator && model.hermite
                # 양 끝 기울기 두 번 계산 (보간 전용, 호출 수에 넣는다).
                f_left = similar(x_left)
                f_right = similar(x_left)
                rhs!(f_left, x_left, left)
                rhs!(f_right, collect(x_right), right)
                HERMITE[] = HermiteStep(left, right, x_left, collect(x_right), f_left, f_right, true)
            end
            guards = model.guards(mode[])
            first_time = Inf
            first_index = 0
            event_times = fill(Inf, length(guards))
            for (index, (guard, direction, terminal)) in enumerate(guards)
                event_times[index] = crossing_time(guard, direction, integrator, buffer, left, right,
                    guard(x_left), guard(x_right))
                if terminal && event_times[index] < first_time
                    first_time = event_times[index]
                    first_index = index
                end
            end
            for (index, (guard, direction, terminal)) in enumerate(guards)
                if !terminal && event_times[index] < first_time
                    interpolate!(buffer, integrator, event_times[index])
                    model.record!(log, buffer, mode[], index)
                end
            end
            if first_index > 0
                interpolate!(buffer, integrator, first_time)
                time_s = first_time
                state = copy(buffer)
                new_mode = model.on_event!(state, mode[], first_index)
                if new_mode < 0
                    rest = true
                else
                    mode[] = new_mode
                end
                push!(get!(log, :switch, Float64[]), first_time)
                switched = true
                break
            end
        end
        if !switched
            break
        end
    end
    return (; log, calls=calls[])
end

# ---------------------------------------------------------------- 모델: 순간 충돌 (공기 저항)

function bounce_model(drag; v_rest=1e-10)
    rhs!(dy, y, mode) = (dy[1] = y[2]; dy[2] = -9.81 - drag * y[2] * abs(y[2]); nothing)
    guards(mode) = [(y -> y[1], -1, true)]
    function on_event!(state, mode, index)
        state[1] = 0.0
        state[2] = -0.9 * state[2]
        return state[2] < v_rest ? -1 : 0
    end
    record!(log, state, mode, index) = nothing
    return (; rhs!, guards, on_event!, record!, hermite=HERMITE_ON[])
end

# ---------------------------------------------------------------- 모델: 연속 접촉

function contact_model()
    k = 1e6
    d = 500.0
    function rhs!(dy, y, mode)
        dy[1] = y[2]
        if mode == 0
            dy[2] = -9.81 - 0.002 * y[2] * abs(y[2])
            dy[3] = -(k / d) * y[3]
        else
            dy[2] = -9.81 - k * y[1] - d * y[2]
            dy[3] = -y[2]
        end
        return nothing
    end
    function guards(mode)
        if mode == 0
            return [(y -> y[1] + y[3], -1, true), (y -> y[2], -1, false)]
        end
        return [(y -> -k * y[1] - d * y[2], -1, true), (y -> y[2], 0, false)]
    end
    function on_event!(state, mode, index)
        if mode == 1
            state[3] = -state[1]
        end
        return 1 - mode
    end
    function record!(log, state, mode, index)
        if mode == 0
            push!(get!(log, :apex, Float64[]), state[1])
        else
            acceleration = -9.81 - k * state[1] - d * state[2]
            if acceleration > 0
                push!(get!(log, :deepest, Float64[]), state[3])
            else
                push!(get!(log, :apex, Float64[]), state[1])
            end
        end
        return nothing
    end
    return (; rhs!, guards, on_event!, record!, hermite=HERMITE_ON[])
end

# ---------------------------------------------------------------- 측정

function read_column(path)
    return [parse(Float64, split(line, ",")[2]) for line in readlines(path)[2:end]]
end

function read_continuous(path)
    heights = [10.0]
    depressions = Float64[]
    for line in readlines(path)[3:end]
        parts = split(line, ",")
        if parts[1] == "apex"
            push!(heights, parse(Float64, parts[3]))
        elseif parts[1] == "deepest"
            push!(depressions, parse(Float64, parts[3]))
        end
    end
    return heights, depressions
end

function method_for(name, tolerance, atol_ratio)
    if name == "dopri5"
        return NO.DormandPrince(; relative_tolerance=tolerance, absolute_tolerance=tolerance * atol_ratio)
    elseif name == "bdf"
        return NO.BDF(; relative_tolerance=tolerance, absolute_tolerance=tolerance * atol_ratio)
    end
    return NO.NDF(; relative_tolerance=tolerance, absolute_tolerance=tolerance * atol_ratio)
end

function sweep_bounce(name, reference)
    @printf("bounce %-6s %-10s %12s %12s %6s %8s %10s\n", name, "tol", "max|dt|100", "last err", "count", "calls", "time_s")
    for m in 0:4:24
        tolerance = 10.0^(-(4 + m / 4))
        method = method_for(name, tolerance, 1.0)
        result = try
            simulate(bounce_model(0.002), method, [10.0, 0.0], 30.0)
        catch err
            @printf("bounce %-6s %-10.3e failed: %s\n", name, tolerance, sprint(showerror, err)[1:min(end, 60)])
            continue
        end
        bounces = result.log[:switch]
        n = min(100, length(bounces))
        worst = maximum(abs.(bounces[1:n] .- reference[1:n]))
        last_error = bounces[end] - reference[min(end, length(bounces))]
        elapsed = minimum(@elapsed(simulate(bounce_model(0.002), method, [10.0, 0.0], 30.0)) for repeat in 1:3)
        @printf("bounce %-6s %-10.3e %12.3e %12.3e %6d %8d %10.3e\n", name, tolerance, worst, last_error,
            length(bounces), result.calls, elapsed)
    end
end

function sweep_contact(name, heights, depressions, end_time)
    @printf("contact %-6s end=%.1f %-10s %10s %10s %8s %10s\n", name, end_time, "tol", "h relerr", "w relerr", "calls", "time_s")
    for m in 0:4:24
        tolerance = 10.0^(-(4 + m / 4))
        method = method_for(name, tolerance, 1e-3)
        result = try
            simulate(contact_model(), method, [10.0, 0.0, 0.0], end_time)
        catch err
            @printf("contact %-6s %-10.3e failed: %s\n", name, tolerance, sprint(showerror, err)[1:min(end, 60)])
            continue
        end
        h = vcat(10.0, get(result.log, :apex, Float64[]))
        w = get(result.log, :deepest, Float64[])
        if length(h) < 10 || length(w) < 10
            @printf("contact %-6s %-10.3e only %d h, %d w\n", name, tolerance, length(h), length(w))
            continue
        end
        h_error = maximum(abs.(h[2:10] .- heights[2:10]) ./ abs.(heights[2:10]))
        w_error = maximum(abs.(w[1:10] .- depressions[1:10]) ./ abs.(depressions[1:10]))
        elapsed = minimum(@elapsed(simulate(contact_model(), method, [10.0, 0.0, 0.0], end_time)) for repeat in 1:3)
        @printf("contact %-6s %-10.3e %10.3e %10.3e %8d %10.3e\n", name, tolerance, h_error, w_error, result.calls, elapsed)
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    drag_reference = read_column(joinpath(@__DIR__, "bounces_drag.csv"))
    heights, depressions = read_continuous(joinpath(@__DIR__, "continuous_reference.csv"))
    for name in ("dopri5", "bdf", "ndf")
        sweep_bounce(name, drag_reference)
    end
    for name in ("bdf", "ndf")
        sweep_contact(name, heights, depressions, 4.5)
    end
end
