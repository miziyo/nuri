# 명세 알고리즘(events_core.jl)으로 판정 수치와 속도 비교용 CSV를 만든다 (NuriODE 층).
# 사용: julia --project=. prototypes/015-state-events/ode_sweeps.jl <output.csv>

include("events_core.jl")

const GRAVITY = 9.81
const RESTITUTION = 0.9
const REST_SPEED = 1e-10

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

# 순간 충돌: 상태 [x, v]. 멈춤 규칙: 튐 직후 속도 < REST_SPEED이면 멈춤 모드 (우변 0, 감시 함수 +1).
function bounce_run(method, drag; x0=10.0, v0=0.0, end_time=30.0)
    resting = Ref(false)
    bounces = Float64[]
    function rhs!(dy, y, t)
        if resting[]
            dy[1] = 0.0
            dy[2] = 0.0
        else
            dy[1] = y[2]
            dy[2] = -GRAVITY - drag * y[2] * abs(y[2])
        end
        return nothing
    end
    guards!(g, y, t) = (g[1] = resting[] ? 1.0 : y[1]; nothing)
    function affect!(y, t, indices)
        push!(bounces, t)
        y[1] = 0.0
        y[2] = -RESTITUTION * y[2]
        if y[2] < REST_SPEED
            y[2] = 0.0
            resting[] = true
        end
        return nothing
    end
    stats = run_events(rhs!, [x0, v0], 0.0, [end_time], method;
        guards!, directions=[-1], terminal=[true], affect!)
    return (; bounces, stats)
end

# 연속 접촉: 상태 [x, v, w], 모드 0 비행 / 1 접촉. 감시 함수 1: 전환, 2: v = 0 (관찰).
function contact_run(method; end_time=4.5)
    k = 1e6
    d = 500.0
    mode = Ref(0)
    heights = [10.0]
    depressions = Float64[]
    function rhs!(dy, y, t)
        dy[1] = y[2]
        if mode[] == 0
            dy[2] = -GRAVITY - 0.002 * y[2] * abs(y[2])
            dy[3] = -(k / d) * y[3]
        else
            dy[2] = -GRAVITY - k * y[1] - d * y[2]
            dy[3] = -y[2]
        end
        return nothing
    end
    function guards!(g, y, t)
        g[1] = mode[] == 0 ? y[1] + y[3] : -k * y[1] - d * y[2]
        g[2] = y[2]
        return nothing
    end
    # 블록 모델(Simulink 그림 4)처럼 w를 다시 정하지 않는다: 접촉 중 ẇ = −v이므로 y = x + w가 유지된다.
    affect!(y, t, indices) = (mode[] = 1 - mode[]; nothing)
    function observe!(y, t, index)
        acceleration = mode[] == 0 ? -GRAVITY - 0.002 * y[2] * abs(y[2]) : -GRAVITY - k * y[1] - d * y[2]
        if acceleration < 0
            push!(heights, y[1])
        elseif mode[] == 1
            push!(depressions, y[3])
        end
        return nothing
    end
    stats = run_events(rhs!, [10.0, 0.0, 0.0], 0.0, [end_time], method;
        guards!, directions=[-1, 0], terminal=[true, false], affect!, observe!)
    return (; heights, depressions, stats)
end

function timed(f)
    f()
    return minimum(@elapsed(f()) for repeat in 1:3)
end

function main(output_file)
    proto = @__DIR__
    linear_reference = read_column(joinpath(proto, "bounces_linear.csv"))
    drag_reference = read_column(joinpath(proto, "bounces_drag.csv"))
    heights, depressions = read_continuous(joinpath(proto, "continuous_reference.csv"))
    analytic_limit = 27.129019335614225
    open(output_file, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for name in ("dopri5", "bdf", "ndf")
            for m in 0:2:36
                tolerance = 10.0^(-(3 + m / 4))
                # 판정 수치 (기록만): 저항 없음, v0 보정.
                method = method_for(name, tolerance, 1.0)
                linear = bounce_run(method, 0.0)
                n = min(100, length(linear.bounces))
                linear_error = maximum(abs.(linear.bounces[1:n] .- linear_reference[1:n]))
                limit_error = linear.bounces[end] - analytic_limit
                compensated = bounce_run(method, 0.002; v0=4.40523045644648)
                compensated_error = compensated.bounces[end] - analytic_limit
                drag = bounce_run(method, 0.002)
                drag_error = maximum(abs.(drag.bounces[1:30] .- drag_reference[1:30]))
                drag_limit_error = drag.bounces[end] - 25.589457570117118
                @printf("%-6s tol=%.3e linear: count=%d max|dt|%d=%.3e limit=%.3e | v0: limit=%.3e | drag: count=%d max|dt|30=%.3e limit=%.3e\n",
                    name, tolerance, length(linear.bounces), n, linear_error, limit_error, compensated_error,
                    length(drag.bounces), drag_error, drag_limit_error)
                elapsed = timed(() -> bounce_run(method, 0.002))
                println(io, "bounce_drag,", name, ",", tolerance, ",", tolerance, ",", -log10(drag_error), ",",
                    drag.stats.steps, ",", drag.stats.failed, ",", drag.stats.calls, ",", elapsed)
                contact_method = method_for(name, tolerance, 1e-3)
                contact = contact_run(contact_method)
                h_error = maximum(abs.(contact.heights[2:10] .- heights[2:10]) ./ abs.(heights[2:10]))
                w_error = maximum(abs.(contact.depressions[1:10] .- depressions[1:10]) ./ abs.(depressions[1:10]))
                contact_elapsed = timed(() -> contact_run(contact_method))
                @printf("%-6s tol=%.3e contact: h=%.3e w=%.3e calls=%d time=%.3e\n", name, tolerance, h_error, w_error,
                    contact.stats.calls, contact_elapsed)
                println(io, "contact,", name, ",", tolerance, ",", tolerance * 1e-3, ",", -log10(max(h_error, w_error)), ",",
                    contact.stats.steps, ",", contact.stats.failed, ",", contact.stats.calls, ",", contact_elapsed)
            end
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    main(ARGS[1])
end
