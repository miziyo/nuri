# ARGESIM C21 튀는 공의 고정밀 기준해 (시제품).
# 모든 구간을 닫힌 해로 풀고, 구간 전환 시각만 BigFloat 근 찾기로 구한다.
# 정의: Körner, Breitenecker, SNE 26(2), 2016, 식 (10)~(23).

using Printf

struct Ball
    gravity::BigFloat      # g, m/s²
    drag::BigFloat         # β, 1/m
    restitution::BigFloat  # μ
    stiffness::BigFloat    # k, N/m (질량 1 kg로 정규화)
    damping::BigFloat      # d, N·s/m
    contact_drag::Bool     # 접촉 중에도 공기 저항을 둘지 (가설 확인용, 정의는 false)
end

decimal(text) = parse(BigFloat, text)

function standard_ball(; drag=decimal("0.002"), contact_drag=false)
    return Ball(decimal("9.81"), drag, decimal("0.9"), decimal("1e6"), decimal("500"), contact_drag)
end

# ---------------------------------------------------------------- 비행 구간

# 비행 구간의 상태 (x, v). 출발 상태 (x0, v0), 경과 시간 tau.
# β = 0: 등가속도. β > 0: 올라갈 때 tan, 내려갈 때 tanh 꼴 (종단 속도 c = √(g/β)).
function flight_state(ball::Ball, x0, v0, tau)
    g = ball.gravity
    beta = ball.drag
    if iszero(beta)
        return (x0 + v0 * tau - g * tau^2 / 2, v0 - g * tau)
    end
    c = sqrt(g / beta)
    if v0 > 0
        theta0 = atan(v0 / c)
        rise_time = c / g * theta0
        if tau <= rise_time
            theta = theta0 - g / c * tau
            return (x0 + log(cos(theta) / cos(theta0)) / beta, c * tan(theta))
        end
        apex = x0 + log1p((v0 / c)^2) / (2 * beta)
        phi = g / c * (tau - rise_time)
        return (apex - log(cosh(phi)) / beta, -c * tanh(phi))
    end
    phi0 = atanh(-v0 / c)
    phi = phi0 + g / c * tau
    return (x0 - log(cosh(phi) / cosh(phi0)) / beta, -c * tanh(phi))
end

# 비행 중 최고점까지의 시간과 높이 (v0 > 0일 때).
function flight_apex(ball::Ball, x0, v0)
    g = ball.gravity
    beta = ball.drag
    if iszero(beta)
        return (v0 / g, x0 + v0^2 / (2 * g))
    end
    c = sqrt(g / beta)
    return (c / g * atan(v0 / c), x0 + log1p((v0 / c)^2) / (2 * beta))
end

# x = 0에 내려와 닿는 시간과 그때의 속도 (닫힌 해).
function flight_ground_time(ball::Ball, x0, v0)
    g = ball.gravity
    beta = ball.drag
    if iszero(beta)
        speed = sqrt(v0^2 + 2 * g * x0)
        return ((v0 + speed) / g, -speed)
    end
    c = sqrt(g / beta)
    if v0 > 0
        rise_time, apex = flight_apex(ball, x0, v0)
        # cosh φ = e^{βH}을 tanh φ = √(1 − e^{−2βH})로 풀어 작은 H에서도 자릿수를 지킨다.
        impact_ratio = sqrt(-expm1(-2 * beta * apex))
        phi = atanh(impact_ratio)
        return (rise_time + c / g * phi, -c * impact_ratio)
    end
    # cosh φ = cosh φ₀ e^{βx₀}를 tanh² φ = 1 − e^{−2βx₀}(1 − tanh² φ₀)로 풀어 낮은 높이에서도 자릿수를 지킨다.
    start_ratio = -v0 / c
    decay = exp(-2 * beta * x0)
    impact_ratio = sqrt(-expm1(-2 * beta * x0) + decay * start_ratio^2)
    phi0 = atanh(start_ratio)
    phi = atanh(impact_ratio)
    return (c / g * (phi - phi0), -c * impact_ratio)
end

# ---------------------------------------------------------------- 순간 충돌 모델

# 튐 시각 t_B,m (m = 1, 2, …)을 구한다. 튐 직후 속도가 stop_speed보다 작아지면 멈추고,
# 남은 튐 시간의 합은 저항을 무시한 등비급수 2v/(g(1−μ))로 더한다.
function event_contact_bounces(ball::Ball, x0, v0; stop_speed=decimal("1e-60"))
    times = BigFloat[]
    time_s = zero(BigFloat)
    x = x0
    v = v0
    while true
        flight_s, impact_velocity = flight_ground_time(ball, x, v)
        time_s += flight_s
        push!(times, time_s)
        x = zero(BigFloat)
        v = -ball.restitution * impact_velocity
        if !isfinite(v)
            error("bounce velocity is not finite after bounce $(length(times))")
        end
        if v < stop_speed
            break
        end
    end
    tail = 2 * v / (ball.gravity * (1 - ball.restitution))
    return (times, time_s + tail)
end

# 식 (15), (16): 저항이 없을 때의 해석해.
function analytic_bounce_time(ball::Ball, x0, m)
    series = sum(ball.restitution^i for i in 0:(m - 1))
    return sqrt(2 * x0 / ball.gravity) * (-1 + 2 * series)
end

function analytic_limit_time(ball::Ball, x0)
    mu = ball.restitution
    return sqrt(2 * x0 / ball.gravity) * (1 + mu) / (1 - mu)
end

# 저항이 있는 모델이 저항 없는 모델과 같은 극한 시각을 갖게 하는 초기 속도 v0 (할선법).
function compensating_velocity(x0)
    linear = standard_ball(; drag=zero(BigFloat))
    target = analytic_limit_time(linear, x0)
    ball = standard_ball()
    residual(v0) = event_contact_bounces(ball, x0, v0)[2] - target
    a = decimal("4")
    b = decimal("5")
    fa = residual(a)
    fb = residual(b)
    for iteration in 1:200
        c = b - fb * (b - a) / (fb - fa)
        a, fa = b, fb
        b, fb = c, residual(c)
        if abs(b - a) < eps(b) * 16
            break
        end
    end
    return b
end

# ---------------------------------------------------------------- 연속 접촉 모델

# 접촉 구간: x'' + d x' + k x = −g (질량 1). ζ = d/(2√k) < 1인 감쇠 진동의 닫힌 해.
struct ContactSolution
    sigma::BigFloat
    omega::BigFloat
    equilibrium::BigFloat
    a::BigFloat
    b::BigFloat
end

function contact_solution(ball::Ball, x0, v0)
    sigma = ball.damping / 2
    omega = sqrt(ball.stiffness - sigma^2)
    equilibrium = -ball.gravity / ball.stiffness
    a = x0 - equilibrium
    b = (v0 + sigma * a) / omega
    return ContactSolution(sigma, omega, equilibrium, a, b)
end

function contact_state(s::ContactSolution, tau)
    decay = exp(-s.sigma * tau)
    c = cos(s.omega * tau)
    sn = sin(s.omega * tau)
    x = s.equilibrium + decay * (s.a * c + s.b * sn)
    v = decay * ((-s.sigma * s.a + s.omega * s.b) * c + (-s.sigma * s.b - s.omega * s.a) * sn)
    return (x, v)
end

# 부호가 +에서 −로 바뀌는 구간 [a, b]에서 이분법으로 근을 찾는다.
function bisect(f, a, b)
    fa = f(a)
    for iteration in 1:4 * precision(BigFloat)
        m = (a + b) / 2
        if m == a || m == b
            break
        end
        fm = f(m)
        if (fm > 0) == (fa > 0)
            a, fa = m, fm
        else
            b = m
        end
    end
    return (a + b) / 2
end

# 함수가 처음으로 +에서 −로 바뀌는 시각을 [0, limit]에서 찾는다. 없으면 nothing.
function first_downward_root(f, step, limit)
    previous_tau = zero(BigFloat)
    previous_value = f(previous_tau)
    tau = step
    while tau <= limit
        value = f(tau)
        if previous_value > 0 && value <= 0
            return bisect(f, previous_tau, tau)
        end
        previous_tau, previous_value = tau, value
        tau += step
    end
    return nothing
end

# 연속 접촉 모델을 끝 시각까지 풀고 사건 목록을 돌려준다.
# 사건: (:apex, t, x)는 v = 0인 x의 극대 (h_max), (:deepest, t, w)는 접촉 중 w의 극대 (w_max),
#       (:contact, t), (:flight, t)는 구간 전환.
function continuous_contact_events(ball::Ball, x0; end_time=decimal("30"))
    events = Any[]
    push!(events, (:apex, zero(BigFloat), x0))
    time_s = zero(BigFloat)
    x = x0
    v = zero(BigFloat)
    w = zero(BigFloat)
    rate = ball.stiffness / ball.damping
    while time_s < end_time
        # 비행: 최고점 사건, 그리고 y = x + w가 아래로 0을 지나는 접촉 사건.
        if v > 0
            rise_time, apex = flight_apex(ball, x, v)
            push!(events, (:apex, time_s + rise_time, apex))
        end
        x_s, v_s, w_s = x, v, w
        y(tau) = flight_state(ball, x_s, v_s, tau)[1] + w_s * exp(-rate * tau)
        if v_s > 0
            start = flight_apex(ball, x_s, v_s)[1]
        else
            start = zero(BigFloat)
        end
        if y(start) <= 0
            error("y ≤ 0 at the flight apex; the flight scan is not implemented")
        end
        ground_time = flight_ground_time(ball, x_s, v_s)[1]
        upper = ground_time
        while y(upper) > 0
            upper += (upper - start) / 1000 + eps(upper) * 1024
        end
        contact_tau = bisect(y, start, upper)
        time_s += contact_tau
        x, v = flight_state(ball, x_s, v_s, contact_tau)
        w = w_s * exp(-rate * contact_tau)
        push!(events, (:contact, time_s))
        # 접촉: y = 0을 유지하므로 w = −x. 접촉력 f_c = −k x − d v가 0이 되면 다시 난다.
        solution = contact_solution(ball, x, v)
        force(tau) = begin
            xc, vc = contact_state(solution, tau)
            -ball.stiffness * xc - ball.damping * vc
        end
        period = 2 * BigFloat(pi) / solution.omega
        remaining = end_time - time_s
        flight_tau = first_downward_root(force, period / 256, min(remaining, 40 * period))
        stop_tau = flight_tau === nothing ? remaining : flight_tau
        # 접촉 중 v = 0인 시각: 감쇠 진동의 위상에서 바로 구한다.
        v1 = -solution.sigma * solution.a + solution.omega * solution.b
        v2 = -solution.sigma * solution.b - solution.omega * solution.a
        theta = atan(-v1 / v2)
        while theta <= 0
            theta += BigFloat(pi)
        end
        tau = theta / solution.omega
        while tau < stop_tau
            xc, vc = contact_state(solution, tau)
            acceleration = -ball.gravity - ball.stiffness * xc
            if acceleration > 0
                push!(events, (:deepest, time_s + tau, -xc))
            else
                push!(events, (:apex, time_s + tau, xc))
            end
            tau += BigFloat(pi) / solution.omega
        end
        if flight_tau === nothing
            break
        end
        time_s += flight_tau
        x, v = contact_state(solution, flight_tau)
        w = -x
        push!(events, (:flight, time_s))
    end
    return events
end

function report(bits)
    setprecision(BigFloat, bits) do
        x0 = decimal("10")
        linear = standard_ball(; drag=zero(BigFloat))
        dragged = standard_ball()
        times, limit = event_contact_bounces(linear, x0, zero(BigFloat))
        worst = maximum(abs(times[m] - analytic_bounce_time(linear, x0, m)) for m in 1:100)
        @printf("bits=%d  linear t_B,inf = %.20f  analytic %.20f  max|t_m - (15)| (m≤100) = %.3e\n",
            bits, limit, analytic_limit_time(linear, x0), worst)
        drag_times, drag_limit = event_contact_bounces(dragged, x0, zero(BigFloat))
        @printf("bits=%d  drag   t_B,inf = %.20f  (published 25.589465 Simulink, 25.5894 Modelica)\n", bits, drag_limit)
        @printf("bits=%d  v0 compensation = %.20f  (published 4.39563)\n", bits, compensating_velocity(x0))
        events = continuous_contact_events(dragged, x0)
        apexes = [e[3] for e in events if e[1] == :apex]
        deepest = [e[3] for e in events if e[1] == :deepest]
        contacts = [e[2] for e in events if e[1] == :contact]
        flights = [e[2] for e in events if e[1] == :flight]
        println("contacts: ", length(contacts), "  flights: ", length(flights))
        for n in 1:min(15, length(apexes), length(deepest))
            @printf("n=%2d  h_max = %.14f m   w_max = %.11f mm\n", n, apexes[n], 1000 * deepest[n])
        end
        return (; limit, drag_limit, apexes, deepest, contacts, flights)
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    report(256)
end
