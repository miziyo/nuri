# 기준해 검사 2(닫힌 해를 미분방정식에 다시 대입)와 검사 4(구간별 에너지 수지).
# 512비트에서 계산한다. 미분은 중앙 차분(간격 1e-50), 적분은 5점 Gauss–Legendre 합성 규칙(2000 구간)이다.

include("reference.jl")

function central_derivative(f, t, h)
    return (f(t + h) - f(t - h)) / (2 * h)
end

# 5점 Gauss–Legendre 마디와 가중치 ([-1, 1]).
function gauss_legendre5()
    a = sqrt(decimal("10") / 7)
    inner = sqrt(5 - 2 * a) / 3
    outer = sqrt(5 + 2 * a) / 3
    w0 = decimal("128") / 225
    w_inner = (322 + 13 * sqrt(decimal("70"))) / 900
    w_outer = (322 - 13 * sqrt(decimal("70"))) / 900
    return ([-outer, -inner, zero(BigFloat), inner, outer], [w_outer, w_inner, w0, w_inner, w_outer])
end

function integrate(f, a, b; panels=2000)
    nodes, weights = gauss_legendre5()
    total = zero(BigFloat)
    width = (b - a) / panels
    for p in 0:(panels - 1)
        left = a + p * width
        for (node, weight) in zip(nodes, weights)
            total += weight * f(left + (node + 1) * width / 2)
        end
    end
    return total * width / 2
end

function check_flight(ball, x0, v0, duration, h)
    # 표본 7점에서 ẋ − v와 v̇ − (−g − β v|v|)의 상대 잔차 최대값.
    worst = zero(BigFloat)
    for k in 1:7
        tau = duration * k / 8
        x(t) = flight_state(ball, x0, v0, t)[1]
        v(t) = flight_state(ball, x0, v0, t)[2]
        velocity = v(tau)
        residual_x = central_derivative(x, tau, h) - velocity
        residual_v = central_derivative(v, tau, h) - (-ball.gravity - ball.drag * velocity * abs(velocity))
        worst = max(worst, abs(residual_x) / (abs(velocity) + 1), abs(residual_v) / ball.gravity)
    end
    # 에너지: E = v²/2 + g x, 잃은 에너지 = ∫ β |v|³ dt.
    energy(state) = state[2]^2 / 2 + ball.gravity * state[1]
    start = flight_state(ball, x0, v0, zero(BigFloat))
    finish = flight_state(ball, x0, v0, duration)
    loss = integrate(t -> ball.drag * abs(flight_state(ball, x0, v0, t)[2])^3, zero(BigFloat), duration)
    balance = (energy(start) - energy(finish) - loss) / energy(start)
    return worst, balance
end

function check_contact(ball, x0, v0, duration, h)
    solution = contact_solution(ball, x0, v0)
    worst = zero(BigFloat)
    for k in 1:7
        tau = duration * k / 8
        x(t) = contact_state(solution, t)[1]
        v(t) = contact_state(solution, t)[2]
        position = x(tau)
        velocity = v(tau)
        acceleration = -ball.gravity - ball.stiffness * position - ball.damping * velocity
        residual_x = central_derivative(x, tau, h) - velocity
        residual_v = central_derivative(v, tau, h) - acceleration
        worst = max(worst, abs(residual_x) / (abs(velocity) + 1), abs(residual_v) / (abs(acceleration) + ball.gravity))
    end
    # 에너지: E = v²/2 + g x + k x²/2, 잃은 에너지 = ∫ d v² dt.
    energy(state) = state[2]^2 / 2 + ball.gravity * state[1] + ball.stiffness * state[1]^2 / 2
    start = contact_state(solution, zero(BigFloat))
    finish = contact_state(solution, duration)
    loss = integrate(t -> ball.damping * contact_state(solution, t)[2]^2, zero(BigFloat), duration)
    balance = (energy(start) - energy(finish) - loss) / energy(start)
    return worst, balance
end

setprecision(BigFloat, 512) do
    h = decimal("1e-50")
    ball = standard_ball()
    x0 = decimal("10")
    # 순간 충돌 모델: 첫 10번의 비행 구간.
    worst_residual = zero(BigFloat)
    worst_balance = zero(BigFloat)
    x = x0
    v = zero(BigFloat)
    for n in 1:10
        duration, impact = flight_ground_time(ball, x, v)
        residual, balance = check_flight(ball, x, v, duration, h)
        worst_residual = max(worst_residual, residual)
        worst_balance = max(worst_balance, abs(balance))
        x = zero(BigFloat)
        v = -ball.restitution * impact
    end
    println("event contact (drag), 10 flights: max ODE residual = ", Float64(worst_residual),
        ", max energy balance = ", Float64(worst_balance))
    # 연속 접촉 모델: 첫 10번의 접촉 구간과 그 사이 비행 구간.
    events = continuous_contact_events(ball, x0; end_time=decimal("4.5"))
    switches = [e[2] for e in events if e[1] == :contact || e[1] == :flight]
    contact_residual = zero(BigFloat)
    contact_balance = zero(BigFloat)
    flight_residual = zero(BigFloat)
    flight_balance = zero(BigFloat)
    # 구간 시작 상태는 사건 함수와 같은 닫힌 해로 다시 구한다.
    time_s = zero(BigFloat)
    x = x0
    v = zero(BigFloat)
    w = zero(BigFloat)
    rate = ball.stiffness / ball.damping
    for (index, switch_time) in enumerate(switches)
        duration = switch_time - time_s
        if isodd(index)
            residual, balance = check_flight(ball, x, v, duration, h)
            flight_residual = max(flight_residual, residual)
            flight_balance = max(flight_balance, abs(balance))
            x_next, v_next = flight_state(ball, x, v, duration)
            w = w * exp(-rate * duration)
            x, v = x_next, v_next
        else
            residual, balance = check_contact(ball, x, v, duration, h)
            contact_residual = max(contact_residual, residual)
            contact_balance = max(contact_balance, abs(balance))
            x, v = contact_state(contact_solution(ball, x, v), duration)
            w = -x
        end
        time_s = switch_time
    end
    println("continuous contact: flights max residual = ", Float64(flight_residual),
        ", energy = ", Float64(flight_balance))
    println("continuous contact: contacts max residual = ", Float64(contact_residual),
        ", energy = ", Float64(contact_balance))
end
