# 시제품 018: ARGESIM C21 줄 진자 (4절)의 자체 고정밀 기준해 (BigFloat 256비트).
#
# 정의 (Körner, Breitenecker, SNE 26(2), 2016, 식 (39)~(46)). φ는 위쪽 수직에서 잰 각이다 (φ = 0이 꼭대기).
#   흔들림: φ̈ = (g/l) sin φ − (k/m) φ̇
#           줄 힘 F = −g m cos φ + m l φ̇²  (식 (41)). F가 아래로 0을 지나면 낙하 (사건 F).
#   낙하:   m ẍ = −k ẋ,  m ÿ = −m g − k ẏ   (x = l sin φ, y = l cos φ)
#           x² + y² − l²가 위로 0을 지나면 흔들림 (사건 S).
#   전환 (Modelica 해답 SNE 28(2) 2018, 47쪽과 같다):
#     F: x = l sin φ, y = l cos φ, ẋ = l φ̇ cos φ, ẏ = −l φ̇ sin φ
#     S: φ = atan2(x, y), φ̇ = (y ẋ − x ẏ) / l²   (반지름 방향 속도는 버린다)
#   ψ = φ − π를 [−π, π]로 줄인 값 (가장 낮은 점에서 잰 각).
#   정지 시각: 흔들림 중 φ̇ = 0 (양쪽 방향)에서 |ψ| ≤ π/10인 첫 시각.
#   반동 (kick): 정지 뒤 첫 ψ = 0 통과에서 φ̇ ← γ φ̇.
#
# 방법
#   흔들림: 테일러 급수 (40차, 걸음 1/256 s). sin φ, cos φ의 계수는 s' = c φ', c' = −s φ' 점화식으로 구한다.
#   낙하: 닫힌 해. 사건 시각은 다항식(흔들림) 또는 닫힌 식(낙하)의 BigFloat 근 (이분법 뒤 Newton).
# 사용 (저장소 최상위): julia --project=. prototypes/018-rope-pendulum/reference.jl [출력 폴더]

using Printf

setprecision(BigFloat, 256)

const MASS = big"1.5"
const DAMPING = big"0.9"
const LENGTH = big"1.0"
const GRAVITY = big"9.81"
const RATE = DAMPING / MASS
const ORDER = 40
const STEP = big(1) / 256
const PI_BIG = big(pi)

# 흔들림의 테일러 계수: φ(τ) = Σ a_n τⁿ, sin φ = Σ s_n τⁿ, cos φ = Σ c_n τⁿ.
function taylor_coefficients(phi0, omega0)
    a = zeros(BigFloat, ORDER + 3)
    s = zeros(BigFloat, ORDER + 3)
    c = zeros(BigFloat, ORDER + 3)
    a[1] = phi0
    a[2] = omega0
    s[1] = sin(phi0)
    c[1] = cos(phi0)
    for n in 0:ORDER
        # a_{n+2} = ((g/l) s_n − (k/m)(n+1) a_{n+1}) / ((n+2)(n+1))
        a[n + 3] = (GRAVITY / LENGTH * s[n + 1] - RATE * (n + 1) * a[n + 2]) / ((n + 2) * (n + 1))
        m = n + 1
        # s_m = (1/m) Σ_{j=1}^{m} j a_j c_{m−j},  c_m = −(1/m) Σ j a_j s_{m−j}
        sum_s = zero(BigFloat)
        sum_c = zero(BigFloat)
        for j in 1:m
            sum_s += j * a[j + 1] * c[m - j + 1]
            sum_c += j * a[j + 1] * s[m - j + 1]
        end
        s[m + 1] = sum_s / m
        c[m + 1] = -sum_c / m
    end
    return a, s, c
end

polynomial(coefficients, tau) = evalpoly(tau, coefficients[1:ORDER + 1])
derivative_polynomial(coefficients, tau) = evalpoly(tau, [n * coefficients[n + 1] for n in 1:ORDER])

swing_angle(a, tau) = polynomial(a, tau)
swing_rate(a, tau) = derivative_polynomial(a, tau)
swing_force(a, c, tau) = MASS * (LENGTH * swing_rate(a, tau)^2 - GRAVITY * polynomial(c, tau))
wrapped_psi(phi) = mod(phi - PI_BIG + PI_BIG, 2 * PI_BIG) - PI_BIG

# 부호가 바뀌는 구간 [left, right]에서 f의 근 (이분법 80번 뒤 할선).
function bracket_root(f, left, right)
    f_left = f(left)
    for iteration in 1:400
        middle = (left + right) / 2
        f_middle = f(middle)
        if signbit(f_middle) == signbit(f_left)
            left = middle
            f_left = f_middle
        else
            right = middle
        end
        if right - left < big(1e-70)
            break
        end
    end
    return (left + right) / 2
end

# 낙하의 닫힌 해 (t는 낙하 시작부터의 시각).
function fall_state(state, t)
    x0, vx0, y0, vy0 = state
    decay = exp(-RATE * t)
    terminal = GRAVITY / RATE
    x = x0 + vx0 * (1 - decay) / RATE
    vx = vx0 * decay
    y = y0 + (vy0 + terminal) * (1 - decay) / RATE - terminal * t
    vy = (vy0 + terminal) * decay - terminal
    return x, vx, y, vy
end

function simulate_reference(t_end; kick_factor=nothing)
    events = Tuple{String, BigFloat, Vector{BigFloat}}[]
    t = big(0.0)
    phi = PI_BIG / 4
    omega = big(15.0)
    stopped = false
    kicked = false
    while t < t_end
        # 흔들림: 걸음마다 사건 함수의 부호 변화를 찾는다.
        a, s, c = taylor_coefficients(phi, omega)
        tau_end = min(STEP, t_end - t)
        candidates = Tuple{BigFloat, String}[]
        force(tau) = swing_force(a, c, tau)
        rate(tau) = swing_rate(a, tau)
        if signbit(force(tau_end)) && !signbit(force(big(0.0)))
            push!(candidates, (bracket_root(force, big(0.0), tau_end), "F"))
        end
        if signbit(rate(tau_end)) != signbit(rate(big(0.0))) && rate(big(0.0)) != 0
            push!(candidates, (bracket_root(rate, big(0.0), tau_end), "apex"))
        end
        # ψ = 0 (가장 낮은 점): sin φ = 0이고 cos φ < 0
        sine(tau) = polynomial(s, tau)
        if signbit(sine(tau_end)) != signbit(sine(big(0.0))) && polynomial(c, tau_end / 2) < 0
            push!(candidates, (bracket_root(sine, big(0.0), tau_end), "bottom"))
        end
        sort!(candidates; by=first)
        handled = false
        for (tau, kind) in candidates
            time = t + tau
            if kind == "apex"
                psi = wrapped_psi(swing_angle(a, tau))
                push!(events, ("apex", time, [swing_angle(a, tau), psi]))
                if !stopped && abs(psi) <= PI_BIG / 10
                    stopped = true
                    push!(events, ("stop", time, [psi]))
                end
            elseif kind == "bottom"
                rate_before = swing_rate(a, tau)
                push!(events, ("bottom", time, [swing_angle(a, tau), rate_before]))
                if stopped && !kicked && kick_factor !== nothing
                    kicked = true
                    phi = swing_angle(a, tau)
                    omega = kick_factor * rate_before
                    t = time
                    push!(events, ("kick", time, [phi, rate_before, omega]))
                    handled = true
                    break
                end
            elseif kind == "F"
                phi_f = swing_angle(a, tau)
                omega_f = swing_rate(a, tau)
                push!(events, ("F", time, [phi_f, omega_f]))
                # 낙하
                state = (LENGTH * sin(phi_f), LENGTH * omega_f * cos(phi_f), LENGTH * cos(phi_f), -LENGTH * omega_f * sin(phi_f))
                slack(tf) = begin
                    x, vx, y, vy = fall_state(state, tf)
                    x^2 + y^2 - LENGTH^2
                end
                # 줄은 처음에 느슨해진다 (d < l). 1e-4 s 간격으로 다시 팽팽해지는 첫 구간을 찾는다.
                previous = big(1e-6)
                while !(slack(previous + big(1e-4)) >= 0)
                    previous += big(1e-4)
                end
                tf = bracket_root(slack, previous, previous + big(1e-4))
                x, vx, y, vy = fall_state(state, tf)
                # 연속 각도를 유지한다: atan2 값에 2π의 정수배를 더해 낙하 시작 각과 가깝게 둔다.
                angle = atan(x, y)
                angle += 2 * PI_BIG * round((phi_f - angle) / (2 * PI_BIG))
                phi = angle
                omega = (y * vx - x * vy) / LENGTH^2
                t = time + tf
                push!(events, ("S", t, [x, vx, y, vy, phi, omega]))
                handled = true
                break
            end
        end
        if !handled
            phi = swing_angle(a, tau_end)
            omega = swing_rate(a, tau_end)
            t += tau_end
        end
    end
    return events
end

# 반동 계수: 가장 낮은 점(φ_k)에서 시작해 이동 거리 D 뒤 |φ̇| = ω_f가 되는 처음 각속도 ω₀를
# 거꾸로 적분해 찾는다 (Modelica 해답과 같은 방법). γ = ω₀ / (반동 직전 각속도).
function kick_factor(phi_kick, omega_before, distance, omega_final)
    direction = -sign(omega_before)
    phi = phi_kick + direction * distance
    omega = direction * omega_final
    target = phi_kick
    # 거꾸로 적분: τ < 0 방향의 테일러 걸음.
    while true
        a, s, c = taylor_coefficients(phi, omega)
        tau = -STEP
        angle_end = swing_angle(a, tau)
        if signbit(angle_end - target) != signbit(phi - target)
            root = bracket_root(x -> swing_angle(a, x) - target, tau, big(0.0))
            return swing_rate(a, root) / omega_before
        end
        phi = angle_end
        omega = swing_rate(a, tau)
    end
end

function main(folder)
    events = simulate_reference(big(10.0))
    for (kind, time, values) in events
        if kind != "bottom"
            @printf("%-6s t = %.20f  %s\n", kind, Float64(time) == 0 ? 0.0 : time, join([@sprintf("%.15f", Float64(v)) for v in values], " "))
        end
    end
    stop_index = findfirst(e -> e[1] == "stop", events)
    stop_time = events[stop_index][2]
    bottom_index = findfirst(i -> events[i][1] == "bottom" && events[i][2] > stop_time, eachindex(events))
    phi_kick = events[bottom_index][3][1]
    omega_before = events[bottom_index][3][2]
    @printf("정지 시각 %.25f s, 반동 시각 %.25f s, 반동 직전 φ̇ %.25f\n", stop_time, events[bottom_index][2], omega_before)
    cases = (("i", 5 * PI_BIG / 4, big(15.0)), ("ii", PI_BIG, sqrt(GRAVITY / LENGTH)), ("iii", 3 * PI_BIG, sqrt(GRAVITY / LENGTH)))
    gammas = BigFloat[]
    for (name, distance, omega_final) in cases
        gamma = kick_factor(phi_kick, omega_before, distance, omega_final)
        push!(gammas, gamma)
        @printf("γ (%s) = %.25f\n", name, gamma)
    end
    if folder !== nothing
        mkpath(folder)
        open(joinpath(folder, "c21_pendulum_events.csv"), "w") do io
            println(io, "kind,time_s,v1,v2,v3,v4,v5,v6")
            for (kind, time, values) in events
                println(io, kind, ",", @sprintf("%.30e", time), ",", join([@sprintf("%.30e", v) for v in values], ","))
            end
        end
        open(joinpath(folder, "c21_pendulum_kick.csv"), "w") do io
            println(io, "case,distance_rad,omega_final_1_s,gamma")
            for ((name, distance, omega_final), gamma) in zip(cases, gammas)
                println(io, name, ",", @sprintf("%.30e", distance), ",", @sprintf("%.30e", omega_final), ",", @sprintf("%.30e", gamma))
            end
        end
    end
    return events, gammas
end

if abspath(PROGRAM_FILE) == @__FILE__
    main(isempty(ARGS) ? nothing : ARGS[1])
end
