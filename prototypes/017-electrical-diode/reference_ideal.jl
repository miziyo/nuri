# 시제품 017: ARGESIM C21 다이오드 RLC 회로, 이상(shortcut) 다이오드의 고정밀 기준해.
#
# 회로 (정의 그림 8): 원천 u0 → R1 → L → 마디 A. 마디 A와 접지 사이에 (R2 + C) 가지와 다이오드가 나란히 있다.
# 다이오드 양극 = 마디 A, 음극 = 접지. j_D: 마디 A에서 다이오드를 지나 접지로 가는 전류 (원문 i_D = −j_D).
#   L di/dt  = u0 − R1 i − u_D
#   C duC/dt = i − j_D
#   u_D      = R2 (i − j_D) + uC
# 원천: u0(t) = −sin(ω t), ω = 2π f, f = 150 kHz (문제 기록 1.1).
#
# 모드
#   꺼짐 (locking):    j_D = 0.  L di/dt = u0 − (R1 + R2) i − uC,  C duC/dt = i.
#                      켜짐으로 바뀌는 조건: u_D = R2 i + uC가 위로 0을 지남.
#   켜짐 (conducting): u_D = 0.  L di/dt = u0 − R1 i,  C duC/dt = −uC / R2.  j_D = i + uC / R2.
#                      꺼짐으로 바뀌는 조건: j_D가 아래로 0을 지남 (문제 기록 1.4).
# 각 모드는 x' = A x + B (−sin ω t), x = (i, uC)의 선형 식이다. 닫힌 해:
#   특수해 x_p(t) = Im(z e^{jωt}),  z = (jω I − A)⁻¹ (−B)
#   전체해 x(t)   = exp(A (t − t0)) (x(t0) − x_p(t0)) + x_p(t)
# 2×2 행렬 지수(서로 다른 실수 고윳값 λ1, λ2): exp(Aτ) = (e^{λ1 τ}(A − λ2 I) − e^{λ2 τ}(A − λ1 I)) / (λ1 − λ2).
# 전환 시각만 BigFloat 이분법과 Newton 법으로 구한다.
#
# 처음 모드: t = 0에서 i = uC = u0 = 0이라 u_D = 0이다. 꺼짐 모드에서 d²i/dt² = u0'/L = −ω/L < 0이므로
# i가 음수로 가고 u_D도 음수가 된다. 그래서 꺼짐 모드로 시작한다.
#
# 사용: julia --startup-file=no reference_ideal.jl [비트 수=256] [출력 폴더]

const BITS = length(ARGS) >= 1 ? parse(Int, ARGS[1]) : 256
setprecision(BigFloat, BITS)

const R1 = big"1e3"           # [Ω]
const R2 = big"20"            # [Ω]
const L = big"25.3e-6"        # [H]
const C = big"100e-9"         # [F]
const FREQUENCY = big"0.15e6" # [Hz]
const OMEGA = 2 * big(pi) * FREQUENCY
const T_END = big"500e-6"     # [s]

source_voltage(t) = -sin(OMEGA * t)

struct LinearMode
    name::Symbol
    A::Matrix{BigFloat}
    B::Vector{BigFloat}
    lambda1::BigFloat
    lambda2::BigFloat
    z::Vector{Complex{BigFloat}}
end

function eigenvalues_2x2(A)
    trace_value = A[1, 1] + A[2, 2]
    determinant_value = A[1, 1] * A[2, 2] - A[1, 2] * A[2, 1]
    discriminant = trace_value^2 - 4 * determinant_value
    if discriminant <= 0
        throw(ArgumentError("expected two distinct real eigenvalues"))
    end
    root = sqrt(discriminant)
    return (trace_value + root) / 2, (trace_value - root) / 2
end

function make_mode(name, A)
    B = [1 / L, big(0)]
    lambda1, lambda2 = eigenvalues_2x2(A)
    # z = (jω I − A)⁻¹ (−B), 2×2 역행렬을 직접 쓴다.
    M = Complex{BigFloat}[im * OMEGA - A[1, 1] -A[1, 2]; -A[2, 1] im * OMEGA - A[2, 2]]
    determinant_value = M[1, 1] * M[2, 2] - M[1, 2] * M[2, 1]
    inverse = [M[2, 2] -M[1, 2]; -M[2, 1] M[1, 1]] / determinant_value
    z = inverse * (-B)
    return LinearMode(name, A, B, lambda1, lambda2, z)
end

const LOCKING = make_mode(:locking, BigFloat[-(R1 + R2) / L -1 / L; 1 / C 0])
const CONDUCTING = make_mode(:conducting, BigFloat[-R1 / L 0; 0 -1 / (R2 * C)])

particular(mode, t) = imag.(mode.z .* exp(im * OMEGA * t))

function matrix_exponential(mode, tau)
    identity_matrix = BigFloat[1 0; 0 1]
    first_term = exp(mode.lambda1 * tau) * (mode.A - mode.lambda2 * identity_matrix)
    second_term = exp(mode.lambda2 * tau) * (mode.A - mode.lambda1 * identity_matrix)
    return (first_term - second_term) / (mode.lambda1 - mode.lambda2)
end

# 구간 시작 (t0, x0)에서 시각 t의 상태.
function state_at(mode, t0, x0, t)
    return matrix_exponential(mode, t - t0) * (x0 - particular(mode, t0)) + particular(mode, t)
end

derivative(mode, x, t) = mode.A * x + mode.B * source_voltage(t)

diode_voltage(mode, x) = mode.name == :locking ? R2 * x[1] + x[2] : big(0)
diode_current(mode, x) = mode.name == :locking ? big(0) : x[1] + x[2] / R2

# 감시 함수: 꺼짐 모드는 u_D (위로 지나면 사건), 켜짐 모드는 −j_D (위로 지나면 사건).
guard(mode, x) = mode.name == :locking ? R2 * x[1] + x[2] : -(x[1] + x[2] / R2)
function guard_rate(mode, x, t)
    dx = derivative(mode, x, t)
    return mode.name == :locking ? R2 * dx[1] + dx[2] : -(dx[1] + dx[2] / R2)
end

# 구간 (t0, x0)에서 감시 함수가 처음으로 음수 → 양수가 되는 시각. 사건 직후에는 감시 함수가 0이므로
# 아주 작은 시간 뒤부터 살핀다. 살피는 간격은 빠른 시간 상수 L/(R1+R2) ≈ 25 ns보다 충분히 작다.
function next_event(mode, t0, x0)
    scan_step = big"2e-10"
    g_of(t) = guard(mode, state_at(mode, t0, x0, t))
    t_left = t0 + big"1e-15"
    g_left = g_of(t_left)
    if g_left > 0
        throw(ErrorException("guard is positive right after the event at t = $(Float64(t0)) in mode $(mode.name)"))
    end
    while t_left < T_END
        t_right = min(t_left + scan_step, T_END)
        g_right = g_of(t_right)
        if g_right > 0
            # 이분법으로 좁힌 뒤 Newton 법으로 다듬는다.
            a = t_left
            b = t_right
            for iteration in 1:80
                middle = (a + b) / 2
                if g_of(middle) > 0
                    b = middle
                else
                    a = middle
                end
            end
            t_event = (a + b) / 2
            for iteration in 1:8
                x = state_at(mode, t0, x0, t_event)
                t_event -= guard(mode, x) / guard_rate(mode, x, t_event)
            end
            return t_event
        end
        t_left = t_right
        g_left = g_right
    end
    return nothing
end

function solve_reference()
    segments = Tuple{LinearMode, BigFloat, Vector{BigFloat}}[]
    mode = LOCKING
    t0 = big(0)
    x0 = BigFloat[0, 0]
    while true
        push!(segments, (mode, t0, x0))
        t_event = next_event(mode, t0, x0)
        if t_event === nothing
            break
        end
        x_event = state_at(mode, t0, x0, t_event)
        mode = mode.name == :locking ? CONDUCTING : LOCKING
        # 모드를 바꾼 직후 새 감시 함수가 줄어드는지 확인한다 (바로 다시 바뀌면 안 된다).
        if guard_rate(mode, x_event, t_event) >= 0
            throw(ErrorException("new mode $(mode.name) would switch back at t = $(Float64(t_event))"))
        end
        t0 = t_event
        x0 = x_event
    end
    return segments
end

function segment_at(segments, t)
    index = findlast(segment -> segment[2] <= t, segments)
    return segments[index]
end

function sample(segments, t)
    mode, t0, x0 = segment_at(segments, t)
    x = state_at(mode, t0, x0, t)
    return x[1], x[2], diode_current(mode, x), diode_voltage(mode, x)
end

function write_reference(segments, folder)
    open(joinpath(folder, "c21_diode_ideal_events.csv"), "w") do file
        println(file, "n,t_s,new_mode,i_A,uC_V")
        for n in 2:length(segments)
            mode, t0, x0 = segments[n]
            println(file, n - 1, ",", string(round(t0; sigdigits=40)), ",", mode.name, ",",
                string(round(x0[1]; sigdigits=30)), ",", string(round(x0[2]; sigdigits=30)))
        end
    end
    open(joinpath(folder, "c21_diode_ideal_samples.csv"), "w") do file
        println(file, "t_s,i_A,uC_V,jD_A,uD_V")
        for k in 0:5000
            t = T_END * k / 5000
            i, uC, jD, uD = sample(segments, t)
            println(file, Float64(t), ",", string(round(i; sigdigits=30)), ",", string(round(uC; sigdigits=30)), ",",
                string(round(jD; sigdigits=30)), ",", string(round(uD; sigdigits=30)))
        end
    end
    return nothing
end

folder = length(ARGS) >= 2 ? ARGS[2] : joinpath(@__DIR__, "results")
mkpath(folder)
elapsed_s = @elapsed segments = solve_reference()
write_reference(segments, folder)
println("bits=$BITS events=$(length(segments) - 1) elapsed=$(round(elapsed_s; digits=1)) s")
for n in 2:min(7, length(segments))
    println("  event $(n - 1): t = ", round(Float64(segments[n][2]) * 1e6; digits=9), " µs → ", segments[n][1].name)
end
