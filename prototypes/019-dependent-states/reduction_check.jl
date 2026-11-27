# 시제품 019: 회로망의 종속 상태 줄이기 (수치 지수 줄이기).
#
# 선형 모드의 회로망 식: F(z; x, u, t) = J z + b(x, u, t) = 0,  상태 미분 ẋ = D z + d(x, u, t).
# J가 특이하면 왼쪽 영공간 W (Wᵀ J = 0)가 숨은 제약 c(x) = Wᵀ b(x) = 0을 준다 (예: 병렬 커패시터 v₁ = v₂).
# 이 행들을 시간 미분 Wᵀ (∂b/∂x) ẋ = Wᵀ (∂b/∂x)(D z + d) = 0으로 바꾸면 z가 정해진다.
# 선형 불변량은 RK와 선형 다단계 방법이 정확히 지키므로 상태가 벌어지지 않는다.
# 이 시제품은 LinearAlgebra(svd)를 쓴다. 패키지 구현은 순수 Julia 계수 드러내는 분해를 써야 한다.
# 사용 (저장소 최상위): julia --project=. prototypes/019-dependent-states/reduction_check.jl
using NuriNetwork
using NuriNetwork: NetworkPoint, visit_groups!, evaluate!, state_derivatives!
using NuriODE: ODEProblem, DormandPrince, BDF, NDF, solve_ode
using LinearAlgebra
using Printf

struct ReducedNetwork
    block::Any
    modes::Vector{Int}
    jacobian::Matrix{Float64}
    null_left::Matrix{Float64}
    keep_rows::Vector{Int}
    derivative_matrix::Matrix{Float64}   # D = ∂ẋ/∂z
    state_matrix::Matrix{Float64}        # B_x = ∂b/∂x
    system::Matrix{Float64}
end

function residual(block, modes, z, x, u, t)
    n = length(z)
    F = zeros(n)
    J = zeros(n, n)
    visit_groups!(evaluate!, (F, J), block.groups, NetworkPoint(z, x, u, t), modes)
    return F, J
end

function derivative(block, modes, z, x, u, t)
    dx = zeros(length(x))
    visit_groups!(state_derivatives!, (dx,), block.groups, NetworkPoint(z, x, u, t), modes)
    return dx
end

function ReducedNetwork(block, x, u, t)
    modes = copy(block.initial_modes)
    n = block.unknowns
    m = length(x)
    z0 = zeros(n)
    b, J = residual(block, modes, z0, x, u, t)
    # 왼쪽 영공간: J = U Σ Vᵀ에서 작은 특잇값의 U 열.
    decomposition = svd(J)
    tolerance = 1e-10 * maximum(decomposition.S)
    null_left = decomposition.U[:, decomposition.S .<= tolerance]
    r = size(null_left, 2)
    D = zeros(m, n)
    d0 = derivative(block, modes, z0, x, u, t)
    for k in 1:n
        e = zeros(n)
        e[k] = 1.0
        D[:, k] = derivative(block, modes, e, x, u, t) - d0
    end
    Bx = zeros(n, m)
    for k in 1:m
        xe = copy(x)
        xe[k] += 1.0
        bk, _ = residual(block, modes, z0, xe, u, t)
        Bx[:, k] = bk - b
    end
    # 지울 행: Wᵀ의 열 선택 (가장 큰 성분) — QR 열 피벗.
    keep = collect(1:n)
    if r > 0
        pivots = qr(Matrix(null_left'), ColumnNorm()).p
        drop = sort(pivots[1:r])
        keep = setdiff(1:n, drop)
    end
    system = vcat(J[keep, :], null_left' * Bx * D)
    return ReducedNetwork(block, modes, J, null_left, keep, D, Bx, system), r
end

function reduced_rhs!(dx, net::ReducedNetwork, x, u, t)
    n = size(net.jacobian, 1)
    z0 = zeros(n)
    b, _ = residual(net.block, net.modes, z0, x, u, t)
    d = derivative(net.block, net.modes, z0, x, u, t)
    # 시간에 따라 바뀌는 제약: d/dt (Wᵀ b) = Wᵀ (B_x ẋ + ∂b/∂t). 시제품은 ∂b/∂t를 중앙 차분으로 구한다.
    step_s = 1e-6 * max(abs(t), 1e-3)
    b_plus, _ = residual(net.block, net.modes, z0, x, u, t + step_s)
    b_minus, _ = residual(net.block, net.modes, z0, x, u, t - step_s)
    b_t = (b_plus - b_minus) / (2 * step_s)
    rhs = vcat(-b[net.keep_rows], -(net.null_left' * (net.state_matrix * d + b_t)))
    z = net.system \ rhs
    dx .= derivative(net.block, net.modes, z, x, u, t)
    return nothing
end

function check(name, network, t_end, exact)
    block = NetworkBlock(network)
    x0 = copy(block.initial)
    net, r = ReducedNetwork(block, x0, Float64[], 0.0)
    @printf("%-34s 종속 %d개, 줄인 계 조건수 %.1e\n", name, r, cond(net.system))
    rhs!(dx, x, t) = reduced_rhs!(dx, net, x, Float64[], t)
    for (label, kind) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
        errors = Float64[]
        for rtol in (1e-6, 1e-8, 1e-10)
            solution = solve_ode(ODEProblem(rhs!, x0, (0.0, t_end)), kind(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol))
            x_end = solution.x[:, end]
            scale = maximum(abs.(exact(t_end)))
            push!(errors, maximum(abs.(x_end .- exact(t_end))) / scale)
        end
        @printf("    %-7s 상대 오차 (1e-6, 1e-8, 1e-10): %s
", label, join([@sprintf("%.2e", e) for e in errors], " "))
    end
end

# (가) 병렬 커패시터 r = 0: 1 V - 1 Ω - (1 µF ‖ 2 µF). v(t) = 1 − e^{−t/τ}, τ = R (C₁ + C₂) = 3 µs.
network = PhysicalNetwork()
add_component!(network, "V", DCVoltageSource(; voltage_V=1.0), "a", "ground")
add_component!(network, "R", Resistor(; resistance_Ohm=1.0), "a", "b")
add_component!(network, "C1", Capacitor(; capacitance_F=1e-6, series_resistance_Ohm=0), "b", "ground")
add_component!(network, "C2", Capacitor(; capacitance_F=2e-6, series_resistance_Ohm=0), "b", "ground")
check("(가) 병렬 커패시터", network, 6e-6, t -> fill(1 - exp(-t / 3e-6), 2))

# (나) 직렬 인덕터 (가운데 절점에 다른 것 없음): 1 V - 1 Ω - L₁ 1 mH - L₂ 2 mH. i(t) = (1 − e^{−t R/(L₁+L₂)}).
network = PhysicalNetwork()
add_component!(network, "V", DCVoltageSource(; voltage_V=1.0), "a", "ground")
add_component!(network, "R", Resistor(; resistance_Ohm=1.0), "a", "b")
add_component!(network, "L1", Inductor(; inductance_H=1e-3, parallel_conductance_S=0), "b", "c")
add_component!(network, "L2", Inductor(; inductance_H=2e-3, parallel_conductance_S=0), "c", "ground")
check("(나) 직렬 인덕터", network, 6e-3, t -> fill(1 - exp(-t / 3e-3), 2))

# (다) 둘 다: 병렬 커패시터 쌍 + 직렬 인덕터 쌍 (RLC). 기준은 C = 3 µF, L = 3 mH 하나짜리 회로의 같은 풀이.
function rlc(parallel)
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(; voltage_V=1.0), "a", "ground")
    add_component!(network, "R", Resistor(; resistance_Ohm=10.0), "a", "b")
    if parallel
        add_component!(network, "L1", Inductor(; inductance_H=1e-3, parallel_conductance_S=0), "b", "c")
        add_component!(network, "L2", Inductor(; inductance_H=2e-3, parallel_conductance_S=0), "c", "d")
        add_component!(network, "C1", Capacitor(; capacitance_F=1e-6, series_resistance_Ohm=0), "d", "ground")
        add_component!(network, "C2", Capacitor(; capacitance_F=2e-6, series_resistance_Ohm=0), "d", "ground")
    else
        add_component!(network, "L", Inductor(; inductance_H=3e-3, parallel_conductance_S=0), "b", "d")
        add_component!(network, "C", Capacitor(; capacitance_F=3e-6, series_resistance_Ohm=0), "d", "ground")
    end
    return network
end
# 닫힌 해: RLC 직렬, q'' L + q' R + q/C = V. 상태 [i, vC].
let L = 3e-3, C = 3e-6, R = 10.0
    alpha = R / (2L)
    omega = sqrt(1 / (L * C) - alpha^2)
    vc(t) = 1 - exp(-alpha * t) * (cos(omega * t) + alpha / omega * sin(omega * t))
    i(t) = C * exp(-alpha * t) * (alpha^2 + omega^2) / omega * sin(omega * t)
    check("(다) 병렬 C + 직렬 L (RLC)", rlc(true), 2e-3, t -> [i(t), i(t), vc(t), vc(t)])
end

# (라) r = 0 커패시터가 교류 전압원에 바로 붙음 (시간에 따른 제약): v_C(t) = V sin(2π f t). 병렬 저항 1 kΩ.
network = PhysicalNetwork()
add_component!(network, "V", ACVoltageSource(; amplitude_V=2.0, frequency_Hz=50.0), "a", "ground")
add_component!(network, "R", Resistor(; resistance_Ohm=1e3), "a", "ground")
add_component!(network, "C", Capacitor(; capacitance_F=1e-6, series_resistance_Ohm=0), "a", "ground")
check("(라) 교류 전압원에 바로 붙은 C", network, 0.013, t -> [2 * sin(2pi * 50 * t)])
