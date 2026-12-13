# 055b 시제품: 시험 회로 C1~C5와 기준해. 출력은 회로의 센서 순서다.
# 사용: julia --project=. prototypes/055b-electrical/circuits.jl

using LinearAlgebra
using NuriNetwork
using NuriSystem
using NuriODE: BDF, NDF, DormandPrince
include(joinpath(@__DIR__, "components.jl"))

capacitor(c; v0=0.0) = Capacitor(; capacitance_F=c, series_resistance_Ohm=0, parallel_conductance_S=0, initial_voltage_V=v0)
resistor(r) = Resistor(; resistance_Ohm=r)

# 회로마다 (network, 입력 신호 블록 또는 nothing, t_end, exact(t) -> 출력 벡터)를 돌려준다.

# C1 Switch: 10 V - R 100 Ω - I(센서) - Switch - c, c에 C 10 µF ∥ RL 1 kΩ.
# 제어 vT = sin(2π 50 t), 문턱 0.5: ωt mod 2π ∈ (π/6, 5π/6)에서 닫힘.
# 출력: 전원 전류 [A], v_c [V].
function circuit(::Val{1})
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=10), "s", "ground")
    add_component!(n, "R", resistor(100), "s", "a")
    add_component!(n, "I", CurrentSensor(), "a", "b")
    add_component!(n, "SW", ElectricalSwitch(), "b", "c")
    add_component!(n, "C", capacitor(10e-6), "c", "ground")
    add_component!(n, "RL", resistor(1e3), "c", "ground")
    add_component!(n, "V", VoltageSensor(), "c", "ground")
    source = SineWave(; amplitude=1, frequency_Hz=50)
    ω = 2π * 50
    Vs, R, C, RL = 10.0, 100.0, 10e-6, 1e3
    closed_G = 1 / (R + 0.01)
    open_G = 1 / (R + 1 / 1e-8)
    t_end = 40e-3
    # 전환 시각을 차례로 모은다.
    switches = Float64[]
    for k in 0:5
        push!(switches, (π / 6 + 2π * k) / ω)
        push!(switches, (5π / 6 + 2π * k) / ω)
    end
    filter!(t -> t < t_end, switches)
    function segment(v0, t0, G, t)
        a = (G + 1 / RL) / C
        b = G * Vs / C
        v_inf = b / a
        return v_inf + (v0 - v_inf) * exp(-a * (t - t0))
    end
    function exact(t)
        v = 0.0
        t0 = 0.0
        closed = false
        for ts in switches
            if ts >= t
                break
            end
            v = segment(v, t0, closed ? closed_G : open_G, ts)
            t0 = ts
            closed = !closed
        end
        G = closed ? closed_G : open_G
        vt = segment(v, t0, G, t)
        return [G * (Vs - vt), vt]
    end
    return n, source, t_end, exact
end

# Gauss–Legendre 절점과 가중치 (Golub–Welsch).
function gauss_legendre(m)
    β = [k / sqrt(4k^2 - 1) for k in 1:m-1]
    E = eigen(SymTridiagonal(zeros(m), β))
    return E.values, 2 .* E.vectors[1, :] .^ 2
end
const GL_NODES, GL_WEIGHTS = gauss_legendre(20)
function integrate(f, a, b; pieces=64)
    total = 0.0
    h = (b - a) / pieces
    for k in 0:pieces-1
        lo = a + k * h
        mid = lo + h / 2
        for (x, w) in zip(GL_NODES, GL_WEIGHTS)
            total += w * h / 2 * f(mid + h / 2 * x)
        end
    end
    return total
end

# C2 Variable Resistor: 1 V - R(t) - c, C 10 µF. R(t) = 50 + 100 sin(2π 100 t) [Ω], R_min = 10 Ω.
# v_c = V (1 − exp(−Φ(t)/C)), Φ = ∫ dt / max(R, R_min). 출력: v_c, 전류.
function circuit(::Val{2})
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(n, "I", CurrentSensor(), "s", "a")
    add_component!(n, "RV", VariableResistor(; minimum_resistance_Ohm=10), "a", "c")
    add_component!(n, "C", capacitor(10e-6), "c", "ground")
    add_component!(n, "V", VoltageSensor(), "c", "ground")
    source = SineWave(; amplitude=100, bias=50, frequency_Hz=100)
    ω = 2π * 100
    Rmin, C, Vs = 10.0, 10e-6, 1.0
    t_end = 20e-3
    resistance(t) = max(50 + 100 * sin(ω * t), Rmin)
    # 자름 경계: sin(ωt) = −0.4.
    φ = asin(0.4)
    breaks = Float64[0.0]
    for k in 0:2
        push!(breaks, (π + φ + 2π * k) / ω)
        push!(breaks, (2π - φ + 2π * k) / ω)
    end
    filter!(t -> t < t_end, breaks)
    function Φ(t)
        total = 0.0
        lo = 0.0
        for b in breaks[2:end]
            if b >= t
                break
            end
            total += integrate(s -> 1 / resistance(s), lo, b)
            lo = b
        end
        return total + integrate(s -> 1 / resistance(s), lo, t)
    end
    function exact(t)
        v = Vs * (1 - exp(-Φ(t) / C))
        return [(Vs - v) / resistance(t), v]
    end
    return n, source, t_end, exact
end

# C3 Memristor: 사인 전류원 10 mA, 1 Hz가 기본 Memristor (R_a 1, R_b 100, Q₀ 0.01, p 2)를 지난다. ξ₀ = 0.5.
# 기준해: 스칼라 식 dξ/dt = i(t)/Q₀ F_clip을 고정 걸음 RK4 (h = 1 µs)로 푼다. 출력: 소자 전압 v = i M(ξ).
function circuit(::Val{3})
    n = PhysicalNetwork()
    add_component!(n, "Is", ACCurrentSource(; amplitude_A=0.01, shift_deg=0, frequency_Hz=1), "a", "ground")
    mem = Memristor(; initial_fraction=0.5)
    add_component!(n, "M", mem, "a", "ground")
    add_component!(n, "V", VoltageSensor(), "a", "ground")
    t_end = 2.0
    current(t) = 0.01 * sin(2π * t)
    rhs(t, ξ) = current(t) / mem.transition_charge_C * memristor_window(mem, ξ, current(t))
    h = 1e-6
    steps_per_output = round(Int, (t_end / 100) / h)
    history = zeros(101)
    ξ = 0.5
    history[1] = ξ
    t = 0.0
    for k in 1:100
        for _ in 1:steps_per_output
            k1 = rhs(t, ξ)
            k2 = rhs(t + h / 2, ξ + h / 2 * k1)
            k3 = rhs(t + h / 2, ξ + h / 2 * k2)
            k4 = rhs(t + h, ξ + h * k3)
            ξ += h / 6 * (k1 + 2k2 + 2k3 + k4)
            t += h
        end
        history[k + 1] = ξ
    end
    function exact(t)
        k = round(Int, t / (t_end / 100)) + 1
        return [current(t) * memristance(mem, history[k])]
    end
    return n, nothing, t_end, exact
end

# C4 Mutual Inductor: 1 V - R1 10 Ω - I1 - (1+), 1− 접지. (2+) - I2 - R2 5 Ω - 접지, 2− 접지.
# L1 10 mH, L2 4 mH, k 0.9. 출력: i1, i2.
function circuit(::Val{4})
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(n, "R1", resistor(10), "s", "a")
    add_component!(n, "I1", CurrentSensor(), "a", "b")
    add_component!(n, "MI", MutualInductor(; L1_H=10e-3, L2_H=4e-3, coupling=0.9), "b", "ground", "c", "ground")
    add_component!(n, "I2", CurrentSensor(), "d", "c")
    add_component!(n, "R2", resistor(5), "d", "ground")
    L1, L2, k, R1, R2, Vs = 10e-3, 4e-3, 0.9, 10.0, 5.0, 1.0
    M = k * sqrt(L1 * L2)
    Lmat = [L1 M; M L2]
    A = -(Lmat \ Diagonal([R1, R2]))
    x_ss = [Vs / R1, 0.0]
    t_end = 5e-3
    # I2는 d에서 c로 흐르는 전류 = 2+로 들어가는 i2.
    exact(t) = x_ss + exp(A * t) * (-x_ss)
    return n, nothing, t_end, exact
end

# C5 Thermal Resistor: 1 V 직류 전압이 R₀ 10 Ω, α 4e-3 1/K, T₀ 298.15 K, mc = 10 s × 1e-3 W/K에 걸린다.
# H는 단열 (Perfect Insulator). T(0) = 300 K. u = 1 + α(T − T₀)에서 u² = u₀² + 2αV²t/(R₀ mc).
# 출력: 전류 [A], 온도 [K].
function circuit(::Val{5})
    n = PhysicalNetwork()
    add_component!(n, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(n, "I", CurrentSensor(), "s", "a")
    tr = ThermalResistor(; nominal_resistance_Ohm=10, temperature_coefficient_1_K=4e-3)
    add_component!(n, "RT", tr, "a", "ground", "h")
    add_component!(n, "INS", PerfectInsulator(), "h")
    add_component!(n, "T", TemperatureSensor(), "h", "ground")
    R0, α, T0, mc, V = 10.0, 4e-3, 298.15, 0.01, 1.0
    u0 = 1 + α * (300 - T0)
    t_end = 10.0
    function exact(t)
        u = sqrt(u0^2 + 2α * V^2 * t / (R0 * mc))
        return [V / (R0 * u), T0 + (u - 1) / α]
    end
    return n, nothing, t_end, exact
end

const CIRCUIT_COUNT = 5

function run_circuit(k, method; solver=:auto, n_steps=100)
    network, source, t_end, exact = circuit(Val(k))
    system = BlockSystem()
    add_block!(system, "circuit", NetworkBlock(network; linear_solver=solver))
    if source !== nothing
        add_block!(system, "u", source)
        connect!(system, ("u", 1), ("circuit", 1))
    end
    result = simulate(system, method; t_end, n_steps)
    values = result.outputs["circuit"]
    reference = reduce(hcat, map(exact, result.t))
    return result, values, reference
end

function relative_error(values, reference)
    worst = 0.0
    for row in axes(reference, 1)
        scale = max(maximum(abs, reference[row, :]), 1e-300)
        worst = max(worst, maximum(abs, values[row, :] - reference[row, :]) / scale)
    end
    return worst
end

if abspath(PROGRAM_FILE) == @__FILE__
    for k in 1:CIRCUIT_COUNT
        for (name, method_type) in (("bdf", BDF), ("ndf", NDF), ("dopri5", DormandPrince))
            for solver in (:dense, :sparse)
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                try
                    result, values, reference = run_circuit(k, method; solver)
                    println("C$k $name $solver: ", round(relative_error(values, reference); sigdigits=3))
                catch err
                    println("C$k $name $solver: ERROR ", sprint(showerror, err)[1:min(end, 300)])
                end
            end
        end
    end
end
