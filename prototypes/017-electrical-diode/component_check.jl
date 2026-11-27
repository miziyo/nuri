# 시제품 017b: 기초 전기 부품마다 작은 회로를 만들어 해석해와 비교한다 (E1~E7).
#   E1 직류 전압원 + 저항 + 커패시터(r, g 있음)      E2 직류 전압원 + 저항 + 인덕터(r, g 있음)
#   E3 교류 전압원(위상 30°) + 직렬 RLC               E4 직류 전류원 + R‖C
#   E5 교류 전류원(위상 −45°) + R‖C                   E6 램프 신호 → 제어 전압원 + RC
#   E7 램프 신호 → 제어 전류원 + R‖C
# 모든 회로에 전류 센서와 전압 센서, 접지(절점 0)가 있다. 출력: 1 = 전류 센서 [A], 2 = 전압 센서 [V].
# 해석해 CSV를 results/component_E*.csv에 쓴다 (Simscape 비교용, 기록 101개).
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/component_check.jl

using Printf
using LinearAlgebra
import NuriSystem
using NuriSystem: BlockSystem, add_block!, connect!, simulate, Constant, Integrator
using NuriODE: DormandPrince, BDF, NDF
include(joinpath(@__DIR__, "network_block.jl"))
include(joinpath(@__DIR__, "network_components_017b.jl"))

nodes(network, n) = [add_node!(network, Electrical, "n$k") for k in 1:n]

# 선형계 x' = A x + b amp sin(ω t + φ)의 해. 특수해는 페이저 (jωI − A)⁻¹ b amp e^{j(ωt+φ)}의 허수부.
function sinusoidal_linear_solution(A, b, amplitude, omega, phase, x0, t)
    phasor = (im * omega * I - A) \ (b * amplitude)
    particular(time) = imag.(phasor * exp(im * (omega * time + phase)))
    return exp(A * t) * (x0 - particular(0.0)) + particular(t)
end

# 각 경우: (이름, 끝 시각, 네트워크 시스템을 만드는 함수, 해석해 출력 함수 t -> [전류, 전압])
cases = []

# E1: 2.5 V - 1 kΩ - 전류 센서 - 커패시터(2.2 µF, r 47 Ω, g 1e-4 S, v_c(0) 0.3 V). 전압 센서는 커패시터 단자.
let V0 = 2.5, R = 1e3, c = 2.2e-6, r = 47.0, g = 1e-4, vc0 = 0.3
    function build()
        network = Network(); n = nodes(network, 3)
        add_component!(network, "V", DCVoltageSource(V0), n[1], 0)
        add_component!(network, "R", Resistor(R), n[1], n[2])
        add_component!(network, "A", CurrentSensor(), n[2], n[3])
        add_component!(network, "C", SeriesCapacitor(c, r, g, vc0), n[3], 0)
        add_component!(network, "Vm", VoltageSensor(), n[3], 0)
        finalize!(network)
        system = BlockSystem(); add_block!(system, "net", NetworkBlock(network)); return system
    end
    a = (1 / (R + r) + g) / c
    b = V0 / ((R + r) * c)
    function exact(t)
        vc = b / a + (vc0 - b / a) * exp(-a * t)
        current = (V0 - vc) / (R + r)
        return [current, vc + r * current]
    end
    push!(cases, ("E1", 10e-3, build, exact))
end

# E2: 1.5 V - 10 Ω - 전류 센서 - 인덕터(4.7 mH, r 3.3 Ω, g 1e-3 S, i_L(0) 0.02 A). 전압 센서는 인덕터 단자.
let V0 = 1.5, R = 10.0, l = 4.7e-3, r = 3.3, g = 1e-3, iL0 = 0.02
    function build()
        network = Network(); n = nodes(network, 3)
        add_component!(network, "V", DCVoltageSource(V0), n[1], 0)
        add_component!(network, "R", Resistor(R), n[1], n[2])
        add_component!(network, "A", CurrentSensor(), n[2], n[3])
        add_component!(network, "L", SeriesInductor(l, r, g, iL0), n[3], 0)
        add_component!(network, "Vm", VoltageSensor(), n[3], 0)
        finalize!(network)
        system = BlockSystem(); add_block!(system, "net", NetworkBlock(network)); return system
    end
    a = (R / (1 + R * g) + r) / l
    b = V0 / ((1 + R * g) * l)
    function exact(t)
        iL = b / a + (iL0 - b / a) * exp(-a * t)
        v = (V0 - R * iL) / (1 + R * g)
        return [(V0 - v) / R, v]
    end
    push!(cases, ("E2", 5e-3, build, exact))
end

# E3: 교류 3 V, 30°, 1 kHz - 50 Ω - 10 mH - 전류 센서 - 1 µF. 전압 센서는 커패시터.
let amp = 3.0, shift = 30.0, f = 1e3, R = 50.0, l = 10e-3, c = 1e-6
    function build()
        network = Network(); n = nodes(network, 4)
        add_component!(network, "V", ACVoltageSource(amp, shift, f), n[1], 0)
        add_component!(network, "R", Resistor(R), n[1], n[2])
        add_component!(network, "L", SeriesInductor(l, 0.0, 0.0, 0.0), n[2], n[3])
        add_component!(network, "A", CurrentSensor(), n[3], n[4])
        add_component!(network, "C", SeriesCapacitor(c, 0.0, 0.0, 0.0), n[4], 0)
        add_component!(network, "Vm", VoltageSensor(), n[4], 0)
        finalize!(network)
        system = BlockSystem(); add_block!(system, "net", NetworkBlock(network)); return system
    end
    # x = [i_L, v_C]: l i' = v_s − R i − v_C, c v_C' = i
    A = [-R/l -1/l; 1/c 0.0]
    b = [1 / l, 0.0]
    exact(t) = sinusoidal_linear_solution(A, b, amp, 2pi * f, deg2rad(shift), [0.0, 0.0], t)
    push!(cases, ("E3", 5e-3, build, exact))
end

# E4: 직류 전류원 3 mA (+ 포트가 절점 1) - 절점 1에 1 µF, 전류 센서 - 500 Ω. 전압 센서는 절점 1.
let i0 = 3e-3, R = 500.0, c = 2e-6
    function build()
        network = Network(); n = nodes(network, 2)
        add_component!(network, "I", DCCurrentSource(i0), n[1], 0)
        add_component!(network, "C", SeriesCapacitor(c, 0.0, 0.0, 0.0), n[1], 0)
        add_component!(network, "A", CurrentSensor(), n[1], n[2])
        add_component!(network, "R", Resistor(R), n[2], 0)
        add_component!(network, "Vm", VoltageSensor(), n[1], 0)
        finalize!(network)
        system = BlockSystem(); add_block!(system, "net", NetworkBlock(network)); return system
    end
    tau = R * c
    function exact(t)
        v = i0 * R * (1 - exp(-t / tau))
        return [v / R, v]
    end
    push!(cases, ("E4", 5e-3, build, exact))
end

# E5: 교류 전류원 2 mA, −45°, 500 Hz - R 1 kΩ (전류 센서 직렬) ‖ C 1 µF.
let amp = 2e-3, shift = -45.0, f = 500.0, R = 1e3, c = 1e-6
    function build()
        network = Network(); n = nodes(network, 2)
        add_component!(network, "I", ACCurrentSource(amp, shift, f), n[1], 0)
        add_component!(network, "C", SeriesCapacitor(c, 0.0, 0.0, 0.0), n[1], 0)
        add_component!(network, "A", CurrentSensor(), n[1], n[2])
        add_component!(network, "R", Resistor(R), n[2], 0)
        add_component!(network, "Vm", VoltageSensor(), n[1], 0)
        finalize!(network)
        system = BlockSystem(); add_block!(system, "net", NetworkBlock(network)); return system
    end
    A = fill(-1 / (R * c), 1, 1)
    b = [1 / c]
    function exact(t)
        v = sinusoidal_linear_solution(A, b, amp, 2pi * f, deg2rad(shift), [0.0], t)[1]
        return [v / R, v]
    end
    push!(cases, ("E5", 10e-3, build, exact))
end

# E6: 램프 1000 t V (Constant → Integrator) → 제어 전압원 - 1 kΩ - 전류 센서 - 1 µF.
let k = 1000.0, R = 1e3, c = 1e-6
    function build()
        network = Network(); n = nodes(network, 3)
        add_component!(network, "V", ControlledVoltageSource(), n[1], 0)
        add_component!(network, "R", Resistor(R), n[1], n[2])
        add_component!(network, "A", CurrentSensor(), n[2], n[3])
        add_component!(network, "C", SeriesCapacitor(c, 0.0, 0.0, 0.0), n[3], 0)
        add_component!(network, "Vm", VoltageSensor(), n[3], 0)
        finalize!(network)
        system = BlockSystem()
        add_block!(system, "slope", Constant(k))
        add_block!(system, "ramp", Integrator(0.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("slope", 1), ("ramp", 1))
        connect!(system, ("ramp", 1), ("net", 1))
        return system
    end
    tau = R * c
    exact(t) = [k * c * (1 - exp(-t / tau)), k * (t - tau + tau * exp(-t / tau))]
    push!(cases, ("E6", 5e-3, build, exact))
end

# E7: 램프 2 t A → 제어 전류원 (+ 포트가 절점 1) - 절점 1에 2 µF, 전류 센서 - 500 Ω.
let k = 2.0, R = 500.0, c = 2e-6
    function build()
        network = Network(); n = nodes(network, 2)
        add_component!(network, "I", ControlledCurrentSource(), n[1], 0)
        add_component!(network, "C", SeriesCapacitor(c, 0.0, 0.0, 0.0), n[1], 0)
        add_component!(network, "A", CurrentSensor(), n[1], n[2])
        add_component!(network, "R", Resistor(R), n[2], 0)
        add_component!(network, "Vm", VoltageSensor(), n[1], 0)
        finalize!(network)
        system = BlockSystem()
        add_block!(system, "slope", Constant(k))
        add_block!(system, "ramp", Integrator(0.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("slope", 1), ("ramp", 1))
        connect!(system, ("ramp", 1), ("net", 1))
        return system
    end
    tau = R * c
    function exact(t)
        v = k * R * (t - tau + tau * exp(-t / tau))
        return [v / R, v]
    end
    push!(cases, ("E7", 5e-3, build, exact))
end

methods = [("DOPRI5", tol -> DormandPrince(; relative_tolerance=tol, absolute_tolerance=tol * 1e-3)),
           ("BDF", tol -> BDF(; relative_tolerance=tol, absolute_tolerance=tol * 1e-3)),
           ("NDF", tol -> NDF(; relative_tolerance=tol, absolute_tolerance=tol * 1e-3))]

results_folder = joinpath(@__DIR__, "results")
for (name, t_end, build, exact) in cases
    times = collect(range(0.0, t_end; length=101))
    reference = reduce(hcat, [exact(t) for t in times])
    open(joinpath(results_folder, "component_$(name).csv"), "w") do io
        println(io, "t_s,current_A,voltage_V")
        for (k, t) in enumerate(times)
            @printf(io, "%.17e,%.17e,%.17e\n", t, reference[1, k], reference[2, k])
        end
    end
    print(rpad(name, 4))
    for tolerance in [1e-6, 1e-10]
        for (method_name, make) in methods
            prepare_start_probe!(t_end)
            result = simulate(build(), make(tolerance); t_end, n_steps=100)
            y = result.outputs["net"]
            worst = maximum(maximum(abs.(y[row, :] .- reference[row, :])) / maximum(abs.(reference[row, :])) for row in 1:2)
            @printf("  %s %.0e %.1e", method_name, tolerance, worst)
        end
    end
    println()
end
