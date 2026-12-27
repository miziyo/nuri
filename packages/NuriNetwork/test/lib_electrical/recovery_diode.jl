# 저장 전류의 완화, 역회복 데이터의 해, 꺼질 때의 단자 전류를 검증한다.
using NuriODE: BDF, NDF

function sample_recovery_diode(; options...)
    settings = (; currents_A=[1, 10], voltages_V=[0.64, 0.94], series_resistance_Ohm=0.02,
        junction_capacitance_F=8e-10, forward_A=5.0, peak_A=-3.0, slope_A_s=-6e7, recovery_s=1.15e-7)
    return RecoveryDiode(; settings..., options...)
end

function recovery_test_network(supply_V, negative_V, resistance_Ohm, capacitance_F, recovery_s; linear_solver=:auto)
    circuit = PhysicalNetwork()
    supply = PulseVoltageSource(; initial_V=0, pulsed_V=supply_V, delay_s=1e-7, rise_s=2.5e-7,
        fall_s=1e-7, width_s=8e-7, period_s=4e-6)
    negative = PulseVoltageSource(; initial_V=0, pulsed_V=negative_V, delay_s=1.15e-6, rise_s=1e-7,
        fall_s=1e-7, width_s=2e-6, period_s=5e-6)
    diode = RecoveryDiode(; currents_A=[1, 10], voltages_V=[0.64, 0.94], series_resistance_Ohm=0.02,
        junction_capacitance_F=capacitance_F, forward_A=5, peak_A=-3, slope_A_s=-60e6,
        recovery_s)
    add_component!(circuit, "pulse", supply, "s", "n")
    add_component!(circuit, "negative", negative, "n", "ground")
    add_component!(circuit, "R", Resistor(; resistance_Ohm), "s", "a")
    add_component!(circuit, "D", diode, "p", "ground")
    add_component!(circuit, "voltage", VoltageSensor(), "p", "ground")
    add_component!(circuit, "current", CurrentSensor(), "a", "p")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(circuit; linear_solver))
    return system
end

@testset "지수 다이오드의 저장 전하와 역회복" begin
    diode = sample_recovery_diode()
    @test_throws ArgumentError sample_recovery_diode(; slope_A_s=6e7)
    @test_throws ArgumentError sample_recovery_diode(; peak_A=3)
    @test_throws ArgumentError sample_recovery_diode(; recovery_s=5e-8)
    @test_throws ArgumentError sample_recovery_diode(; currents_A=[1, 3, 10])
    @test_throws ArgumentError sample_recovery_diode(; series_resistance_Ohm=0.1)
    @test_throws ArgumentError sample_recovery_diode(; junction_capacitance_F=0)
    @test_throws ArgumentError sample_recovery_diode(; initial_storage_A=Inf)

    lifetime = diode.lifetime_s
    transit = diode.transit_s
    @test 1 / diode.decay_s ≈ 1 / lifetime + 1 / transit
    @test 5e-8 + log(10) * diode.decay_s ≈ 1.15e-7
    # q_M(t) = τ(i_F + a t) + a τ² (exp(−t/τ) − 1)이고 가장 작은 전류에서 q_E는 0이다.
    sweep_s = (5.0 + 3.0) / 6e7
    stored_C = lifetime * (5.0 - 6e7 * sweep_s) - 6e7 * lifetime^2 * expm1(-sweep_s / lifetime)
    @test stored_C ≈ 3 * transit

    # v_j = 0에서 i₀ = 0, 저장 전류 1 A는 τ_rr에 따라 줄어든다.
    location = NuriNetwork.LocalView([1, 0], 2:2, 1:2, 1:0, 1:0, 1:0)
    state = [0.0, 1.0]
    rate = zeros(2)
    current_A = -lifetime / transit
    point = NuriNetwork.NetworkPoint([0.02 * current_A, current_A], state, Float64[], 0.0)
    NuriNetwork.state_derivatives!(rate, diode, location, point, 0)
    @test iszero(rate[1])
    @test rate[2] ≈ -1 / diode.decay_s

    # 동일 저항 회로의 두 미분방정식을 SciPy Radau로 따로 적분했다.
    # 상대 허용 오차 2e-9, 절대 [2e-11 V, 2e-10 A], 최대 걸음 0.5 ns.
    # 지수식의 강한 과도 구간과 영점 부근을 함께 비교하므로 전류 절대 1 μA로 검사한다.
    numbers = [600, 1400, 4600, 4800, 4900, 5000, 5100, 6000, 7900]
    values_A = [0.5243588466191, 3.627993967696, 3.620274164615, 0.1696508213909,
        -1.543247228446, -2.60441668691, -1.03366058108, -0.0003639514071606, -6.812963804556e-6]
    for (method, linear_solver) in ((BDF, :auto), (NDF, :sparse))
        system = recovery_test_network(8.0, -6.0, 2.0, 8e-10, 115e-9; linear_solver)
        solver = method(; relative_tolerance=2e-9, absolute_tolerance=1e-11, maximum_step_s=5e-10)
        result = simulate(system, solver; t_end=2e-6, n_steps=8000)
        @test maximum(abs, result.outputs["net"][2, numbers .+ 1] .- values_A) < 1e-6
        supply_V = 8 .* clamp.((result.t .- 1e-7) ./ 2.5e-7, 0, 1) .-
            14 .* clamp.((result.t .- 1.15e-6) ./ 1e-7, 0, 1)
        @test maximum(abs, result.outputs["net"][1, :] .+ 2 .* result.outputs["net"][2, :] .- supply_V) < 1e-8
    end
end
