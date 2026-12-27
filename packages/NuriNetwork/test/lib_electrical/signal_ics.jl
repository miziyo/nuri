# 작업 305d: OTA, Voltage-Controlled Oscillator, Controlled PWM Voltage의 식, 구조, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "signal_ics_fixtures.jl"))

@testset "305d Electrical OTA·VCO·Controlled PWM Voltage" begin
    @testset "1. 식" begin
        vco = VoltageControlledOscillator(; frequency_gain_Hz_V=400)
        @test vco_frequency_deviation_Hz(vco, 0.9) ≈ 160
        @test vco_frequency_deviation_Hz(vco, 3.0) ≈ 200
        table = VoltageControlledOscillator(; frequency_dependence=:tabulated)
        @test vco_frequency_deviation_Hz(table, 0.3) ≈ (-329 - 51) / 2
        @test vco_frequency_deviation_Hz(table, -1) ≈ -1000
        pwm = ControlledPWMVoltage()
        @test pwm_duty_cycle(pwm, 2.0) == (0.4, 0.2)
        signal = ControlledPWMVoltage(; input=:signal, input_zero_duty=0.2, input_full_duty=0.6)
        @test pwm_duty_cycle(signal, 0.5)[1] ≈ 0.75
    end

    @testset "2. 구조와 검사" begin
        @test component_states(OTA()) == 0
        @test component_states(OTA(; dynamics=:finite_bandwidth, initial_current_A=1e-6)) == 1
        @test initial_states(OTA(; dynamics=:finite_bandwidth, initial_current_A=1e-6)) == [1e-6]
        tracking = VoltageControlledOscillator(; dynamics=:tracking, initial_frequency_Hz=900)
        @test initial_states(tracking) == [0.0, -100.0]
        @test VoltageControlledOscillator(; input_resistance_Ohm=1e6).input_conductance_S == 1e-6
        @test port_domains(ControlledPWMVoltage(; input=:signal)) == (Electrical, Electrical)
        @test component_inputs(ControlledPWMVoltage(; input=:signal)) == 1
        @test component_guards(ControlledPWMVoltage(; simulation_mode=:averaged)) == 0
        @test_throws ArgumentError OTA(; dynamics=:lag)
        @test_throws ArgumentError VoltageControlledOscillator(; frequency_dependence=:tabulated,
            input_V_table=[0, 1, 0.5], frequency_deviation_Hz_table=[0, 1, 2])
        @test_throws ArgumentError ControlledPWMVoltage(; input_zero_duty_V=1, input_full_duty_V=1)
    end

    @testset "3. 케이스 파일 등록" begin
        ota = Dict{String, Any}("name" => "o", "type" => "ota", "nodes" => ["p", "n", "c", "out"],
            "dynamics" => "finite_bandwidth", "gm" => 1e-3)
        @test NuriNetwork.network_component_from_params(ota).finite_bandwidth
        vco = Dict{String, Any}("name" => "v", "type" => "voltage_controlled_oscillator",
            "nodes" => ["i", "ground", "o", "ground"], "frequency_dependence" => "tabulated",
            "v_table" => [0, 1], "f_table" => [-10, 10])
        @test NuriNetwork.network_component_from_params(vco).input_V_table == [0.0, 1.0]
        pwm = Dict{String, Any}("name" => "p", "type" => "controlled_pwm_voltage", "nodes" => ["o", "ground"],
            "input" => "signal", "simulation_mode" => "averaged", "frequency" => 2e3)
        @test NuriNetwork.network_component_from_params(pwm).averaged
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalSignalICsFixtures.SIGNAL_IC_CASE_NAMES
            case = ElectricalSignalICsFixtures.SIGNAL_IC_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSignalICsFixtures.signal_ic_reference_outputs(name, times_s)
            if name == "P1" || name == "P3"
                # 펄스가 여러 번 켜지고 꺼지는지 확인한다.
                @test count(diff(reference[1, :] .> 2.5) .!= 0) >= 4
            end
            system = ElectricalSignalICsFixtures.signal_ic_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10,
                absolute_tolerance=case.absolute_tolerance); t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalSignalICsFixtures.signal_ic_relative_error(outputs, reference) <= 1e-8
        end
    end
end

# 정수 표본 번호로 [주기 시작, 펄스 끝) 안에 있는지를 센다. 감시 함수의 실수 계산을 재사용하지 않는다.
using NuriODE: BDF, NDF

function build_pwm_boundary_test(period_s, delay_s, fraction; linear_solver=:auto, simulation_mode=:pwm)
    network = PhysicalNetwork()
    source = ControlledPWMVoltage(; input=:signal, frequency_Hz=1 / period_s, delay_s, simulation_mode)
    add_component!(network, "pwm", source, "out", "ground")
    add_component!(network, "load", Resistor(; resistance_Ohm=1e3), "out", "ground")
    add_component!(network, "voltage", VoltageSensor(), "out", "ground")
    system = BlockSystem()
    add_block!(system, "input", Constant(fraction))
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    connect!(system, ("input", 1), ("net", 1))
    return system
end

function check_pwm_boundary_test(period_s, delay_s, fraction, divisor)
    system = build_pwm_boundary_test(period_s, delay_s, fraction)
    shift = round(Int, delay_s * 100 / period_s)
    high = round(Int, 100 * fraction)
    expected = zeros(401)
    for i in 0:400
        if i >= shift && mod(i - shift, 100) < high
            expected[i + 1] = 5.0
        end
    end
    for method_type in (DormandPrince, BDF, NDF)
        method = method_type(; maximum_step_s=period_s / divisor)
        result = simulate(system, method; t_end=4 * period_s, n_steps=400)
        @test maximum(abs, result.outputs["net"][1, :] .- expected) <= 1e-8
    end
end

@testset "PWM 전압을 주기 경계에서 기록" begin
    first_cases = ((20.0, 10.0), (0.1, 0.05), (1.0, 0.0), (0.001, 0.0005))
    for (period_s, delay_s) in first_cases
        for fraction in (0.0, 0.25, 0.5, 1.0)
            check_pwm_boundary_test(period_s, delay_s, fraction, 11.0)
        end
    end
    more_cases = ((0.0001, 0.000001), (0.0005, 0.0002), (1 / 7, 0.0), (0.013, 0.00169),
        (0.3, 0.375), (0.01, 0.002), (0.000004, 0.00001), (0.25, 0.3125))
    for (period_s, delay_s) in more_cases
        for fraction in (0.01, 0.3, 0.37, 0.57, 0.98)
            check_pwm_boundary_test(period_s, delay_s, fraction, 7.3)
        end
    end
    # 훨씬 늦은 전환이나 표본과 비슷한 폭의 펄스는 같은 시각으로 묶지 않는다.
    system = build_pwm_boundary_test(1.0, 0.0, 0.5)
    block = system.blocks[2]
    work = NuriSystem.simulation_internal_state(block)
    @test NuriSystem.record_rounded_event(block, work, Float64[], [0.5], 1.0, eps(1.0), 2)
    @test !NuriSystem.record_rounded_event(block, work, Float64[], [0.5], 1.0, 1e-8, 2)
    @test !NuriSystem.record_rounded_event(block, work, Float64[], [eps(1.0)], 1.0, eps(1.0), 2)
    @test !NuriSystem.record_rounded_event(block, work, Float64[], [prevfloat(1.0)], 1.0, eps(1.0), 1)
    @test !NuriSystem.record_rounded_event(block, work, Float64[], [0.0], 1.0, eps(1.0), 2)
end

# 한 주기마다 시작과 끝이 한 번씩 있다. 고정 듀티를 적분하면 면적은 5 V × 켜진 시간이다.
function check_pwm_area(period_s, periods, shift, high, maximum_ratio; linear_solver=:auto)
    delay_s = shift / 20 * period_s
    fraction = high / 20
    n_steps = 20 * periods
    on_samples = [i >= shift && mod(i - shift, 20) < high for i in 0:n_steps]
    expected = 5.0 .* on_samples
    integral_Vs = 5.0 * count(on_samples[1:end-1]) * (period_s / 20)
    for method_type in (DormandPrince, BDF, NDF)
        system = build_pwm_boundary_test(period_s, delay_s, fraction; linear_solver)
        add_block!(system, "area", Integrator(0.0))
        connect!(system, ("net", 1), ("area", 1))
        method = method_type(; maximum_step_s=maximum_ratio * period_s)
        result = simulate(system, method; t_end=period_s * periods, n_steps)
        @test maximum(abs, result.outputs["net"][1, :] .- expected) <= 1e-8
        @test last(result.outputs["area"][1, :]) ≈ integral_Vs rtol=1e-10
        # 같은 입력을 다른 기록 간격으로 풀어도 누적한 면적은 같다.
        sparse_output = simulate(system, method; t_end=period_s * periods, n_steps=periods)
        @test last(sparse_output.outputs["area"][1, :]) ≈ integral_Vs rtol=1e-10
    end
end

@testset "긴 PWM 전압열의 적분과 블록의 최대 걸음" begin
    check_pwm_area(1e-7, 127, 0, 2, Inf)
    check_pwm_area(0.0001, 65, 175, 11, 10.0)
    check_pwm_area(0.1, 65, 0, 2, Inf)
    check_pwm_area(1 / 737, 56, 7, 19, Inf; linear_solver=:sparse)
    check_pwm_area(0.013, 131, 20, 1, 0.17)

    system = build_pwm_boundary_test(1.0, 0.0, 0.5)
    @test NuriSystem.block_maximum_step_s(system.blocks[2]) == 0.5
    @test NuriSystem.event_simulation_method(system, BDF(), 100.0).maximum_step_s == 0.5
    small = BDF(; maximum_step_s=0.002)
    @test NuriSystem.event_simulation_method(system, small, 100.0).maximum_step_s == 0.002
    fixed = NuriSystem.RK4()
    @test NuriSystem.event_simulation_method(system, fixed, 100.0) === fixed
    averaged = build_pwm_boundary_test(1.0, 0.0, 0.5; simulation_mode=:averaged)
    @test isinf(NuriSystem.block_maximum_step_s(averaged.blocks[2]))

    component = ControlledPWMVoltage(; input=:signal, frequency_Hz=1)
    @test NuriNetwork.boundary_pwm_mode(component, 0.5, prevfloat(1.0), 0) == 1
    @test NuriNetwork.boundary_pwm_mode(component, 0.5, prevfloat(0.5), 1) == 0
    @test NuriNetwork.boundary_pwm_mode(component, 0.5, 0.49, 1) == 1
    @test NuriNetwork.boundary_pwm_mode(component, eps(1.0), 1.0, 0) == 0
    @test NuriNetwork.boundary_pwm_mode(component, prevfloat(1.0), 1.0, 1) == 1
end
