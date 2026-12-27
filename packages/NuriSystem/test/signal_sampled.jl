# 일정한 간격으로 읽는 이산 상태 공간 블록과 되돌림이 있는 계전기를 점화식, 해석해와 케이스 설정으로 검증한다.

using NuriODE: BDF, DormandPrince

@testset "이산 상태 공간과 계전기" begin
    no_state(D) = (zeros(0, 0), zeros(0, size(D, 2)), zeros(size(D, 1), 0), D)

    @testset "1. 매개변수 검사" begin
        one1 = ones(1, 1)
        @test_throws ArgumentError DiscreteStateSpace(no_state(one1)...; sample_time_s=0.0)
        @test_throws ArgumentError DiscreteStateSpace(ones(2, 2), one1, one1, one1; sample_time_s=0.1)
        @test_throws ArgumentError DiscreteStateSpace(no_state(fill(NaN, 1, 1))...; sample_time_s=0.1)
        @test_throws ArgumentError HysteresisRelay(; on_threshold=0.0, off_threshold=0.0)
    end

    @testset "2. 표본 유지와 한 표본 늦추기 ($(nameof(typeof(method))))" for method in (BDF(), DormandPrince())
        # 늦추는 블록을 먼저 더해도 같은 시각에 앞 블록이 새로 읽은 값을 받아야 한다.
        system = BlockSystem()
        add_block!(system, "delay", DiscreteStateSpace(zeros(1, 1), ones(1, 1), ones(1, 1), zeros(1, 1);
            sample_time_s=0.1, x0=[-1.0]))
        add_block!(system, "gain", Gain(2.0))
        add_block!(system, "hold", DiscreteStateSpace(no_state(ones(1, 1))...; sample_time_s=0.1))
        add_block!(system, "ramp", Ramp(; slope=1.0))
        connect!(system, ("ramp", 1), ("hold", 1))
        connect!(system, ("hold", 1), ("gain", 1))
        connect!(system, ("gain", 1), ("delay", 1))
        # 기록 시각은 표본 사이의 가운데 0.05, 0.15, …다.
        result = simulate(system, method; t_end=1.0, n_steps=20)
        middle = 2:2:20
        @test signal(result, "hold")[middle] ≈ 0.1 .* (0:9) atol=1e-12
        @test signal(result, "delay")[middle] ≈ [-1.0; 0.2 .* (0:8)] atol=1e-12
    end

    @testset "3. 이산 전달 함수의 점화식" begin
        # y[k] = 0.5 y[k-1] + 0.25 u[k] + 0.25 u[k-1], u = t
        system = BlockSystem()
        add_block!(system, "ramp", Ramp(; slope=1.0))
        add_block!(system, "filter", DiscreteStateSpace([0.5;;], [1.0;;], [0.375;;], [0.25;;]; sample_time_s=0.1))
        connect!(system, ("ramp", 1), ("filter", 1))
        result = simulate(system, BDF(); t_end=2.0, n_steps=40)
        expected = zeros(20)
        for k in 1:19
            expected[k + 1] = 0.5 * expected[k] + 0.25 * 0.1k + 0.25 * 0.1 * (k - 1)
        end
        @test signal(result, "filter")[2:2:40] ≈ expected atol=1e-12
    end

    @testset "4. 표본 제어 고리의 해석해" begin
        # dx/dt = -u, u = x(tₖ)을 유지하면 x(tₖ₊₁) = (1 − Ts) x(tₖ)다.
        system = BlockSystem()
        add_block!(system, "x", Integrator(1.0))
        add_block!(system, "hold", DiscreteStateSpace(no_state(fill(-1.0, 1, 1))...; sample_time_s=0.2))
        connect!(system, ("x", 1), ("hold", 1))
        connect!(system, ("hold", 1), ("x", 1))
        result = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=2.0, n_steps=10)
        @test signal(result, "x") ≈ 0.8 .^ (0:10) rtol=1e-8
    end

    @testset "5. 계전기로 켜고 끄는 가열" begin
        # x가 0.25보다 작아지면 켜지고 0.75보다 커지면 꺼진다. dx/dt = 2y − 1.
        system = BlockSystem()
        add_block!(system, "x", Integrator(0.5))
        add_block!(system, "opposite", Gain(-1.0))
        add_block!(system, "relay", HysteresisRelay(; on_threshold=-0.25, off_threshold=-0.75, on_value=1.0, off_value=-1.0))
        connect!(system, ("x", 1), ("opposite", 1))
        connect!(system, ("opposite", 1), ("relay", 1))
        connect!(system, ("relay", 1), ("x", 1))
        result = simulate(system, BDF(); t_end=2.0, n_steps=80)
        # 0.25초에 켜지고, 그 뒤 0.5초마다 바뀐다.
        @test event_times(result, "relay"; index=1) ≈ [0.25, 1.25] atol=1e-8
        @test event_times(result, "relay"; index=2) ≈ [0.75, 1.75] atol=1e-8
        triangle(t) = t < 0.25 ? 0.5 - t : 0.75 - abs(mod(t - 0.25, 1.0) - 0.5)
        @test signal(result, "x") ≈ triangle.(result.t) atol=1e-8
    end

    @testset "6. 뛰는 입력과 처음 상태" begin
        for (initially_on, expected) in ((true, 3.0), (false, 2.0))
            system = BlockSystem()
            add_block!(system, "input", Step(1.0, 0.0, 5.0; zero_crossing=true))
            add_block!(system, "relay", HysteresisRelay(; on_threshold=1.0, off_threshold=-1.0, on_value=3.0, off_value=2.0, initially_on))
            connect!(system, ("input", 1), ("relay", 1))
            output = signal(simulate(system, BDF(); t_end=2.0, n_steps=4), "relay")
            @test output[1] == expected
            @test output[end] == 3.0
        end
    end

    @testset "7. 시작 시각의 표본을 받는 계전기" begin
        # 표본을 읽기 전의 출력 0이 계전기를 켠 채로 두면 안 된다.
        system = BlockSystem()
        add_block!(system, "relay", HysteresisRelay(; on_threshold=-1.0, off_threshold=-3.0))
        add_block!(system, "hold", DiscreteStateSpace(no_state(ones(1, 1))...; sample_time_s=0.5))
        add_block!(system, "input", Ramp(; slope=1.0, initial_output=-2.0))
        connect!(system, ("input", 1), ("hold", 1))
        connect!(system, ("hold", 1), ("relay", 1))
        output = signal(simulate(system, BDF(); t_end=2.0, n_steps=8), "relay")
        @test output[[1, 2, 4]] == [0.0, 0.0, 0.0]
        @test output[end] == 1.0
    end

    @testset "8. 케이스 설정" begin
        hold = NuriSystem.discrete_state_space_from_params(Dict("D" => [[2.0]], "sample_time" => 0.5))
        @test (hold.D, hold.sample_time_s, length(hold.x0)) == ([2.0;;], 0.5, 0)
        delay = NuriSystem.discrete_state_space_from_params(Dict("A" => [[0.0]], "B" => [[1.0]], "C" => [[1.0]],
            "D" => [[0.0]], "x0" => [4.0], "sample_time" => 0.5))
        @test (delay.A, delay.x0) == ([0.0;;], [4.0])
    end

    @testset "9. 표본 시각에 현재 입력을 기록하는 선택" begin
        mapping = Dict{String, Any}("D" => [[2.0]], "sample_time" => 0.1, "record_current_sample" => true)
        sample = NuriSystem.discrete_state_space_from_params(mapping)
        @test sample.record_current_sample
        @test !DiscreteStateSpace(no_state([2.0;;])...; sample_time_s=0.1).record_current_sample
        @test_throws ArgumentError DiscreteStateSpace([0.0;;], [1.0;;], [1.0;;], [0.0;;];
            sample_time_s=0.1, record_current_sample=true)
        @test_throws ArgumentError DiscreteStateSpace(no_state([2.0;;])...;
            sample_time_s=0.1, record_current_sample=1)
        for method in (DormandPrince(), BDF())
            system = BlockSystem()
            add_block!(system, "source", Ramp(; slope=1.0))
            add_block!(system, "sample", sample)
            add_block!(system, "gain", Gain(3.0))
            connect!(system, ("source", 1), ("sample", 1))
            connect!(system, ("sample", 1), ("gain", 1))
            result = simulate(system, method; t_end=0.4, n_steps=8)
            expected = [0.0, 0.0, 0.2, 0.2, 0.4, 0.4, 0.6, 0.6, 0.8]
            @test signal(result, "sample") ≈ expected atol=1e-12
            @test signal(result, "gain") ≈ 3 .* expected atol=1e-12
            first_sample = first(event for event in result.events if event.block == "sample")
            @test first_sample.outputs["sample"] == [0.0]
        end
    end
end

using NuriODE: NDF

@testset "10. 한 표본 지연의 경계와 0으로 뛰는 부호" begin
    sign_block = Sign()
    sign_mode = NuriSystem.simulation_internal_state(sign_block)
    for previous in (-1.0, 1.0)
        sign_mode.region = Int(previous)
        NuriSystem.refresh_mode!(sign_mode, sign_block, Float64[], [0.0], 0.5)
        @test sign_mode.region == previous
        NuriSystem.jump_mode!(sign_mode, sign_block, Float64[], [0.0], 0.5)
        @test sign_mode.region == 0
        NuriSystem.jump_mode!(sign_mode, sign_block, Float64[], [-previous], 0.6)
        @test sign_mode.region == -previous
    end

    for method in (DormandPrince(), BDF(), NDF())
        for history in (false, true)
            # 두 표본마다 같은 부호가 되는 이산 피드백과, 입력이 0이 되는 계단을 함께 넣는다.
            system = BlockSystem()
            delay = DiscreteStateSpace([0.0;;], [1.0;;], [1.0;;], [0.0;;]; sample_time_s=0.025, x0=[-1.0])
            add_block!(system, "delay", delay)
            add_block!(system, "invert", Gain(-1.0))
            connect!(system, ("delay", 1), ("invert", 1))
            connect!(system, ("invert", 1), ("delay", 1))
            add_block!(system, "input", Step(1.0, -5.0, 0.0; zero_crossing=true))
            add_block!(system, "direction", Sign())
            connect!(system, ("input", 1), ("direction", 1))
            if history
                add_block!(system, "history", ConstantDelay(; delay_s=0.03))
                connect!(system, ("invert", 1), ("history", 1))
            end
            result = simulate(system, method; t_end=2.0, n_steps=400)
            expected = [iseven(div(i, 5)) ? -1.0 : 1.0 for i in 0:400]
            @test signal(result, "delay") == expected
            @test signal(result, "invert") == -expected
            @test signal(result, "direction") == [i < 200 ? -1.0 : 0.0 for i in 0:400]
            @test signal(result, "input") == [i < 200 ? -5.0 : 0.0 for i in 0:400]
            # 5 ms 간격의 출력 표가 사건 전 기록까지 덮지 않는다.
            first_tick = first(event for event in result.events if event.block == "delay")
            @test first_tick.time_s ≈ 0.025 atol=1e-14
            @test first_tick.outputs["delay"] == [-1.0]
            @test first_tick.outputs["invert"] == [1.0]
            @test first(event for event in result.events if event.block == "input").outputs["direction"] == [-1.0]
        end
    end
end
