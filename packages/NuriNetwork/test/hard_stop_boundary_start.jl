# 작업 137: 행정 끝 (경계 위)에서 쉬다가 떠나는 Hard Stop. 감시 함수가 정확히 0에서 커져도 접촉에서 벗어나야 한다.

# 1 kg 물체가 한쪽 경계에서 쉰다. start_s 뒤에 1 N이 반대쪽으로 밀면 자유 구간에서 거리 (t − start_s)²/2를 간다.
function boundary_start_result(model, method, lower_m, side, start_s; n_steps=200)
    start_m = side > 0 ? lower_m : lower_m + 0.1
    network = PhysicalNetwork()
    add_component!(network, "mass", Mass(; mass_kg=1), "a")
    add_component!(network, "force", ControlledForceSource(), "a", "ground")
    add_component!(network, "stop", TranslationalHardStop(; model, lower_bound_m=lower_m, upper_bound_m=lower_m + 0.1,
        initial_position_m=start_m), "a", "ground")
    add_component!(network, "motion", TranslationalMotionSensor(; initial_position_m=start_m), "a", "ground")
    system = circuit_system(network)
    add_block!(system, "force", Step(start_s, 0.0, Float64(side); zero_crossing=true))
    connect!(system, ("force", 1), ("circuit", 1))
    result = simulate(system, method; t_end=start_s + 2, n_steps)
    return result.t, side .* (result.outputs["circuit"][2, :] .- start_m)
end

@testset "137. 행정 끝에서 시작하는 Hard Stop" begin
    @testset "$model, 아래 경계 $lower_m, 방향 $side, 힘 시각 $start_s" for model in (:smooth, :full_undamped, :full_damped),
            (lower_m, side) in ((0.0, 1), (-0.1, 1), (0.05, -1)), start_s in (0.0, 0.1)
        for (name, method_type) in ELECTRICAL_METHODS
            method = method_type(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
            times, travel = boundary_start_result(model, method, lower_m, side, start_s)
            arrival_s = start_s + sqrt(0.2)
            flying = findall(t -> start_s <= t <= arrival_s, times)
            @test maximum(abs, travel[flying] - (times[flying] .- start_s) .^ 2 ./ 2) <= 2e-6
            # 반대쪽 끝에서 멈춘다. 속도 0.45 m/s, 강성 1e6 N/m에서 파고드는 깊이는 0.45 mm보다 얕다.
            @test 0.1 <= maximum(travel) <= 0.1005
            @test minimum(travel) >= -1e-9
        end
    end

    @testset "고정 간격 $model, 힘 시각 $start_s" for model in (:smooth, :full_undamped, :full_damped), start_s in (0.0, 0.1)
        _, travel = boundary_start_result(model, RK4(), 0.05, -1, start_s; n_steps=round(Int, (start_s + 2) / 1e-4))
        @test 0.1 <= maximum(travel) <= 0.1005
        @test minimum(travel) >= -1e-9
    end

    @testset "경계에서 계속 쉬면 사건이 없다" begin
        network = PhysicalNetwork()
        add_component!(network, "mass", Mass(; mass_kg=1), "a")
        add_component!(network, "stop", TranslationalHardStop(; lower_bound_m=-0.1, upper_bound_m=0.1,
            initial_position_m=-0.1), "a", "ground")
        result = simulate(circuit_system(network), ELECTRICAL_METHODS[2][2](; relative_tolerance=1e-8, absolute_tolerance=1e-10); t_end=1, n_steps=10)
        @test isempty(result.events)
    end
end

# 물체 F가 벽 B에 간격 0으로 닿아 쉰다. 0.1 s 뒤 1 N이 떼어 놓고, 힘이 뒤집히면 돌아와 부딪힌다.
@testset "137. 간격 0에서 시작하는 한쪽 정지면 $model" for model in (:smooth, :full_undamped, :full_damped)
    for (name, method_type) in ELECTRICAL_METHODS
        network = PhysicalNetwork()
        add_component!(network, "mass", MassPB(; mass_kg=1), "a")
        add_component!(network, "force", ForceActuatorPB(), "ground", "a")
        add_component!(network, "stop", TranslationalHardStopPB(; model), "ground", "a")
        add_component!(network, "motion", TranslationalMotionSensorPB(), "ground", "a")
        system = circuit_system(network)
        add_block!(system, "push", Step(0.1, 0.0, 1.0; zero_crossing=true))
        add_block!(system, "pull", Step(0.5, 0.0, -3.0; zero_crossing=true))
        add_block!(system, "force", Sum([1, 1]))
        connect!(system, ("push", 1), ("force", 1))
        connect!(system, ("pull", 1), ("force", 2))
        connect!(system, ("force", 1), ("circuit", 1))
        result = simulate(system, method_type(; relative_tolerance=1e-8, absolute_tolerance=1e-10); t_end=1.5, n_steps=150)
        gap_m = result.outputs["circuit"][2, :]
        flying = findall(t -> 0.1 <= t <= 0.5, result.t)
        @test maximum(abs, gap_m[flying] - (result.t[flying] .- 0.1) .^ 2 ./ 2) <= 2e-6
        @test minimum(gap_m) >= -2e-3
    end
end

# 부피 유량이 0.1 s부터 천천히 늘면 피스톤이 위치 0에서 떠나 행정 끝 0.1까지 간다.
@testset "137. 위치 0에서 시작하는 작동기 (IL) $model" for model in (:smooth, :full_undamped, :full_damped)
    network = PhysicalNetwork()
    add_component!(network, "atmosphere", ReservoirIL(), "n0")
    add_component!(network, "source", FlowRateSourceIL(), "n0", "a")
    add_component!(network, "actuator", SingleActingActuatorIL(; piston_area_m2=1e-3, stroke_m=0.1, hard_stop_model=model,
        stiffness_N_m=1e7, damping_N_s_m=1e3), "a", "r", "ground")
    add_component!(network, "leakage", LaminarLeakageIL(; diameter_m=2e-3, length_m=0.1), "a", "n0")
    add_component!(network, "mass", Mass(; mass_kg=5), "r")
    add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=200), "r", "ground")
    add_component!(network, "motion", TranslationalMotionSensor(), "r", "ground")
    system = circuit_system(network)
    add_block!(system, "flow", Ramp(; slope=0.1, start_time_s=0.1))
    connect!(system, ("flow", 1), ("circuit", 1))
    result = simulate(system, last(ELECTRICAL_METHODS)[2](; relative_tolerance=1e-7, absolute_tolerance=1e-10); t_end=2.5, n_steps=100)
    @test 0.1 <= result.outputs["circuit"][2, end] <= 0.1002
end
