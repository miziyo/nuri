# Dog Clutch (Two-mode)의 부품 계약, 매개변수 검사, 결합 규칙, 출력 X, 시험 모델 G1~G3, 상태 보존,
# 희소·조밀 일치와 CLI를 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "dog_clutch_fixtures.jl"))
using .DogClutchFixtures

# "두 관성 모델": 관성 H (h), 센서 H, 관성 R (j), 센서 R, Dog Clutch (h − j), R에 ControlledTorqueSource를
# 이 순서로 더한다 (시제품 build와 같다). 회로망 입력 순서는 Dog Clutch의 S, 토크다. 회로망 출력은
# [ω_H, θ_H, ω_R, θ_R, X]다. 토크는 `torque = (시각 [s], 값 [N·m])`의 계단이다.
# steps는 S의 계단 (시각 [s], 크기)이고 여러 개면 Sum으로 더한다. ramp = true면 S 대신
# z = 0.01 t − 0.02 (t − 2) [t > 2] [m] (Ramp 둘의 차)를 쓴다. topology = :gear면 Dog Clutch (h − r)와
# Simple Gear 비 2 (r − j)를 둔다.
function dog_two_inertia_system(; jh=1.0, wh=0.4, jr=1.0, wr=0.0, steps=[(1.0, 1.0)], ramp=false,
        torque=(100.0, 0.0), clutch=DogClutch(), topology=:plain, zero_crossing=true)
    network = PhysicalNetwork()
    add_component!(network, "JH", Inertia(; inertia_kg_m2=jh, initial_velocity_rad_s=wh), "h")
    add_component!(network, "sensH", RotationalMotionSensor(), "h", "ground")
    add_component!(network, "JR", Inertia(; inertia_kg_m2=jr, initial_velocity_rad_s=wr), "j")
    add_component!(network, "sensR", RotationalMotionSensor(), "j", "ground")
    if topology == :gear
        add_component!(network, "dog", clutch, "h", "r")
        add_component!(network, "gear", SimpleGear(; ratio=2.0), "r", "j")
    else
        add_component!(network, "dog", clutch, "h", "j")
    end
    add_component!(network, "src", ControlledTorqueSource(), "j", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    if ramp
        add_block!(system, "r1", NuriSystem.Ramp(; slope=0.01, start_time_s=0.0))
        add_block!(system, "r2", NuriSystem.Ramp(; slope=0.02, start_time_s=2.0))
        add_block!(system, "sum", NuriSystem.Sum([1, -1]))
        connect!(system, ("r1", 1), ("sum", 1))
        connect!(system, ("r2", 1), ("sum", 2))
        connect!(system, ("sum", 1), ("net", 1))
    elseif length(steps) == 1
        time_s, delta = only(steps)
        add_block!(system, "s1", NuriSystem.Step(time_s, 0.0, delta; zero_crossing))
        connect!(system, ("s1", 1), ("net", 1))
    else
        step_names = String[]
        for (k, (time_s, delta)) in enumerate(steps)
            step_name = "s$k"
            add_block!(system, step_name, NuriSystem.Step(time_s, 0.0, delta; zero_crossing))
            push!(step_names, step_name)
        end
        add_block!(system, "sum", NuriSystem.Sum(fill(1, length(step_names))))
        for (k, step_name) in enumerate(step_names)
            connect!(system, (step_name, 1), ("sum", k))
        end
        connect!(system, ("sum", 1), ("net", 1))
    end
    add_block!(system, "tau", NuriSystem.Step(torque[1], 0.0, torque[2]; zero_crossing=true))
    connect!(system, ("tau", 1), ("net", 2))
    return system
end

# 마지막 기록의 [ω_H, ω_R] [rad/s]를 반환한다.
function dog_end_velocities(result)
    outputs = result.outputs["net"]
    return outputs[1, end], outputs[3, end]
end

# 회로망 블록의 사건 시각 [s] 목록이다 (계단 블록 사건은 뺀다).
function dog_network_event_times(result)
    return [event.time_s for event in result.events if event.block == "net"]
end

# 1e-12 · max(1, |기대값|) 안에서 같은지 반환한다.
function dog_close(actual, expected; tolerance=1e-12)
    return abs(actual - expected) <= tolerance * max(1.0, abs(expected))
end

# 임시 파일에 케이스 TOML을 써서 읽는다.
function dog_case_from_text(text)
    return mktempdir() do directory
        path = joinpath(directory, "case.toml")
        write(path, text)
        return load_case(path)
    end
end

@testset "038. Dog Clutch" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
    example_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    example_path = joinpath(REPO, "examples", "system", "dog_clutch.toml")
    threshold_rad_s = 5 * 2pi / 60

    @testset "1. 부품 인터페이스" begin
        dog = DogClutch()
        @test port_domains(dog) == (MechanicalRotational, MechanicalRotational)
        @test component_inputs(dog) == 1
        @test component_outputs(dog) == 1
        @test component_internals(dog) == 1
        @test component_states(dog) == 0
        @test component_guards(dog) == 3
        @test guard_directions(dog) == (1, 1, 1)
        @test is_linear(dog)
        @test initial_mode(dog) == 2
        @test reset_free_mode(dog, 1) == 2
        @test reset_free_mode(dog, 2) == 2
        @test reset_probe_mode(dog, 2) == 3
        @test !resolves_after_reset(dog)
        @test resets_while_settling(dog)
        @test !resets_while_settling(FundamentalFrictionClutch())
        @test !resets_while_settling(RotationalHardStop())

        # 국소 점: z = [ω_H, ω_R, τ], 입력 u = [S].
        view = LocalView([1, 2], 3:3, 1:0, 1:1, 1:1, 1:3)
        function dog_guards(component, mode, velocities, signal)
            point = NetworkPoint([velocities[1], velocities[2], 0.0], Float64[], [signal], 0.0)
            values = zeros(3)
            guards!(values, component, view, point, mode)
            return values
        end
        function dog_point(velocities, signal)
            return NetworkPoint([velocities[1], velocities[2], 0.0], Float64[], [signal], 0.0)
        end

        # 풂 모드의 감시 1, 2는 w_thr ∓ Δω이고 S == 1이 아니면 둘 다 −1이다.
        values = dog_guards(dog, 2, (0.4, 0.0), 1.0)
        @test abs(values[1] - (threshold_rad_s - 0.4)) <= 1e-15
        @test abs(values[2] - (threshold_rad_s + 0.4)) <= 1e-15
        @test values[3] == -1.0
        for signal in (0.999, 1.001, 2.0, 0.5, -1.0, 0.0)
            @test dog_guards(dog, 2, (0.4, 0.0), signal) == [-1.0, -1.0, -1.0]
        end
        # 잠김 모드의 감시 3은 S == 0일 때만 양수다.
        @test dog_guards(dog, 1, (0.4, 0.4), 0.0) == [-1.0, -1.0, 1.0]
        for signal in (0.5, 0.999, 1.0, 2.0, -1.0)
            @test dog_guards(dog, 1, (0.4, 0.4), signal) == [-1.0, -1.0, -1.0]
        end
        # 위치 방식: g = min(w_thr ∓ Δω, z − gap − overlap), 잠김의 g3 = gap − z.
        position_dog = DogClutch(; linkage=:position)
        values = dog_guards(position_dog, 2, (0.4, 0.0), 0.01)
        @test abs(values[1] - 0.004) <= 1e-15
        @test abs(values[2] - 0.004) <= 1e-15
        values = dog_guards(position_dog, 2, (0.4, 0.0), 0.0061)
        @test abs(values[1] - 0.0001) <= 1e-15
        values = dog_guards(position_dog, 1, (0.4, 0.4), 0.01)
        @test values[1] == -1.0
        @test values[2] == -1.0
        @test abs(values[3] - (0.003 - 0.01)) <= 1e-15
        # w_thr = Inf: 논리의 g1, g2는 Inf, 위치의 g1, g2는 z − gap − overlap이다.
        infinite_dog = DogClutch(; engagement_threshold_rad_s=Inf)
        values = dog_guards(infinite_dog, 2, (0.4, 0.0), 1.0)
        @test values[1] == Inf
        @test values[2] == Inf
        infinite_position_dog = DogClutch(; linkage=:position, engagement_threshold_rad_s=Inf)
        values = dog_guards(infinite_position_dog, 2, (10.0, 0.0), 0.01)
        @test abs(values[1] - 0.004) <= 1e-15
        @test abs(values[2] - 0.004) <= 1e-15

        # 결합 규칙: 풂 모드의 감시 1, 2에서 E가 참이면 (잠김, 목표 Δω 0)을 돌려준다.
        @test velocity_reset(dog, 2, 1, view, dog_point((0.4, 0.0), 1.0)) == (1, 0.0, nothing)
        @test velocity_reset(dog, 2, 2, view, dog_point((0.0, 0.4), 1.0)) == (1, 0.0, nothing)
        @test velocity_reset(dog, 2, 1, view, dog_point((0.6, 0.0), 1.0)) === nothing
        @test velocity_reset(dog, 2, 1, view, dog_point((0.4, 0.0), 0.999)) === nothing
        @test velocity_reset(dog, 2, 3, view, dog_point((0.4, 0.0), 1.0)) === nothing
        @test velocity_reset(dog, 1, 3, view, dog_point((0.4, 0.4), 0.0)) === nothing
        @test next_mode(dog, 2, 1, view, dog_point((0.4, 0.0), 1.0)) == 1
        @test next_mode(dog, 2, 1, view, dog_point((0.6, 0.0), 1.0)) == 2
        @test next_mode(dog, 1, 3, view, dog_point((0.4, 0.4), 0.0)) == 2
        @test next_mode(dog, 1, 1, view, dog_point((0.4, 0.4), 0.0)) == 1
        # 위치 방식의 E는 z ≥ gap + overlap이다.
        @test velocity_reset(position_dog, 2, 1, view, dog_point((0.4, 0.0), 0.006)) == (1, 0.0, nothing)
        @test velocity_reset(position_dog, 2, 1, view, dog_point((0.4, 0.0), 0.0059)) === nothing
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError DogClutch(; engagement_threshold_rad_s=0)
        @test_throws ArgumentError DogClutch(; engagement_threshold_rad_s=-1)
        @test_throws ArgumentError DogClutch(; engagement_threshold_rad_s=NaN)
        @test_throws ArgumentError DogClutch(; linkage=:position, ring_hub_gap_m=0)
        @test_throws ArgumentError DogClutch(; linkage=:position, engagement_overlap_m=0)
        @test_throws ArgumentError DogClutch(; linkage=:position, tooth_height_m=0)
        @test_throws ArgumentError DogClutch(; linkage=:position, engagement_overlap_m=0.01)
        @test_throws ArgumentError DogClutch(; linkage=:position, engagement_overlap_m=0.012)
        @test_throws ArgumentError("only the two-mode Dog Clutch model is supported") DogClutch(; model=:clutch)
        @test_throws ArgumentError DogClutch(; model=:backlash)
        @test_throws ArgumentError DogClutch(; model=:dynamicmodal)
        @test_throws ArgumentError DogClutch(; linkage=:foo)
        # 논리 방식은 위치 매개변수를 검사하지 않는다. w_thr = Inf도 받는다.
        @test DogClutch(; linkage=:logic, engagement_overlap_m=0) isa DogClutch
        @test DogClutch(; engagement_threshold_rad_s=Inf) isa DogClutch
        @test DogClutch(; linkage=:position, engagement_threshold_rad_s=Inf) isa DogClutch

        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "model" => "dynamicmodal"))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "shift_linkage_twomode" => "position"))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "dog_clutch", "w_threshold" => 0))
        # 기존 Hard Stop의 model 키는 그대로 Hard Stop 모델 표를 쓴다.
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "rotational_hard_stop", "model" => "twomode"))
    end

    @testset "3, 4. 결합 규칙과 출력 X" begin
        # (a) J_H 1 (1), J_R 2 (0.8): 운동량 보존으로 (1 + 2 0.8) / 3 = 0.8667. Simscape 시험 B와 같다.
        system = dog_two_inertia_system(; jh=1.0, wh=1.0, jr=2.0, wr=0.8, steps=[(1.0, 1.0)])
        result = simulate(system, accurate_method; t_end=3.0, n_steps=100)
        speed_h, speed_r = dog_end_velocities(result)
        @test dog_close(speed_h, 0.8666666666666667)
        @test dog_close(speed_r, 0.8666666666666667)

        # (a2) 영점 교차 없는 계단 Step(1, 0, 1)로 바꿔도 끝 값이 같다.
        for method in (accurate_method, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11))
            system = dog_two_inertia_system(; jh=1.0, wh=1.0, jr=2.0, wr=0.8, steps=[(1.0, 1.0)], zero_crossing=false)
            result = simulate(system, method; t_end=3.0, n_steps=100)
            speed_h, speed_r = dog_end_velocities(result)
            @test dog_close(speed_h, 0.8666666666666667)
            @test dog_close(speed_r, 0.8666666666666667)
        end

        # (b) J_H 1 (0.4), J_R 1 (0): 끝 0.2, 0.2. ω_H0 0.6이면 |Δω| > w_thr라 결합하지 않는다.
        system = dog_two_inertia_system(; wh=0.4)
        result = simulate(system, accurate_method; t_end=3.0, n_steps=100)
        speed_h, speed_r = dog_end_velocities(result)
        @test dog_close(speed_h, 0.2)
        @test dog_close(speed_r, 0.2)
        system = dog_two_inertia_system(; wh=0.6)
        result = simulate(system, accurate_method; t_end=3.0, n_steps=100)
        speed_h, speed_r = dog_end_velocities(result)
        @test dog_close(speed_h, 0.6)
        @test dog_close(speed_r, 0.0)

        # (c) 속도 띠로 결합: J_H 1 (10), J_R 1 (0), R에 토크 2 (0 s), S 계단 (0.5 s). Δω = 10 − 2t가
        # w_thr에 내려오는 t = (10 − w_thr) / 2에서 결합하고, 그 뒤 관성 2에 토크 2라 ω는 t_end = 8에서 13이다.
        system = dog_two_inertia_system(; wh=10.0, steps=[(0.5, 1.0)], torque=(0.0, 2.0))
        result = simulate(system, accurate_method; t_end=8.0, n_steps=80)
        speed_h, speed_r = dog_end_velocities(result)
        @test dog_close(speed_h, 13.0; tolerance=1e-9)
        @test dog_close(speed_r, 13.0; tolerance=1e-9)
        engage_time_s = (10 - threshold_rad_s) / 2
        @test minimum(abs.(dog_network_event_times(result) .- engage_time_s)) <= 1e-9

        # (d) S 값: 0.5, 2, −1은 결합하지 않는다.
        for signal in (0.5, 2.0, -1.0)
            system = dog_two_inertia_system(; wh=0.4, steps=[(1.0, signal)])
            result = simulate(system, accurate_method; t_end=3.0, n_steps=100)
            speed_h, speed_r = dog_end_velocities(result)
            @test dog_close(speed_h, 0.4)
            @test dog_close(speed_r, 0.0)
        end
        # S 1 (1 s) 다음 2 s에 S를 0.5로 내려도 (계단 −0.5) 풀리지 않는다 (이력). R에 토크 0.1 (1.5 s).
        system = dog_two_inertia_system(; wh=0.4, steps=[(1.0, 1.0), (2.0, -0.5)], torque=(1.5, 0.1))
        result = simulate(system, accurate_method; t_end=3.0, n_steps=100)
        speed_h, speed_r = dog_end_velocities(result)
        @test abs(speed_h - speed_r) <= 1e-12
        # 같은 모델에서 2 s에 S를 0으로 내리면 풀린다.
        system = dog_two_inertia_system(; wh=0.4, steps=[(1.0, 1.0), (2.0, -1.0)], torque=(1.5, 0.1))
        result = simulate(system, accurate_method; t_end=3.0, n_steps=100)
        speed_h, speed_r = dog_end_velocities(result)
        @test abs(speed_h - speed_r) > 1e-3

        # (e) 시작: S 계단이 0 s에 있고 |Δω| ≤ w_thr면 첫 기록 (t = 0)에서 이미 결합해 있다.
        system = dog_two_inertia_system(; wh=1.0, wr=0.8, steps=[(0.0, 1.0)])
        result = simulate(system, accurate_method; t_end=1.0, n_steps=100)
        outputs = result.outputs["net"]
        @test dog_close(outputs[1, 1], 0.9)
        @test dog_close(outputs[3, 1], 0.9)
        @test dog_close(outputs[1, end], 0.9)
        @test dog_close(outputs[3, end], 0.9)
        # ω_H0 = 1.6이면 차이 0.8이 w_thr보다 커서 결합하지 않는다.
        system = dog_two_inertia_system(; wh=1.6, wr=0.8, steps=[(0.0, 1.0)])
        result = simulate(system, accurate_method; t_end=1.0, n_steps=100)
        outputs = result.outputs["net"]
        @test dog_close(outputs[1, 1], 1.6)
        @test dog_close(outputs[3, 1], 0.8)

        # (f) 기어: 관성 H 1 (0.4) — Dog Clutch (H − r) — Simple Gear 비 2 (r − j) — 관성 1 (j, 0).
        system = dog_two_inertia_system(; wh=0.4, steps=[(1.0, 1.0)], topology=:gear)
        result = simulate(system, accurate_method; t_end=2.0, n_steps=100)
        speed_h, speed_j = dog_end_velocities(result)
        @test dog_close(speed_h, 0.32)
        @test dog_close(speed_j, -0.16)

        # (h) w_thr = Inf: J_H 1 (10), J_R 1 (0)이 속도 차와 관계없이 결합해 5, 5가 된다.
        system = dog_two_inertia_system(; wh=10.0, steps=[(1.0, 1.0)], clutch=DogClutch(; engagement_threshold_rad_s=Inf))
        result = simulate(system, accurate_method; t_end=2.0, n_steps=100)
        speed_h, speed_r = dog_end_velocities(result)
        @test dog_close(speed_h, 5.0)
        @test dog_close(speed_r, 5.0)

        # (i) BDF, NDF도 시작 결합 (e)를 첫 기록에서 맞춘다.
        for method in (BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11),
                NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11))
            system = dog_two_inertia_system(; wh=1.0, wr=0.8, steps=[(0.0, 1.0)])
            result = simulate(system, method; t_end=1.0, n_steps=100)
            outputs = result.outputs["net"]
            @test dog_close(outputs[1, 1], 0.9; tolerance=1e-10)
            @test dog_close(outputs[3, 1], 0.9; tolerance=1e-10)
        end

        # (g) 위치 방식: z = 0.01 t − 0.02 (t − 2) [t > 2] [m]. t = 0.6 (z = 6 mm)에 결합하고 t = 3.7 (z = 3 mm)에
        # 풀리며, R에 토크 0.1 (2.5 s)이 걸려 t_end = 4에서 ω_H 0.26, ω_R 0.29다.
        position_dog = DogClutch(; linkage=:position)
        system = dog_two_inertia_system(; wh=0.4, ramp=true, torque=(2.5, 0.1), clutch=position_dog)
        result = simulate(system, accurate_method; t_end=4.0, n_steps=40)
        event_times_s = dog_network_event_times(result)
        @test minimum(abs.(event_times_s .- 0.6)) <= 1e-9
        @test minimum(abs.(event_times_s .- 3.7)) <= 1e-9
        speed_h, speed_r = dog_end_velocities(result)
        @test dog_close(speed_h, 0.26; tolerance=1e-9)
        @test dog_close(speed_r, 0.29; tolerance=1e-9)

        # 4. 출력 X. 기록 간격은 0.1 s다 (t_end 4, n_steps 40).
        record(time_s) = round(Int, time_s / 0.1) + 1
        x_outputs = result.outputs["net"][5, :]
        # t = 0.3 (z 3 mm, 풂): 0.003. t = 1.0 (z 10 mm, 잠김): 0.01. t = 1.9 (z 19 mm, 잠김): gap + h = 0.013.
        @test abs(result.t[record(0.3)] - 0.3) <= 1e-12
        @test abs(x_outputs[record(0.3)] - 0.003) <= 1e-12
        @test abs(x_outputs[record(1.0)] - 0.01) <= 1e-12
        @test abs(x_outputs[record(1.9)] - 0.013) <= 1e-12
        # 결합 전 z = 10 mm (ω_H0 2라 결합하지 않음): 풂의 한계 gap + overlap = 0.006.
        system = dog_two_inertia_system(; wh=2.0, ramp=true, torque=(2.5, 0.1), clutch=position_dog)
        result = simulate(system, accurate_method; t_end=4.0, n_steps=40)
        @test abs(result.outputs["net"][5, record(1.0)] - 0.006) <= 1e-12

        # (b)의 논리 방식 X는 결합 전 0, 후 1이다. 기록 간격 0.03 s (t_end 3, n_steps 100)에서 t = 0.9와 1.2다.
        system = dog_two_inertia_system(; wh=0.4)
        result = simulate(system, accurate_method; t_end=3.0, n_steps=100)
        x_outputs = result.outputs["net"][5, :]
        @test abs(result.t[31] - 0.9) <= 1e-12
        @test abs(result.t[41] - 1.2) <= 1e-12
        @test x_outputs[31] == 0.0
        @test x_outputs[41] == 1.0
    end

    @testset "5. G1~G3 기준해와 사건 수" begin
        # DOPRI5 rtol 1e-10의 B1 한계.
        cases = (("G1", 3e-11), ("G2", 1e-9), ("G3", 8e-10))
        for (name, reference_limit) in cases
            result = simulate(build_dog_clutch_system(name), accurate_method; t_end=dog_clutch_end_s(name),
                n_steps=DOG_CLUTCH_STEPS)
            reference_error = dog_clutch_relative_error(dog_clutch_outputs(result), dog_clutch_reference(name))
            @test reference_error <= reference_limit
            @test length(result.events) == 4
        end
    end

    @testset "6. 상태 보존" begin
        # (e)의 회로망 (S 1, |Δω| < w_thr): 도함수와 출력 계산은 상태를 바꾸지 않고 풂 모드에 머문다.
        network = PhysicalNetwork()
        add_component!(network, "JH", Inertia(; inertia_kg_m2=1.0, initial_velocity_rad_s=1.0), "h")
        add_component!(network, "sensH", RotationalMotionSensor(), "h", "ground")
        add_component!(network, "JR", Inertia(; inertia_kg_m2=1.0, initial_velocity_rad_s=0.8), "j")
        add_component!(network, "sensR", RotationalMotionSensor(), "j", "ground")
        add_component!(network, "dog", DogClutch(), "h", "j")
        block = NetworkBlock(network)
        x = NuriSystem.initial_state(block)
        saved_x = copy(x)
        u = [1.0]
        dx = zeros(length(x))
        y = zeros(NuriSystem.n_outputs(block))
        NuriSystem.derivatives!(dx, block, x, u, 0.0)
        @test x == saved_x
        NuriSystem.outputs!(y, block, x, u, 0.0)
        @test x == saved_x
        @test y[5] == 0.0
        @test abs(y[1] - 1.0) <= 1e-12
        @test abs(y[3] - 0.8) <= 1e-12
        # 회전 상태의 도함수도 계산한 값이 유한하다.
        @test all(isfinite, dx)
    end

    @testset "7. 희소와 조밀" begin
        for name in DOG_CLUTCH_FIXTURE_MODELS
            dense = simulate(build_dog_clutch_system(name; linear_solver=:dense), accurate_method;
                t_end=dog_clutch_end_s(name), n_steps=DOG_CLUTCH_STEPS)
            sparse = simulate(build_dog_clutch_system(name; linear_solver=:sparse), accurate_method;
                t_end=dog_clutch_end_s(name), n_steps=DOG_CLUTCH_STEPS)
            @test length(sparse.events) == length(dense.events)
            dense_outputs = dense.outputs["net"]
            sparse_outputs = sparse.outputs["net"]
            @test maximum(abs, sparse_outputs - dense_outputs) <= 1e-11 * max(1.0, maximum(abs, dense_outputs))
        end
    end

    @testset "8. CLI 예제와 키" begin
        # 예제는 G1이다.
        api_result = simulate(build_dog_clutch_system("G1"), example_method; t_end=5.0, n_steps=DOG_CLUTCH_STEPS)
        @test run_case(load_case(example_path)) == api_result

        # 키 기본값은 API 기본값과 같다.
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch")) == DogClutch()
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch", "model" => "twomode",
            "shift_linkage_twomode" => "PS")) == DogClutch(; linkage=:position)
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch", "w_threshold" => Inf)) ==
            DogClutch(; engagement_threshold_rad_s=Inf)
        @test NuriNetwork.network_component_from_params(Dict("type" => "dog_clutch", "shift_linkage_twomode" => "PS",
            "w_threshold" => 0.4, "ring_hub_gap" => 0.002, "tooth_height" => 0.02, "engagement_overlap" => 0.001)) ==
            DogClutch(; linkage=:position, engagement_threshold_rad_s=0.4, ring_hub_gap_m=0.002,
                tooth_height_m=0.02, engagement_overlap_m=0.001)

        # G3 (위치 방식)는 모든 키를 적은 케이스 글로 API와 같은 결과를 낸다.
        g3_text = """
        [case]
        name = "g3"
        solver = "system"

        [simulation]
        t_end = 6.0
        n_steps = 100
        method = "dopri5"
        relative_tolerance = 1e-8
        absolute_tolerance = 1e-11

        [[block]]
        name = "net"
        type = "physical_network"

        [[block.component]]
        name = "sensH"
        type = "rotational_motion_sensor"
        nodes = ["h", "ground"]

        [[block.component]]
        name = "sensR"
        type = "rotational_motion_sensor"
        nodes = ["r", "ground"]

        [[block.component]]
        name = "JH"
        type = "inertia"
        nodes = ["h"]
        inertia = 0.4
        w = 3.0

        [[block.component]]
        name = "JR"
        type = "inertia"
        nodes = ["r"]
        inertia = 0.6
        w = 3.8

        [[block.component]]
        name = "dog"
        type = "dog_clutch"
        nodes = ["h", "r"]
        model = "twomode"
        shift_linkage_twomode = "PS"
        w_threshold = $(5 * 2pi / 60)
        ring_hub_gap = 0.003
        tooth_height = 0.01
        engagement_overlap = 0.003

        [[block.component]]
        name = "dR"
        type = "rotational_damper"
        nodes = ["r", "ground"]
        D = 0.05

        [[block.component]]
        name = "kR"
        type = "rotational_spring"
        nodes = ["r", "ground"]
        spr_rate = 0.5

        [[block.component]]
        name = "srcH"
        type = "controlled_torque_source"
        nodes = ["h", "ground"]

        [[block]]
        name = "S"
        type = "sine_wave"
        amplitude = 0.007
        bias = 0.008
        frequency_angular = 1.5

        [[block]]
        name = "tauH"
        type = "sine_wave"
        amplitude = 0.6
        frequency_angular = 2.0

        [[connection]]
        from = "S:1"
        to = "net:1"

        [[connection]]
        from = "tauH:1"
        to = "net:2"
        """
        g3_api = simulate(build_dog_clutch_system("G3"), example_method; t_end=6.0, n_steps=DOG_CLUTCH_STEPS)
        @test run_case(dog_case_from_text(g3_text)) == g3_api

        # 3 (b)의 논리 모델: 계단 하나로 결합하는 두 관성 모델.
        logic_text = """
        [case]
        name = "logic"
        solver = "system"

        [simulation]
        t_end = 3.0
        n_steps = 100
        method = "dopri5"
        relative_tolerance = 1e-8
        absolute_tolerance = 1e-11

        [[block]]
        name = "net"
        type = "physical_network"

        [[block.component]]
        name = "JH"
        type = "inertia"
        nodes = ["h"]
        inertia = 1.0
        w = 0.4

        [[block.component]]
        name = "sensH"
        type = "rotational_motion_sensor"
        nodes = ["h", "ground"]

        [[block.component]]
        name = "JR"
        type = "inertia"
        nodes = ["j"]
        inertia = 1.0
        w = 0.0

        [[block.component]]
        name = "sensR"
        type = "rotational_motion_sensor"
        nodes = ["j", "ground"]

        [[block.component]]
        name = "dog"
        type = "dog_clutch"
        nodes = ["h", "j"]
        model = "twomode"
        shift_linkage_twomode = "logic"
        w_threshold = $(5 * 2pi / 60)

        [[block.component]]
        name = "src"
        type = "controlled_torque_source"
        nodes = ["j", "ground"]

        [[block]]
        name = "s1"
        type = "step"
        t_step = 1.0
        before = 0.0
        after = 1.0
        zero_crossing = true

        [[block]]
        name = "tau"
        type = "step"
        t_step = 100.0
        before = 0.0
        after = 0.0
        zero_crossing = true

        [[connection]]
        from = "s1:1"
        to = "net:1"

        [[connection]]
        from = "tau:1"
        to = "net:2"
        """
        logic_api = simulate(dog_two_inertia_system(; wh=0.4), example_method; t_end=3.0, n_steps=100)
        @test run_case(dog_case_from_text(logic_text)) == logic_api
    end
end
