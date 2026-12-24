# 흔들리는 수조: 스플라인, 겉보기 힘, 비회전 흐름, 선형 이론의 물 출렁임, 케이스 파일.

using Test
using NuriFlow3D
using NuriFlow3D: tank_frame, frame_acceleration, value_and_rates, turn_vector, resting_liquid_velocity, sub3, add3, cross3, face_center, cell_center

const TANK_FLUIDS = FluidPair(1000.0, 1.0, 1e-3, 1e-5)
slip_tank() = DomainBoundaries((SlipBC(), SlipBC(), SlipBC()), (SlipBC(), SlipBC(), SlipBC()))

@testset "흔들리는 수조" begin
    @testset "3차 스플라인은 사인의 값과 두 미분을 따라간다" begin
        times = collect(0:0.02:2)
        curve = SmoothCurve(times, sin.(3 .* times))
        value, rate, acceleration = value_and_rates(curve, 1.013)
        @test isapprox(value, sin(3.039); atol=1e-6)
        @test isapprox(rate, 3 * cos(3.039); atol=1e-4)
        @test isapprox(acceleration, -9 * sin(3.039); atol=1e-2)
        @test_throws ArgumentError value_and_rates(curve, 2.1)
    end

    @testset "겉보기 힘은 바깥에서 포물선으로 나는 점의 가속도와 같다" begin
        motion = TankMotion(axis=1, center=(0.1, 0.2, -0.3), angle=SineSignal(0.7, 0.6; mean=0.1),
                            displacement=(ConstantSignal(), SineSignal(0.9, 0.2), SineSignal(0.4, -0.3)))
        gravity = (0.0, 0.0, -9.81)
        # 바깥 좌표의 포물선을 수조 좌표로 옮긴다: x = c + Rᵀ(X − c − s).
        function tank_position(t)
            outside = (0.3 + 0.5 * t, 0.4 - 0.8 * t, 1.0 + 0.6 * t - 0.5 * 9.81 * t^2)
            shift = ntuple(a -> value_and_rates(motion.displacement[a], t)[1], 3)
            arm = sub3(sub3(outside, motion.center), shift)
            return add3(motion.center, turn_vector(arm, 1, -value_and_rates(motion.angle, t)[1]))
        end
        t, step = 0.37, 1e-4
        before, now, after = tank_position(t - step), tank_position(t), tank_position(t + step)
        velocity = (after .- before) ./ (2 * step)
        measured = (after .- 2 .* now .+ before) ./ step^2
        frame = tank_frame(motion, gravity, t)
        expected = ntuple(d -> frame_acceleration(frame, now, d) - 2 * cross3(frame.omega, velocity)[d], 3)
        @test all(isapprox.(measured, expected; atol=1e-5))
        # 바깥에서 멈춘 점의 처음 속도.
        still(t) = add3(motion.center, turn_vector(sub3(sub3((0.3, 0.4, 1.0), motion.center), ntuple(a -> value_and_rates(motion.displacement[a], t)[1], 3)), 1, -value_and_rates(motion.angle, t)[1]))
        @test all(isapprox.((still(step) .- still(-step)) ./ (2 * step), resting_liquid_velocity(motion)(still(0.0)); atol=1e-6))
    end

    @testset "가득 찬 수조가 돌면 물은 바깥에서 볼 때 돌지 않는다" begin
        grid = StaggeredGrid((0.0, -0.5, -0.5), 1 / 24, (2, 24, 24))
        motion = TankMotion(axis=1, angle=SineSignal(0.5, 0.4))
        simulation = FreeSurfaceSimulation(grid, slip_tank(), (center, h) -> 1.0; fluids=TANK_FLUIDS, tank_motion=motion)
        run_free_surface!(simulation; end_time=0.6)
        middle = CartesianIndex(2, 14, 14)
        u, h = simulation.u, grid.h
        vorticity = (u[middle, 3] - u[middle - CartesianIndex(0, 1, 0), 3] - u[middle, 2] + u[middle - CartesianIndex(0, 0, 1), 2]) / h
        # 속도는 수면보다 velocity_lead만큼 앞선 시각의 값이다.
        rate = value_and_rates(motion.angle, simulation.time + simulation.velocity_lead)[2]
        # 방향을 나눈 수송 때문에 시간 간격에 비례하는 오차가 남는다. 가장 큰 소용돌이도 2 Ω(0)의 2%로 본다.
        @test isapprox(vorticity, -2 * rate; atol=0.02 * 2 * value_and_rates(motion.angle, 0.0)[2])
    end

    @testset "작게 흔든 수조의 수위는 선형 이론과 같다" begin
        length_m, depth, amplitude, frequency = 1.0, 0.5, 0.002, 0.5
        grid = StaggeredGrid((0.0, 0.0, 0.0), length_m / 40, (40, 2, 32))
        motion = TankMotion(displacement=(SineSignal(frequency, amplitude), ConstantSignal(), ConstantSignal()))
        simulation = FreeSurfaceSimulation(grid, slip_tank(), liquid_below_level(3, depth); fluids=TANK_FLUIDS, tank_motion=motion)
        recorder = FreeSurfaceRecorder(gauges=[("left", (0.0125, 0.0125, 0.0))], with_center=true)
        run_free_surface!(simulation; end_time=3.0, recorder=recorder)
        # β̈ + ω_n² β = −P s̈, P = −4 tanh(k d)/(n π), β(0) = 0, β̇(0) = −P ṡ(0), η = Σ β cos(k x) (홀수 n).
        function exact_level(t)
            drive = 2 * pi * frequency
            level = depth
            for n in 1:2:15
                k = n * pi / length_m
                natural = sqrt(9.81 * k * tanh(k * depth))
                strength = 4 * tanh(k * depth) / (n * pi) * amplitude
                forced = -strength * drive^2 / (natural^2 - drive^2)
                free = (strength * drive - forced * drive) / natural
                level += (forced * sin(drive * t) + free * sin(natural * t)) * cos(k * 0.0125)
            end
            return level
        end
        times = recorded_column(recorder, "time_s")
        measured = recorded_column(recorder, "left_height_m")
        exact = exact_level.(times)
        @test sqrt(sum(abs2, measured .- exact) / sum(abs2, exact .- depth)) < 0.08
        @test abs(recorded_column(recorder, "liquid_volume_m3")[end] / (0.5 * 0.05) - 1) < 1e-8
    end

    @testset "케이스 파일" begin
        mktempdir() do folder
            write(joinpath(folder, "motion.csv"), "time_s,angle_deg,displacement_y_m\n" * join(["$(t),$(5 * sin(4 * t)),$(0.01 * t^2)" for t in 0:0.02:0.4], "\n"))
            params(motion) = Dict{String, Any}("free_surface" => Dict{String, Any}("level" => 0.2), "tank_motion" => motion,
                "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [0.05, 0.5, 0.4]),
                "grid" => Dict{String, Any}("cell_size" => 0.05), "time" => Dict{String, Any}("end_time" => 0.4))
            result = run_flow3d_free_surface(params(Dict{String, Any}("motion_csv" => "motion.csv", "axis" => "x")); base_directory=folder)
            @test "liquid_center_y_m" in first.(result.report)
            sine = Dict{String, Any}("type" => "sine", "frequency_hz" => 1.0, "amplitude" => 5.0, "mean" => 0.0)
            @test run_flow3d_free_surface(params(Dict{String, Any}("angle_deg" => sine, "axis" => "x"))).run_status.time ≈ 0.4
            @test_throws ArgumentError run_flow3d_free_surface(params(Dict{String, Any}("angle_deg" => sine)))
            @test_throws ArgumentError run_flow3d_free_surface(params(Dict{String, Any}("axis" => "x")))
            too_long = params(Dict{String, Any}("motion_csv" => "motion.csv", "axis" => "x"))
            too_long["time"]["end_time"] = 1.0
            @test_throws ArgumentError run_flow3d_free_surface(too_long; base_directory=folder)
            opened = params(Dict{String, Any}("angle_deg" => sine, "axis" => "x"))
            opened["boundary"] = Dict{String, Any}("z_max" => "open")
            @test_throws ArgumentError run_flow3d_free_surface(opened)
        end
    end
end
