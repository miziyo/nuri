# 시간에 따라 변하는 내부 유동: 시작하는 흐름, 남기는 시각, 가장 큰 압력 강하와 속도, 칸과 시간 간격을 바꾼 오차.

using LinearAlgebra: I
using SparseArrays: spdiagm
using NuriFlow3D: frame_times, period_statistics, judged_from, ChangingProfile, advance!

@testset "시간에 따라 변하는 내부 유동" begin
    table(pairs...) = Dict{String, Any}(pairs...)
    pipe_step = joinpath(@__DIR__, "..", "..", "..", "examples", "step", "straight_pipe.step")
    diameter, length_m, nu, density = 0.01, 0.04, 1e-6, 1000.0
    # 들어오는 평균 속도 = velocity × g(t)
    function pipe_case(velocity, profile; time=table(), cells=8)
        return table("fluid" => table("viscosity" => nu, "density" => density), "geometry" => table("step" => pipe_step),
                     "port" => [table("name" => "in", "faces" => [3], "type" => "inflow", "velocity" => velocity, "profile" => "developed", "time_profile" => profile),
                                table("name" => "out", "faces" => [2], "type" => "pressure", "pressure" => 0.0)],
                     "grid" => table("cell_size" => diameter / cells), "time" => time)
    end
    decided(result) = Dict(decision.name => decision.value for decision in result.decisions)

    @testset "남길 시각" begin
        ramp = TableSignal([0.0, 0.13, 1.0], [1.0, 2.0, 1.0])
        times = frame_times([ramp, ConstantSignal()], 0.0, 1.0, 1e6)
        @test times[1] == 0 && times[end] == 1 && 0.13 in times && length(times) == 42 && issorted(times)
        # 되풀이하는 표의 시각은 주기만큼 옮긴다. 이미 있는 시각은 두 번 적지 않는다.
        again = frame_times([TableSignal([0.0, 0.13, 0.5, 1.0], [1.0, 2.0, 1.0, 1.0]; repeat=true)], 2.0, 3.0, 1e6)
        @test any(≈(2.13), again) && count(≈(2.5), again) == 1 && length(again) == 42
        # 흐름 하나가 크면 덜 남긴다.
        @test length(frame_times([ConstantSignal()], 0.0, 1.0, 1e9)) == 11
    end

    @testset "표로 정한 유량: 정상 흐름에서 시작해 관성만큼 압력이 더 든다" begin
        velocity, ramp_s = 5e-4, 2.0
        result = run_flow3d(pipe_case(velocity, table("type" => "table", "times" => [0.0, ramp_s, 2 * ramp_s], "factors" => [1.0, 2.0, 2.0])))
        @test decided(result)["time.initial"] == "steady"
        @test decided(result)["time.end_time"] == 2 * ramp_s
        histories = port_histories(result.history, 2)
        times, drops = result.history.times, pressure_drops(histories.pressures)
        steady_drop = 32 * nu * density * velocity / diameter^2 * length_m
        area = pi * diameter^2 / 4
        @test times[1] == 0
        @test drops[1] ≈ steady_drop rtol = 0.03 # 하겐-푸아죄유
        @test histories.flow_rates[:, 1] ≈ velocity * area .* clamp.(1 .+ times ./ ramp_s, 1, 2) rtol = 1e-3 # 관의 단면은 다각형이라 원보다 조금 작다.
        @test histories.flow_rates[:, 2] ≈ -histories.flow_rates[:, 1] rtol = 1e-3
        # 유량이 고르게 늘면 압력은 마찰과 ρ L dU/dt (속도 분포의 운동량 계수 때문에 그 1배와 4/3배 사이)를 이긴다.
        ramp_end = argmin(abs.(times .- ramp_s))
        inertia = density * length_m * velocity / ramp_s
        @test times[ramp_end] ≈ ramp_s
        @test steady_drop + inertia < drops[ramp_end] < 2 * steady_drop + 4 / 3 * inertia
        @test argmax(drops) == ramp_end
        frames = result.history.frames
        @test [frame.time_s for frame in frames] ≈ result.history.frame_times
        speed, _, time_s = fastest_moment(result)
        @test speed ≈ 4 * velocity rtol = 0.06
        @test time_s >= ramp_s
        @test largest_reynolds(result) ≈ 2 * velocity * diameter / nu rtol = 0.05

        # 시각마다의 표본. 마지막 표본은 끝 흐름과 같고, 풀이의 상태는 바뀌지 않는다.
        before = copy(result.simulation.u)
        volume = fluid_volume(result.simulation, result.history; largest_count=20_000)
        last_only = fluid_volume(result.simulation; largest_count=20_000)
        @test volume.times_s ≈ result.history.frame_times
        @test size(volume.speed_m_s) == (volume.counts..., length(frames))
        @test volume.speed_m_s[:, :, :, end] ≈ last_only.speed_m_s[:, :, :, 1] rtol = 1e-5
        @test volume.pressure_pa[:, :, :, end] ≈ last_only.pressure_pa[:, :, :, 1]
        @test maximum(volume.speed_m_s[:, :, :, 1]) ≈ 2 * velocity rtol = 0.06
        @test result.simulation.u == before
        walls = wall_pressures(result.simulation, result.history, [(0.005, diameter / 2, 0.0), (0.035, diameter / 2, 0.0)])
        @test size(walls) == (2, length(frames))
        @test walls[1, 1] - walls[2, 1] ≈ 0.75 * steady_drop rtol = 0.05

        change = coarser_flow_change(result)
        @test 0 < change.pressure < 0.15 && change.flow_rate < 1e-3
    end

    @testset "유량이 변하면 유입 속도의 모양도 변한다" begin
        # 두 판 사이 (폭 1, 단면의 칸 200개)에서 맥동하는 유량. 답은 w = Im[ŵ e^{iωt}], (iω − ν∇²) ŵ = 상수다.
        count, viscosity, omega = 200, 0.01, 2.0
        step = 1 / count
        stiffness = (spdiagm(0 => [3.0; fill(2.0, count - 2); 3.0], 1 => fill(-1.0, count - 1), -1 => fill(-1.0, count - 1))) ./ step^2
        areas = fill(step, count)
        exact_shape = (im * omega * I + viscosity * stiffness) \ ones(count)
        exact_shape ./= sum(exact_shape .* areas)
        signal = SineSignal(omega / (2 * pi), 1.0; mean=0.0)
        function largest_error(steps_per_period)
            profile = ChangingProfile(stiffness \ ones(count), stiffness, areas, 3.0, viscosity, signal(0.0))
            dt = 2 * pi / omega / steps_per_period
            errors = map(1:(12 * steps_per_period)) do number
                speeds = advance!(profile, signal, number * dt)
                @test sum(speeds .* areas) ≈ 3.0 * signal(number * dt) atol = 1e-10
                maximum(abs, speeds .- 3.0 .* imag.(exact_shape .* cis(omega * number * dt)))
            end
            return maximum(errors[(11 * steps_per_period):end]) / 3.0
        end
        coarse, fine = largest_error(20), largest_error(40)
        @test fine < 0.005
        @test coarse / fine > 3 # 시간에 대해 2차

        # 앞의 시각을 물으면 처음부터 다시 시작한다. 같은 시각을 다시 물으면 같은 답이다.
        profile = ChangingProfile(stiffness \ ones(count), stiffness, areas, 3.0, viscosity, 1.0)
        rising = TableSignal([0.0, 1.0], [1.0, 2.0])
        first_answer = copy(advance!(profile, rising, 0.5))
        @test advance!(profile, rising, 0.5) == first_answer
        advance!(profile, rising, 0.8)
        @test advance!(profile, rising, 0.5) ≈ first_answer rtol = 1e-12

        # 풀이의 압력 강하: 흔들리는 폭이 Womersley의 해와 같다 (Womersley 수 4). 모양을 붙들면 더 작다 (칸 11개에서 약 4%).
        pulse = table("type" => "sine", "frequency_hz" => 16 * nu / (diameter / 2)^2 / (2 * pi), "amplitude" => 0.5)
        period = 1 / pulse["frequency_hz"]
        z = 4 * im^1.5
        bessel(order) = sum((-1)^k * (z / 2)^(2k + order) / (factorial(k) * factorial(k + order)) for k in 0:18)
        function amplitude(shape, grid_type)
            params = pipe_case(5e-3, pulse; time=table("end_time" => 2 * period))
            params["port"][1]["profile"] = shape
            params["grid"]["type"] = grid_type
            history = run_flow3d(params).history
            pressures = port_histories(history, 2).pressures
            selected = findall(>(period), history.times)
            matrix = [part(2 * pi / period * time) for time in history.times[selected], part in (sin, cos, one)]
            sine, cosine, _ = matrix \ (pressures[selected, 1] .- pressures[selected, 2])
            exact = 0.5 * 5e-3 * density * length_m * im * 2 * pi / period / (1 - 2 * bessel(1) / (z * bessel(0)))
            return abs(complex(sine, cosine) / exact)
        end
        changing = amplitude("auto", "uniform")
        @test changing ≈ 1 atol = 0.015
        @test amplitude("auto", "octree") ≈ 1 atol = 0.015
        @test amplitude("steady_developed", "uniform") < changing - 0.015
    end

    @testset "처음 상태를 고른다" begin
        rising = table("type" => "table", "times" => [0.0, 0.2], "factors" => [0.0, 1.0])
        @test decided(run_flow3d(pipe_case(5e-4, rising; cells=6)))["time.initial"] == "rest"
        steps = table("type" => "table", "times" => [0.0, 0.2], "factors" => [1.0, 1.01])
        drops(initial) = pressure_drops(port_histories(run_flow3d(pipe_case(5e-4, steps; cells=6, time=table("initial" => initial))).history, 2).pressures)
        @test maximum(drops("rest")) > 3 * maximum(drops("steady")) # 멈춘 유체에 유량을 갑자기 주면 압력이 튄다.
        @test_throws ArgumentError run_flow3d(pipe_case(5e-4, steps; time=table("initial" => "inflow")))
        constant = pipe_case(5e-4, steps; time=table("initial" => "rest"))
        delete!(constant["port"][1], "time_profile")
        @test_throws ArgumentError run_flow3d(constant)
    end

    @testset "옥트리도 같은 답" begin
        profile = table("type" => "sine", "frequency_hz" => 2.0, "amplitude" => 0.5)
        settings = table("end_time" => 1.0)
        uniform = run_flow3d(pipe_case(5e-4, profile; time=settings))
        params = pipe_case(5e-4, profile; time=settings)
        params["grid"] = table("type" => "octree", "cell_size" => diameter / 8)
        octree = run_flow3d(params)
        amount(result) = maximum(pressure_drops(port_histories(result.history, 2).pressures)[result.history.times .>= judged_from(result.run_status.schedule)])
        @test judged_from(octree.run_status.schedule) == 0.5
        @test amount(octree) ≈ amount(uniform) rtol = 0.03
        @test coarser_flow_change(octree).pressure < 0.15
        @test first(octree.history.frames).time_s ≈ 0.5
        @test fluid_volume(octree.simulation, octree.history; largest_count=5_000).times_s[end] ≈ 1.0
    end
end
