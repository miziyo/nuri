# 난류의 정상 해를 큰 시간 단계로 찾는 음해 전진 (`ImplicitMarch`)
@testset "난류의 음해 전진" begin
    pipe = boundary_faces(read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "straight_pipe.step"); tolerance_m=5e-6))
    diameter, speed, nu = 0.01, 1.0, 1e-7
    region = FluidRegion(pipe, [FlowPort("in", pipe, [3]; velocity=speed), FlowPort("out", pipe, [2]; pressure=0.0)])
    turbulent_pipe(; settings...) = InternalFlowSimulation(region, diameter / 8; nu=nu, reference_velocity=speed, reference_length=diameter, turbulence=true, settings...)

    @testset "이웃과 함께 푸는 식" begin
        places = vec([CartesianIndex(i, j, 3) for i in 2:6, j in 2:5])
        system = NuriFlow3D.LinearSweep(places)
        @test sort(vcat(system.colors...)) == eachindex(places)
        system.couplings .= 1.0
        system.diagonal .= 60.0
        system.force .= 1:length(places)
        change = NuriFlow3D.solve_changes!(fill(7.0, 8, 8, 8), system)
        for (number, place) in enumerate(places)
            beside = sum(change[place + side * NuriFlow3D.unit_offset(e)] for e in 1:3, side in (-1, 1))
            @test 60 * change[place] - beside ≈ number rtol = 1e-4
        end
        @test count(!=(0), change) == length(places)
    end

    @testset "앞의 풀이에서도 정상인 해: $(name)" for (name, settings) in (("Realizable k-ε", (;)), ("k-ω SST", (shear_stress_turbulence=true,)))
        simulation = turbulent_pipe(; settings...)
        status = run_until_steady!(simulation; end_time=1.0, steady_tolerance=1e-5)
        @test status.steady
        @test status.steps < 1000
        @test simulation.turbulence.march === nothing
        # 음해 전진을 끄고 전처럼 전진해도 변하지 않아야 한다.
        before, k_before = copy(simulation.u), copy(simulation.turbulence.k)
        for _ in 1:40
            step!(simulation)
        end
        @test maximum(abs, simulation.u .- before) < 1e-3 * speed
        @test maximum(abs, simulation.turbulence.k .- k_before) < 0.01 * maximum(k_before)
    end

    @testset "줄지 않는 변화율" begin
        simulation = turbulent_pipe()
        simulation.cfl = NuriFlow3D.steady_cfl(simulation)
        NuriFlow3D.start_march!(simulation)
        slow(residual, count) = [NuriFlow3D.slow_march!(simulation, residual) for _ in 1:count]
        first_step = stable_time_step(simulation)
        @test !any(slow(1.0, 30))
        @test slow(1.0, 1) == [true]
        @test stable_time_step(simulation) ≈ first_step / 2
        # 변화율이 줄면 시간 단계를 그대로 둔다.
        @test !any(NuriFlow3D.slow_march!(simulation, 0.8^count) for count in 1:60)
        slow(1.0, 62)
        @test simulation.turbulence.march === nothing
        @test stable_time_step(simulation) ≈ first_step * NuriFlow3D.TURBULENT_CFL / NuriFlow3D.MARCH_CFL
    end

    @testset "발산하기 시작하면 처음 상태로: $(name)" for (name, settings) in (("Realizable k-ε", (;)), ("k-ω SST", (shear_stress_turbulence=true,)))
        simulation = turbulent_pipe(; settings...)
        simulation.cfl = 5.0
        @test !NuriFlow3D.is_blowing_up(simulation, Inf)
        NuriFlow3D.start_march!(simulation)
        before = deepcopy(NuriFlow3D.marched_fields(simulation))
        NuriFlow3D.slow_march!(simulation, 0.2)
        @test !NuriFlow3D.is_blowing_up(simulation, 1.0)
        @test all(residual -> NuriFlow3D.is_blowing_up(simulation, residual), (2.1, Inf, NaN))
        for _ in 1:3
            step!(simulation)
        end
        simulation.openings[2].boundary_pressure += 1.0
        @test all(NuriFlow3D.marched_fields(simulation) .!= before)
        NuriFlow3D.restart_march!(simulation)
        @test NuriFlow3D.marched_fields(simulation) == before
        @test simulation.turbulence.march.cfl == 2.5
        # 다시 시작한 뒤의 첫 변화율은 앞의 값과 비교하지 않는다.
        @test !NuriFlow3D.is_blowing_up(simulation, 2.1)
    end

    @testset "끝 시각과 사용자가 정한 CFL" begin
        # `end_time`은 음해법을 쓰지 않는 풀이의 시간이다. 그래서 단계의 수가 CFL에 따라 줄지 않는다.
        largest_step(cfl) = cfl * diameter / 8 / speed
        for cfl in (5.0, 1.0, 0.5)
            steps_until_end = run_until_steady!(turbulent_pipe(); end_time=0.02, cfl=cfl).steps
            @test steps_until_end >= 0.02 / largest_step(0.5)
            @test steps_until_end <= 2 * 0.02 / largest_step(0.5) + 1
        end
        seen = Float64[]
        run_until_steady!(turbulent_pipe(); end_time=0.02, cfl=1.0, monitor=(simulation, _) -> push!(seen, simulation.turbulence.march.cfl))
        @test all(==(1.0), seen)
        # 1보다 작은 CFL에서는 앞의 풀이를 쓴다.
        run_until_steady!(turbulent_pipe(); end_time=0.005, cfl=0.5, monitor=(simulation, _) -> @test simulation.turbulence.march === nothing)
    end
end
