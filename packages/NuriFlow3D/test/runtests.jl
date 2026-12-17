# NuriFlow3D 단위 테스트: 커널, 압력 풀이기, 경계 조건, 자유 흐름 보존, 몸 주위 흐름, CLI 케이스.
using Test
using NuriCore
using NuriGeometry
using NuriFlow3D

@testset "NuriFlow3D" begin
    @testset "BDIM 커널" begin
        @test smoothing_kernel_zero(-1.0) == 0.0
        @test smoothing_kernel_zero(1.0) == 1.0
        @test smoothing_kernel_zero(0.0) ≈ 0.5
        @test smoothing_kernel_zero(-3.0) == 0.0
        @test abs(smoothing_kernel_first(1.0)) < 1e-15
        @test abs(smoothing_kernel_first(-1.0)) < 1e-15
        # κ₁(r) = ∫_{−r}^{1} t (1 + cos πt)/2 dt (중점 규칙으로 확인)
        for r in (-0.6, 0.0, 0.3, 0.8)
            n = 20000
            width = (1 + r) / n
            numeric = sum((-r + (q - 0.5) * width) * (1 + cos(pi * (-r + (q - 0.5) * width))) / 2 for q in 1:n) * width
            @test abs(smoothing_kernel_first(r) - numeric) < 1e-8
        end
        # μ₀의 기울기 dμ₀/dr = (1 + cos π r)/2 ≥ 0 (단조)
        values = [smoothing_kernel_zero(r) for r in -1:0.1:1]
        @test all(diff(values) .>= 0)
    end

    @testset "압력 풀이기: 제조해 2차 수렴" begin
        # φ = cos(πx) cos(πy) cos(πz), 단위 정육면체, 모든 경계 ∂φ/∂n = 0.
        # ∇²φ = −3π² φ. 이산식 Aφ = h² ∇²φ.
        errors = Float64[]
        for n in (8, 16, 32)
            grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / n, (n, n, n))
            fraction = ones((array_size(grid)..., 3))
            poisson = MultigridPoisson(grid, fraction)
            source = scalar_field(grid)
            exact = scalar_field(grid)
            for cell in interior_cells(grid)
                x = cell_center(grid, cell)
                exact[cell] = cos(pi * x[1]) * cos(pi * x[2]) * cos(pi * x[3])
                source[cell] = -3 * pi^2 * exact[cell] * grid.h^2
            end
            solution = scalar_field(grid)
            iterations, residual = solve_poisson!(poisson, solution, source; tolerance=1e-12)
            @test residual <= 1e-12
            @test iterations <= 30
            # 상수 차이를 빼고 비교한다.
            shift = sum(solution[cell] - exact[cell] for cell in interior_cells(grid)) / n^3
            push!(errors, maximum(abs(solution[cell] - shift - exact[cell]) for cell in interior_cells(grid)))
        end
        orders = log2.(errors[1:end-1] ./ errors[2:end])
        @test all(orders .> 1.9)
    end

    @testset "닫힌 상자의 경계 유량 = 0, 유출 보정" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.25, (4, 4, 4))
        u = vector_field(grid)
        boundaries = closed_box_boundaries(lid_axis=3, lid_velocity=(1.0, 0.0, 0.0))
        apply_velocity_bc!(u, grid, boundaries, 0.0)
        @test abs(boundary_net_outflow(u, grid)) < 1e-15
        # 뚜껑 접선 속도: 유령 칸과 안쪽 칸의 평균이 1
        cell = CartesianIndex(3, 3, grid.dims[3] + 1)
        ghost = CartesianIndex(3, 3, grid.dims[3] + 2)
        @test 0.5 * (u[cell, 1] + u[ghost, 1]) ≈ 1.0

        inflow = VelocityBC((2.0, 0.0, 0.0))
        channel = DomainBoundaries((inflow, SlipBC(), SlipBC()), (OutflowBC(), SlipBC(), SlipBC()))
        apply_velocity_bc!(u, grid, channel, 0.0)
        @test abs(boundary_net_outflow(u, grid)) < 1e-12
    end

    @testset "자유 흐름 보존 (몸 없음)" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.125, (16, 8, 8))
        inflow = VelocityBC((1.0, 0.0, 0.0))
        channel = DomainBoundaries((inflow, SlipBC(), SlipBC()), (OutflowBC(), SlipBC(), SlipBC()))
        simulation = FlowSimulation(grid, channel; nu=0.01, initial_velocity=(1.0, 0.0, 0.0))
        for n in 1:10
            step!(simulation)
        end
        deviation = maximum(abs(simulation.u[cell, 1] - 1.0) for cell in interior_cells(grid))
        @test deviation < 1e-10
        @test max_divergence(simulation) < 1e-8
    end

    @testset "몸 안 속도 ≈ 0, 발산 ≈ 0, 항력 양수" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.0625, (32, 16, 16))
        sphere = Sphere((0.6, 0.5, 0.5), 0.15)
        inflow = VelocityBC((1.0, 0.0, 0.0))
        channel = DomainBoundaries((inflow, SlipBC(), SlipBC()), (OutflowBC(), SlipBC(), SlipBC()))
        simulation = FlowSimulation(grid, channel; nu=0.01, shape=sphere, initial_velocity=(1.0, 0.0, 0.0))
        for n in 1:30
            step!(simulation)
        end
        center_velocity = velocity_at(simulation, (0.6, 0.5, 0.5))
        @test maximum(abs, center_velocity) < 1e-6
        @test max_divergence(simulation) < 1e-4
        force = control_volume_force(simulation, (0.25, 0.125, 0.125), (1.0, 0.875, 0.875))
        @test force[1] > 0
        # 대칭: 옆 방향 힘은 항력보다 훨씬 작다.
        @test abs(force[2]) < 0.05 * force[1]
        @test abs(force[3]) < 0.05 * force[1]
    end

    @testset "케이스 실행과 자동 설정 기록" begin
        params = Dict{String, Any}(
            "fluid" => Dict{String, Any}("viscosity" => 0.01),
            "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [1.0, 1.0, 1.0]),
            "boundary" => Dict{String, Any}("z_max" => Dict{String, Any}("type" => "wall", "velocity" => [1.0, 0.0, 0.0])),
            "grid" => Dict{String, Any}("cell_size" => 0.125),
            "time" => Dict{String, Any}("end_time" => 0.5),
            "report" => Dict{String, Any}("probes" => Any[Dict{String, Any}("name" => "center", "point" => [0.5, 0.5, 0.5])]),
        )
        result = NuriFlow3D.run_flow3d(params)
        names = [decision.name for decision in result.decisions]
        @test "time.scheme" in names
        @test "time.cfl" in names
        modes = Dict(decision.name => decision.mode for decision in result.decisions)
        @test modes["grid.cell_size"] == :user
        @test modes["time.cfl"] == :auto
        @test result.simulation.grid.dims == (8, 8, 8)
        summary = NuriFlow3D.flow3d_summary(result)
        @test occursin("center_ux", summary)
        @test occursin("[auto] time.cfl", summary)
    end

    @testset "몸이 있는 케이스: 자동 칸 크기, 유입 시작값, 표면 힘" begin
        params = Dict{String, Any}(
            "fluid" => Dict{String, Any}("viscosity" => 0.05),
            "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [2.0, 1.0, 1.0]),
            "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "sphere", "center" => [0.6, 0.5, 0.5], "radius" => 0.2)]),
            "boundary" => Dict{String, Any}(
                "x_min" => Dict{String, Any}("type" => "inflow", "velocity" => [1.0, 0.0, 0.0]),
                "x_max" => "outflow", "y_min" => "slip", "y_max" => "slip", "z_min" => "slip", "z_max" => "slip"),
            "grid" => Dict{String, Any}("cell_size" => "auto"),
            "time" => Dict{String, Any}("end_time" => 0.05),
            "report" => Dict{String, Any}("reference_velocity" => 1.0, "reference_area" => pi * 0.2^2,
                "pressure_differences" => Any[Dict{String, Any}("name" => "front_back", "first" => [0.4, 0.5, 0.5], "second" => [0.8, 0.5, 0.5])]),
        )
        result = NuriFlow3D.run_flow3d(params)
        modes = Dict(decision.name => decision for decision in result.decisions)
        # 지름 0.4 m에 칸 16개 → h 목표 0.025 m, 짧은 변 1 m를 8의 배수 칸 (40)으로 맞춤
        @test modes["grid.cell_size"].mode == :auto
        @test result.simulation.grid.dims == (80, 40, 40)
        @test modes["time.initial"].value == "inflow"
        report = Dict(result.report)
        @test report["force_coefficient_x"] > 0
        @test haskey(report, "front_back")
        # 표면 적분의 겉넓이 = 4πR² (델타 함수 적분 점검, 3% 안)
        _, _, area = surface_force(result.simulation, Sphere((0.6, 0.5, 0.5), 0.2))
        @test abs(area - 4 * pi * 0.2^2) / (4 * pi * 0.2^2) < 0.03
    end
end
