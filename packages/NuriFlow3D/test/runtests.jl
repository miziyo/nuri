# NuriFlow3D 단위 테스트: 커널, 압력 풀이기, 경계 조건, 자유 흐름 보존, 몸 주위 흐름, CLI 케이스.
using Test
using NuriCore
using NuriGeometry
using NuriFlow3D
import NuriGrid3D

include("oscillation_tests.jl")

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

    @testset "벽 옆의 마찰: 2차식인 속도에서 정확하다" begin
        # 두 벽 (z = 0, 1) 사이의 u = z (1 − z) + 0.3 z. 위 벽은 0.3으로 움직인다. 벽의 기울기는 1.3과 −0.7이다.
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.25, (4, 4, 4))
        profile(z) = z * (1 - z) + 0.3 * z
        still, moving = VelocityBC((0.0, 0.0, 0.0)), VelocityBC((0.3, 0.0, 0.0))
        wall_slopes(lower, upper) = begin
            u = vector_field(grid)
            for cell in CartesianIndices(size(u)[1:3])
                u[cell, 1] = profile(face_center(grid, cell, 1)[3])
            end
            apply_velocity_bc!(u, grid, DomainBoundaries((PeriodicBC(), SlipBC(), lower), (PeriodicBC(), SlipBC(), upper)), 0.0)
            return ((u[3, 3, 2, 1] - u[3, 3, 1, 1]) / grid.h, (u[3, 3, 6, 1] - u[3, 3, 5, 1]) / grid.h, u[3, 3, 1, 1] + u[3, 3, 2, 1])
        end
        lower_slope, upper_slope, _ = wall_slopes(still, moving)
        @test lower_slope ≈ 1.3
        @test upper_slope ≈ -0.7
        # 유체가 지나는 면에서는 면의 평균이 정한 속도다.
        @test wall_slopes(VelocityBC((0.1, 0.0, 0.2)), moving)[3] ≈ 2 * 0.1
    end

    @testset "닫힌 상자의 경계 유량 = 0, 유출 보정" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.25, (4, 4, 4))
        u = vector_field(grid)
        boundaries = closed_box_boundaries(lid_axis=3, lid_velocity=(1.0, 0.0, 0.0))
        apply_velocity_bc!(u, grid, boundaries, 0.0)
        @test abs(boundary_net_outflow(u, grid)) < 1e-15
        # 뚜껑 접선 속도: 유령 칸과 안쪽 두 칸을 지나는 2차식의 뚜껑 자리 값이 1
        ghost, first_cell, second_cell = (u[3, 3, grid.dims[3] + layer, 1] for layer in (2, 1, 0))
        @test (3 * ghost + 6 * first_cell - second_cell) / 8 ≈ 1.0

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

    @testset "정해진 강체 운동: 운동학" begin
        motion = RigidMotion(; center=(0.5, 0.5, 0.5), velocity=(0.1, 0.0, 0.0), amplitude=(0.0, 0.02, 0.0),
                             frequency_hz=2.0, angular_velocity=(0.0, 0.0, 3.0))
        t = 0.37
        # 몸 좌표 ↔ 공간 좌표: 몸 위 점 X를 시간에 따라 따라가면 속도가 V(x, t)와 같다 (중심 차분).
        body_point = (0.7, 0.45, 0.52)
        function spatial_point(time)
            # X = c₀ + Rᵀ (x − c₀ − s)를 x에 대해 푼다: 뉴턴 반복 대신 회전을 직접 적용한다.
            displacement = body_displacement(motion, time)
            relative = ntuple(a -> body_point[a] - motion.center[a], 3)
            rotated = NuriFlow3D.rotate_about(relative, (0.0, 0.0, 1.0), 3.0 * time)
            return ntuple(a -> motion.center[a] + displacement[a] + rotated[a], 3)
        end
        x = spatial_point(t)
        back = body_frame_point(motion, x, t)
        @test maximum(abs.(back .- body_point)) < 1e-12
        step = 1e-6
        numeric = (spatial_point(t + step) .- spatial_point(t - step)) ./ (2 * step)
        @test maximum(abs.(numeric .- body_point_velocity(motion, x, t))) < 1e-7
        # s̈ = −(2πf)² A sin(2πft)
        numeric_acceleration = (body_translation_velocity(motion, t + step) .- body_translation_velocity(motion, t - step)) ./ (2 * step)
        @test maximum(abs.(numeric_acceleration .- body_acceleration(motion, t))) < 1e-5
        # 움직이는 구의 부호 거리
        sphere = Sphere((0.5, 0.5, 0.5), 0.2)
        moving = MovingShape(sphere, motion, t)
        center_now = (0.5, 0.5, 0.5) .+ body_displacement(motion, t)
        @test abs(signed_distance(moving, center_now)) - 0.2 < 1e-12
        @test_throws ArgumentError RigidMotion(; center=(0.0, 0.0, 0.0), amplitude=(1.0, 0.0, 0.0))
        # 표본 64개가 진동 주기와 맞물려 모두 sin = 0에 떨어져도 휩쓴 상자는 진동 끝점을 덮는다.
        aliased = RigidMotion(; center=(0.5, 0.5, 0.5), amplitude=(0.0, 0.1, 0.0), frequency_hz=32.0)
        swept = NuriFlow3D.swept_bounding_box(sphere, aliased, 0.0, 1.0; samples=64)
        @test swept.hi[2] >= 0.5 + 0.2 + 0.1 - 1e-12
        @test swept.lo[2] <= 0.5 - 0.2 - 0.1 + 1e-12
    end

    @testset "몸과 함께 흐르는 균일 흐름: 흐름이 바뀌지 않고 힘 ≈ 0" begin
        # 유입 U와 같은 속도로 몸이 움직이면 (갈릴레이 변환) 균일 흐름 u = U가 해다.
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.0625, (32, 16, 16))
        sphere = Sphere((0.6, 0.5, 0.5), 0.15)
        inflow = VelocityBC((1.0, 0.0, 0.0))
        channel = DomainBoundaries((inflow, SlipBC(), SlipBC()), (OutflowBC(), SlipBC(), SlipBC()))
        motion = RigidMotion(; center=(0.6, 0.5, 0.5), velocity=(1.0, 0.0, 0.0))
        simulation = FlowSimulation(grid, channel; nu=0.01, shape=sphere, motion=motion, initial_velocity=(1.0, 0.0, 0.0))
        recorder = TransientForceRecorder(simulation, (0.25, 0.125, 0.125), (1.75, 0.875, 0.875))
        run_transient!(simulation; end_time=0.3, recorder=recorder)
        @test maximum(abs.(view(simulation.u, 2:33, 2:17, 2:17, 1) .- 1.0)) < 1e-6
        @test maximum(abs, view(simulation.u, :, :, :, 2)) < 1e-6
        @test maximum(abs(force[1]) for force in recorder.forces) < 1e-4
        # 몸이 옮겨 간 자리: 계수가 새 위치를 따른다.
        center_now = (0.9, 0.5, 0.5)
        cell = CartesianIndex(round(Int, 0.9 / 0.0625) + 2, 10, 10)
        @test simulation.body.fluid_fraction[cell, 1] < 0.01
    end

    @testset "제자리 회전하는 구: 몸 안 속도는 강체 회전, 모멘트는 회전을 막는 방향" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.0625, (16, 16, 16))
        sphere = Sphere((0.5, 0.5, 0.5), 0.2)
        boundaries = DomainBoundaries((SlipBC(), SlipBC(), SlipBC()), (SlipBC(), SlipBC(), SlipBC()))
        motion = RigidMotion(; center=(0.5, 0.5, 0.5), angular_velocity=(0.0, 0.0, 2.0))
        simulation = FlowSimulation(grid, boundaries; nu=0.1, shape=sphere, motion=motion, reference_velocity=0.4)
        for n in 1:20
            step!(simulation)
        end
        # 중심에서 x로 0.1 떨어진 점의 속도 ≈ Ω × r = (0, 0.2, 0)
        inside = velocity_at(simulation, (0.6, 0.5, 0.5))
        @test abs(inside[2] - 0.2) < 0.01
        moment = surface_moment(simulation, MovingShape(sphere, motion, simulation.time), (0.5, 0.5, 0.5))
        @test moment[3] < 0
        @test abs(moment[1]) < 0.05 * abs(moment[3])
        @test max_divergence(simulation) < 1e-4
    end

    @testset "진동 통계: 최댓값, 최솟값, 진동수" begin
        times = collect(0:0.001:3)
        values = [0.5 + 2 * sin(2 * pi * 1.7 * t) for t in times]
        statistics = oscillation_statistics(times, values; start_time=0.5)
        @test abs(statistics.maximum - 2.5) < 1e-3
        @test abs(statistics.minimum + 1.5) < 1e-3
        @test abs(statistics.frequency_hz - 1.7) < 1e-3
    end

    @testset "횡력 진동수의 반올림 한계" begin
        times = collect(0:0.001:3)
        table = Dict("reference_length" => 2.0, "reference_velocity" => 4.0)
        # 진동 구의 극값으로 교차가 반복되는 기록을 만든다.
        noise = [(-17.4684, isodd(i) ? -2.25594e-15 : 2.50469e-15, 0.0) for i in eachindex(times)]
        signal = [(0.0, 1e-30 * sinpi(3.4t), 1e-20) for t in times]
        signal[1] = (1.0, 0.0, 0.0)
        recorder = (; times, forces=noise, surface_times=times, surface_forces=signal)
        function measure(method, scale, start)
            report = Pair{String, Float64}[]
            return Dict(NuriFlow3D.push_transient_report!(report, recorder, table, scale, method, start))
        end
        @test isfinite(oscillation_statistics(times, getindex.(noise, 2)).frequency_hz)
        for scale in (nothing, 1e-20)
            quiet = measure("control_volume", scale, 0.5)
            @test isnan(quiet["frequency_y_hz"])
            @test isnan(quiet["strouhal_y"])
            @test quiet["force_y_N"] == noise[end][2]
            active = measure("surface", scale, 0.5)
            @test abs(active["frequency_y_hz"] - 1.7) < 1e-3
            @test abs(active["strouhal_y"] - 0.85) < 1e-3
            @test isnan(measure("surface", scale, 0.0)["frequency_y_hz"])
        end
    end

    @testset "비정상 케이스: 사인 유입, 힘 기록과 CSV" begin
        directory = mktempdir()
        params = Dict{String, Any}(
            "fluid" => Dict{String, Any}("viscosity" => 0.01),
            "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [2.0, 1.0, 1.0]),
            "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "sphere", "center" => [0.6, 0.5, 0.5], "radius" => 0.2)]),
            "boundary" => Dict{String, Any}(
                "x_min" => Dict{String, Any}("type" => "inflow_parabolic", "peak_velocity" => 1.0,
                    "time_profile" => Dict{String, Any}("type" => "sine", "frequency_hz" => 1.0)),
                "x_max" => "outflow"),
            "grid" => Dict{String, Any}("cell_size" => 0.125),
            "time" => Dict{String, Any}("mode" => "transient", "end_time" => 0.1, "initial" => "rest"),
            "report" => Dict{String, Any}("reference_velocity" => 1.0, "reference_area" => pi * 0.2^2, "reference_length" => 0.4),
            "output" => Dict{String, Any}("history" => "history.csv"),
        )
        result = NuriFlow3D.run_flow3d(params; base_directory=directory)
        report = Dict(result.report)
        @test haskey(report, "force_coefficient_x_max")
        @test haskey(report, "strouhal_y")
        @test haskey(report, "frequency_y_crossings")
        @test haskey(report, "frequency_y_coverage")
        @test haskey(report, "frequency_y_longest_gap_periods")
        @test haskey(report, "frequency_y_period_cv")
        @test report["force_coefficient_x_max"] > 0
        @test length(result.history.times) == result.run_status.steps
        lines = readlines(joinpath(directory, "history.csv"))
        @test startswith(lines[1], "time_s,force_x_N")
        @test length(lines) == result.run_status.steps + 1
        # 사인 유입: t = 1/4 주기 앞에서는 유입이 시간에 비례해 커진다.
        profile = ParabolicChannelProfile(1, (0.0, 0.0, 0.0), (2.0, 1.0, 1.0), 1.0, NuriFlow3D.SineFactor(1.0))
        @test abs(profile((0.0, 0.5, 0.5), 0.25)[1] - 1.0) < 1e-12
        @test abs(profile((0.0, 0.5, 0.5), 0.0)[1]) < 1e-12
        # 2D 포물선: 한 축만
        flat = ParabolicChannelProfile(1, (0.0, 0.0, 0.0), (2.0, 1.0, 1.0), 1.5, NuriFlow3D.SteadyFactor(), [2])
        @test abs(flat((0.0, 0.5, 0.1), 0.0)[1] - 1.5) < 1e-12
    end

    @testset "옥트리 격자: 칸과 면" begin
        tree = NuriGrid3D.Octree((0.0, 0.0, 0.0), 0.25, (4, 4, 4))
        refine_near_body(tree, Sphere((0.5, 0.5, 0.5), 0.2); max_level=2, band_cells=1)
        mesh = OctreeFlowMesh(tree)
        @test abs(sum(mesh.volumes) - 1.0) < 1e-12
        @test minimum(mesh.sizes) ≈ 0.0625
        # 칸마다 각 축 양쪽 면 넓이의 합 = h² (굵은 칸 쪽 면은 가는 칸 면 4개)
        largest_gap = 0.0
        for c in 1:cell_count(mesh)
            covered = zeros(3, 2)
            for (f, side) in mesh.cell_faces[c]
                covered[mesh.face_axis[f], side < 0 ? 1 : 2] += mesh.face_area[f]
            end
            largest_gap = max(largest_gap, maximum(abs.(covered .- mesh.sizes[c]^2)))
        end
        @test largest_gap < 1e-12
        @test locate_cell(mesh, (0.5, 0.5, 0.5)) == locate_cell(mesh, mesh.centers[locate_cell(mesh, (0.5, 0.5, 0.5))])
    end

    @testset "옥트리 압력 풀이기: 제조해 수렴" begin
        errors = Float64[]
        for base in (8, 16, 32)
            tree = NuriGrid3D.Octree((0.0, 0.0, 0.0), 1.0 / base, (base, base, base))
            refine_near_body(tree, Sphere((0.5, 0.5, 0.5), 0.2); max_level=1, band_cells=1)
            mesh = OctreeFlowMesh(tree)
            poisson = OctreePoisson(mesh, ones(face_count(mesh)))
            exact = [cos(pi * x[1]) * cos(pi * x[2]) * cos(pi * x[3]) for x in mesh.centers]
            source = [-3 * pi^2 * exact[c] * mesh.volumes[c] for c in 1:cell_count(mesh)]
            solution = zeros(cell_count(mesh))
            iterations, residual = solve_octree_poisson!(poisson, solution, source; tolerance=1e-12 * minimum(mesh.volumes))
            @test residual <= 1e-12 * minimum(mesh.volumes)
            @test iterations < 150
            shift = sum(solution .- exact) / length(exact)
            push!(errors, maximum(abs.(solution .- shift .- exact)))
        end
        # 굵은·가는 칸 경계의 단순 플럭스 (중심 거리 0.75 h_c)는 그 면에서 1차라 전체 차수는 1과 2 사이다.
        orders = log2.(errors[1:end-1] ./ errors[2:end])
        @test all(orders .> 1.2)
    end

    @testset "옥트리 유동: 굵은 유입 면의 유량과 QUICK 면값" begin
        # 변마다 4칸뿐인 정사각 관로에 포물선 유입: 유량 = U_m (2/3)² H². 면 중심값만 쓰면 6.3% 크다.
        width = 0.4
        mesh = OctreeFlowMesh(NuriGrid3D.Octree((0.0, 0.0, 0.0), width / 4, (8, 4, 4)))
        profile = ParabolicChannelProfile(1, (0.0, 0.0, 0.0), (0.8, width, width), 1.5, NuriFlow3D.SteadyFactor(), [2, 3])
        wall = VelocityBC((0.0, 0.0, 0.0))
        channel = DomainBoundaries((VelocityBC(profile), wall, wall), (OutflowBC(), wall, wall))
        simulation = OctreeFlowSimulation(mesh, channel; nu=0.01)
        inflow_faces = [f for f in 1:face_count(mesh) if mesh.face_axis[f] == 1 && mesh.face_lower[f] == 0]
        flow_rate = sum(simulation.face_velocity[f] * mesh.face_area[f] for f in inflow_faces)
        @test abs(flow_rate / (1.5 * (2 / 3)^2 * width^2) - 1) < 1e-12
        # QUICK: 크기가 같은 칸, u_x = 1로 나르는 u_y = x³. 면값 차이 (φ_{i+½} − φ_{i−½})/h를 균일 격자 식과 비교한다.
        h = 0.1
        row = OctreeFlowMesh(NuriGrid3D.Octree((0.0, 0.0, 0.0), h, (10, 2, 2)))
        inflow = VelocityBC((1.0, 0.0, 0.0))
        open_channel = DomainBoundaries((inflow, SlipBC(), SlipBC()), (OutflowBC(), SlipBC(), SlipBC()))
        nu = 1e-3
        carried = OctreeFlowSimulation(row, open_channel; nu=nu, initial_velocity=(1.0, 0.0, 0.0))
        field = [d == 1 ? 1.0 : (d == 2 ? row.centers[c][1]^3 : 0.0) for c in 1:cell_count(row), d in 1:3]
        rate = NuriFlow3D.octree_momentum_rhs!(zeros(cell_count(row), 3), carried, field, 0.0)
        quick(x) = (6 * x^3 + 3 * (x + h)^3 - (x - h)^3) / 8
        largest_gap = 0.0
        for c in 1:cell_count(row)
            x = row.centers[c][1]
            if 3 * h < x < 7 * h
                diffusion = nu * ((x + h)^3 - 2 * x^3 + (x - h)^3) / h^2
                largest_gap = max(largest_gap, abs(rate[c, 2] - (diffusion - (quick(x) - quick(x - h)) / h)))
            end
        end
        @test largest_gap < 1e-10
    end

    @testset "옥트리 유동: 정상 해는 시간 간격과 무관하다" begin
        # 얇은 관로 안 원기둥 (지름에 칸 6개, Re 15). 전에는 CFL 0.5와 0.125의 항력이 9% 달랐다 (작업 107c).
        h = 0.05
        drags = Float64[]
        for cfl in (0.5, 0.125)
            params = Dict{String, Any}(
                "fluid" => Dict{String, Any}("viscosity" => 0.02),
                "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [2.0, 1.0, 2 * h]),
                "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "cylinder",
                    "center" => [0.6, 0.5, h], "axis" => [0.0, 0.0, 1.0], "radius" => 0.15, "length" => 4.0)]),
                "boundary" => Dict{String, Any}(
                    "x_min" => Dict{String, Any}("type" => "inflow", "velocity" => [1.0, 0.0, 0.0]),
                    "x_max" => "outflow", "y_min" => "slip", "y_max" => "slip", "z_min" => "slip", "z_max" => "slip"),
                "grid" => Dict{String, Any}("type" => "octree", "cell_size" => h, "levels" => 1),
                "time" => Dict{String, Any}("end_time" => 2.0, "cfl" => cfl, "steady_tolerance" => 1e-9),
                "report" => Dict{String, Any}("reference_velocity" => 1.0, "reference_area" => 0.3 * 2 * h),
            )
            result = NuriFlow3D.run_flow3d(params)
            push!(drags, Dict(result.report)["force_coefficient_x"])
        end
        @test abs(drags[2] / drags[1] - 1) < 0.01
    end

    @testset "칸 수 자동 선택과 경고" begin
        hours = Dict(16 => 0.1, 24 => 0.4, 32 => 1.0)
        measured = Int[]
        hours_for = function (across)
            push!(measured, across)
            return hours[across]
        end
        @test NuriFlow3D.choose_cells_across(hours_for, 2.0) == (32, 1.0, nothing)
        @test NuriFlow3D.choose_cells_across(hours_for, 0.5) == (24, 0.4, (32, 1.0))
        @test NuriFlow3D.choose_cells_across(hours_for, 0.2) == (16, 0.1, (24, 0.4))
        empty!(measured)
        empty!(measured)
        @test NuriFlow3D.choose_cells_across(hours_for, 0.01) == (16, 0.1, (24, 0.4))
        @test !(32 in measured)    # 24개가 한계를 넘으면 32개 격자는 만들지 않는다
        # 24개가 16개보다 빠른 경우 (먼 칸이 많은 영역): 한계 안인 24개를 고른다
        hours[16] = 0.6
        @test NuriFlow3D.choose_cells_across(hours_for, 0.5) == (24, 0.4, (32, 1.0))
        @test NuriFlow3D.duration_text(0.001) == "4초"
        @test NuriFlow3D.duration_text(0.2) == "12분"
        @test NuriFlow3D.duration_text(3.24) == "3.2시간"

        small_case = function (grid)
            return Dict{String, Any}(
                "fluid" => Dict{String, Any}("viscosity" => 0.05),
                "domain" => Dict{String, Any}("lower" => [-1.0, -1.0, -1.0], "upper" => [2.0, 1.0, 1.0]),
                "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "sphere", "center" => [0.0, 0.0, 0.0], "radius" => 0.2)]),
                "boundary" => Dict{String, Any}("x_min" => Dict{String, Any}("type" => "inflow", "velocity" => [1.0, 0.0, 0.0]), "x_max" => "outflow",
                    "y_min" => "slip", "y_max" => "slip", "z_min" => "slip", "z_max" => "slip"),
                "grid" => merge(Dict{String, Any}("type" => "octree"), grid),
                "time" => Dict{String, Any}("mode" => "transient", "end_time" => 0.01),
            )
        end
        decisions_of = params -> Dict(d.name => d for d in NuriFlow3D.run_flow3d(params).decisions)
        # 시간이 넉넉하면 32개, 경고 없음
        fine = decisions_of(small_case(Dict{String, Any}("max_hours" => 10.0)))
        @test fine["grid.cells_across_body"].value == 32
        @test fine["grid.cell_size"].value ≈ 0.4 / 32
        @test fine["grid.levels"].value == 4
        @test occursin("예상 계산 시간", fine["grid.cells_across_body"].reason)
        @test !haskey(fine, "grid.resolution")
        # 한계가 아주 짧으면 16개, 경고 있음
        coarse = decisions_of(small_case(Dict{String, Any}("max_hours" => 1e-9)))
        @test coarse["grid.cells_across_body"].value == 16
        @test coarse["grid.levels"].value == 3
        @test startswith(coarse["grid.resolution"].reason, "경고")
        # 사용자가 적은 값은 그대로 쓴다
        given = decisions_of(small_case(Dict{String, Any}("cells_across_body" => 8, "levels" => 2)))
        @test given["grid.cells_across_body"].mode == :user
        @test given["grid.cell_size"].value ≈ 0.4 / 8
        @test given["grid.levels"].value == 2
        @test occursin("3 % 넘게", given["grid.resolution"].reason)
        sized = decisions_of(small_case(Dict{String, Any}("cell_size" => 0.05)))
        @test sized["grid.cell_size"].mode == :user
        @test sized["grid.cell_size"].value == 0.05
        @test !haskey(sized, "grid.cells_across_body")
        for bad in (Dict{String, Any}("cells_across_body" => 0), Dict{String, Any}("max_hours" => 0.0), Dict{String, Any}("cell_size" => -0.1))
            @test_throws ArgumentError NuriFlow3D.run_flow3d(small_case(bad))
        end
        # 균일 격자: 자동 칸 수는 그대로 16이고 경고를 남긴다
        uniform = decisions_of(small_case(Dict{String, Any}("type" => "uniform", "cell_size" => 0.05)))
        @test startswith(uniform["grid.resolution"].reason, "경고")
    end

    @testset "옥트리 유동: 자유 흐름 보존, 몸 주위 정상 흐름 케이스" begin
        tree = NuriGrid3D.Octree((0.0, 0.0, 0.0), 0.25, (8, 4, 4))
        refine_box!(tree, (0.5, 0.25, 0.25), (1.0, 0.75, 0.75); level=1)
        mesh = OctreeFlowMesh(tree)
        inflow = VelocityBC((1.0, 0.0, 0.0))
        channel = DomainBoundaries((inflow, SlipBC(), SlipBC()), (OutflowBC(), SlipBC(), SlipBC()))
        simulation = OctreeFlowSimulation(mesh, channel; nu=0.01, initial_velocity=(1.0, 0.0, 0.0))
        for n in 1:10
            step!(simulation)
        end
        @test maximum(abs.(simulation.u[:, 1] .- 1.0)) < 1e-10
        @test maximum(abs, simulation.u[:, 2]) < 1e-10
        params = Dict{String, Any}(
            "fluid" => Dict{String, Any}("viscosity" => 0.05),
            "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [2.0, 1.0, 1.0]),
            "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "sphere", "center" => [0.6, 0.5, 0.5], "radius" => 0.2)]),
            "boundary" => Dict{String, Any}(
                "x_min" => Dict{String, Any}("type" => "inflow", "velocity" => [1.0, 0.0, 0.0]),
                "x_max" => "outflow", "y_min" => "slip", "y_max" => "slip", "z_min" => "slip", "z_max" => "slip"),
            "grid" => Dict{String, Any}("type" => "octree", "cell_size" => 0.05, "levels" => 2),
            "time" => Dict{String, Any}("end_time" => 0.3),
            "report" => Dict{String, Any}("reference_velocity" => 1.0, "reference_area" => pi * 0.2^2,
                "pressure_differences" => Any[Dict{String, Any}("name" => "front_back", "first" => [0.4, 0.5, 0.5], "second" => [0.8, 0.5, 0.5])]),
        )
        result = NuriFlow3D.run_flow3d(params)
        report = Dict(result.report)
        @test report["force_coefficient_x"] > 0
        @test report["front_back"] > 0
        # 몸 근처만 가는 칸: 같은 h의 균일 격자 (40 × 20 × 20 = 16 000칸)보다 적다.
        @test report["cells"] < 16000
        @test occursin("octree", NuriFlow3D.flow3d_summary(result))
        # 옥트리는 검사 체적 힘만, VTK 출력은 아직 없다: 조용히 무시하지 않고 오류를 낸다.
        surface_params = deepcopy(params)
        surface_params["report"]["force_method"] = "surface"
        @test_throws ArgumentError NuriFlow3D.run_flow3d(surface_params)
        vtk_params = deepcopy(params)
        vtk_params["output"] = Dict{String, Any}("vtk" => "flow.vtk")
        @test_throws ArgumentError NuriFlow3D.run_flow3d(vtk_params)
    end
end

include("fixed_body_tests.jl")
include("cut_body_tests.jl")
include("thin_grid_tests.jl")
include("box_heat_tests.jl")
include("box_material_tests.jl")
include("box_viscoelastic_tests.jl")
include("free_surface_tests.jl")
include("tank_motion_tests.jl")
include("compressible_tests.jl")
include("zone_heat_tests.jl")
include("internal_flow_tests.jl")
include("internal_turbulence_tests.jl")
include("implicit_march_tests.jl")
include("refined_walls_tests.jl")
include("implicit_heat_tests.jl")
include("shear_stress_tests.jl")
include("rotating_zone_tests.jl")
include("internal_octree_tests.jl")
include("internal_heat_tests.jl")
include("heat_volume_tests.jl")
include("mean_heat_tests.jl")
include("internal_buoyancy_tests.jl")
include("internal_radiation_tests.jl")
include("internal_porosity_tests.jl")
include("internal_sampling_tests.jl")
include("internal_transient_tests.jl")
