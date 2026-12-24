# 움직이는 몸과 멈춘 몸을 함께 푸는 시험.

@testset "도는 몸과 멈춘 몸: 계수는 두 몸을 합친 형상과 같고 몸이 떠난 자리는 되돌아온다" begin
    grid = StaggeredGrid((-0.5, -0.5, 0.0), 0.05, (20, 20, 2))
    blade = Box((0.0, 0.0, 0.0), (0.5, 0.12, 1.0))
    wall = ShapeDifference(Box((0.0, 0.0, 0.0), (2.0, 2.0, 1.0)), Cylinder((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.42, 2.0))
    motion = RigidMotion(; center=(0.0, 0.0, 0.0), angular_velocity=(0.0, 0.0, 1.0))
    fixed = FixedBody(grid, wall)
    body = measure_body(grid, wall)
    region = update_moving_body!(body, grid, MovingShape(blade, motion, 0.0), CartesianIndices((1:0, 1:0, 1:0)), fixed)
    for time in (0.4, 1.3)
        moving = MovingShape(blade, motion, time)
        region = update_moving_body!(body, grid, moving, region, fixed)
        together = measure_body(grid, ShapeUnion(moving, wall))
        @test body.fluid_fraction ≈ together.fluid_fraction atol = 1e-12
        @test body.first_moment ≈ together.first_moment atol = 1e-12
        # 날개 안의 속도는 강체 회전, 벽 안의 속도는 0
        inside = findfirst(cell -> signed_distance(moving, face_center(grid, cell, 2)) < -0.03, NuriFlow3D.interior_cells(grid))
        cell = NuriFlow3D.interior_cells(grid)[inside]
        @test body.body_velocity[cell, 2] ≈ face_center(grid, cell, 2)[1]
        @test all(body.body_velocity[corner, 1] == 0 for corner in (CartesianIndex(2, 2, 2), CartesianIndex(21, 21, 2)))
    end
end

# 두 원통 사이의 흐름 (Taylor–Couette): 안쪽 원통만 돈다. 정상 해 u_θ = A r + B/r는 층류이면 정확하다.
function couette_case(cell_size)
    return Dict{String, Any}(
        "fluid" => Dict{String, Any}("viscosity" => 0.05),
        "domain" => Dict{String, Any}("lower" => [-0.6, -0.6, 0.0], "upper" => [0.6, 0.6, 2 * cell_size]),
        "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "cylinder", "center" => [0.0, 0.0, 0.0], "axis" => [0.0, 0.0, 1.0], "radius" => 0.2, "length" => 1.0)]),
        "fixed_geometry" => Dict{String, Any}("shapes" => Any[
            Dict{String, Any}("type" => "box", "center" => [0.0, 0.0, 0.0], "size" => [2.0, 2.0, 1.0]),
            Dict{String, Any}("type" => "cylinder", "operation" => "difference", "center" => [0.0, 0.0, 0.0], "axis" => [0.0, 0.0, 1.0], "radius" => 0.5, "length" => 2.0)]),
        "motion" => Dict{String, Any}("center" => [0.0, 0.0, 0.0], "angular_velocity" => [0.0, 0.0, 1.0]),
        "boundary" => Dict{String, Any}("z_min" => "slip", "z_max" => "slip"),
        "grid" => Dict{String, Any}("cell_size" => cell_size),
        "time" => Dict{String, Any}("end_time" => 1.0, "cfl" => 0.5),
        "report" => Dict{String, Any}("force_box_margin" => 1))
end

# 속도의 가장 큰 오차 (안쪽 벽 속도로 나눈 값)와 모멘트의 상대 오차.
function couette_errors(cell_size; output=Dict{String, Any}(), base_directory=".")
    inner, outer, viscosity, rate = 0.2, 0.5, 0.05, 1.0
    params = merge(couette_case(cell_size), Dict{String, Any}("output" => output))
    result = run_flow3d(params; base_directory=base_directory)
    slope = -rate * inner^2 / (outer^2 - inner^2)
    strength = rate * inner^2 * outer^2 / (outer^2 - inner^2)
    speed_error = maximum(Iterators.product((0.25, 0.3, 0.35, 0.4, 0.45), (0.0, 0.3, 0.8, 2.0))) do (radius, angle)
        velocity = velocity_at(result.simulation, (radius * cos(angle), radius * sin(angle), cell_size))
        abs(velocity[2] * cos(angle) - velocity[1] * sin(angle) - (slope * radius + strength / radius)) / (rate * inner)
    end
    exact_torque = -4 * pi * viscosity * strength * 2 * cell_size
    return speed_error, Dict(result.report)["torque_N_m"] / exact_torque - 1, result
end

@testset "두 원통 사이의 흐름: 속도와 모멘트의 오차가 칸 크기에 비례해 준다" begin
    directory = mktempdir()
    coarse_speed, coarse_torque, result = couette_errors(0.05; output=Dict{String, Any}("history" => "history.csv"), base_directory=directory)
    fine_speed, fine_torque, _ = couette_errors(0.025)
    @test fine_speed < 0.05
    @test abs(fine_torque) < 0.08
    @test fine_speed < 0.65 * coarse_speed
    @test abs(fine_torque) < 0.65 * abs(coarse_torque)
    lines = readlines(joinpath(directory, "history.csv"))
    @test lines[1] == "time_s,force_x_N,force_y_N,force_z_N,torque_N_m"
    @test length(lines) == result.run_status.steps + 1
end

@testset "도는 몸의 상자: 축을 따라서는 늘어나지 않는다" begin
    blade = Box((0.1, 0.0, 0.3), (0.6, 0.2, 1.0))
    motion = RigidMotion(; center=(0.0, 0.0, 0.0), angular_velocity=(0.0, 0.0, 2.0))
    box = bounding_box(MovingShape(blade, motion, 0.7))
    radius = hypot(0.4, 0.1)
    @test all(box.lo .≈ (-radius, -radius, -0.2))
    @test all(box.hi .≈ (radius, radius, 0.8))
end

@testset "멈춘 몸을 쓸 수 없는 케이스는 까닭을 알린다" begin
    still = couette_case(0.05)
    delete!(still, "motion")
    @test_throws "needs a moving body" run_flow3d(still)
    octree = couette_case(0.05)
    octree["grid"]["type"] = "octree"
    @test_throws "[fixed_geometry] is not available" run_flow3d(octree)
    wide = couette_case(0.05)
    wide["report"] = Dict{String, Any}("force_box_margin" => 5)
    @test_throws "[fixed_geometry] reaches into the box" run_flow3d(wide)
end
