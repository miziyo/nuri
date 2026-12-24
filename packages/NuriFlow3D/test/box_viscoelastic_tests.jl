# 되풀이되는 경계와 점탄성 유체의 시험.

# 두 판 사이의 Oldroyd-B 유체를 갑자기 밀었을 때의 속도 (Waters, King 1970). y는 가운데에서 잰 거리 / 반너비 h.
function waters_king(time, y; acceleration, half_width, solvent, polymer, relaxation)
    total = solvent + polymer
    elasticity = relaxation * total / half_width^2
    share = solvent / total
    speed = 1.5 * (1 - y^2)
    t = time / relaxation
    for k in 1:40
        a = (2k - 1) / 2 * pi * sqrt(elasticity)
        b = (1 + share * a^2) / 2
        c = sqrt(complex(b^2 - a^2))
        # sinh와 cosh의 지수를 exp(−b t)와 먼저 합쳐 넘침을 막는다.
        rise, fall = exp((c - b) * t), exp((-c - b) * t)
        amplitude = real((b - a^2) / c * (rise - fall) / 2 + (rise + fall) / 2)
        speed += 48 * (-1)^k / ((2k - 1) * pi)^3 * cos((2k - 1) * pi * y / 2) * amplitude
    end
    return acceleration * half_width^2 / (3 * total) * speed
end

# `flow` 축으로 밀고 `across` 축에 벽과 대칭면을 둔 관로.
function pushed_channel(flow, across, cells; end_time, options...)
    dims = ntuple(a -> a == across ? cells : 4, 3)
    wall, slip, wrapped = VelocityBC((0.0, 0.0, 0.0)), SlipBC(), PeriodicBC()
    lower = ntuple(a -> a == flow ? wrapped : (a == across ? wall : slip), 3)
    upper = ntuple(a -> a == flow ? wrapped : slip, 3)
    simulation = FlowSimulation(StaggeredGrid((0.0, 0.0, 0.0), 1 / cells, dims), DomainBoundaries(lower, upper);
                                acceleration=ntuple(a -> a == flow ? 5.0 : 0.0, 3), reference_velocity=2.0, options...)
    while simulation.time < end_time
        step!(simulation)
    end
    return simulation
end

@testset "되풀이되는 경계와 점탄성 유체" begin
    @testset "되풀이되는 상자의 압력 풀이: 칸 수 $(dims)" for dims in ((16, 8, 4), (12, 6, 2), (1, 10, 3))
        # 반대쪽 면과 이어진 상자에서 φ를 정하고 b = Aφ를 만든 뒤 되찾는다.
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.1, dims)
        poisson = MultigridPoisson(grid, fill(1.0, array_size(grid)..., 3); periodic_axes=[1, 2])
        exact, source, solution = scalar_field(grid), scalar_field(grid), scalar_field(grid)
        for cell in interior_cells(grid)
            exact[cell] = sin(2 * pi * cell[1] / dims[1] + 0.3) + cos(2 * pi * cell[2] / dims[2]) * cell[3]
        end
        cells = interior_cells(grid)
        exact[cells] .-= sum(exact[cells]) / length(cells)
        NuriFlow3D.apply_operator!(source, poisson.levels[1], exact)
        iterations, _ = solve_poisson!(poisson, solution, source; tolerance=1e-10)
        solution[cells] .-= sum(solution[cells]) / length(cells)
        @test maximum(abs, solution[cells] - exact[cells]) < 1e-8
        @test iterations < 25
    end

    @testset "흘러가며 약해지는 소용돌이 (Taylor–Green): 용매만, 점탄성" begin
        # u = U + a(t) (sin kx' cos ky', −cos kx' sin ky'), x' = x − U t. 작은 a에서 a' = −2 k² ν a − s, s' = (2 k² ν_p a − s) / λ.
        nu, speed, k, amplitude = 0.02, 0.5, 2 * pi, 1e-3
        for polymer in (nothing, PolymerModel(0.05, 0.4))
            errors = map((16, 32)) do cells
                grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / cells, (cells, cells, 2))
                wrapped = (PeriodicBC(), PeriodicBC(), SlipBC())
                vortex(x) = (speed + amplitude * sin(k * x[1]) * cos(k * x[2]), -amplitude * cos(k * x[1]) * sin(k * x[2]), 0.0)
                simulation = FlowSimulation(grid, DomainBoundaries(wrapped, wrapped); nu=nu, reference_velocity=speed, initial_velocity=vortex,
                                            polymer_model=polymer, poisson_tolerance=1e-10)
                run_transient!(simulation; end_time=0.5)
                time = simulation.time
                rates = polymer === nothing ? [-2k^2 * nu 0.0; 0.0 -1.0] :
                                              [-2k^2 * nu -1.0; 2k^2 * polymer.viscosity/polymer.relaxation_time -1 / polymer.relaxation_time]
                expected = (exp(rates * time) * [1.0, 0.0])[1] * amplitude
                worst = 0.0
                for cell in interior_cells(grid)
                    x = NuriFlow3D.face_center(grid, cell, 1)
                    worst = max(worst, abs(simulation.u[cell, 1] - speed - expected * sin(k * (x[1] - speed * time)) * cos(k * x[2])))
                end
                @test simulation.u[2, 5, 2, 1] == simulation.u[cells + 2, 5, 2, 1]
                worst / amplitude
            end
            @test errors[2] < 0.01
            @test errors[1] / errors[2] > 3
        end
    end

    @testset "갑자기 민 점탄성 유체: 축 $(flow), 벽 $(across)" for (flow, across) in ((1, 2), (2, 3), (3, 1))
        solvent, polymer, relaxation = 0.1, 1.0, 5.0
        simulation = pushed_channel(flow, across, 16; end_time=3.0, nu=solvent, polymer_model=PolymerModel(polymer, relaxation))
        for n in 2:17
            y = 1 - (n - 1.5) / 16
            cell = CartesianIndex(ntuple(a -> a == across ? n : 3, 3))
            exact = waters_king(simulation.time, y; acceleration=5.0, half_width=1.0, solvent=solvent, polymer=polymer, relaxation=relaxation)
            @test simulation.u[cell, flow] ≈ exact atol = 0.03
        end
    end

    @testset "정상 관로: 첫째 수직 응력 차 2 ν_p λ γ²" begin
        simulation = pushed_channel(1, 2, 16; end_time=6.0, nu=0.5, polymer_model=PolymerModel(0.5, 0.3))
        for n in (2, 6, 12)
            rate = 5.0 * (1 - (n - 1.5) / 16)
            @test simulation.polymer.normal[3, n, 3, 1] ≈ 2 * 0.5 * 0.3 * rate^2 rtol = 0.02
        end
        @test maximum(abs, simulation.polymer.normal[:, :, :, 2]) < 1e-10
    end

    @testset "케이스 파일과 오류" begin
        params = Dict{String, Any}(
            "fluid" => Dict{String, Any}("viscosity" => 0.5), "polymer" => Dict{String, Any}("viscosity" => 0.5, "relaxation_time" => 0.3),
            "driving" => Dict{String, Any}("acceleration" => [5.0, 0.0, 0.0]),
            "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [0.5, 1.0, 0.25]),
            "boundary" => Dict{String, Any}("x_min" => "periodic", "x_max" => "periodic", "y_max" => "slip", "z_min" => "slip", "z_max" => "slip"),
            "grid" => Dict{String, Any}("cell_size" => 0.125), "time" => Dict{String, Any}("mode" => "transient", "end_time" => 0.5),
            "report" => Dict{String, Any}("probes" => [Dict{String, Any}("name" => "center", "point" => [0.2, 1.0, 0.1])]),
            "output" => Dict{String, Any}("history" => "center.csv"))
        folder = mktempdir()
        report = Dict(NuriFlow3D.run_flow3d(params; base_directory=folder).report)
        rows = readlines(joinpath(folder, "center.csv"))
        @test rows[1] == "time_s,center_ux_m_s,center_uy_m_s,center_uz_m_s"
        @test parse(Float64, split(rows[end], ",")[2]) ≈ report["center_ux"]
        @test report["center_ux"] > 1
        changed(edit) = (copied = deepcopy(params); edit(copied); copied)
        for edit in (table -> table["boundary"]["x_max"] = "slip", table -> delete!(table["polymer"], "viscosity"), table -> table["polymer"]["relaxation_time"] = -1.0,
                     table -> table["driving"]["acceleration"] = [5.0], table -> table["grid"]["type"] = "octree", table -> delete!(table, "driving"),
                     table -> table["geometry"] = Dict{String, Any}("shapes" => [Dict{String, Any}("type" => "sphere", "center" => [0.25, 0.5, 0.1], "radius" => 0.1)]))
            @test_throws ArgumentError NuriFlow3D.run_flow3d(changed(edit))
        end
        octree = changed(table -> (table["grid"]["type"] = "octree"; delete!(table, "polymer"); delete!(table, "driving")))
        @test_throws "periodic" NuriFlow3D.run_flow3d(octree)
    end
end
