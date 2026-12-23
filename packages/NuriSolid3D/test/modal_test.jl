# 고유 진동 시험: 고윳값 풀이, 질량 행렬, 이론 진동수, 강체 모드, 하중을 받는 상태, 케이스 파일.
module ModalTest

using Test
using LinearAlgebra
using SparseArrays
using NuriCore
using NuriGeometry
using NuriSolid3D

const STEEL = LinearElastic(200e9, 0.3; density_kg_m3=7800.0)
const BLOCK = Box((0.5, 0.4, 0.3), (1.0, 0.8, 0.6))
const ALL_FACES = ("x_min", "x_max", "y_min", "y_max", "z_min", "z_max")

# 여섯 면의 법선 방향만 잡은 상자. 진동수는 전단파와 압축파 속도로 정확히 정해진다.
function roller_problem(mesh)
    supports = [FixedSupport(face_quadrature(mesh, bounding_face(BLOCK, name)), [(k + 1) ÷ 2], (0.0, 0.0, 0.0))
                for (k, name) in enumerate(ALL_FACES)]
    return SolidProblem(mesh, STEEL; supports=supports)
end

clamped(mesh, shape) = [FixedSupport(face_quadrature(mesh, bounding_face(shape, "x_min")), [1, 2, 3], (0.0, 0.0, 0.0))]

@testset "고유 진동" begin
    @testset "고윳값 풀이: 밀집 행렬 풀이와 비교, 겹친 고윳값, 질량이 없는 자유도" begin
        line(n) = spdiagm(0 => fill(2.0, n), 1 => fill(-1.0, n - 1), -1 => fill(-1.0, n - 1))
        unit(n) = sparse(1.0I, n, n)
        # 세 방향이 같은 격자라서 고윳값이 3개씩 겹친다.
        stiffness = kron(line(6), unit(6), unit(6)) + kron(unit(6), line(6), unit(6)) + kron(unit(6), unit(6), line(6))
        mass = copy(stiffness)
        for column in axes(mass, 2), entry in nzrange(mass, column)
            row = rowvals(mass)[entry]
            nonzeros(mass)[entry] = row == column && row > 20 ? 1.0 + row / 1000 : 0.0
        end
        finite = 21:size(mass, 1)
        # 질량이 없는 자유도를 없앤 (정적 응축) 문제의 고윳값
        K = Matrix(stiffness)
        condensed = K[finite, finite] - K[finite, 1:20] * (K[1:20, 1:20] \ K[1:20, finite])
        exact = eigvals(Symmetric(condensed), Symmetric(Matrix(mass)[finite, finite]))
        for solver in (SkylineLDLT(), MultifrontalLDLT())
            pairs = NuriSolid3D.smallest_eigenpairs(solver, stiffness, mass, values -> 12; shift=0.01)
            @test pairs.values ≈ exact[1:12] rtol = 1e-10
            @test transpose(pairs.vectors) * mass * pairs.vectors ≈ I atol = 1e-9
        end
        # 빠뜨린 고윳값 세기: 네 번째를 못 찾은 목록을 주면 1개가 모자란다고 알린다.
        found = exact[[1, 2, 3, 5, 6, 7, 8]]
        @test NuriSolid3D.missing_eigenvalues(MultifrontalLDLT(), stiffness, mass, found, 6) == 1
        @test NuriSolid3D.missing_eigenvalues(MultifrontalLDLT(), stiffness, mass, exact, 6) == 0
        unstable = NuriSolid3D.shifted_matrix(stiffness, mass, -5.0)
        @test_throws DomainError NuriSolid3D.smallest_eigenpairs(MultifrontalLDLT(), unstable, mass, values -> 2; shift=0.01)
    end

    @testset "질량과 이론 진동수: 형상에 맞지 않는 격자, 나눈 격자" begin
        shear_speed = sqrt(STEEL.shear_modulus_pa / STEEL.density_kg_m3)
        # 가장 낮은 다섯 모드: 전단파 (1,1,0), (1,0,1), (0,1,1)과 (2,1,0). 압축파는 (1,0,0)이 더 낮은 자리에 낀다.
        pressure_speed = shear_speed * sqrt(2 * (1 - 0.3) / (1 - 0.6))
        wave(m, n, p) = sqrt((m / 1.0)^2 + (n / 0.8)^2 + (p / 0.6)^2) / 2
        exact = sort([shear_speed * wave(1, 1, 0), shear_speed * wave(1, 0, 1), shear_speed * wave(0, 1, 1),
                      pressure_speed * wave(1, 0, 0), shear_speed * wave(2, 1, 0)])
        aligned = solid_mesh(BLOCK, 0.2)
        shifted = solid_mesh(BLOCK, 0.2; origin=(-0.07, -0.07, -0.07))
        refined = refine_elements(shifted, shifted.active_elements[1:7])
        @test !isempty(refined.hanging_nodes)
        for mesh in (aligned, shifted, refined)
            result = solve_modes(roller_problem(mesh); mode_count=4)
            @test result.mass_kg ≈ 7800 * 0.48 rtol = 1e-9
            @test result.frequencies_hz ≈ exact[1:4] rtol = 2e-3
            @test result.rigid_mode_count == 0
        end
    end

    @testset "떠 있는 막대: 강체 모드 6개, 겹친 굽힘 모드" begin
        bar = Box((0.5, 0.05, 0.05), (1.0, 0.1, 0.1))
        mesh = solid_mesh(bar, 0.05; origin=(-0.01, -0.02, -0.02))
        problem = SolidProblem(mesh, STEEL; allow_free=true)
        result = solve_modes(problem; mode_count=9)
        @test result.rigid_mode_count == 6
        # 정사각 단면은 두 방향의 굽힘 진동수가 같다 (잘린 요소의 적분 오차만큼 다르다).
        @test result.frequencies_hz[1] ≈ result.frequencies_hz[2] rtol = 1e-4
        # 길이 방향 첫 모드: √(E/ρ) / 2L (푸아송 효과로 약 0.1% 낮음)
        longitudinal = sqrt(200e9 / 7800) / 2
        @test minimum(abs.(result.frequencies_hz ./ longitudinal .- 1)) < 5e-3
        # 떠 있는 물체의 탄성 모드는 무게중심을 옮기지 않는다.
        @test maximum(result.effective_mass_fraction) < 1e-8
        @test all(1:9) do mode
            NuriSolid3D.largest_physical_displacement(problem, result.modes[:, mode])[1] ≈ 1
        end
    end

    @testset "하중을 받는 기둥: 누르면 진동수가 내리고 좌굴 하중에서 0이 된다" begin
        column = Box((0.5, 0.025, 0.015), (1.0, 0.05, 0.03))
        mesh = solid_mesh(column, 0.05)
        function first_frequency(factor)
            load = surface_load_from_force(face_quadrature(mesh, bounding_face(column, "x_max")), (factor, 0.0, 0.0))
            problem = SolidProblem(mesh, STEEL; supports=clamped(mesh, column), loads=[load])
            state, _ = solve_linear(problem)
            return solve_modes(problem; mode_count=1, loaded_state=state).frequencies_hz[1], state
        end
        unloaded, state = first_frequency(-1.0)
        critical_n = linear_buckling(state).load_factors[1]
        # 보 이론 EI w'''' + P w'' = ρA ω² w (고정-자유, 방향이 변하지 않는 힘)의 해: P = P_cr/2에서 (ω/ω₀)² = 0.51964
        half, _ = first_frequency(-0.5 * critical_n)
        @test (half / unloaded)^2 ≈ 0.51964 rtol = 2e-3
        @test first_frequency(0.5 * critical_n)[1] > unloaded
        @test_throws ArgumentError first_frequency(-1.05 * critical_n)
        massless = SolidProblem(mesh, LinearElastic(200e9, 0.3); supports=clamped(mesh, column))
        @test_throws ArgumentError solve_modes(massless)
        @test_throws ArgumentError solve_modes(state.problem; mode_count=0)
        other = SolidProblem(mesh, STEEL; supports=clamped(mesh, column))
        @test_throws ArgumentError solve_modes(other; loaded_state=state)
    end

    @testset "케이스 파일" begin
        geometry = Dict{String, Any}("type" => "box", "center" => [0.1, 0.01, 0.005], "size" => [0.2, 0.02, 0.01])
        base() = Dict{String, Any}("geometry" => Dict{String, Any}("shapes" => Any[geometry]),
                                   "material" => Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3, "density" => 7800.0),
                                   "fixed" => Any[Dict{String, Any}("face" => "x_min")],
                                   "analysis" => Dict{String, Any}("mode_count" => 2))
        run_modal(params) = run_solid3d_modal_case(NuriCore.Case("vibration", "solid3d_modal", params))
        decision(result, name) = only(filter(entry -> entry.name == name, result.decisions.decisions))
        mktempdir() do directory
            params = base()
            params["output"] = Dict{String, Any}("vtk" => joinpath(directory, "modes.vtk"))
            result = run_modal(params)
            # 외팔보 첫 진동수 1.8751² / (2π L²) √(E t² / (12 ρ)) = 204.5 Hz
            beam_hz = 1.8751040687^2 / (2 * pi * 0.2^2) * sqrt(200e9 * 0.01^2 / (12 * 7800))
            @test result.modal.frequencies_hz[1] ≈ beam_hz rtol = 0.01
            @test result.frequency_change < 0.01
            @test decision(result, "analysis.load_stress").value == "off"
            @test occursin("VECTORS mode_2 double", read(joinpath(directory, "modes.vtk"), String))
            @test occursin("Natural frequencies", solid3d_modal_summary(result))

            # 자유도 한도가 작으면 처음부터 요소를 키우고, 오차가 크면 경고한다.
            params = base()
            params["mesh"] = Dict{String, Any}("max_dofs" => 700, "element_size" => "auto")
            limited = run_modal(params)
            @test dof_count(limited.modal.problem) <= 700 < dof_count(result.modal.problem)

            params = base()
            params["load"] = Any[Dict{String, Any}("face" => "x_max", "force" => [20e3, 0.0, 0.0])]
            pulled = run_modal(params)
            @test decision(pulled, "analysis.load_stress").value == "on"
            @test pulled.modal.frequencies_hz[1] > result.modal.frequencies_hz[1]

            params = base()
            delete!(params, "fixed")
            free = run_modal(params)
            @test free.modal.rigid_mode_count == 6
            @test occursin("고정이 없는", decision(free, "result.rigid_modes").reason)
            params["analysis"]["load_stress"] = "on"
            @test_throws ArgumentError run_modal(params)

            # 한 방향만 잡으면 고정이 모자란다고 경고한다.
            params = base()
            params["fixed"] = Any[Dict{String, Any}("face" => "x_min", "components" => ["x"])]
            @test occursin("경고", decision(run_modal(params), "result.rigid_modes").reason)
            params["defeaturing"] = Dict{String, Any}("mode" => "auto")
            @test_throws ArgumentError run_modal(params)
        end
    end
end

end
