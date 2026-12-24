# 흔들리는 하중의 응답 시험: 복소 크기, 1자유도 공진, 정적 한계, 나눈 격자, 바닥 진동, 케이스 파일.
module HarmonicTest

using Test
using LinearAlgebra
using NuriCore
using NuriGeometry
using NuriSolid3D

const STEEL = LinearElastic(200e9, 0.3; density_kg_m3=7800.0)
const BEAM = Box((0.2, 0.02, 0.01), (0.4, 0.04, 0.02))
const TIP = (0.4, 0.02, 0.01)

function beam_problem(mesh; force_n=(0.0, 0.0, 10.0), displacement_m=(0.0, 0.0, 0.0), supported=true)
    face(name) = face_quadrature(mesh, bounding_face(BEAM, name))
    supports = supported ? [FixedSupport(face("x_min"), [1, 2, 3], displacement_m)] : FixedSupport[]
    loads = all(iszero, force_n) ? SurfaceLoad[] : [surface_load_from_force(face("x_max"), force_n)]
    return SolidProblem(mesh, STEEL; supports=supports, loads=loads, allow_free=!supported)
end

@testset "흔들리는 하중의 응답" begin
    @testset "한 주기의 최대 크기" begin
        phases = range(0, 2 * pi; length=20_001)
        a = (1.0 + 2.0im, -0.5im, 0.3 - 1.0im)
        @test NuriSolid3D.vector_amplitude(a...) ≈ maximum(norm(real.(collect(a) .* cis(phase))) for phase in phases) rtol = 1e-7
        stress = [1.0+2im 0.3 0.1im; 0.3 -1.0im 0.5-0.2im; 0.1im 0.5-0.2im 2.0]
        @test von_mises_stress(stress) ≈ maximum(von_mises_stress(real.(stress .* cis(phase))) for phase in phases) rtol = 1e-7
        @test NuriSolid3D.vector_amplitude(1.0, 2.0, 2.0) == 3.0
    end

    mesh = solid_mesh(BEAM, 0.02)
    problem = beam_problem(mesh)
    static_solution, _ = solve_linear(problem)
    static_m = displacement_at(static_solution, TIP)[3]
    response = solve_harmonic(problem, (0.0, 800.0); damping_ratio=0.01)

    @testset "천천히 흔들면 정적 해와 같다" begin
        @test vibration_at(response, 0.0, TIP)[3] ≈ static_m rtol = 1e-9
        @test norm(vibration_at(response, 0.0) - static_solution.u) <= 1e-9 * norm(static_solution.u)
        @test largest_vibration_stress(solve_harmonic(problem, (0.0, 1e-3); damping_ratio=0.01))[1] ≈ max_von_mises(static_solution) rtol = 1e-6
    end

    @testset "공진의 크기와 위상" begin
        first_hz = response.modal.frequencies_hz[1]
        # 첫 모드의 몫만 남기면 1자유도 식 1 / (2ζ)다. 다른 모드의 몫은 정적 변위의 약 3 %다.
        modal = response.modal
        shape = displacement_at(SolidSolution(problem, modal.modes[:, 1], false, 1, 1), TIP)[3]
        single_m = shape * response.modal_loads_n[1] / (modal.modal_masses_kg[1] * (2 * pi * first_hz)^2)
        @test single_m ≈ static_m rtol = 0.05
        resonance = vibration_at(response, first_hz, TIP)[3]
        @test imag(resonance) ≈ -single_m / (2 * 0.01) rtol = 1e-3
        # 봉우리는 진동수 목록 안에 있고, 형상 전체의 가장 큰 변위는 끝에 있다.
        @test response.frequencies_hz[argmax(response.displacement_amplitudes_m)] ≈ first_hz rtol = 1e-6
        @test maximum(response.displacement_amplitudes_m) ≈ abs(resonance) rtol = 0.01
        # 감쇠를 두 배로 하면 공진이 절반이 된다.
        damped = solve_harmonic(problem, (0.0, 800.0); damping_ratio=0.02)
        @test maximum(damped.displacement_amplitudes_m) ≈ maximum(response.displacement_amplitudes_m) / 2 rtol = 2e-3
    end

    @testset "나눈 격자와 바닥 진동" begin
        refined = refine_elements(mesh, [element for element in mesh.active_elements if reference_to_physical(mesh, element, (0.0, 0.0, 0.0))[1] < 0.05])
        fine = solve_harmonic(beam_problem(refined), (0.0, 800.0); damping_ratio=0.01)
        @test fine.modal_loads_n ≈ [sum(beam_problem(refined).external_force .* fine.modal.modes[:, mode]) for mode in axes(fine.modal.modes, 2)] rtol = 1e-6
        @test vibration_at(fine, 40.0, TIP)[3] ≈ vibration_at(response, 40.0, TIP)[3] rtol = 0.01
        # 바닥을 천천히 가속하면 반대 방향 중력을 받는 것과 같다.
        shaken = solve_harmonic(beam_problem(refined; force_n=(0.0, 0.0, 0.0)), (0.0, 800.0); damping_ratio=0.01, base_acceleration_m_s2=(0.0, 0.0, 9.81))
        weight = SolidProblem(refined, STEEL; supports=beam_problem(refined).supports, gravity_m_s2=(0.0, 0.0, -9.81))
        @test vibration_at(shaken, 0.0, TIP)[3] ≈ displacement_at(solve_linear(weight)[1], TIP)[3] rtol = 1e-3
    end

    @testset "형상 안에 절점이 없는 격자" begin
        # 요소 0.02 m의 절점은 0.01 m마다 있다. 막대의 단면을 절점 사이에 둔다.
        thin = Box((0.05, 0.005, 0.005), (0.096, 0.006, 0.006))
        thin_mesh = solid_mesh(thin, 0.02; origin=(0.0, 0.0, 0.0))
        @test isempty(NuriSolid3D.physical_nodes(thin_mesh))
        thin_face(name) = face_quadrature(thin_mesh, bounding_face(thin, name))
        thin_problem = SolidProblem(thin_mesh, STEEL; supports=[FixedSupport(thin_face("x_min"), [1, 2, 3], (0.0, 0.0, 0.0))],
                                    loads=[surface_load_from_force(thin_face("x_max"), (0.0, 0.0, 1.0))])
        thin_response = solve_harmonic(thin_problem, (0.0, 100.0); damping_ratio=0.01)
        @test thin_response.displacement_amplitudes_m[1] ≈ max_displacement(solve_linear(thin_problem)[1])[1] rtol = 1e-6

        # 조립품에서는 절점이 없는 부품만 적분점에서 찾는다. 가장 크게 흔들리는 끝이 그런 부품이다.
        block = Box((0.03, 0.005, 0.005), (0.06, 0.02, 0.02))
        block_mesh = solid_mesh(block, 0.02; origin=bounding_box(block).lo)
        block_support = FixedSupport(face_quadrature(block_mesh, bounding_face(block, "x_min")), [1, 2, 3], (0.0, 0.0, 0.0))
        strip = Box((0.108, 0.005, 0.005), (0.096, 0.006, 0.006))
        strip_mesh = solid_mesh(strip, 0.02; origin=(0.0, 0.0, 0.0))
        @test isempty(NuriSolid3D.physical_nodes(strip_mesh))
        strip_load = surface_load_from_force(face_quadrature(strip_mesh, bounding_face(strip, "x_max")), (0.0, 0.0, 1.0))
        parts = [SolidPart("block", SolidProblem(block_mesh, STEEL; supports=[block_support])),
                 SolidPart("strip", SolidProblem(strip_mesh, STEEL; loads=[strip_load], allow_free=true))]
        # 띠의 단면이 요소보다 작으므로 띠의 표면에 적분점을 놓는다.
        pairs = [find_contact(parts, 2, 1; kind=:bonded, search_distance_m=1e-4)]
        joined_response = solve_harmonic(SolidAssembly(parts, pairs), (0.0, 100.0); damping_ratio=0.01)
        # 접촉 풀이에는 부품을 잡는 약한 스프링이 있어 2e-5쯤 다르다.
        strip_solution = solve_contact(parts, pairs).solutions[2]
        @test joined_response.displacement_amplitudes_m[1] ≈ max_displacement(strip_solution)[1] rtol = 1e-4
    end

    @testset "잘못된 입력" begin
        @test_throws ArgumentError solve_harmonic(problem, (800.0, 0.0); damping_ratio=0.01)
        @test_throws ArgumentError solve_harmonic(problem, (0.0, 800.0); damping_ratio=0.0)
        @test_throws ArgumentError solve_harmonic(beam_problem(mesh; force_n=(0.0, 0.0, 0.0)), (0.0, 800.0); damping_ratio=0.01)
        @test_throws ArgumentError solve_harmonic(beam_problem(mesh; supported=false), (0.0, 800.0); damping_ratio=0.01)
        @test_throws ArgumentError solve_harmonic(beam_problem(mesh; displacement_m=(0.0, 0.0, 1e-3)), (0.0, 800.0); damping_ratio=0.01)
    end
end

@testset "응답 케이스 파일" begin
    params = Dict{String, Any}(
        "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "box", "center" => [0.2, 0.02, 0.01], "size" => [0.4, 0.04, 0.02])]),
        "material" => Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3, "density" => 7800.0),
        "mesh" => Dict{String, Any}("element_size" => 0.02),
        "fixed" => Any[Dict{String, Any}("face" => "x_min")],
        "base" => Dict{String, Any}("acceleration" => [0.0, 0.0, 10.0]),
        "point" => Any[Dict{String, Any}("name" => "tip", "position" => collect(TIP)), Dict{String, Any}("position" => [0.01, 0.02, 0.01])],
        "analysis" => Dict{String, Any}("frequency_range" => [10.0, 800.0]))
    run_case(; changes...) = run_solid3d_harmonic_case(NuriCore.Case("beam", "solid3d_harmonic",
        merge(params, Dict{String, Any}(string(key) => value for (key, value) in changes))))
    mktempdir() do directory
        csv = joinpath(directory, "response.csv")
        vtk = joinpath(directory, "peak.vtk")
        result = run_case(; output=Dict{String, Any}("csv" => csv, "vtk" => vtk))
        lines = readlines(csv)
        @test lines[1] == "frequency_hz,max_displacement_m,tip_displacement_m,tip_acceleration_m_s2,point 2_displacement_m,point 2_acceleration_m_s2"
        @test length(lines) == 1 + length(result.response.frequencies_hz)
        # 고정한 자리 가까이는 바닥과 함께 움직인다.
        near_base = [parse(Float64, split(line, ",")[6]) for line in lines[2:end]]
        @test near_base[1] ≈ 10.0 rtol = 1e-3
        @test occursin("displacement_imaginary", read(vtk, String))
        @test result.peak_frequency_hz ≈ result.response.modal.frequencies_hz[1] rtol = 1e-6
        @test result.stress_point[1] < 0.03
        @test any(decision -> decision.name == "analysis.damping_ratio" && occursin("가정", decision.reason), result.decisions.decisions)
        text = solid3d_harmonic_summary(result)
        @test occursin("Point tip", text) && occursin("상대 변위", text)
    end
    @test_throws ArgumentError run_case(; analysis=Dict{String, Any}())
    @test_throws ArgumentError run_case(; point=Any[Dict{String, Any}("name" => "a")])
    # 조립품에서는 최대 응력 근처의 요소를 나누지 않는다.
    @test_throws "stress_refinement for assemblies" run_case(; mesh=Dict{String, Any}("stress_refinement" => true), part=Any[])
end

@testset "흔들릴 때의 최대 응력을 확인하기" begin
    table(; values...) = Dict{String, Any}(string(key) => value for (key, value) in values)
    run_plate(; changes...) = run_solid3d_harmonic_case(NuriCore.Case("plate", "solid3d_harmonic", merge(table(
        geometry=table(shapes=Any[table(type="box", center=[0.05, 0.03, 0.005], size=[0.1, 0.06, 0.01]),
                                  table(type="cylinder", center=[0.03, 0.03, 0.0], axis=[0.0, 0.0, 1.0], radius=0.008, length=0.04, operation="difference")]),
        material=table(youngs_modulus=200e9, poisson_ratio=0.3, density=7800.0), mesh=table(element_size=0.005),
        fixed=Any[table(face="x_min")], base=table(acceleration=[0.0, 0.0, 10.0]), analysis=table(frequency_range=[100.0, 1500.0])), table(; changes...))))
    result = run_plate()
    check = result.stress_check
    # 요소가 정한 점만 보는 값보다 작지 않고, 형상 안의 점이다.
    @test check.stress_pa >= result.peak_stress_pa
    @test NuriGeometry.signed_distance(result.response.modal.problem.mesh.shape, check.point) <= 1e-8
    @test check.change < 0.1
    # 공진에서 응력은 감쇠비에 반비례한다.
    @test check.half_damping_stress_pa ≈ 2 * check.stress_pa rtol = 0.01
    # 그 자리에서 다시 재면 같은 값이다. 변위의 크기도 절점의 값과 같다.
    response = result.response
    sampler, u = NuriSolid3D.vibration_sampler(response), vibration_at(response, check.frequency_hz)
    moved, stress_pa = NuriSolid3D.sample_vibration(response, sampler, u, check.point, (0.0, 0.0, 0.0))
    @test stress_pa ≈ check.stress_pa rtol = 1e-9
    @test collect(moved) ≈ collect(vibration_at(response, check.frequency_hz, check.point)) rtol = 1e-6
    @test check.refinement === nothing # 요소 크기를 정하면 나누지 않는다.
    # 최대 응력 근처의 요소를 나눈다. 모드는 처음 격자의 것을 고쳐 쓰지만, 나눈 격자에서 처음부터 찾은 답과 같다.
    for changes in ((;), (; load=Any[table(face="x_max", force=[1e4, 0.0, 0.0], steady=true)]))
        refined = run_plate(; mesh=table(element_size=0.01, stress_refinement=true, max_refinements=2), changes...)
        steps = refined.stress_check.refinement.steps
        @test length(steps) >= 2 && issorted([step.dof_count for step in steps])
        problem, state = refined.response.modal.problem, refined.response.loaded_state
        @test (state === nothing) == isempty(changes)
        whole = solve_harmonic(problem, (100.0, 1500.0); damping_ratio=0.02, base_acceleration_m_s2=(0.0, 0.0, 10.0), loaded_state=state)
        found_hz, whole_hz = refined.response.modal.frequencies_hz, whole.modal.frequencies_hz
        @test found_hz[1] ≈ whole_hz[1] rtol = 1e-8
        @test all(isapprox.(found_hz, whole_hz; rtol=1e-4)) # 범위 (1500 Hz) 위의 모드는 응답에 적게 들어간다.
        @test maximum(refined.response.displacement_amplitudes_m) ≈ maximum(whole.displacement_amplitudes_m) rtol = 1e-5
        used = NuriSolid3D.used_exclusion(refined.stress_check.exclusion)
        @test refined.stress_check.stress_pa ≈ NuriSolid3D.vibration_peak(whole, used)[1] rtol = 1e-4
        @test any(decision -> decision.name == "mesh.stress_refinements", refined.decisions.decisions)
    end
    # 둥글기가 없는 오목한 모서리의 응력은 뺀다.
    stepped = run_plate(; geometry=table(shapes=Any[table(type="box", center=[0.05, 0.02, 0.01], size=[0.1, 0.04, 0.02]),
                                                    table(type="box", center=[0.075, 0.02, 0.02], size=[0.07, 0.06, 0.02], operation="difference")]))
    exclusion = stepped.stress_check.exclusion
    @test exclusion.sharp_corners && any(spot -> occursin("오목한 모서리", spot.description), exclusion.spots)
    @test !NuriSolid3D.is_excluded(exclusion, stepped.stress_check.point)
    @test any(decision -> decision.name == "result.excluded_stress", stepped.decisions.decisions)
end

end
