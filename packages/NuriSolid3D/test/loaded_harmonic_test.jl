# 하중을 받은 상태에서 흔들리는 응답: 정적 해의 차이와 비교, 볼트로 조인 조립품, 케이스 파일의 `steady`를 검사한다.
module LoadedHarmonicTest

using NuriCore
using NuriGeometry
using NuriSolid3D
using Test

const STEEL = LinearElastic(200e9, 0.3; density_kg_m3=7800.0)
const BEAM = Box((0.1, 0.01, 0.005), (0.2, 0.02, 0.01))
const TIP = (0.2, 0.01, 0.005)

face(mesh, name) = face_quadrature(mesh, bounding_face(mesh.shape, name))
clamp_face(mesh, name) = FixedSupport(face(mesh, name), [1, 2, 3], (0.0, 0.0, 0.0))
beam(mesh, force_n; supports=[clamp_face(mesh, "x_min")]) =
    SolidProblem(mesh, STEEL; supports=supports, loads=[surface_load_from_force(face(mesh, "x_max"), force_n)])

@testset "하중을 받은 상태의 응답" begin
    mesh = solid_mesh(BEAM, 0.01)
    pull = (4e4, 0.0, 0.0)
    shake = (0.0, 0.0, 10.0)
    state = solve_large_deformation(beam(mesh, pull))
    problem = beam(mesh, shake)
    loaded = solve_harmonic(problem, (0.0, 600.0); damping_ratio=0.02, loaded_state=state)
    plain = solve_harmonic(problem, (0.0, 600.0); damping_ratio=0.02)

    @testset "천천히 흔들면 큰 변형 정적 해의 차이와 같다" begin
        both = solve_large_deformation(beam(mesh, pull .+ shake))
        moved = displacement_at(both, TIP) .- displacement_at(state, TIP)
        @test abs(vibration_at(loaded, 0.0, TIP)[3]) ≈ moved[3] rtol = 1e-3
        # 당기면 단단해진다.
        @test abs(vibration_at(loaded, 0.0, TIP)[3]) < 0.9 * abs(vibration_at(plain, 0.0, TIP)[3])
        @test loaded.modal.frequencies_hz ≈ solve_modes(state.problem; mode_count=length(loaded.modal.frequencies_hz), loaded_state=state).frequencies_hz
        @test loaded.modal.frequencies_hz[1] > 1.05 * plain.modal.frequencies_hz[1]
    end

    @testset "작은 하중이면 하중이 없는 응답과 같다" begin
        small = solve_harmonic(problem, (0.0, 600.0); damping_ratio=0.02, loaded_state=solve_linear(beam(mesh, (1e-3, 0.0, 0.0)))[1])
        @test small.displacement_amplitudes_m ≈ plain.displacement_amplitudes_m rtol = 1e-5
        @test largest_vibration_stress(small)[1] ≈ largest_vibration_stress(plain)[1] rtol = 1e-5
    end

    @testset "잘못된 입력" begin
        other = solid_mesh(BEAM, 0.01)
        @test_throws ArgumentError solve_harmonic(beam(other, shake), (0.0, 600.0); damping_ratio=0.02, loaded_state=state)
        moved_support = [FixedSupport(face(mesh, "x_min"), [1, 2, 3], (1e-5, 0.0, 0.0))]
        @test_throws ArgumentError solve_harmonic(beam(mesh, shake; supports=moved_support), (0.0, 600.0); damping_ratio=0.02)
    end
end

# 볼트로 조인 판 두 장 대신, 바닥 블록에 누른 블록을 옆으로 흔든다.
@testset "눌러 이은 조립품" begin
    lower, upper = Box((0.0, 0.0, 0.025), (0.05, 0.05, 0.05)), Box((0.0, 0.0, 0.075), (0.05, 0.05, 0.05))
    lower_mesh, upper_mesh = solid_mesh(lower, 0.025), solid_mesh(upper, 0.025)
    blocks(force_n) = [SolidPart("lower", SolidProblem(lower_mesh, STEEL; supports=[clamp_face(lower_mesh, "z_min")])),
                       SolidPart("upper", SolidProblem(upper_mesh, STEEL; loads=[surface_load_from_force(face(upper_mesh, "z_max"), force_n)], allow_free=true))]
    steady_parts = blocks((0.0, 0.0, -1e5))
    pairs = [find_contact(steady_parts, 1, 2; kind=:friction, friction_coefficient=0.3, search_distance_m=1e-3)]
    contact_state = solve_contact(steady_parts, pairs)
    joined = SolidAssembly(steady_parts, pairs; contact_state=contact_state)
    response(side_n) = solve_harmonic(with_loads(joined, blocks((side_n, 0.0, 0.0))), (0.0, 100.0); damping_ratio=0.02)

    # 천천히 흔들면 접촉 해의 차이와 같다 (미끄러지지 않을 만큼 작은 힘).
    side_n = 100.0
    both = solve_contact(blocks((side_n, 0.0, -1e5)), pairs)
    top = (0.0, 0.0, 0.1)
    moved = displacement_at(both.solutions[2], top)[1] - displacement_at(contact_state.solutions[2], top)[1]
    @test abs(vibration_at(response(side_n), 0.0, top)[1]) ≈ moved rtol = 0.02
    @test overloaded_contact_share(response(side_n), contact_state, 0.0) < 0.1
    # 한도 30 kN을 넘는 옆 힘이면 접촉 전체가 미끄러진다.
    @test overloaded_contact_share(response(3.5e4), contact_state, 0.0) == 1.0
    # 일정한 옆 힘이 한도의 0.8배일 때 누르는 힘이 0.5배까지 줄면 미끄러진다. 옆 힘이 없으면 버틴다.
    shares = map((0.0, 8e3)) do steady_side_n
        parts = blocks((steady_side_n, 0.0, -1e5))
        smooth_pairs = [find_contact(parts, 1, 2; kind=:friction, friction_coefficient=0.1, search_distance_m=1e-3)]
        state = solve_contact(parts, smooth_pairs)
        assembly = with_loads(SolidAssembly(parts, smooth_pairs; contact_state=state), blocks((0.0, 0.0, 5e4)))
        return overloaded_contact_share(solve_harmonic(assembly, (0.0, 100.0); damping_ratio=0.02), state, 0.0)
    end
    @test shares[1] < 0.1 && shares[2] == 1.0
    @test_throws ArgumentError with_loads(joined, steady_parts[1:1])
    @test_throws ArgumentError with_loads(joined, reverse(steady_parts))
end

table(; entries...) = Dict{String, Any}(string(key) => value for (key, value) in entries)
box_table(shape) = table(shapes=Any[table(type="box", center=collect(shape.center), size=collect(2 .* shape.half_size))])
reasons(result, name) = [decision.reason for decision in result.decisions.decisions if startswith(decision.name, name)]

@testset "일정한 하중의 케이스 파일" begin
    beam_case(; changes...) = NuriCore.Case("beam", "solid3d_harmonic", merge(table(
        geometry=box_table(BEAM), material=table(youngs_modulus=200e9, poisson_ratio=0.3, density=7800.0), mesh=table(element_size=0.01),
        fixed=Any[table(face="x_min")], analysis=table(frequency_range=[10.0, 600.0]),
        load=Any[table(face="x_max", force=[4e4, 0.0, 0.0], steady=true), table(face="x_max", force=[0.0, 0.0, 10.0])]), table(; changes...)))
    pulled = run_solid3d_harmonic_case(beam_case())
    shaken = run_solid3d_harmonic_case(beam_case(load=Any[table(face="x_max", force=[0.0, 0.0, 10.0])]))
    @test pulled.peak_frequency_hz > 1.05 * shaken.peak_frequency_hz
    @test pulled.response.loaded_state !== nothing && shaken.response.loaded_state === nothing
    @test occursin("Steady state", solid3d_harmonic_summary(pulled)) && !occursin("Steady state", solid3d_harmonic_summary(shaken))
    ignored = run_solid3d_harmonic_case(beam_case(analysis=table(frequency_range=[10.0, 600.0], load_stress="off")))
    @test ignored.peak_frequency_hz ≈ shaken.peak_frequency_hz
    # 정해진 변위는 일정한 하중이다. 응력의 효과를 끄면 답에 영향이 없다.
    stretched(load_stress) = run_solid3d_harmonic_case(beam_case(fixed=Any[table(face="x_min", displacement=[1e-5, 0.0, 0.0])],
        load=Any[table(face="x_max", force=[0.0, 0.0, 10.0])], analysis=table(frequency_range=[10.0, 600.0], load_stress=load_stress)))
    @test stretched("off").peak_displacement_m ≈ shaken.peak_displacement_m
    @test stretched("auto").peak_displacement_m ≈ shaken.peak_displacement_m rtol = 1e-3
    # 무게는 일정한 하중으로 적는다. 적지 않으면 흔들리는 것으로 보고 알린다.
    @test !isempty(reasons(run_solid3d_harmonic_case(beam_case(body=table(gravity=[0.0, 0.0, -9.81]))), "body.gravity"))
    @test isempty(reasons(run_solid3d_harmonic_case(beam_case(body=table(gravity=[0.0, 0.0, -9.81], steady=true))), "body.gravity"))
    @test_throws ArgumentError run_solid3d_harmonic_case(beam_case(analysis=table(frequency_range=[10.0, 600.0], load_stress="maybe")))
    # 좌굴 하중보다 세게 누른 상태에서는 흔들 수 없다.
    @test_throws ArgumentError run_solid3d_harmonic_case(beam_case(analysis=table(frequency_range=[10.0, 600.0], geometric_nonlinearity="off"),
        load=Any[table(face="x_max", force=[-5e5, 0.0, 0.0], steady=true), table(face="x_max", force=[0.0, 0.0, 10.0])]))

    # 바닥 블록에 눌러 놓은 블록: 누르는 힘이 일정하고 옆 힘이 흔들린다.
    lower, upper = Box((0.0, 0.0, 0.025), (0.05, 0.05, 0.05)), Box((0.0, 0.0, 0.075), (0.05, 0.05, 0.05))
    pressed_case(side_n; changes...) = NuriCore.Case("blocks", "solid3d_harmonic", merge(table(
        material=table(youngs_modulus=200e9, poisson_ratio=0.3, density=7800.0), mesh=table(element_size=0.025),
        part=Any[merge(table(name=name), table(geometry=box_table(shape))) for (name, shape) in (("lower", lower), ("upper", upper))],
        contact=Any[table(parts=["lower", "upper"], type="friction", friction_coefficient=0.3)],
        fixed=Any[table(part="lower", face="z_min")], analysis=table(frequency_range=[10.0, 1000.0]),
        load=Any[table(part="upper", face="z_max", force=[0.0, 0.0, -1e5], steady=true),
                 table(part="upper", face="z_max", force=[side_n, 0.0, 0.0])]), table(; changes...)))
    gentle = run_solid3d_harmonic_case(pressed_case(100.0))
    @test isempty(reasons(gentle, "result.overloaded_contact"))
    @test !isempty(reasons(gentle, "analysis.contact_state"))
    glued(moved_m) = run_solid3d_harmonic_case(pressed_case(100.0; contact=Any[table(parts=["lower", "upper"], type="bonded")],
                                                           fixed=Any[table(part="lower", face="z_min", displacement=[moved_m, 0.0, 0.0])]))
    @test glued(1e-5).peak_displacement_m ≈ glued(0.0).peak_displacement_m
    strong = run_solid3d_harmonic_case(pressed_case(3.5e4))
    @test any(contains("미끄러질"), reasons(strong, "result.overloaded_contact"))
    @test_throws ArgumentError run_solid3d_harmonic_case(pressed_case(100.0; analysis=table(frequency_range=[10.0, 1000.0], load_stress="on")))
end

end
