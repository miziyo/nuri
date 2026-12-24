# 조립품의 진동 시험: 잘라 붙인 보, 떠 있는 조립품의 강체 모드, 나눈 격자, 눌린 자리만 잇기, 응답, 케이스 파일.
module AssemblyTest

using Test
using LinearAlgebra
using NuriCore
using NuriGeometry
using NuriSolid3D

const STEEL = LinearElastic(200e9, 0.3; density_kg_m3=7800.0)
const WHOLE = Box((0.2, 0.02, 0.01), (0.4, 0.04, 0.02))
const ROOT = Box((0.08, 0.02, 0.01), (0.16, 0.04, 0.02))
const TIP = Box((0.28, 0.02, 0.01), (0.24, 0.04, 0.02))
const END_POINT = (0.4, 0.02, 0.01)

function problem(shape, h; origin=bounding_box(shape).lo, clamped=false, force_n=(0.0, 0.0, 0.0), refined=false)
    mesh = solid_mesh(shape, h; origin=origin)
    if refined
        mesh = refine_elements(mesh, [element for element in mesh.active_elements if reference_to_physical(mesh, element, (0.0, 0.0, 0.0))[1] < 0.05])
    end
    supports = clamped ? [FixedSupport(face_quadrature(mesh, bounding_face(shape, "x_min")), [1, 2, 3], (0.0, 0.0, 0.0))] : FixedSupport[]
    loads = all(iszero, force_n) ? SurfaceLoad[] : [surface_load_from_force(face_quadrature(mesh, bounding_face(shape, "x_max")), force_n)]
    return SolidProblem(mesh, STEEL; supports=supports, loads=loads, allow_free=true)
end

function joined_beam(; clamped=true, force_n=(0.0, 0.0, 0.0), refined=false)
    parts = [SolidPart("root", problem(ROOT, 0.02; clamped=clamped, refined=refined)),
             SolidPart("tip", problem(TIP, 0.018; origin=(0.155, -0.006, -0.004), force_n=force_n))]
    return SolidAssembly(parts, [find_contact(parts, 1, 2; kind=:bonded, search_distance_m=1e-3)])
end

@testset "조립품의 진동" begin
    whole = solve_modes(problem(WHOLE, 0.02; clamped=true); mode_count=4)

    @testset "잘라 붙인 보는 한 덩어리와 같다" begin
        for refined in (false, true)
            joined = solve_modes(joined_beam(; refined=refined); mode_count=4)
            reference = solve_modes(problem(WHOLE, 0.02; clamped=true, refined=refined); mode_count=4)
            @test joined.frequencies_hz ≈ reference.frequencies_hz rtol = 3e-3
            @test joined.mass_kg ≈ reference.mass_kg rtol = 1e-6
            @test joined.effective_mass_fraction ≈ reference.effective_mass_fraction atol = 5e-3
            @test joined.rigid_mode_count == 0
            # 모드의 크기는 조립품 전체에서 가장 큰 변위가 1이다.
            @test NuriSolid3D.largest_physical_displacement(joined.problem, joined.modes[:, 1])[1] ≈ 1
        end
        @test dof_count(joined_beam()) == sum(part -> dof_count(part.problem), joined_beam().parts)
    end

    @testset "떠 있는 조립품은 강체 모드가 6개다" begin
        free = solve_modes(joined_beam(; clamped=false); mode_count=2)
        @test free.rigid_mode_count == 6
        @test free.frequencies_hz ≈ solve_modes(problem(WHOLE, 0.02); mode_count=2).frequencies_hz rtol = 3e-3
    end

    @testset "틈을 두고 붙여도 함께 돈다" begin
        # 0.2 mm 떨어진 두 블록을 붙인다. 붙임이 회전을 막으면 강체 모드가 6개보다 적다.
        shapes = (Box((0.05, 0.05, 0.05), (0.1, 0.1, 0.1)), Box((0.1502, 0.05, 0.05), (0.1, 0.1, 0.1)))
        parts = [SolidPart("$(k)", problem(shape, 0.05)) for (k, shape) in enumerate(shapes)]
        pair = find_contact(parts, 1, 2; kind=:bonded, search_distance_m=1e-3)
        @test solve_modes(SolidAssembly(parts, [pair]); mode_count=1).rigid_mode_count == 6
    end

    @testset "흔들리는 응답" begin
        force_n = (0.0, 0.0, 10.0)
        one = solve_harmonic(problem(WHOLE, 0.02; clamped=true, force_n=force_n), (0.0, 800.0); damping_ratio=0.02)
        joined = solve_harmonic(joined_beam(; force_n=force_n), (0.0, 800.0); damping_ratio=0.02)
        for frequency_hz in (0.0, 40.0, 400.0)
            @test vibration_at(joined, frequency_hz, END_POINT)[3] ≈ vibration_at(one, frequency_hz, END_POINT)[3] rtol = 0.01
        end
        @test maximum(joined.displacement_amplitudes_m) ≈ maximum(one.displacement_amplitudes_m) rtol = 0.01
        # 두 부품의 어디서나 읽을 수 있고, 이음매의 양쪽이 함께 움직인다.
        @test norm(vibration_at(joined, 40.0, (0.1599, 0.02, 0.01)) .- vibration_at(joined, 40.0, (0.1601, 0.02, 0.01))) <
              0.01 * norm(vibration_at(joined, 40.0, END_POINT))
        stress_pa, point, _ = largest_vibration_stress(joined)
        @test point[1] < 0.03
        @test stress_pa ≈ largest_vibration_stress(one)[1] rtol = 0.02
    end

    @testset "누른 접촉은 밀고 있는 자리만 잇는다" begin
        function pressed(kind, force_x_n)
            parts = [SolidPart("root", problem(ROOT, 0.02; clamped=true)), SolidPart("tip", problem(TIP, 0.02; force_n=(force_x_n, 0.0, 0.0)))]
            pair = find_contact(parts, 1, 2; kind=kind, friction_coefficient=kind == :friction ? 0.3 : 0.0, search_distance_m=1e-3)
            state = solve_contact(parts, [pair])
            return parts, pair, state
        end
        parts, pair, state = pressed(:friction, -1e4)
        # 마찰이 있으면 세 방향이 이어져 보처럼 흔들린다. 접촉의 벌칙 강성은 붙임보다 무르다.
        with_friction = solve_modes(SolidAssembly(parts, [pair]; contact_state=state); mode_count=2)
        @test with_friction.rigid_mode_count == 0
        @test with_friction.frequencies_hz ≈ whole.frequencies_hz[1:2] rtol = 0.05
        @test all(with_friction.frequencies_hz .< whole.frequencies_hz[1:2])
        # 마찰이 없으면 옆으로 두 방향과 막대 축 둘레의 회전이 남는다.
        slippery_parts, slippery_pair, slippery_state = pressed(:frictionless, -1e4)
        @test solve_modes(SolidAssembly(slippery_parts, [slippery_pair]; contact_state=slippery_state); mode_count=1).rigid_mode_count == 3
        # 당겨서 떨어지면 끝 부품은 떠 있다.
        open_parts, open_pair, open_state = pressed(:friction, 1e4)
        @test solve_modes(SolidAssembly(open_parts, [open_pair]; contact_state=open_state); mode_count=1).rigid_mode_count == 6
        @test_throws ArgumentError SolidAssembly(parts, [pair])
        @test_throws ArgumentError SolidAssembly(parts, [pair]; contact_state=slippery_state)
    end
end

part_table(name, shape::Box) = Dict{String, Any}("name" => name, "geometry" => Dict{String, Any}("shapes" =>
    Any[Dict{String, Any}("type" => "box", "center" => collect(shape.center), "size" => collect(2 .* shape.half_size))]))

function beam_case(solver; changes...)
    params = Dict{String, Any}(
        "material" => Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3, "density" => 7800.0),
        "mesh" => Dict{String, Any}("element_size" => 0.02),
        "part" => Any[part_table("root", ROOT), part_table("tip", TIP)],
        "fixed" => Any[Dict{String, Any}("part" => "root", "face" => "x_min")])
    return NuriCore.Case("beam", solver, merge(params, Dict{String, Any}(string(key) => value for (key, value) in changes)))
end

reasons(result, name) = [decision.reason for decision in result.decisions.decisions if startswith(decision.name, name)]

@testset "조립품 진동 케이스 파일" begin
    friction = Any[Dict{String, Any}("parts" => ["root", "tip"], "type" => "friction", "friction_coefficient" => 0.3)]
    press = Any[Dict{String, Any}("part" => "tip", "face" => "x_max", "force" => [-1e4, 0.0, 0.0])]
    mktempdir() do directory
        result = run_solid3d_modal_case(beam_case("solid3d_modal"; output=Dict{String, Any}("vtk" => joinpath(directory, "modes.vtk"))))
        @test isfile(joinpath(directory, "modes_1.vtk")) && isfile(joinpath(directory, "modes_2.vtk"))
        @test any(contains("붙임"), reasons(result, "contact.root - tip"))
        text = solid3d_modal_summary(result)
        @test occursin("Parts: 2", text) && occursin("Rigid body modes: 0", text)
        pressed = run_solid3d_modal_case(beam_case("solid3d_modal"; contact=friction, load=press, analysis=Dict{String, Any}("load_stress" => "off")))
        @test pressed.modal.frequencies_hz[1] ≈ result.modal.frequencies_hz[1] rtol = 0.05
        # 누르는 힘 P가 만든 응력은 외팔보의 첫 진동수를 약 √(1 − P / P_cr)배로 낮춘다. P_cr = π² E I / (4 L²).
        softened = run_solid3d_modal_case(beam_case("solid3d_modal"; contact=friction, load=press))
        buckling_n = pi^2 * 200e9 * (0.04 * 0.02^3 / 12) / (4 * 0.4^2)
        @test softened.modal.frequencies_hz[1] / pressed.modal.frequencies_hz[1] ≈ sqrt(1 - 1e4 / buckling_n) rtol = 5e-3
        @test !isempty(reasons(pressed, "analysis.contact_state"))
        # 하중이 만든 응력을 빼면 그 크기를 어림해 알린다. 넣고 푼 결과와 같다.
        left_out = only(decision for decision in pressed.decisions.decisions if decision.name == "result.load_stiffening")
        @test left_out.estimate ≈ 1 - softened.modal.frequencies_hz[1] / pressed.modal.frequencies_hz[1] rtol = 0.02
        @test startswith(left_out.reason, "경고") && isempty(reasons(softened, "result.load_stiffening"))
        # 부품마다 나눈 모드를 이으면 조립품의 모드다.
        part_shapes = [NuriSolid3D.part_modes(result.modal, number).modes for number in 1:2]
        @test reduce(vcat, part_shapes) == result.modal.modes
        response = run_solid3d_harmonic_case(beam_case("solid3d_harmonic"; base=Dict{String, Any}("acceleration" => [0.0, 0.0, 10.0]),
            analysis=Dict{String, Any}("frequency_range" => [10.0, 400.0]), point=Any[Dict{String, Any}("position" => collect(END_POINT))],
            output=Dict{String, Any}("vtk" => joinpath(directory, "shake.vtk"))))
        @test response.peak_frequency_hz ≈ result.modal.frequencies_hz[1] rtol = 1e-3
        @test isfile(joinpath(directory, "shake_2.vtk"))
        @test occursin("Parts: 2", solid3d_harmonic_summary(response))
    end
    # 붙이기만 한 조립품을 당기면서 흔든다. 당기는 응력은 어디서나 F / A = 12.5 MPa이고, 고정한 끝에서 굽힘 응력에 더해진다.
    loads = Any[Dict{String, Any}("part" => "tip", "face" => "x_max", "force" => [0.0, 0.0, 10.0]),
                Dict{String, Any}("part" => "tip", "face" => "x_max", "force" => [1e4, 0.0, 0.0], "steady" => true)]
    pulled_with(changes...) = run_solid3d_harmonic_case(beam_case("solid3d_harmonic"; load=loads, analysis=Dict{String, Any}("frequency_range" => [10.0, 60.0], changes...)))
    pulled = pulled_with("load_stress" => "off")
    tip = only(part for part in pulled.parts if part.name == "tip")
    mean_pa = NuriSolid3D.sample_combined_stress(tip.response, NuriSolid3D.vibration_sampler(tip.response), NuriSolid3D.vibration_at(tip.response, 10.0),
                                                 (0.3, 0.02, 0.01), (0.0, 0.0, 0.0)).mean_pa
    @test mean_pa ≈ 12.5e6 rtol = 0.01
    @test pulled.has_steady_load && all(part -> part.check.combined !== nothing, pulled.parts)
    # 흔들리는 하중만 있으면 합칠 응력이 없다.
    plain = run_solid3d_harmonic_case(beam_case("solid3d_harmonic"; load=loads[1:1], analysis=Dict{String, Any}("frequency_range" => [10.0, 60.0])))
    @test !plain.has_steady_load && all(part -> part.check.combined === nothing, plain.parts)
    @test plain.peak_displacement_m ≈ pulled.peak_displacement_m rtol = 1e-6
    # STEP에 입체가 여럿이면 [[part]]가 없어도 조립품이다.
    step(name) = Dict{String, Any}("geometry" => Dict{String, Any}("step" => joinpath(@__DIR__, "..", "..", "..", "examples", "step", name)))
    @test NuriSolid3D.is_assembly_case(step("lap_joint.step")) && !NuriSolid3D.is_assembly_case(step("plate_hole.step"))
    # 자동이면 당기는 응력이 이은 막대를 단단하게 한다. 막대 하나를 같은 힘으로 당겼을 때와 같은 비율로 진동수가 오른다.
    stiffened = pulled_with()
    whole_state = solve_static(problem(WHOLE, 0.02; clamped=true, force_n=(1e4, 0.0, 0.0)); geometric_nonlinearity="off", buckling_check="off").solution
    rise = solve_modes(whole_state.problem; mode_count=1, loaded_state=whole_state).frequencies_hz[1] / solve_modes(whole_state.problem; mode_count=1).frequencies_hz[1]
    first_hz(result) = result.response.modal.frequencies_hz[1]
    @test rise > 1.005
    @test first_hz(stiffened) / first_hz(pulled) ≈ rise rtol = 2e-4
    @test stiffened.peak_displacement_m < pulled.peak_displacement_m
    @test any(contains("강성에 넣고 풂"), reasons(stiffened, "result.load_stiffening")) && any(contains("강성에는 넣지 않음"), reasons(pulled, "result.load_stiffening"))
    estimate(result) = only(decision.estimate for decision in result.decisions.decisions if decision.name == "result.load_stiffening")
    @test estimate(stiffened) ≈ rise - 1 rtol = 0.02
    @test estimate(pulled) ≈ rise - 1 rtol = 0.02
    pulled_modes = run_solid3d_modal_case(beam_case("solid3d_modal"; load=loads[2:2]))
    @test pulled_modes.modal.frequencies_hz[1] ≈ first_hz(stiffened) rtol = 1e-3
    # 양 끝을 막은 막대를 데우면 힘 P = E A α ΔT로 눌려서 진동수가 약 √(1 − 0.97 P / P_cr)배로 내린다. P_cr = 4 π² E I / L². 막대 하나를 풀 때와 같은 비율이다.
    ends = Any[Dict{String, Any}("part" => "root", "face" => "x_min"), Dict{String, Any}("part" => "tip", "face" => "x_max")]
    steel = Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3, "density" => 7800.0, "thermal_expansion" => 1.2e-5)
    heat = Dict{String, Any}("rise" => 20.0)
    drop(run) = run("auto") / run("off")
    joined_hz(load_stress) = run_solid3d_modal_case(beam_case("solid3d_modal"; fixed=ends, material=steel, temperature=heat,
                                                              analysis=Dict{String, Any}("load_stress" => load_stress, "mode_count" => 1))).modal.frequencies_hz[1]
    whole_bar = Dict{String, Any}("geometry" => part_table("whole", WHOLE)["geometry"], "material" => steel, "temperature" => heat, "mesh" => Dict{String, Any}("element_size" => 0.02),
                                  "fixed" => Any[Dict{String, Any}("face" => "x_min"), Dict{String, Any}("face" => "x_max")])
    whole_hz(load_stress) = run_solid3d_modal_case(NuriCore.Case("whole", "solid3d_modal", merge(whole_bar,
        Dict{String, Any}("analysis" => Dict{String, Any}("load_stress" => load_stress, "mode_count" => 1))))).modal.frequencies_hz[1]
    heated_share = 1.2e-5 * 20.0 * 0.4^2 * (0.04 * 0.02) / (4 * pi^2 * (0.04 * 0.02^3 / 12))
    @test drop(joined_hz) ≈ sqrt(1 - 0.97 * heated_share) rtol = 2e-3
    @test drop(joined_hz) ≈ drop(whole_hz) rtol = 2e-3
    # 좌굴할 때까지 누르면 진동수가 없다. 좌굴에 가까우면 일정한 응력이 부정확할 수 있다고 알린다.
    pushed(force_n) = beam_case("solid3d_harmonic"; load=[loads[1:1]; Dict{String, Any}("part" => "tip", "face" => "x_max", "force" => [-force_n, 0.0, 0.0], "steady" => true)],
                                analysis=Dict{String, Any}("frequency_range" => [10.0, 60.0]))
    @test any(contains("경고"), reasons(run_solid3d_harmonic_case(pushed(4e4)), "result.load_stiffening"))
    @test_throws ArgumentError run_solid3d_harmonic_case(pushed(3e5))
    # 마찰 없는 접촉에서는 넣지 못한다. 고정이 없으면 하중을 받은 상태를 구할 수 없다.
    slippery = Any[Dict{String, Any}("parts" => ["root", "tip"], "type" => "frictionless")]
    @test_throws ArgumentError run_solid3d_modal_case(beam_case("solid3d_modal"; contact=slippery, load=press, analysis=Dict{String, Any}("load_stress" => "on")))
    @test any(contains("마찰 없는 접촉"), reasons(run_solid3d_modal_case(beam_case("solid3d_modal"; contact=slippery, load=press)), "analysis.load_stress"))
    @test_throws ArgumentError run_solid3d_modal_case(beam_case("solid3d_modal"; fixed=Any[], analysis=Dict{String, Any}("load_stress" => "on")))
    @test_throws ArgumentError run_solid3d_modal_case(beam_case("solid3d_modal"; analysis=Dict{String, Any}("load_stress" => "maybe")))
    # 누르는 하중이 일정하지 않고 흔들리면 누르는 접촉이 없다.
    @test_throws ArgumentError run_solid3d_harmonic_case(beam_case("solid3d_harmonic"; contact=friction, load=press,
        analysis=Dict{String, Any}("frequency_range" => [10.0, 400.0])))
end

@testset "조립품에서 최대 응력 근처의 요소를 나누기" begin
    table(; values...) = Dict{String, Any}(string(key) => value for (key, value) in values)
    box(center, size) = table(type="box", center=center, size=size)
    hole = table(type="cylinder", center=[0.03, 0.03, 0.0], axis=[0.0, 0.0, 1.0], radius=0.01, length=0.04, operation="difference")
    # 구멍 뚫린 판 끝에 토막을 붙이고, 일정하게 당기면서 옆으로 흔든다.
    function run_joined(; refinement=table(), changes...)
        run_solid3d_harmonic_case(NuriCore.Case("joined", "solid3d_harmonic", merge(table(
            material=table(youngs_modulus=200e9, poisson_ratio=0.3, density=7800.0), mesh=merge(table(element_size=0.01), refinement),
            part=Any[table(name="plate", geometry=table(shapes=Any[box([0.05, 0.03, 0.005], [0.1, 0.06, 0.01]), hole])),
                     table(name="block", geometry=table(shapes=Any[box([0.115, 0.03, 0.005], [0.03, 0.06, 0.01])]))],
            fixed=Any[table(part="plate", face="x_min")], analysis=table(frequency_range=[100.0, 900.0]),
            load=Any[table(part="block", face="x_max", force=[0.0, 0.0, 20.0]), table(part="block", face="x_max", force=[1e4, 0.0, 0.0], steady=true)]), table(; changes...))))
    end
    even = run_joined()
    @test all(part -> part.check.refinement === nothing, even.parts) # 요소 크기를 정하면 나누지 않는다.
    refined = run_joined(; refinement=table(stress_refinement=true, max_refinements=2))
    plate, block = refined.parts
    meshes(result) = [part.response.modal.problem.mesh for part in result.parts]
    @test length(plate.check.refinement.steps) == 3 && length(meshes(refined)[1].active_elements) > length(meshes(even)[1].active_elements)
    @test plate.total_change ≈ abs(plate.check.refinement.steps[3].separate_pa[2] / plate.check.refinement.steps[2].separate_pa[2] - 1)
    # 고른 격자 두 개의 응력이 같아도 한 번은 나눈다. 성긴 두 격자의 틀린 답이 우연히 같을 수 있다. 나눈 답도 같으면 거기서 멈춘다.
    settled = [after for (before, after) in zip(even.parts, refined.parts) if max(before.total_change, before.fatigue_change) <= 0.03]
    @test !isempty(settled)
    for part in settled
        changes = abs.(NuriSolid3D.stress_changes(part.check.refinement.steps))
        @test !isempty(changes) && (length(changes) == 1) == (changes[1] <= 0.03)
    end
    @test count(decision -> decision.name == "mesh.stress_refinements", refined.decisions.decisions) == 2
    # 모드는 고른 격자의 것을 고쳐 쓰지만, 나눈 격자에서 처음부터 찾은 답과 같다.
    response = refined.response
    fresh = solve_harmonic(response.modal.problem, (100.0, 900.0); damping_ratio=response.damping_ratio)
    @test fresh.modal.frequencies_hz[1] ≈ response.modal.frequencies_hz[1] rtol = 1e-5
    @test maximum(fresh.displacement_amplitudes_m) ≈ maximum(response.displacement_amplitudes_m) rtol = 1e-3
    # 최대에 가까운 응력이 넓게 퍼진 큰 부품은 나누지 않는다. 일부만 나누거나, 한도에 견주어 작은 부품은 나눈다.
    coarse_mesh = solid_mesh(WHOLE, 0.02; origin=bounding_box(WHOLE).lo)
    elements = coarse_mesh.active_elements
    everywhere, corner = refine_elements(coarse_mesh, elements), refine_elements(coarse_mesh, elements[1:2])
    @test NuriSolid3D.is_broadly_stressed(coarse_mesh, everywhere, 1000)
    @test !NuriSolid3D.is_broadly_stressed(coarse_mesh, corner, 1000) && !NuriSolid3D.is_broadly_stressed(coarse_mesh, everywhere, 1e6)
    @test occursin("한도 (3.0%) 안", NuriSolid3D.unrefined_part_reason(0.02, 0.03)) && occursin("넓게 퍼져", NuriSolid3D.unrefined_part_reason(0.032, 0.03))
    # 자유도의 한도를 넘으면 나누지 않고 그 까닭을 적는다.
    even_dofs = sum(NuriSolid3D.free_dof_count, meshes(even))
    limited = run_joined(; refinement=table(stress_refinement=true, max_dofs=even_dofs + 100)).parts[1]
    @test length(limited.check.refinement.steps) == 1 && limited.check.refinement.status == :limit && occursin("자유도", limited.check.refinement.reason)
    @test limited.total_change ≈ even.parts[1].total_change

    # 자동: 접촉이 모두 붙임이고 요소 크기가 모두 자동일 때만 켠다.
    wants(params) = (log = NuriCore.DecisionLog(); (NuriSolid3D.wants_part_refinement!(log, params), only(log.decisions).reason))
    @test wants(table())[1] && wants(table(contact=Any[table(type="bonded"), table(type="none")]))[1]
    @test !wants(table(contact=Any[table(type="friction")]))[1] && occursin("접촉", wants(table(contact=Any[table(type="friction")]))[2])
    @test wants(table(contact=Any[table(type="friction")], mesh=table(stress_refinement=true)))[1]
    @test !wants(table(part=Any[table(name="a"), table(mesh=table(element_size=0.01))]))[1]
end

@testset "나누다가 최대 응력이 붙인 자리의 끝에 오면 뺀다" begin
    response = solve_harmonic(joined_beam(; force_n=(0.0, 0.0, 10.0)), (10.0, 60.0); damping_ratio=0.02)
    part = NuriSolid3D.part_response(response, 1)
    stress_pa, point, frequency_hz = NuriSolid3D.vibration_peak(part, nothing)
    function state_with(place)
        exclusion = NuriSolid3D.empty_exclusion(ROOT, 0.01)
        check = NuriSolid3D.VibrationStressCheck(stress_pa, point, frequency_hz, 0.1, exclusion, 2 * stress_pa, nothing, nothing)
        step(size_pa) = NuriSolid3D.StressRefinementStep(1, 1, size_pa, point)
        return NuriSolid3D.PartRefinement(NuriSolid3D.PartVibration("root", part, check, 0.1, 0.1), [place], nothing, false, [step(stress_pa / 1.05), step(stress_pa)], :continue, "")
    end
    edge(is_always) = NuriSolid3D.SingularPlace("끝", [(point, point .+ (0.0, 0.001, 0.0))], nothing, is_always)
    always = state_with(edge(true))
    @test NuriSolid3D.exclude_part_place!(always, :continue, 4) && isempty(always.places) && only(always.even.check.exclusion.spots).description == "끝"
    # 먼저 멈춘 부품의 응력이 다른 부품을 나눈 뒤에 많이 바뀌면 정해지지 않은 것으로 본다.
    louder = solve_harmonic(joined_beam(; force_n=(0.0, 0.0, 11.0)), (10.0, 60.0); damping_ratio=0.02)
    function stopped(later, is_current)
        state = state_with(edge(false))
        state.status, state.steps = :converged, [NuriSolid3D.StressRefinementStep(1, 1, ratio * NuriSolid3D.largest_vibration_stress(part)[1], point) for ratio in (0.99, 1.0)]
        return NuriSolid3D.refined_part(state, NuriSolid3D.part_response(later, 1), 0, 0.03, is_current)
    end
    changed, same, current = stopped(louder, false), stopped(response, false), stopped(response, true)
    @test changed.check.refinement.status == :limit
    @test changed.total_change ≈ 0.1 rtol = 1e-6
    @test same.check.refinement.status == :converged && same.total_change ≈ current.total_change ≈ 1 / 0.99 - 1
    # 언제나 무한대라고 할 수 없는 자리는 응력이 계속 커질 때만 뺀다.
    @test !NuriSolid3D.exclude_part_place!(state_with(edge(false)), :continue, 4)
    @test NuriSolid3D.exclude_part_place!(state_with(edge(false)), :growing, 4)
end

end
