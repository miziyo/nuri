# 3D 해석의 시간을 OpenFOAM, CalculiX와 같은 컴퓨터에서 비교한다 (작업 170). CPU 1개, 컴파일 시간은 뺀다. 같은 계산을 두 번 하고 두 번째를 잰다.
# 쓰임: JULIA_NUM_THREADS=1 julia --project=. benchmarks/compare/speed_3d.jl <사례> ...
#   사례: cavity, column, plate, plate_auto, contact
# 상대의 시간은 benchmarks/openfoam, benchmarks/calculix의 스크립트를 OMP_NUM_THREADS=1로 돌려 잰다. 결과는 docs/accuracy.md의 "속도"에 적는다.
# 다른 계산이 돌지 않을 때 잰다.
using LinearAlgebra
using NuriFlow3D
using NuriGeometry
using NuriSolid3D
using Printf

BLAS.set_num_threads(1)

const STEEL = LinearElastic(200e9, 0.3)

report(name, seconds, note) = (@printf("SPEED_3D %s nuri=%.1f s %s\n", name, seconds, note); flush(stdout))
second_run(calculate) = (calculate(); (@elapsed calculate()))

# 공동 Re 100, 32³ 칸, 20 s까지. 상대: cavity3d.sh 32 0.01 <폴더> 20
function cavity()
    params = Dict{String, Any}(
        "fluid" => Dict{String, Any}("viscosity" => 0.01),
        "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [1.0, 1.0, 1.0]),
        "boundary" => Dict{String, Any}("z_max" => Dict{String, Any}("type" => "wall", "velocity" => [1.0, 0.0, 0.0])),
        "grid" => Dict{String, Any}("cell_size" => 1 / 32),
        "time" => Dict{String, Any}("end_time" => 20.0, "steady_tolerance" => 1e-12, "scheme" => "central"))
    steps = 0
    seconds = second_run(() -> steps = run_flow3d(params).simulation.steps)
    report("cavity", seconds, "steps=$(steps)")
end

# 물기둥 붕괴 N = 32, 0.4 s까지. 상대: dambreak3d.sh column 32
function column()
    h = 0.146 / 32
    wall, slip = VelocityBC((0.0, 0.0, 0.0)), SlipBC()
    boundaries = DomainBoundaries((wall, slip, wall), (wall, slip, wall))
    fluids = FluidPair(1000.0, 1.2, 1.0e-3, 1.8e-5)
    steps = 0
    seconds = second_run() do
        simulation = FreeSurfaceSimulation(StaggeredGrid((0.0, 0.0, 0.0), h, (128, 4, 128)), boundaries,
                                           (center, size) -> center[1] < 0.146 && center[3] < 0.292 ? 1.0 : 0.0; fluids=fluids)
        run_free_surface!(simulation; end_time=0.4)
        steps = simulation.steps
    end
    report("column", seconds, "steps=$(steps)")
end

# 구멍 뚫린 판 (STEP) 당기기. 상대: calculix/solid3d_plate_hole. 판 전체를 똑같이 잘게 나눈 격자다.
function plate()
    shape = read_step(joinpath(@__DIR__, "..", "..", "examples", "step", "plate_hole.step"))
    catalog = boundary_faces(shape)
    for h in (0.004, 0.0025, 0.002)
        stress_pa = 0.0
        seconds = second_run() do
            mesh = solid_mesh(shape, h)
            face(number) = face_quadrature(mesh, CadFaceSelector(catalog, [number]))
            problem = SolidProblem(mesh, STEEL;
                supports=[FixedSupport(face(number), [axis], (0.0, 0.0, 0.0)) for (number, axis) in ((1, 1), (2, 2), (5, 3))],
                loads=[surface_load_from_pressure(face(6), -100e6)])
            solution, _ = solve_linear(problem)
            stress_pa = first(largest_von_mises(solution))
        end
        report("plate h=$(h)", seconds, @sprintf("stress_error=%+.3f", stress_pa / 3.1995e8 - 1))
    end
end

# 같은 판을 자동 설정으로 푼다: 요소 크기 5 mm에서 시작해 최대 응력 근처만 나눈다. STEP 파일 읽기와 격자 만들기도 시간에 넣는다.
function plate_auto()
    params = Dict{String, Any}("step" => joinpath(@__DIR__, "..", "..", "examples", "step", "plate_hole.step"))
    refinement = nothing
    seconds = second_run() do
        shape = shape_from_table(params; step_tolerance_ratio=1e-5)
        catalog = boundary_faces(shape)
        previous = nothing
        function problem_for(mesh)
            face(number) = face_quadrature(mesh, CadFaceSelector(catalog, [number]))
            previous = SolidProblem(mesh, STEEL; previous=previous,
                supports=[FixedSupport(face(number), [axis], (0.0, 0.0, 0.0)) for (number, axis) in ((1, 1), (2, 2), (5, 3))],
                loads=[surface_load_from_pressure(face(6), -100e6)])
            return previous
        end
        _, refinement = solve_stress_refined(problem_for, solid_mesh(shape, 0.005))
    end
    last_step = refinement.steps[end]
    report("plate_auto", seconds, @sprintf("dof=%d stress_error=%+.3f", last_step.dof_count, last_step.stress_pa / 3.1995e8 - 1))
end

# 기울어지는 블록 (마찰 접촉). 상대: calculix/solid3d_contact.jl
function contact()
    block, base = Box((0.0, 0.01, 0.02), (0.04, 0.02, 0.04)), Box((0.0, 0.02, -0.01), (0.12, 0.04, 0.02))
    held(mesh, shape, face, axes) = FixedSupport(face_quadrature(mesh, bounding_face(shape, face)), axes, (0.0, 0.0, 0.0))
    for h in (0.0067, 0.004)
        displacement_m = 0.0
        seconds = second_run() do
            block_mesh, base_mesh = solid_mesh(block, h), solid_mesh(base, 1.25 * h)
            load = surface_load_from_force(face_quadrature(block_mesh, bounding_face(block, "z_max")), (2000.0, 0.0, -10000.0))
            parts = [SolidPart("block", SolidProblem(block_mesh, STEEL; supports=[held(block_mesh, block, "y_min", [2])], loads=[load], allow_free=true)),
                     SolidPart("base", SolidProblem(base_mesh, STEEL; supports=[held(base_mesh, base, "y_min", [2]), held(base_mesh, base, "z_min", [1, 2, 3])]))]
            pair = find_contact(parts, 1, 2; kind=:friction, friction_coefficient=0.5, search_distance_m=h, gap_tolerance_m=1e-9)
            displacement_m = displacement_at(solve_contact(parts, [pair]).solutions[1], (-0.02, 0.0, 0.04))[1]
        end
        report("contact h=$(h)", seconds, @sprintf("displacement_error=%+.4f", displacement_m / 4.94952e-6 - 1))
    end
end

const CASES = Dict("cavity" => cavity, "column" => column, "plate" => plate, "plate_auto" => plate_auto, "contact" => contact)
foreach(name -> CASES[name](), ARGS)
