# 3D 해석의 시간을 OpenFOAM, CalculiX와 같은 컴퓨터에서 비교한다 (작업 170). CPU 1개, 컴파일 시간은 뺀다. 같은 계산을 두 번 하고 두 번째를 잰다.
# 쓰임: JULIA_NUM_THREADS=1 julia --project=. benchmarks/compare/speed_3d.jl <사례> ...
#   사례: cavity, column, plate, plate_auto, contact, heat, heat_auto, heat_transient, modal, tee, sphere
# 상대의 시간은 benchmarks/openfoam, benchmarks/calculix의 스크립트를 OMP_NUM_THREADS=1로 돌려 잰다. 결과는 docs/accuracy.md의 "속도"에 적는다.
# 다른 계산이 돌지 않을 때 잰다.
using LinearAlgebra
using NuriCore
using NuriFlow3D
using NuriGeometry
using NuriHeat3D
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

# 구멍 난 판의 정상 열전도 (벤치마크 H4). 상대: calculix/heat3d_plate_hole. 오차는 같은 폴더의 1.2 mm 격자와의 차이다.
function heat_problem()
    hole = Cylinder((-0.02, 0.005, 0.0), (0.0, 0.0, 1.0), 0.008, 0.02)
    shape = ShapeDifference(Box((0.0, 0.0, 0.0), (0.1, 0.06, 0.01)), hole)
    return HeatProblem3D(shape; conductivity_W_mK=200.0, boundary_conditions=[
        TemperatureBC(RegionSelector(Cylinder((-0.02, 0.005, 0.0), (0.0, 0.0, 1.0), 0.0081, 0.02)), 400.0),
        ConvectionBC(RegionSelector(Box((0.0, 0.0, 0.005), (1.0, 1.0, 1e-9))), 200.0, 300.0),
        ConvectionBC(RegionSelector(Box((0.0, 0.0, -0.005), (1.0, 1.0, 1e-9))), 200.0, 300.0)])
end

# `make_tree(shape)`가 만든 격자로 풀고 시간과 점 4개의 가장 큰 오차를 적는다.
function report_heat(make_tree, name)
    problem = heat_problem()
    probes = [(0.03, 0.0, 0.0), (0.0, 0.02, 0.0), (0.04, -0.02, 0.004), (-0.02, -0.02, -0.004)]
    reference_K = [366.3493, 381.5493, 363.8920, 384.6070]
    error_K = 0.0
    seconds = second_run() do
        space = Q1Space(problem, make_tree(problem.shape))
        solution = solve_steady(problem, space)
        error_K = maximum(abs(evaluate_field(space, solution.temperature_K, probe)[1] - value) for (probe, value) in zip(probes, reference_K))
    end
    report(name, seconds, @sprintf("max_error=%.4f K", error_K))
end

function heat()
    for level in (2, 3, 4)
        report_heat("heat surface_level=$(level)") do shape
            heat_octree(shape; root_size_m=0.01, interior_level=level - 1, surface_level=level, max_level=level + 1)
        end
    end
    for level in (2, 3)
        report_heat(shape -> uniform_heat_octree(shape, level; root_size_m=0.01), "heat uniform_level=$(level)")
    end
end

# 같은 문제를 케이스 파일의 자동 격자 설정으로 푼다.
function heat_auto()
    report_heat("heat_auto") do shape
        settings = decide_heat3d_mesh!(NuriCore.DecisionLog(), shape, Dict{String, Any}())
        NuriHeat3D.initial_heat_octree(shape, settings)
    end
end

# 한쪽을 고정한 구멍 난 판의 진동수 6개 (벤치마크 V3). 상대: calculix/solid3d_modal. 오차는 같은 폴더의 1.2 mm 격자와의 차이다.
function modal()
    shape = read_step(joinpath(@__DIR__, "..", "..", "examples", "step", "plate_hole.step"))
    steel = LinearElastic(200e9, 0.3; density_kg_m3=7800.0)
    reference_hz = [789.4203, 2719.659, 3811.705, 4949.595, 9068.663, 11768.71]
    for h in (0.01, 0.005)
        largest = 0.0
        seconds = second_run() do
            mesh = solid_mesh(shape, h)
            support = FixedSupport(face_quadrature(mesh, bounding_face(shape, "x_min")), [1, 2, 3], (0.0, 0.0, 0.0))
            result = solve_modes(SolidProblem(mesh, steel; supports=[support]); mode_count=6)
            largest = maximum(abs.(result.frequencies_hz ./ reference_hz .- 1))
        end
        report("modal h=$(h)", seconds, @sprintf("max_error=%.2e", largest))
    end
end

# 갈라진 관 Re 100 (벤치마크 I3). 상대: openfoam/tee.sh. 오차는 칸 0.33 mm의 OpenFOAM과의 차이다.
function tee()
    catalog = boundary_faces(read_step(joinpath(@__DIR__, "..", "..", "examples", "step", "pipe_tee.step"); tolerance_m=2e-6))
    velocity = 0.01
    ports = [FlowPort("in", catalog, [2]; velocity=velocity, profile=:developed), FlowPort("main", catalog, [3]; pressure=0.0),
             FlowPort("branch", catalog, [5]; pressure=0.0)]
    for cells in (8, 12)
        drop_Pa = 0.0
        seconds = second_run() do
            simulation = InternalFlowSimulation(FluidRegion(catalog, ports), 0.01 / cells; nu=1e-6, density=1000.0,
                                                reference_velocity=velocity, reference_length=0.01)
            run_until_steady!(simulation; end_time=400.0)
            drop_Pa = port_pressure(simulation, 1) - port_pressure(simulation, 2)
        end
        report("tee D/h=$(cells)", seconds, @sprintf("drop_error=%+.4f", drop_Pa / 0.10933 - 1))
    end
end

# 같은 판의 비정상 열전도 (벤치마크 H7), 30 s까지. 상대: calculix/heat3d_plate_hole의 "비정상". 기준은 간격 0으로 외삽한 값이다.
function heat_transient()
    steady = heat_problem()
    problem = HeatProblem3D(steady.shape; conductivity_W_mK=200.0, density_heat_capacity_J_m3K=2.43e6,
        initial_temperature_K=300.0, boundary_conditions=steady.boundary_conditions)
    probes = [(0.03, 0.0, 0.0), (0.0, 0.02, 0.0), (0.04, -0.02, 0.004), (-0.02, -0.02, -0.004)]
    reference_K = [319.367 357.464 313.357 362.393; 338.863 368.562 333.898 375.739; 350.652 374.214 346.762 380.102]
    for (surface_level, time_step_s) in ((3, 0.1), (3, 0.5), (4, 0.1))
        error_K = 0.0
        seconds = second_run() do
            tree = heat_octree(problem.shape; root_size_m=0.01, interior_level=surface_level - 1, surface_level, max_level=surface_level + 1)
            space = Q1Space(problem, tree)
            history = solve_transient(problem, space; end_time_s=30.0, time_step_s, save_every=round(Int, 10 / time_step_s))
            values = [evaluate_field(space, history.temperatures_K[n + 1], probe)[1] for n in 1:3, probe in probes]
            error_K = maximum(abs.(values .- reference_K))
        end
        report("heat_transient surface_level=$(surface_level) dt=$(time_step_s)", seconds, @sprintf("max_error=%.4f K", error_K))
    end
end

# 구 Re 100의 정상 항력 (옥트리 D/16, long_flow3d_octree.jl과 같은 설정). 상대: openfoam/sphere.sh 0.01. 길어서 한 번만 잰다.
function sphere()
    params = Dict{String, Any}(
        "fluid" => Dict{String, Any}("viscosity" => 0.01),
        "domain" => Dict{String, Any}("lower" => [-4.0, -4.0, -4.0], "upper" => [12.0, 4.0, 4.0]),
        "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "sphere", "center" => [0.0, 0.0, 0.0], "radius" => 0.5)]),
        "boundary" => Dict{String, Any}("x_min" => Dict{String, Any}("type" => "inflow", "velocity" => [1.0, 0.0, 0.0]),
            "x_max" => "outflow", "y_min" => "slip", "y_max" => "slip", "z_min" => "slip", "z_max" => "slip"),
        "grid" => Dict{String, Any}("type" => "octree", "cell_size" => 1 / 16, "levels" => 3,
            "refine_boxes" => Any[Dict{String, Any}("lower" => [-1.0, -1.0, -1.0], "upper" => [4.0, 1.0, 1.0], "cell_size" => 0.125)]),
        "time" => Dict{String, Any}("end_time" => 60.0, "steady_tolerance" => 1e-4),
        "report" => Dict{String, Any}("reference_velocity" => 1.0, "reference_area" => pi / 4))
    seconds = @elapsed result = run_flow3d(params)
    drag = Dict(result.report)["force_coefficient_x"]
    report("sphere", seconds, @sprintf("Cd=%.4f steady=%s steps=%d", drag, result.run_status.steady, result.run_status.steps))
end

const CASES = Dict("cavity" => cavity, "column" => column, "plate" => plate, "plate_auto" => plate_auto, "contact" => contact,
                   "heat" => heat, "heat_auto" => heat_auto, "heat_transient" => heat_transient, "modal" => modal, "tee" => tee, "sphere" => sphere)
foreach(name -> CASES[name](), ARGS)
