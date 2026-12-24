# 103i. 하중을 받은 상태에서 흔들리는 응답: 늘여 놓은 막대의 정확한 해 (격자 3개), 누른 STEP 판의 CalculiX,
#       눌러 맞댄 막대의 정확한 해를 검사한다. V4와 V5는 일정한 응력과 흔들리는 응력을 합친 값이다 (작업 193).
#       V6과 V7은 조립품의 부품마다의 값이다 (작업 195): 두 재질을 붙인 판의 CalculiX, 억지로 끼운 고리의 라메 식.
#       V8은 V6에 당긴 응력이 강성을 바꾸는 효과를 넣은 것이다 (작업 199).
module Solid3DLoadedHarmonicBenchmark

using NuriCore
using NuriGeometry
using NuriSolid3D
using Printf
using Test

const E = 200e9
const DENSITY = 7800.0
const DAMPING = 0.02
const LENGTH_M = 0.5
const SIDE_M = 0.05

# 한쪽을 고정한 막대 (ν = 0)의 끝을 힘 F로 흔들 때의 정확한 해. `modulus`: 그 상태의 접선 강성 (처음 단면과 길이 기준).
wave_number(k) = (k - 0.5) * pi / LENGTH_M
natural_omega(k, modulus) = wave_number(k) * sqrt(modulus / DENSITY)
# `kept`보다 높은 모드는 정적으로만 따라간다 (풀이가 넣지 않은 모드를 다루는 방법).
transfer(omega, k, modulus, kept=typemax(Int)) = k > kept ? complex(1 / natural_omega(k, modulus)^2) :
    1 / complex(natural_omega(k, modulus)^2 - omega^2, 2 * DAMPING * natural_omega(k, modulus) * omega)
end_displacement(omega, force_n, modulus, kept=typemax(Int)) =
    sum(2 * force_n / (DENSITY * SIDE_M^2 * LENGTH_M) * transfer(omega, k, modulus, kept) for k in 200_000:-1:1)
# 위치 x의 단면에 걸리는 힘 / 처음 단면적. 정적 몫 F / A에 모드의 동적 몫을 더한다.
section_stress(x_m, omega, force_n, modulus) = force_n / SIDE_M^2 +
    sum(2 * modulus * force_n / (DENSITY * SIDE_M^2 * LENGTH_M) * wave_number(k) * sin(wave_number(k) * LENGTH_M) * cos(wave_number(k) * x_m) *
        (transfer(omega, k, modulus) - 1 / natural_omega(k, modulus)^2) for k in 20_000:-1:1)

# 길이 방향으로 [from_m, to_m]인 막대. 옆면은 옆으로 움직이지 않는다.
function bar_problem(mesh, bar, force_n; is_fixed=true)
    support(name, components) = FixedSupport(face_quadrature(mesh, bounding_face(bar, name)), components, (0.0, 0.0, 0.0))
    supports = [support("y_min", [2]), support("y_max", [2]), support("z_min", [3]), support("z_max", [3])]
    if is_fixed
        push!(supports, support("x_min", [1, 2, 3]))
    end
    loads = force_n == 0 ? SurfaceLoad[] : [surface_load_from_force(face_quadrature(mesh, bounding_face(bar, "x_max")), (force_n, 0.0, 0.0))]
    return SolidProblem(mesh, LinearElastic(E, 0.0; density_kg_m3=DENSITY); supports=supports, loads=loads, penalty_factor=1e6, allow_free=!is_fixed)
end
bar_box(from_m, to_m) = Box(((from_m + to_m) / 2, SIDE_M / 2, SIDE_M / 2), (to_m - from_m, SIDE_M, SIDE_M))

listed(numbers) = join([@sprintf("%.2e", number) for number in numbers], ",")

@testset "103i. 하중을 받은 상태의 응답" begin
    # V1. 막대를 1.05배로 늘여 놓고 흔든다. St. Venant–Kirchhoff, ν = 0: 끝의 힘 / 처음 단면적 P = E F (F² − 1) / 2,
    # 접선 강성 dP/dF = E (3F² − 1) / 2 (늘이지 않은 막대의 1.154배). 밀도는 처음 부피 기준이다.
    # 진동수와 오차의 정의는 103e의 V1과 같다. 허용: total 1e-3, 관측 차수 3 이상. 응력 5e-3.
    stretch = 1.05
    pull_pa = E * stretch * (stretch^2 - 1) / 2
    modulus = E * (3 * stretch^2 - 1) / 2
    first_hz = natural_omega(1, modulus) / (2 * pi)
    force_n = 1000.0
    end_point = (LENGTH_M, 0.02, 0.02)
    bar = bar_box(0.0, LENGTH_M)
    sizes_m = [0.1, 0.05, 0.025]
    responses = map(sizes_m) do h
        mesh = solid_mesh(bar, h)
        state = solve_large_deformation(bar_problem(mesh, bar, pull_pa * SIDE_M^2))
        return solve_harmonic(bar_problem(mesh, bar, force_n), (0.0, 4 * first_hz); damping_ratio=DAMPING, loaded_state=state)
    end
    errors = map(responses) do response
        largest_error(kept) = maximum(first_hz .* (0.5, 1.0, 2.0, 3.0)) do frequency_hz
            exact = end_displacement(2 * pi * frequency_hz, force_n, modulus, kept)
            return abs(vibration_at(response, frequency_hz, end_point)[1] - exact) / abs(end_displacement(0.0, force_n, modulus))
        end
        axial_mode_count = count(k -> natural_omega(k, modulus) <= 2 * pi * response.modal.frequencies_hz[end] * (1 + 1e-3), 1:100)
        return (total=largest_error(typemax(Int)), mesh=largest_error(axial_mode_count))
    end
    mesh_errors = [error.mesh for error in errors]
    orders = [log(mesh_errors[n] / mesh_errors[n + 1]) / log(sizes_m[n] / sizes_m[n + 1]) for n in 1:2]
    # 흔들리는 응력 (두 번째 Piola–Kirchhoff): δS = E F δF, 단면의 힘은 dP/dF δF이다.
    stress_pa, stress_point, stress_hz = largest_vibration_stress(responses[3])
    exact_stress_pa = E * stretch / modulus * abs(section_stress(0.0, 2 * pi * stress_hz, force_n, modulus))
    stress_error = stress_pa / exact_stress_pa - 1
    @printf("SOLID3D_LOADED_HARMONIC V1 stretched bar total=%s mesh=%s observed_order=%.2f,%.2f stress error=%.2e at f/f1=%.4f x=%.3f\n",
            listed(error.total for error in errors), listed(mesh_errors), orders..., stress_error, stress_hz / first_hz, stress_point[1])
    @test errors[3].total <= 1e-3
    @test all(>=(3), orders)
    @test abs(stress_error) <= 5e-3
    @test stress_hz ≈ first_hz rtol = 1e-3

    # V4. V1의 막대에서 합친 응력 (두 번째 Piola–Kirchhoff). 일정한 몫은 어디서나 E (F² − 1) / 2이고, 흔들리는 몫은 고정한 끝에서 가장 크다.
    # 둘 다 길이 방향이라 가장 큰 값은 더한 값이다. 허용 5e-3.
    # 흔들리는 응력의 관측 차수는 뒤의 두 격자에서 1.5 이상 (2차 요소의 응력은 이론으로 2차). 가장 거친 격자는 공진 진동수가 달라 차수를 따지지 않는다.
    steady_pa = E * (stretch^2 - 1) / 2
    combined = [NuriSolid3D.combined_stress_of(response, nothing) for response in responses]
    total_errors = [abs(found.highest.stress.total_pa / (steady_pa + exact_stress_pa) - 1) for found in combined]
    mean_errors = [abs(found.highest.stress.mean_pa / steady_pa - 1) for found in combined]
    shaking_errors = [abs(found.highest.stress.amplitude_pa / exact_stress_pa - 1) for found in combined]
    @printf("SOLID3D_LOADED_HARMONIC V4 stretched bar total stress=%s steady=%s shaking=%s observed_order=%.2f\n", listed(total_errors), listed(mean_errors), listed(shaking_errors), log2(shaking_errors[2] / shaking_errors[3]))
    @test log2(shaking_errors[2] / shaking_errors[3]) >= 1.5
    @test total_errors[3] <= 5e-3
    @test mean_errors[3] <= 5e-3
    @test shaking_errors[3] <= 5e-3

    # V2. 구멍 뚫린 STEP 판을 100 MPa로 누른 채 끝을 z 방향 100 N으로 흔든다 (요소 3.5 mm). 기준: CalculiX C3D10, 모드 40개
    # (`benchmarks/calculix/solid3d_harmonic/`). 끝 가운데의 복소 변위 차이 / 기준 크기. 허용 5e-3.
    # 683 Hz는 첫 공진이라 고유 진동수의 차이가 약 1/(2ζ)배로 커진다. 그 자리만 허용 2e-2이고, 크기 |u|는 5e-3이다.
    plate = shape_from_table(Dict{String, Any}("step" => joinpath(@__DIR__, "..", "examples", "step", "plate_hole.step")))
    mesh = solid_mesh(plate, 0.0035)
    face(x) = face_quadrature(mesh, FaceSelector(1, x))
    plate_problem(load) = SolidProblem(mesh, LinearElastic(E, 0.3; density_kg_m3=DENSITY); loads=[load],
                                       supports=[FixedSupport(face(-0.05), [1, 2, 3], (0.0, 0.0, 0.0))])
    pushed_state = solve_large_deformation(plate_problem(SurfaceLoad(face(0.05), (-100e6, 0.0, 0.0))))
    response = solve_harmonic(plate_problem(surface_load_from_force(face(0.05), (0.0, 0.0, 100.0))), (1.0, 3000.0);
                              damping_ratio=DAMPING, loaded_state=pushed_state)
    references = [(400.0, 7.391610e-5 - 2.602763e-6im), (683.0, -1.697234e-5 - 1.197359e-3im),
                  (1500.0, -1.137887e-5 - 3.014160e-7im), (2720.0, -1.771117e-6 - 7.773692e-8im)]
    values = [vibration_at(response, frequency_hz, (0.05, 0.0, 0.0))[3] for (frequency_hz, _) in references]
    differences = [abs(value - reference) / abs(reference) for (value, (_, reference)) in zip(values, references)]
    size_differences = [abs(abs(value) / abs(reference) - 1) for (value, (_, reference)) in zip(values, references)]
    @printf("SOLID3D_LOADED_HARMONIC V2 pushed plate differences=%s size_differences=%s\n", listed(differences), listed(size_differences))
    @test all(<=(5e-3), differences[[1, 3, 4]])
    @test differences[2] <= 2e-2
    @test all(<=(5e-3), size_differences)

    # V3. V1의 막대 (늘이지 않음)를 가운데에서 나누어 마찰 접촉으로 맞대고 일정한 힘 100 kN으로 누른다. 흔들면 한 덩어리 막대처럼 움직인다.
    # 기준: 한 덩어리 막대의 정확한 해. 첫 공진의 크기와 진동수 허용 5e-3 (접촉의 스프링 때문에 h / (20 L) = 0.25 %만큼 물러진다).
    # 이음의 한계: 가운데 단면의 흔들리는 힘이 누르는 힘의 0.9배면 경고할 자리가 없고 (비율 0), 1.1배면 전부 떨어진다 (비율 1).
    press_n = 1e5
    halves = (bar_box(0.0, LENGTH_M / 2), bar_box(LENGTH_M / 2, LENGTH_M))
    meshes = [solid_mesh(half, 0.025) for half in halves]
    parts(end_force_n) = [SolidPart("fixed", bar_problem(meshes[1], halves[1], 0.0)),
                          SolidPart("free", bar_problem(meshes[2], halves[2], end_force_n; is_fixed=false))]
    pressed_parts = parts(-press_n)
    pairs = [find_contact(pressed_parts, 1, 2; kind=:friction, friction_coefficient=0.3, search_distance_m=1e-3)]
    contact_state = solve_contact(pressed_parts, pairs)
    joined = SolidAssembly(pressed_parts, pairs; contact_state=contact_state)
    plain_omega = natural_omega(1, E)
    shaken(end_force_n) = solve_harmonic(with_loads(joined, parts(end_force_n)), (0.0, 2 * plain_omega / (2 * pi)); damping_ratio=DAMPING)
    joint_ratio = abs(section_stress(LENGTH_M / 2, plain_omega, 1.0, E)) * SIDE_M^2
    held, opened = [shaken(ratio * press_n / joint_ratio) for ratio in (0.9, 1.1)]
    peak = argmax(held.displacement_amplitudes_m)
    peak_hz = held.frequencies_hz[peak]
    peak_error = held.displacement_amplitudes_m[peak] / abs(end_displacement(plain_omega, 0.9 * press_n / joint_ratio, E)) - 1
    frequency_error = held.modal.frequencies_hz[1] / (plain_omega / (2 * pi)) - 1
    shares = [overloaded_contact_share(result, contact_state, peak_hz) for result in (held, opened)]
    @printf("SOLID3D_LOADED_HARMONIC V3 pressed halves peak=%.2e frequency=%.2e overloaded_share=%.2f,%.2f\n", peak_error, frequency_error, shares...)
    @test abs(peak_error) <= 5e-3
    @test abs(frequency_error) <= 5e-3
    @test shares == [0.0, 1.0]

    # V5. V2의 판을 100 MPa로 당긴 채 흔든다. 자동 설정으로 풀고 판정에 쓰는 세 응력을 CalculiX와 견준다 (h = 1.2 mm, `read_combined_stress.py`).
    # 허용 2e-2. CalculiX의 값은 절점 평균값이라 조금 작을 수 있다 (일정한 응력만 견준 S9 벤치마크).
    # 요소는 최대 응력 근처에서 자동으로 나눈다. 격자마다의 변화는 `refinement.steps`에 있다.
    table(; entries...) = Dict{String, Any}(String(key) => value for (key, value) in entries)
    end_load(force_n; entries...) = table(; axis="x", value=0.05, force=force_n, entries...)
    result = run_solid3d_harmonic_case(NuriCore.Case("pulled plate", "solid3d_harmonic", table(
        geometry=table(step=joinpath(@__DIR__, "..", "examples", "step", "plate_hole.step")), material=table(youngs_modulus=E, poisson_ratio=0.3, density=DENSITY),
        fixed=Any[table(axis="x", value=-0.05)], load=Any[end_load([0.0, 0.0, 100.0]), end_load([60e3, 0.0, 0.0]; steady=true)],
        analysis=table(frequency_range=[100.0, 1500.0], damping_ratio=DAMPING))))
    check = result.stress_check
    harm(sensitivity) = maximum(pair -> equivalent_amplitude(sensitivity, pair.stress.amplitude_pa, pair.stress.mean_pa), check.combined.pairs)
    found = (check.stress_pa, check.combined.highest.stress.total_pa, harm(0.2))
    plate_errors = [value / reference - 1 for (value, reference) in zip(found, (289.17e6, 602.43e6, 348.81e6))]
    @printf("SOLID3D_LOADED_HARMONIC V5 pulled plate shaking=%.2f total=%.2f fatigue(M=0.2)=%.2f MPa errors=%s steps=%s MPa\n", (found ./ 1e6)..., listed(plate_errors),
            join([@sprintf("%.1f", step.stress_pa / 1e6) for step in check.refinement.steps], ","))
    @test all(error -> abs(error) <= 2e-2, plate_errors)

    # V6. 구멍 뚫린 강철판 끝에 알루미늄 토막을 붙이고, 18 kN으로 당긴 채 z 방향 50 N으로 흔든다. 자동 설정으로 푼 판의 세 응력을 CalculiX와 견준다
    # (h = 1.2 mm, `benchmarks/calculix/solid3d_joined_plates/`). 두 툴 모두 당긴 응력을 강성에 넣지 않는다. 허용도는 5e-2다. 최대 응력 근처의 요소를 나눈 뒤에는 (작업 198) V5와 같은 2e-2도 지킨다.
    solve_joined_plates(load_stress) = run_solid3d_harmonic_case(NuriCore.Case("joined plates", "solid3d_harmonic", table(
        material=table(youngs_modulus=E, poisson_ratio=0.3, density=DENSITY),
        part=Any[table(name="plate", geometry=table(step=joinpath(@__DIR__, "..", "examples", "step", "plate_hole.step"))),
                 table(name="block", material=table(youngs_modulus=70e9, poisson_ratio=0.33, density=2700.0),
                       geometry=table(shapes=Any[table(type="box", center=[0.065, 0.0, 0.0], size=[0.03, 0.06, 0.01])]))],
        fixed=Any[table(part="plate", axis="x", value=-0.05)],
        load=Any[table(part="block", axis="x", value=0.08, force=[0.0, 0.0, 50.0]), table(part="block", axis="x", value=0.08, force=[18e3, 0.0, 0.0], steady=true)],
        analysis=table(frequency_range=[100.0, 1500.0], damping_ratio=DAMPING, load_stress=load_stress))))
    joined_plates = solve_joined_plates("off")
    check = joined_plates.parts[1].check
    found = (check.stress_pa, check.combined.highest.stress.total_pa,
             maximum(pair -> equivalent_amplitude(0.2, pair.stress.amplitude_pa, pair.stress.mean_pa), check.combined.pairs))
    joined_errors = [value / reference - 1 for (value, reference) in zip(found, (273.52e6, 367.34e6, 292.29e6))]
    joined_hz = joined_plates.response.modal.frequencies_hz[1]
    @printf("SOLID3D_LOADED_HARMONIC V6 joined plates shaking=%.2f total=%.2f fatigue(M=0.2)=%.2f MPa errors=%s f1=%.2f Hz\n", (found ./ 1e6)..., listed(joined_errors), joined_hz)
    @test all(error -> abs(error) <= 5e-2, joined_errors)
    @test check.refinement.status == :converged && all(error -> abs(error) <= 2e-2, joined_errors)
    @test joined_hz ≈ 617.2 rtol = 5e-3

    # V8. V6과 같은 조립품에서 당긴 응력을 강성에 넣는다 (자동 설정). CalculiX도 정적 해석 뒤에 `*STEP, PERTURBATION`으로 푼다 (`make_inp.py --load-stress`).
    # 진동수 허용 5e-3, 응력 허용 2e-2.
    stiffened_plates = solve_joined_plates("auto")
    check = stiffened_plates.parts[1].check
    found = (check.stress_pa, check.combined.highest.stress.total_pa,
             maximum(pair -> equivalent_amplitude(0.2, pair.stress.amplitude_pa, pair.stress.mean_pa), check.combined.pairs))
    stiffened_errors = [value / reference - 1 for (value, reference) in zip(found, (241.15e6, 334.97e6, 259.92e6))]
    stiffened_hz = stiffened_plates.response.modal.frequencies_hz[1]
    @printf("SOLID3D_LOADED_HARMONIC V8 stiffened plates shaking=%.2f total=%.2f fatigue(M=0.2)=%.2f MPa errors=%s f1=%.2f Hz (%+.2f%% from V6)\n", (found ./ 1e6)...,
            listed(stiffened_errors), stiffened_hz, 100 * (stiffened_hz / joined_hz - 1))
    @test stiffened_hz ≈ 652.79 rtol = 5e-3
    @test check.refinement.status == :converged && all(error -> abs(error) <= 2e-2, stiffened_errors)

    # V7. 억지로 끼운 1/4 고리 두 개 (겹침 0.03 mm, 마찰 없음)의 바깥 면을 누르는 압력을 ±10 MPa로 흔든다. 진동수가 첫 고유 진동수의 1/7보다 낮다.
    # 안쪽 고리의 안쪽 면에는 둘레 방향의 응력만 있다 (라메 식). 끼운 응력 145.4 MPa, 흔들리는 응력 24.9 MPa. 허용 2e-2.
    r1, r2, r3 = 0.020, 0.030, 0.045
    steel_pa = 210e9
    press_pa = 0.03e-3 * steel_pa / (r2 * ((r3^2 + r2^2) / (r3^2 - r2^2) + (r2^2 + r1^2) / (r2^2 - r1^2)))
    steady_ring_pa, shaking_ring_pa = 2 * press_pa * r2^2 / (r2^2 - r1^2), 2 * 10e6 * r3^2 / (r3^2 - r1^2)
    rings = run_solid3d_harmonic_case(NuriCore.Case("rings", "solid3d_harmonic", table(
        geometry=table(step=joinpath(@__DIR__, "..", "examples", "step", "press_fit.step")), material=table(youngs_modulus=steel_pa, poisson_ratio=0.3, density=7850.0),
        fixed=Any[table(faces=[3, 9], components=["x"]), table(faces=[5, 11], components=["y"]), table(faces=[4, 10], components=["z"])],
        part=Any[table(solid=1, name="inner"), table(solid=2, name="outer")], contact=Any[table(parts=["inner", "outer"], type="frictionless")], load=Any[table(faces=[7], pressure=10e6)],
        analysis=table(frequency_range=[100.0, 1000.0], damping_ratio=DAMPING))))
    ring = rings.parts[1].check
    ring_errors = [ring.combined.highest.stress.total_pa / (steady_ring_pa + shaking_ring_pa) - 1, ring.stress_pa / shaking_ring_pa - 1]
    @printf("SOLID3D_LOADED_HARMONIC V7 pressed rings total=%.2f shaking=%.2f MPa errors=%s\n", ring.combined.highest.stress.total_pa / 1e6, ring.stress_pa / 1e6, listed(ring_errors))
    @test all(error -> abs(error) <= 2e-2, ring_errors)
end

end
