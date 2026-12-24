# 요소보다 작은 둥글기 옆의 접촉. 머리 밑에 반지름 0.4 mm의 둥글기가 있는 볼트 (4분의 1)를 판에 걸고 축으로 당긴다.
# 기준: CalculiX 축대칭 모델 (보고서 189). 머리 끝의 변위 -5.522 µm, 둥글기의 최대 응력 540 MPa.
module SmallFilletContactTest

using Test
using NuriGeometry
using NuriSolid3D

const FORCE_N = 10e3
const HEAD_DISPLACEMENT_M = -5.522e-6

roller(mesh, axis, position_m) = FixedSupport(face_quadrature(mesh, FaceSelector(axis, position_m)), [axis], (0.0, 0.0, 0.0))

function pulled_bolt(size_m)
    folder = joinpath(@__DIR__, "..", "..", "..", "examples", "step")
    steel = LinearElastic(210e9, 0.3)
    bolt = solid_mesh(read_step(joinpath(folder, "quarter_bolt_fillet.step")), size_m; origin=(0.0, 0.0, -8e-3))
    plate = solid_mesh(read_step(joinpath(folder, "quarter_bolt_plate.step")), size_m; origin=(0.0, 0.0, 0.0))
    pull = surface_load_from_pressure(face_quadrature(bolt, FaceSelector(3, -8e-3)), -FORCE_N / (pi * 5e-3^2))
    parts = [SolidPart("bolt", SolidProblem(bolt, steel; supports=[roller(bolt, axis, 0.0) for axis in 1:2], loads=[pull], allow_free=true)),
             SolidPart("plate", SolidProblem(plate, steel; supports=[roller(plate, axis, 0.0) for axis in 1:3], allow_free=true))]
    return solve_contact(parts, [find_contact(parts, 1, 2; search_distance_m=1e-4)])
end

@testset "볼트 머리 밑의 작은 둥글기" begin
    for size_m in (3.2e-3, 1.6e-3)
        solution = pulled_bolt(size_m)
        contact = only(solution.contacts)
        bolt = solution.solutions[1]
        # 자른 면이 둥글기를 벗어나도 판과 겹쳤다고 보지 않는다.
        @test displacement_at(bolt, (1e-4, 1e-4, 14e-3))[3] ≈ HEAD_DISPLACEMENT_M rtol = 0.1
        # 마찰이 없는 접촉은 평평한 밑면에 수직으로만 민다.
        @test abs(contact.force_n[3]) ≈ FORCE_N / 4 rtol = 5e-3
        @test hypot(contact.force_n[1], contact.force_n[2]) < 1e-3 * FORCE_N
        # 머리 밑면이 요소 면에 놓여도, 그 요소에 없는 재료의 응력을 읽지 않는다.
        @test largest_von_mises(bolt)[1] < 1.3 * 540e6
    end
end

# 계단 모양 판의 단 (x = 0)이 요소 면에 놓인다. x > 0인 요소의 재료는 y < 15 mm에만 있다.
# 그 요소의 변위를 단의 표면까지 늘여 읽으면 응력이 906 MPa로 튄다. CalculiX: 오목한 모서리가 최대이고, 거기서 멀어지면 작아진다.
@testset "단이 요소 면에 놓인 판" begin
    plate = read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "stepped_plate.step"))
    mesh = solid_mesh(plate, 6e-3; origin=(-0.06, -0.03, -0.005))
    clamp = FixedSupport(face_quadrature(mesh, FaceSelector(1, -0.06)), [1, 2, 3], (0.0, 0.0, 0.0))
    pull = surface_load_from_pressure(face_quadrature(mesh, FaceSelector(1, 0.06)), -100e6)
    solution = solve_linear(SolidProblem(mesh, LinearElastic(210e9, 0.3); supports=[clamp], loads=[pull]))[1]
    highest_pa, place = largest_von_mises(solution)
    @test highest_pa < 500e6
    @test abs(place[1]) < 1e-9 && abs(abs(place[2]) - 0.015) < 1e-9
    # 화면의 색: 단의 가장자리에서 두 면의 값이 같다.
    sampler = SurfaceSampler(solution)
    for y in (0.0171, 0.0178, 0.02)
        by_face = [sample_surface(sampler, (0.0, y, -0.005), normal)[2] for normal in ((0.0, 0.0, -1.0), (1.0, 0.0, 0.0))]
        @test by_face[1] ≈ by_face[2] rtol = 1e-6
        @test by_face[1] < 200e6
    end
end

end
