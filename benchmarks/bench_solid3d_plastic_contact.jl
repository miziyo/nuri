# 241. 접촉과 소성: 억지로 끼운 고리가 다 항복했을 때의 접촉 압력 (이론 해, 격자 3개)과, 항복할 때까지 조인 볼트 (CalculiX)를 견준다.
module Solid3DPlasticContactBenchmark

using LinearAlgebra
using NuriGeometry
using NuriSolid3D
using Printf
using Test

const E, NU = 200e9, 0.3

symmetry(mesh, axes, value_m=0.0) = [FixedSupport(face_quadrature(mesh, FaceSelector(axis, value_m)), [axis], (0.0, 0.0, 0.0)) for axis in axes]

# V1. 탄성인 고리 (20~30 mm)를 굳지 않는 고리 (30~45 mm)에 0.1 mm 겹치게 끼운다. 축 방향으로는 늘어나지 못한다 (평면 변형률).
# 바깥 고리가 다 항복하면 압력은 겹침과 무관하게 p = (2/√3) σ_y ln(b/a)다.
const RADII_M = (0.02, 0.03, 0.045)
const OVERLAP_M = 1e-4
const LENGTH_M = 0.01
const SOFT_PA = 100e6
const LIMIT_PRESSURE_PA = 2 / sqrt(3) * SOFT_PA * log(RADII_M[3] / RADII_M[2])

function quarter_ring(inner_m, outer_m)
    middle = (0.0, 0.0, LENGTH_M / 2)
    ring = ShapeDifference(Cylinder(middle, (0.0, 0.0, 1.0), outer_m, LENGTH_M), Cylinder(middle, (0.0, 0.0, 1.0), inner_m, 2 * LENGTH_M))
    return ShapeIntersection(ring, Box((outer_m, outer_m, LENGTH_M / 2), (2 * outer_m, 2 * outer_m, 2 * LENGTH_M)))
end

function limit_pressure_error(h)
    ring(name, shape, size_m, curve) = (mesh = solid_mesh(shape, size_m);
                                        SolidPart(name, SolidProblem(mesh, LinearElastic(E, NU); supports=[symmetry(mesh, 1:3); symmetry(mesh, 3, LENGTH_M)], yield_curve=curve)))
    r1, r2, r3 = RADII_M
    parts = [ring("inner", quarter_ring(r1, r2 + OVERLAP_M), h, nothing), ring("outer", quarter_ring(r2, r3), 1.2 * h, YieldCurve([(SOFT_PA, 0.0)]))]
    pair = find_contact(parts, 1, 2; search_distance_m=h / 2)
    contact = solve_plastic_contact(parts, [pair]).steps[end].contacts[1]
    # 압력은 안쪽 고리의 표면 (반지름 r₂ + 겹침)의 넓이로 잰다. 이론의 반지름 r₂로 고친다.
    return NuriSolid3D.mean_pressure_pa(contact) * (r2 + OVERLAP_M) / r2 / LIMIT_PRESSURE_PA - 1
end

# V2. 원통 볼트 (지름 10 mm, 항복 강도 240 MPa, 굳는 기울기 2 GPa)로 판 두 장을 20 kN으로 조이고 (평균 응력 255 MPa), 판을 16 kN으로 벌렸다가 놓는다. 1/4 모형.
# 볼트가 항복했으므로 조인 길이가 탄성일 때의 3배고, 하중을 뺀 뒤 조인 힘이 줄어 있다. 기준: CalculiX C3D20, 요소 1 mm (benchmarks/calculix/solid3d_bolt/).
const STEEL = LinearElastic(E, NU; density_kg_m3=1000.0)
const BOLT_CURVE = YieldCurve([(240e6, 0.0), (2240e6, 1.0)])
const QUARTER_PRELOAD_N = 5e3
const QUARTER_PULL_N = 4e3
const REFERENCE = (shortening_m=1.522203e-4, loaded_n=5004.449, released_n=4809.370, opening_m=1.81091e-6)

function bolted_plates(h)
    disc(radius_mm, low_mm, high_mm) = Cylinder((0.0, 0.0, (low_mm + high_mm) / 2000), (0.0, 0.0, 1.0), radius_mm / 1000, (high_mm - low_mm) / 1000)
    quarter(shape) = ShapeIntersection(shape, Box((0.05, 0.05, 0.0), (0.1, 0.1, 0.2)))
    plate(low_mm, high_mm) = quarter(ShapeDifference(disc(15, low_mm, high_mm), disc(6, low_mm - 5, high_mm + 5)))
    bolt = quarter(ShapeUnion([disc(5, -6, 26), disc(9, -6, 0), disc(9, 20, 26)]))
    pull_m_s2 = QUARTER_PULL_N / (pi / 4 * (0.015^2 - 0.006^2) * 0.01 * STEEL.density_kg_m3)
    entries = (("bolt", bolt, 0.0, BOLT_CURVE), ("lower", plate(0, 10), -pull_m_s2, nothing), ("upper", plate(10, 20), pull_m_s2, nothing))
    parts = SolidPart[]
    for (name, shape, gravity_m_s2, curve) in entries
        mesh = solid_mesh(shape, h; origin=(0.0, 0.0, bounding_box(shape).lo[3]))
        push!(parts, SolidPart(name, SolidProblem(mesh, STEEL; supports=symmetry(mesh, 1:2), gravity_m_s2=(0.0, 0.0, gravity_m_s2), yield_curve=curve)))
    end
    pairs = [find_contact(parts, 1, 2; kind=:bonded, search_distance_m=1e-5), find_contact(parts, 1, 3; kind=:bonded, search_distance_m=1e-5),
             find_contact(parts, 2, 3; search_distance_m=1e-3)]
    history = solve_plastic_contact(parts, pairs; bolts=[bolt_section(parts, pairs, 1; force_n=QUARTER_PRELOAD_N)], load_factors=[1.0, 0.0])
    edge = (0.015 / sqrt(2) * (1 - 1e-6), 0.015 / sqrt(2) * (1 - 1e-6), 0.01)
    loaded = history.steps[2].solutions
    return (shortening_m=only(history.shortenings_m), loaded_n=only(history.bolt_forces_n[2]), released_n=only(history.bolt_forces_n[3]),
            opening_m=displacement_at(loaded[3], edge)[3] - displacement_at(loaded[2], edge)[3])
end

@testset "241. 접촉과 소성" begin
    # V1. 허용 1e-3. 압력이 극한값이라 성긴 격자에서도 정확하다. 관측 차수는 적기만 한다.
    sizes_m = [0.0075, 0.005, 0.0035]
    errors = limit_pressure_error.(sizes_m)
    orders = [log(abs(errors[n] / errors[n + 1])) / log(sizes_m[n] / sizes_m[n + 1]) for n in 1:2]
    @printf("SOLID3D_PLASTIC_CONTACT V1 limit_pressure errors=%.2e,%.2e,%.2e observed_order=%.2f,%.2f\n", errors..., orders...)
    @test all(error -> abs(error) <= 1e-3, errors)

    # V2. 허용: 볼트의 힘 0.2%, 조인 길이 3%, 벌어진 길이 5%.
    results = bolted_plates.((0.003, 0.002))
    for (h, result) in zip((0.003, 0.002), results)
        differences = [getfield(result, name) / getfield(REFERENCE, name) - 1 for name in keys(REFERENCE)]
        @printf("SOLID3D_PLASTIC_CONTACT V2 bolt h=%.3f shortening=%+.2e loaded=%+.2e released=%+.2e opening=%+.2e\n", h, differences...)
    end
    fine = results[end]
    @test fine.shortening_m ≈ REFERENCE.shortening_m rtol = 0.03
    @test fine.loaded_n ≈ REFERENCE.loaded_n rtol = 2e-3
    @test fine.released_n ≈ REFERENCE.released_n rtol = 2e-3
    @test fine.opening_m ≈ REFERENCE.opening_m rtol = 0.05
end

end
