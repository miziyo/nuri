# 103h. 볼트 조임: 볼트와 관이 하중을 나누는 식, 조인 판의 마찰이 하중을 되돌릴 때 남기는 힘, 볼트로 조인 판 두 장 (CalculiX)을 검사한다.
module Solid3DBoltBenchmark

using NuriGeometry
using NuriSolid3D
using Printf
using Test

const E = 200e9
# 푸아송 비가 0이면 막대가 1차원 식을 그대로 따른다.
const BAR_STEEL = LinearElastic(E, 0.0)
# 뚜껑은 굽지 않도록 아주 단단하게 만든다.
const RIGID = LinearElastic(1e3 * E, 0.0)
const SUPPORT_PENALTY = 1e4

box_mesh(shape, h) = solid_mesh(shape, h; origin=bounding_box(shape).lo)
fixed(mesh, name, components=[1, 2, 3]) = FixedSupport(face_quadrature(mesh, bounding_face(mesh.shape, name)), components, (0.0, 0.0, 0.0))
relative_error(value, reference) = abs(value / reference - 1)

# V1. 바닥에 고정한 볼트 (10 × 10 mm)와 그 둘레의 네모난 관 (바깥 30, 안 14 mm), 길이 50 mm. 뚜껑은 볼트에 붙고 관에는 얹혀 있다.
# 볼트를 20 kN으로 조인 뒤 뚜껑을 당긴다. 식: 관이 눌려 있는 동안 F = F₀ + P k_b / (k_b + k_s), 관이 떨어지면 F = P.
const BAR_LENGTH_M = 0.05
const PRELOAD_N = 20e3
const PULL_N = 30e3
const PULL_FACTORS = [0.5, 1.0, 0.0]

function sleeve_joint(h)
    column = Box((0.0, 0.0, BAR_LENGTH_M / 2), (0.01, 0.01, BAR_LENGTH_M))
    sleeve = ShapeDifference(Box((0.0, 0.0, BAR_LENGTH_M / 2), (0.03, 0.03, BAR_LENGTH_M)), Box((0.0, 0.0, BAR_LENGTH_M / 2), (0.014, 0.014, 1.0)))
    cap = Box((0.0, 0.0, BAR_LENGTH_M + 0.005), (0.03, 0.03, 0.01))
    column_mesh, sleeve_mesh, cap_mesh = box_mesh(column, h), box_mesh(sleeve, h), box_mesh(cap, h)
    pull = surface_load_from_force(face_quadrature(cap_mesh, bounding_face(cap, "z_max")), (0.0, 0.0, PULL_N))
    parts = [SolidPart("bolt", SolidProblem(column_mesh, BAR_STEEL; supports=[fixed(column_mesh, "z_min")], penalty_factor=SUPPORT_PENALTY)),
             SolidPart("sleeve", SolidProblem(sleeve_mesh, BAR_STEEL; supports=[fixed(sleeve_mesh, "z_min")], penalty_factor=SUPPORT_PENALTY)),
             SolidPart("cap", SolidProblem(cap_mesh, RIGID; loads=[pull], allow_free=true))]
    pairs = [find_contact(parts, 1, 3; kind=:bonded, search_distance_m=1e-4), find_contact(parts, 2, 3; search_distance_m=1e-3)]
    return parts, pairs
end

# 막대, 이음의 벌칙 스프링, 고정의 벌칙 스프링을 차례로 이은 강성 (N/m).
series_stiffness(area_m2, joint_pa_m, h) = area_m2 / (BAR_LENGTH_M / E + 1 / joint_pa_m + h / (SUPPORT_PENALTY * E))

function sleeve_errors(h)
    parts, pairs = sleeve_joint(h)
    history = solve_contact_history(parts, pairs; bolts=[bolt_section(parts, pairs, 1; force_n=PRELOAD_N, axis=(0.0, 0.0, 1.0))],
                                    load_factors=PULL_FACTORS)
    bolt_stiffness = series_stiffness(0.01^2, pairs[1].stiffness_pa_m, h)
    sleeve_stiffness = series_stiffness(0.03^2 - 0.014^2, pairs[2].stiffness_pa_m, h)
    share = bolt_stiffness / (bolt_stiffness + sleeve_stiffness)
    forces_n = [PRELOAD_N; [max(PRELOAD_N + factor * PULL_N * share, factor * PULL_N) for factor in PULL_FACTORS]]
    shortening_m = PRELOAD_N / bolt_stiffness + PRELOAD_N / sleeve_stiffness
    return (force=maximum(relative_error.(only.(history.bolt_forces_n), forces_n)),
            shortening=relative_error(only(history.shortenings_m), shortening_m), is_open=history.steps[3].contacts[2].area_m2 == 0)
end

# V2. 볼트가 뚜껑으로 판을 바닥에 누른다 (마찰 계수 0.2). 판에 붙은 팔 (길이 60 mm)의 끝이 고정되어 판을 잡는다.
# 옆으로 미는 힘 Q를 +Q, 0, −Q, 0으로 바꾼다. 판의 변위 하나로 쓴 식 (팔의 스프링 k와 마찰):
# 마찰 스프링의 힘 t는 앞 단계의 t에서 이어지고 |t| ≤ μF다.
const CLAMP_N = 10e3
const FRICTION = 0.2
const SIDE_FACTORS = [1.0, 0.0, -1.0, 0.0]

function clamped_plate(h, side_n)
    thickness = 0.01
    hole = Box((0.0, 0.0, 0.0), (0.014, 0.014, 1.0))
    base = Box((0.0, 0.0, -0.005), (0.03, 0.03, 0.01))
    plate = ShapeUnion([ShapeDifference(Box((0.0, 0.0, thickness / 2), (0.03, 0.03, thickness)), hole), Box((0.045, 0.0, thickness / 2), (0.06, 0.01, thickness))])
    column = Box((0.0, 0.0, thickness / 2), (0.01, 0.01, thickness))
    cap = Box((0.0, 0.0, thickness + 0.005), (0.03, 0.03, 0.01))
    base_mesh, plate_mesh, column_mesh, cap_mesh = box_mesh(base, h), box_mesh(plate, h), box_mesh(column, h), box_mesh(cap, h)
    push = surface_load_from_force(face_quadrature(plate_mesh, bounding_face(plate, "x_min")), (side_n, 0.0, 0.0))
    parts = [SolidPart("base", SolidProblem(base_mesh, RIGID; supports=[fixed(base_mesh, "z_min")])),
             SolidPart("plate", SolidProblem(plate_mesh, BAR_STEEL; supports=[fixed(plate_mesh, "x_max", [1])], loads=[push])),
             SolidPart("bolt", SolidProblem(column_mesh, BAR_STEEL; supports=[fixed(column_mesh, "z_min")])),
             SolidPart("cap", SolidProblem(cap_mesh, RIGID; allow_free=true))]
    pairs = [find_contact(parts, 1, 2; kind=:friction, friction_coefficient=FRICTION, search_distance_m=1e-4),
             find_contact(parts, 2, 4; search_distance_m=1e-4), find_contact(parts, 3, 4; kind=:bonded, search_distance_m=1e-4)]
    return parts, pairs
end

# 단계마다 판이 바닥에 주는 마찰력 / (μF).
function friction_ratios(h, side_ratio)
    parts, pairs = clamped_plate(h, side_ratio * FRICTION * CLAMP_N)
    history = solve_contact_history(parts, pairs; bolts=[bolt_section(parts, pairs, 3; force_n=CLAMP_N, axis=(0.0, 0.0, 1.0))],
                                    load_factors=SIDE_FACTORS)
    plate_on_base = pairs[1].part_a == 2 ? 1 : -1
    return [plate_on_base * step.contacts[1].force_n[1] / (FRICTION * CLAMP_N) for step in history.steps[2:end]]
end

# 마찰의 스프링이 팔보다 훨씬 단단하면: 새 마찰력 = 앞 마찰력 + 하중의 변화, 한도 ±1에서 자른다.
expected_friction_ratios(side_ratio) =
    accumulate((friction, change) -> clamp(friction + change, -1.0, 1.0), side_ratio .* diff([0.0; SIDE_FACTORS]); init=0.0)

# V3. 원통 볼트 (지름 10, 머리 18 mm)가 판 두 장 (두께 10, 지름 30, 구멍 12 mm)을 20 kN으로 조인다. 1/4 모형.
# 머리는 판에 붙고 판끼리는 마찰 없이 닿는다. 조인 뒤 두 판을 부피 힘으로 5 kN씩 (전체 10 kN 가운데 1/4 모형에 2.5 kN) 벌린다.
# 기준: CalculiX C3D20, `*PRE-TENSION SECTION` (benchmarks/calculix/solid3d_bolt/).
const STEEL = LinearElastic(E, 0.3; density_kg_m3=1000.0)
const QUARTER_PRELOAD_N = 5e3
const QUARTER_PULL_N = 2.5e3
const REFERENCE = (shortening_m=4.9096e-5, force_n=5098.86, opening_m=2.3257e-7)

function bolted_plates(h)
    disc(radius_mm, low_mm, high_mm) = Cylinder((0.0, 0.0, (low_mm + high_mm) / 2000), (0.0, 0.0, 1.0), radius_mm / 1000, (high_mm - low_mm) / 1000)
    quarter(shape) = ShapeIntersection(shape, Box((0.05, 0.05, 0.0), (0.1, 0.1, 0.2)))
    plate(low_mm, high_mm) = quarter(ShapeDifference(disc(15, low_mm, high_mm), disc(6, low_mm - 5, high_mm + 5)))
    bolt = quarter(ShapeUnion([disc(5, -6, 26), disc(9, -6, 0), disc(9, 20, 26)]))
    pull_m_s2 = QUARTER_PULL_N / (pi / 4 * (0.015^2 - 0.006^2) * 0.01 * STEEL.density_kg_m3)
    parts = map((("bolt", bolt, 0.0), ("lower", plate(0, 10), -pull_m_s2), ("upper", plate(10, 20), pull_m_s2))) do (name, shape, gravity)
        mesh = solid_mesh(shape, h; origin=(0.0, 0.0, bounding_box(shape).lo[3]))
        symmetry = [FixedSupport(face_quadrature(mesh, FaceSelector(axis, 0.0)), [axis], (0.0, 0.0, 0.0)) for axis in 1:2]
        return SolidPart(name, SolidProblem(mesh, STEEL; supports=symmetry, gravity_m_s2=(0.0, 0.0, gravity)))
    end
    parts = collect(SolidPart, parts)
    pairs = [find_contact(parts, 1, 2; kind=:bonded, search_distance_m=1e-5), find_contact(parts, 1, 3; kind=:bonded, search_distance_m=1e-5),
             find_contact(parts, 2, 3; search_distance_m=1e-3)]
    history = solve_contact_history(parts, pairs; bolts=[bolt_section(parts, pairs, 1; force_n=QUARTER_PRELOAD_N)])
    edge = (0.015 / sqrt(2) * (1 - 1e-6), 0.015 / sqrt(2) * (1 - 1e-6), 0.01)
    loaded = history.steps[2].solutions
    return (shortening_m=only(history.shortenings_m), force_n=only(history.bolt_forces_n[2]),
            opening_m=displacement_at(loaded[3], edge)[3] - displacement_at(loaded[2], edge)[3])
end

@testset "103h. 볼트 조임" begin
    # V1. 격자 3개. 1차원 상태라 격자 오차가 없고, 남는 오차는 뚜껑의 무름에서 온다. 허용 1e-3.
    sleeve = [sleeve_errors(h) for h in (0.01, 0.005, 0.0025)]
    @printf("SOLID3D_BOLT V1 sleeve force_errors=%.2e,%.2e,%.2e shortening_errors=%.2e,%.2e,%.2e\n",
            getfield.(sleeve, :force)..., getfield.(sleeve, :shortening)...)
    @test all(result -> result.is_open && max(result.force, result.shortening) <= 1e-3, sleeve)

    # V2. 허용 0.01 (μF의 비율). 1.5 μF: 되돌리면 붙은 채 −0.5가 남는다. 3 μF: 되돌릴 때도 미끄러져 −1이 남는다.
    for side_ratio in (1.5, 3.0), h in (0.005, 0.0025)
        ratios = friction_ratios(h, side_ratio)
        expected = expected_friction_ratios(side_ratio)
        @printf("SOLID3D_BOLT V2 h=%.1f mm Q/muF=%.1f friction/muF=%.4f,%.4f,%.4f,%.4f expected=%.1f,%.1f,%.1f,%.1f\n",
                1000 * h, side_ratio, ratios..., expected...)
        @test maximum(abs, ratios .- expected) <= 0.01
    end

    # V3. 격자 3개. 허용: 조인 길이 1e-2, 하중 뒤의 축력 1e-3, 벌어진 틈의 차이 1e-3 × 조인 길이 (마지막 격자).
    # 벌어진 틈은 조인 길이의 1/200이라, 틈으로 나누면 작은 변위 차이가 크게 보인다.
    plates = [bolted_plates(h) for h in (0.003, 0.002, 0.0015)]
    errors(name) = [relative_error(getfield(result, name), getfield(REFERENCE, name)) for result in plates]
    @printf("SOLID3D_BOLT V3 plates shortening_errors=%.2e,%.2e,%.2e force_errors=%.2e,%.2e,%.2e opening_errors=%.2e,%.2e,%.2e\n",
            errors(:shortening_m)..., errors(:force_n)..., errors(:opening_m)...)
    @test errors(:shortening_m)[3] <= 1e-2
    @test errors(:force_n)[3] <= 1e-3
    @test abs(plates[3].opening_m - REFERENCE.opening_m) <= 1e-3 * REFERENCE.shortening_m
end

end
