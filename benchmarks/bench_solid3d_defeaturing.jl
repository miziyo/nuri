# 103. 구조 영향 기준 defeaturing 함정 벤치마크: 작지만 중요한 특징을 지우지 않는지 검사한다.
# 이 벤치마크를 통과해야 NuriSolid3D.SOLID_AUTO_DEFEATURING_VALIDATED를 켤 수 있다.
module Solid3DDefeaturingBenchmark

using NuriCore: DecisionLog
using NuriGeometry
using NuriSolid3D
using Printf
using Test

# 외팔 판 0.1 × 0.03 × 0.01 m (E = 70 GPa, ν = 0.3). x = 0 고정, x = 0.1 면에 전체 힘 (0, 0, −50) N.
# 요소 h = 2.5 mm (Q2 유한 셀), 특징 반지름 r = 3 mm.
# 목표 두 개 (같은 형상들을 한 번씩 풀고 두 목표를 함께 잰다):
# - 끝 처짐: 끝 5 mm 영역의 평균 u_z.
# - 가운데 아래 응력: x ∈ [0.04, 0.06], 아래 2 mm 층의 von Mises p-노름 (p = 8).
#
# 특징과 기대 판단:
# - 옆 탭 (얇은 돌출, 끝 근처 옆면): 힘 경로 밖 → 지움.
# - 끝 근처 가로 구멍 (중립축, 굽힘 모멘트 작음): → 지움.
# - 뿌리 홈 (폭 4 mm, 깊이 8 mm, 판을 가로지름): 부피는 작지만 뿌리 단면을 끊어 처짐이 3배 → 남김 (함정).
# - 윗면 리브 (두께 3 mm, 높이 7 mm): 얇지만 굽힘 강성을 키움 → 남김 (함정).
# - 끝 아래 러그: 보호 규칙 (하중 면과 목표 영역에서 r 안) → 남김.
const FEATURE_POINTS = Dict(
    "tab" => (0.075, 0.0345, 0.005),
    "tip hole" => (0.085, 0.015, 0.005),
    "root slot" => (0.015, 0.015, 0.006),
    "rib" => (0.0375, 0.006, 0.0135),
    "lug" => (0.095, 0.015, -0.0045),
)
const EXPECTED_REMOVED = ["tab", "tip hole"]
const EXPECTED_KEPT = ["root slot", "rib", "lug"]
const TOLERANCE = 0.01
const ELEMENT_SIZE_M = 0.0025

function trap_shape()
    plate = Box((0.05, 0.015, 0.005), (0.1, 0.03, 0.01))
    tab = Box((0.075, 0.0335, 0.005), (0.006, 0.007, 0.003))
    rib = Box((0.0375, 0.006, 0.0135), (0.03, 0.003, 0.007))
    lug = Box((0.095, 0.015, -0.0035), (0.003, 0.01, 0.007))
    slot = Box((0.015, 0.015, 0.0075), (0.004, 0.04, 0.008))
    hole = Cylinder((0.085, 0.015, 0.005), (0.0, 1.0, 0.0), 0.0015, 0.04)
    shape = ShapeUnion(plate, tab, rib, lug)
    shape = ShapeDifference(shape, slot)
    return ShapeDifference(shape, hole)
end

# 모든 형상을 같은 격자 원점과 요소 크기로 풀어 이산화 차이가 "실제 영향"에 섞이지 않게 한다.
function problem_builder(original)
    origin = bounding_box(original).lo
    material = LinearElastic(70e9, 0.3)
    return function (shape)
        mesh = solid_mesh(shape, ELEMENT_SIZE_M; origin=origin)
        support = FixedSupport(face_quadrature(mesh, FaceSelector(1, 0.0)), [1, 2, 3], (0.0, 0.0, 0.0))
        load = surface_load_from_force(face_quadrature(mesh, FaceSelector(1, 0.1)), (0.0, 0.0, -50.0))
        return SolidProblem(mesh, material; supports=[support], loads=[load])
    end
end

# 특징 상자가 점을 담는 특징 번호.
function feature_at(scan, point)
    for feature in scan.features
        inside = all(feature.box.lo[axis] <= point[axis] <= feature.box.hi[axis] for axis in 1:3)
        if inside
            return feature.id
        end
    end
    return 0
end

# 형상 하나를 풀고 목표마다 (값, 쌍대 해)를 잰다.
function solve_goals(problem, goals)
    solution, factorization = solve_linear(problem)
    evaluations = [evaluate_solid_goal(goal, solution, factorization) for goal in goals]
    return solution, evaluations
end

@testset "103. 구조 defeaturing 함정 벤치마크" begin
    shape = trap_shape()
    tip_region = Box((0.0975, 0.015, 0.005), (0.005, 0.03, 0.01))
    goals = [RegionAverageDisplacement(tip_region, (0.0, 0.0, 1.0); name="tip deflection"),
             RegionStressPNorm(Box((0.05, 0.015, 0.001), (0.02, 0.03, 0.002)); exponent=8, name="midspan stress")]
    protected = [ProtectedRegion("tip deflection", tip_region),
                 ProtectedRegion("fixed face", Box((0.0, 0.015, 0.0), (1e-9, 1.0, 1.0))),
                 ProtectedRegion("load face", Box((0.1, 0.015, 0.0), (1e-9, 1.0, 1.0)))]
    scan = detect_features(shape; feature_radius_m=0.003, protected=protected)
    ids = Dict(name => feature_at(scan, point) for (name, point) in FEATURE_POINTS)
    @printf("SOLID3D_DEFEATURING features=%d ids=%s\n", length(scan.features), ids)
    # D1. 특징 찾기: 다섯 특징을 모두 찾고, 러그만 보호된다.
    @test length(scan.features) == 5
    @test all(id > 0 for id in values(ids))
    @test scan.features[ids["lug"]].protected
    @test count(feature.protected for feature in scan.features) == 1

    problem_for = problem_builder(shape)
    _, full = solve_goals(problem_for(shape), goals)
    for (goal, evaluation) in zip(goals, full)
        @printf("SOLID3D_DEFEATURING full %s Q=%.6e\n", goal.name, evaluation.value)
    end

    # D2. 특징 하나씩: 실제 영향 (지운 형상과 원래 형상의 목표값 차이)과 추정 R, 상한 |R| + 나머지.
    # 허용 (목표마다):
    # - 추정을 믿을 수 있고, 실제 영향 ≤ 상한 (탄성의 나머지 식은 증명된 상한이 아니므로 여기서 확인한다).
    # - 실제 영향이 0.1%보다 크고 10%보다 작으면 (판단 문턱 근처) R/실제가 0.3 이상 3 이하 (부호 같음).
    #   10%를 넘는 큰 영향 (뿌리 홈: 210%)에서는 1차 추정 R이 크게 작다. 판단은 R이 아니라 상한으로 하므로
    #   큰 영향 특징은 상한 ≥ 실제만 본다. 기준: Weder–Buffa (arXiv:2512.20124)의 효율 지수 범위 0.3~3.
    # - 함정 특징은 상한 ≥ 문턱.
    for name in sort(collect(keys(ids)))
        feature = scan.features[ids[name]]
        if feature.protected
            continue
        end
        problem0 = problem_for(defeature(scan, [feature.id]))
        solution0, evaluations0 = solve_goals(problem0, goals)
        for (goal_number, goal) in enumerate(goals)
            evaluation0 = evaluations0[goal_number]
            impact = solid_feature_impact(problem0, shape, solution0, evaluation0, scan, feature)
            actual = full[goal_number].value - evaluation0.value
            relative_actual = actual / abs(evaluation0.value)
            ratio = impact.estimate / actual
            @printf("SOLID3D_DEFEATURING %s / %s actual=%.3e (%.3f%%) R=%.3e bound=%.3f%% ratio=%.2f reliable=%s\n",
                name, goal.name, actual, 100 * relative_actual, impact.estimate, 100 * impact.relative_bound, ratio,
                impact.reliable)
            @test impact.reliable
            @test abs(relative_actual) <= impact.relative_bound
            if 0.001 < abs(relative_actual) < 0.1
                @test 0.3 <= ratio <= 3.0
            end
            if name in EXPECTED_KEPT && goal_number == 1
                @test impact.relative_bound >= TOLERANCE
            end
        end
    end

    # D3. 영향 기준 판단 (auto), 목표마다: 함정과 보호 특징은 남기고, 힘 경로 밖 특징만 지운다.
    # 허용: 지운 형상의 목표값이 원래 목표값과 1% (문턱) 안, 그 변화 ≤ 누적 상한 < 문턱.
    expected_removed = sort([ids[name] for name in EXPECTED_REMOVED])
    for (goal_number, goal) in enumerate(goals)
        log = DecisionLog()
        plan = plan_solid_defeaturing!(log, problem_for, goal, scan; tolerance=TOLERANCE, mode="auto")
        @printf("SOLID3D_DEFEATURING plan %s removed=%s kept=%s applied=%s iterations=%d cumulative_bound=%.3f%%\n",
            goal.name, plan.removed, plan.kept, plan.applied, plan.iterations, 100 * plan.total_relative_bound)
        @test plan.applied
        @test plan.removed == expected_removed
        for name in EXPECTED_KEPT
            @test ids[name] in plan.kept
        end
        @test plan.total_relative_bound < TOLERANCE
        _, planned = solve_goals(problem_for(plan.shape), [goal])
        planned_change = abs(full[goal_number].value - planned[1].value) / abs(full[goal_number].value)
        @printf("SOLID3D_DEFEATURING planned %s Q=%.6e relative_change=%.4f%%\n", goal.name, planned[1].value,
            100 * planned_change)
        @test planned_change <= plan.total_relative_bound
        @test planned_change < TOLERANCE
    end
end

end
