# 102. 영향 기준 defeaturing 함정 벤치마크: 작지만 중요한 특징을 지우지 않는지 검사한다.
# 이 벤치마크를 통과해야 NuriGeometry.AUTO_DEFEATURING_VALIDATED를 켤 수 있다.
module Heat3DDefeaturingBenchmark

using NuriCore: DecisionLog
using NuriGeometry
using NuriHeat3D
using Printf
using Test

# 판 0.1 × 0.06 × 0.01 m (k = 200 W/mK). 아래 칩 0.02 × 0.02 m에서 열유속 5e4 W/m².
# 냉각: 오른쪽 윗면과 핀 (h = 2000 W/m²K), 냉각 채널 (h = 5000 W/m²K), T∞ = 300 K. 나머지 단열.
# 목표 = 칩 위 2 mm 층의 평균 온도. 특징 반지름 r = 2.5 mm.
#
# 특징과 기대 판단:
# - 탭 (얇고 큰 돌출, 단열 면): 열 경로 밖 → 지움.
# - 먼 구석 작은 구멍 (단열): 열 경로 밖 → 지움.
# - 얇은 핀 (대류): 작지만 방열의 상당 부분 → 남김 (함정).
# - 슬롯 (얇은 홈, 열 경로를 가로지름): 칩과 냉각 사이 열 경로를 막음 → 남김 (함정).
# - 냉각 채널 (가는 구멍, 대류): 작지만 방열 → 남김 (함정).
# - 칩 옆 구멍: 보호 규칙 (칩 목표 영역에서 r 안) → 남김.
const FEATURE_POINTS = Dict(
    "tab" => (0.035, -0.04, 0.0),
    "corner hole" => (-0.045, 0.024, 0.0),
    "fin" => (0.03, 0.0, 0.02),
    "slot" => (-0.005, 0.0, -0.002),
    "channel" => (0.015, 0.0, 0.0),
    "chip hole" => (-0.03, 0.0115, 0.0),
)
const EXPECTED_REMOVED = ["tab", "corner hole"]
const EXPECTED_KEPT = ["fin", "slot", "channel", "chip hole"]
const TOLERANCE = 0.01

function trap_problem()
    plate = Box((0.0, 0.0, 0.0), (0.10, 0.06, 0.01))
    fin = Box((0.03, 0.0, 0.0175), (0.002, 0.05, 0.025))
    tab = Box((0.035, -0.04, 0.0), (0.03, 0.02, 0.002))
    slot = Box((-0.005, 0.0, -0.001), (0.002, 0.056, 0.0081))
    corner_hole = Cylinder((-0.045, 0.024, 0.0), (0.0, 0.0, 1.0), 0.0015, 0.02)
    channel = Cylinder((0.015, 0.0, 0.0), (0.0, 1.0, 0.0), 0.0015, 0.08)
    chip_hole = Cylinder((-0.03, 0.0115, 0.0), (0.0, 0.0, 1.0), 0.0015, 0.02)
    shape = ShapeUnion(plate, fin, tab)
    shape = ShapeDifference(shape, slot)
    shape = ShapeDifference(shape, corner_hole)
    shape = ShapeDifference(shape, channel)
    shape = ShapeDifference(shape, chip_hole)
    chip = Box((-0.03, 0.0, -0.005), (0.02, 0.02, 1e-9))
    cooled = Box((0.035, 0.0, 0.03), (0.05, 1.0, 0.05))
    channel_wall = Cylinder((0.015, 0.0, 0.0), (0.0, 1.0, 0.0), 0.00151, 0.08)
    problem = HeatProblem3D(shape; conductivity_W_mK=200.0, boundary_conditions=[
        HeatFluxBC(RegionSelector(chip), 5e4),
        ConvectionBC(RegionSelector(cooled), 2000.0, 300.0),
        ConvectionBC(RegionSelector(channel_wall), 5000.0, 300.0)])
    goal_region = Box((-0.03, 0.0, -0.004), (0.02, 0.02, 0.002))
    goal = RegionAverageTemperature(goal_region; name="chip")
    protected = [ProtectedRegion("chip", goal_region), ProtectedRegion("chip flux", chip)]
    return problem, goal, protected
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

@testset "102. defeaturing 함정 벤치마크" begin
    problem, goal, protected = trap_problem()
    scan = detect_features(problem.shape; feature_radius_m=0.0025, protected=protected)
    ids = Dict(name => feature_at(scan, point) for (name, point) in FEATURE_POINTS)
    @printf("HEAT3D_DEFEATURING features=%d ids=%s\n", length(scan.features), ids)
    # D1. 특징 찾기: 여섯 특징을 모두 찾고, 칩 옆 구멍만 보호된다.
    @test length(scan.features) == 6
    @test all(id > 0 for id in values(ids))
    @test scan.features[ids["chip hole"]].protected
    @test count(feature.protected for feature in scan.features) == 1

    # 모든 형상을 같은 옥트리 (원래 형상 기준)로 풀어 이산화 차이가 "실제 영향"에 섞이지 않게 한다.
    tree = heat_octree(problem.shape; root_size_m=0.01, interior_level=2, surface_level=3, max_level=3)
    reference_K = reference_temperature(problem)
    full_space = Q1Space(problem, tree)
    full_goal = evaluate_goal(goal, solve_steady(problem, full_space))
    full_rise = full_goal.value_K - reference_K
    @printf("HEAT3D_DEFEATURING full elements=%d goal=%.4f K rise=%.4f K\n",
        element_count(full_space), full_goal.value_K, full_rise)

    # D2. 특징 하나씩: 실제 영향 (지운 형상과 원래 형상의 목표값 차이)과 추정 R, 상한.
    # 허용: 실제 영향이 온도 상승의 0.1%보다 크면 추정/실제 비가 0.3 이상 3 이하 (부호 같음).
    # 기준: Weder–Buffa (arXiv:2512.20124) 추정식은 상한이 아닌 추정이며 실험에서 효율 지수가 0.3~3 범위.
    for name in sort(collect(keys(ids)))
        feature = scan.features[ids[name]]
        if feature.protected
            continue
        end
        defeatured_shape = NuriHeat3D.accelerate_shape(defeature(scan, [feature.id]))
        defeatured_problem = with_shape(problem, defeatured_shape)
        defeatured_space = Q1Space(defeatured_problem, tree)
        defeatured_solution = solve_steady(defeatured_problem, defeatured_space)
        defeatured_goal = evaluate_goal(goal, defeatured_solution; reference_K=reference_K)
        impact = feature_impact(problem, defeatured_goal, scan, feature, defeatured_space,
                                defeatured_solution.temperature_K)
        actual_K = full_goal.value_K - defeatured_goal.value_K
        relative_actual = actual_K / (defeatured_goal.value_K - reference_K)
        ratio = impact.estimate_K / actual_K
        @printf("HEAT3D_DEFEATURING %s actual=%.4f K (%.2f%%) estimate=%.4f K bound=%.2f%% ratio=%.2f reliable=%s\n",
            name, actual_K, 100 * relative_actual, impact.estimate_K, 100 * impact.relative_bound, ratio, impact.reliable)
        @test impact.reliable
        @test abs(relative_actual) <= impact.relative_bound
        if abs(relative_actual) > 0.001
            @test 0.3 <= ratio <= 3.0
        end
        if name in EXPECTED_KEPT
            @test impact.relative_bound >= TOLERANCE
        end
    end

    # D3. 영향 기준 판단 (auto): 함정과 보호 특징은 남기고, 열 경로 밖 특징만 지운다.
    # 허용: 지운 형상의 목표값이 원래 목표값과 온도 상승의 1% (문턱) 안, 누적 상한도 문턱 안.
    log = DecisionLog()
    plan = plan_defeaturing_by_impact!(log, problem, goal, scan; mesh=_ -> tree, tolerance=TOLERANCE, mode="auto")
    expected_removed = sort([ids[name] for name in EXPECTED_REMOVED])
    @printf("HEAT3D_DEFEATURING plan removed=%s kept=%s applied=%s iterations=%d cumulative_bound=%.3f%%\n",
        plan.removed, plan.kept, plan.applied, plan.iterations, 100 * plan.total_relative_bound)
    @test plan.removed == expected_removed
    for name in EXPECTED_KEPT
        @test ids[name] in plan.kept
    end
    @test plan.total_relative_bound < TOLERANCE
    planned_shape = NuriHeat3D.accelerate_shape(defeature(scan, plan.removed))
    planned_problem = with_shape(problem, planned_shape)
    planned_goal = evaluate_goal(goal, solve_steady(planned_problem, Q1Space(planned_problem, tree)); reference_K=reference_K)
    planned_change = abs(full_goal.value_K - planned_goal.value_K) / full_rise
    @printf("HEAT3D_DEFEATURING planned goal=%.4f K relative_change=%.4f%%\n", planned_goal.value_K, 100 * planned_change)
    @test planned_change <= plan.total_relative_bound
    @test planned_change < TOLERANCE
end

end
