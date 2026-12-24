# 102. 3D 열전도 (잘린 칸 Q1): 제작 해 수렴, 패치 시험, CalculiX 비교, 목표 기준 세분화를 검사한다.
module Heat3DBenchmark

import NuriCore
using NuriGeometry
using NuriHeat3D
using Printf
using Test

# 제작 해 (MMS): T = eˣ cos y + z², ∇²T = 2. k = 2 W/mK이면 f = −k ∇²T = −2k.
const MMS_K = 2.0
mms_temperature(x) = exp(x[1]) * cos(x[2]) + x[3]^2
mms_gradient(x) = (exp(x[1]) * cos(x[2]), -exp(x[1]) * sin(x[2]), 2 * x[3])
const MMS_CENTER = (0.013, -0.021, 0.007)
const MMS_RADIUS = 0.4

# 구 경계의 Robin 자료: −k ∂T/∂n = h (T − T∞) → T∞ = T + k ∂T/∂n / h.
function mms_robin_ambient(x, h)
    normal = (x .- MMS_CENTER) ./ MMS_RADIUS
    gradient = mms_gradient(x)
    normal_derivative = gradient[1] * normal[1] + gradient[2] * normal[2] + gradient[3] * normal[3]
    return mms_temperature(x) + MMS_K * normal_derivative / h
end

@testset "102. 3D 열전도" begin
    sphere = Sphere(MMS_CENTER, MMS_RADIUS)

    # H1. 정상 MMS, 구 (격자와 어긋난 중심), 균일 단계 2, 3, 4. 기대 차수: L2 2, H1 반노름 1.
    # 허용: L2 관측 차수 ≥ 1.9, H1 관측 차수 ≥ 0.9.
    robin_h = 10.0
    cases = (
        ("dirichlet", [TemperatureBC(AllBoundary(), (x, t) -> mms_temperature(x))]),
        ("robin", [ConvectionBC(AllBoundary(), robin_h, (x, t) -> mms_robin_ambient(x, robin_h))]),
    )
    for (name, conditions) in cases
        problem = HeatProblem3D(sphere; conductivity_W_mK=MMS_K, source_W_m3=-2 * MMS_K, boundary_conditions=conditions)
        sizes = Float64[]
        l2_errors = Float64[]
        h1_errors = Float64[]
        for level in 2:4
            tree = uniform_heat_octree(sphere, level; root_size_m=MMS_RADIUS)
            space = Q1Space(problem, tree)
            solution = solve_steady(problem, space)
            push!(sizes, MMS_RADIUS / 2^level)
            push!(l2_errors, l2_error(space, solution.temperature_K, mms_temperature))
            push!(h1_errors, h1_seminorm_error(space, solution.temperature_K, mms_gradient))
            @printf("HEAT3D H1 %s level=%d unknowns=%d L2=%.3e H1=%.3e\n",
                name, level, free_count(space), l2_errors[end], h1_errors[end])
        end
        l2_orders = observed_orders(sizes, l2_errors)
        h1_orders = observed_orders(sizes, h1_errors)
        @printf("HEAT3D H1 %s L2_orders=%s H1_orders=%s\n", name, round.(l2_orders; digits=3), round.(h1_orders; digits=3))
        @test minimum(l2_orders) >= 1.9
        @test minimum(h1_orders) >= 0.9
    end

    # H2. 비정상 MMS: T = e⁻ᵗ (eˣ cos y + z²), ρc = 3, BDF2, Δt ∝ h (0.2, 0.1, 0.05), t = 1 s.
    # f = ρc ∂T/∂t − k ∇²T = −ρc T − 2k e⁻ᵗ. 기대 L2 차수 2. 허용 ≥ 1.9.
    density_heat_capacity = 3.0
    transient_exact(x, t) = exp(-t) * mms_temperature(x)
    transient_problem = HeatProblem3D(sphere; conductivity_W_mK=MMS_K,
        density_heat_capacity_J_m3K=density_heat_capacity,
        source_W_m3=(x, t) -> -density_heat_capacity * transient_exact(x, t) - 2 * MMS_K * exp(-t),
        boundary_conditions=[TemperatureBC(AllBoundary(), transient_exact)],
        initial_temperature_K=(x, t) -> mms_temperature(x))
    sizes = Float64[]
    errors = Float64[]
    for (level, dt) in ((2, 0.2), (3, 0.1), (4, 0.05))
        tree = uniform_heat_octree(sphere, level; root_size_m=MMS_RADIUS)
        space = Q1Space(transient_problem, tree)
        result = solve_transient(transient_problem, space; end_time_s=1.0, time_step_s=dt, save_every=1000)
        push!(sizes, MMS_RADIUS / 2^level)
        push!(errors, l2_error(space, result.temperatures_K[end], x -> transient_exact(x, 1.0)))
        @printf("HEAT3D H2 level=%d dt=%.3f L2=%.3e\n", level, dt, errors[end])
    end
    transient_orders = observed_orders(sizes, errors)
    @printf("HEAT3D H2 L2_orders=%s\n", round.(transient_orders; digits=3))
    @test minimum(transient_orders) >= 1.9

    # H3. 패치 시험: 선형 해 T = 1 + 2x − 3y + 0.5z는 Q1이 정확히 나타낸다.
    # 격자와 어긋난 상자 + 원통 구멍 (구멍에 Dirichlet), 상자 면에 정확한 열유속. 허용 L2 오차 1e-7.
    linear_temperature(x) = 1 + 2 * x[1] - 3 * x[2] + 0.5 * x[3]
    linear_gradient = (2.0, -3.0, 0.5)
    patch_k = 3.0
    patch_box = Box((0.0123, 0.0071, -0.0042), (1.0, 0.6, 0.4))
    patch_hole = Cylinder((0.21, -0.05, 0.0), (0.0, 0.0, 1.0), 0.09, 1.0)
    patch_shape = ShapeDifference(patch_box, patch_hole)
    patch_conditions = ThermalBoundaryCondition[TemperatureBC(RegionSelector(Cylinder((0.21, -0.05, 0.0), (0.0, 0.0, 1.0), 0.0901, 1.0)),
                                                              (x, t) -> linear_temperature(x))]
    half_sizes = (0.5, 0.3, 0.2)
    for axis in 1:3
        for side in (-1.0, 1.0)
            center = ntuple(index -> index == axis ? patch_box.center[index] + side * half_sizes[index] : patch_box.center[index], 3)
            size = ntuple(index -> index == axis ? 1e-9 : 4.0, 3)
            # 몸으로 들어가는 열유속 q = k ∇T · n (n은 바깥 법선).
            inward_flux = patch_k * side * linear_gradient[axis]
            push!(patch_conditions, HeatFluxBC(RegionSelector(Box(center, size)), inward_flux))
        end
    end
    patch_problem = HeatProblem3D(patch_shape; conductivity_W_mK=patch_k, boundary_conditions=patch_conditions)
    patch_tree = heat_octree(patch_shape; root_size_m=0.25, interior_level=2, surface_level=3, max_level=3)
    patch_space = Q1Space(patch_problem, patch_tree)
    patch_solution = solve_steady(patch_problem, patch_space)
    patch_error = l2_error(patch_space, patch_solution.temperature_K, linear_temperature)
    @printf("HEAT3D H3 patch elements=%d hanging=%d L2=%.3e\n", element_count(patch_space), patch_space.hanging_count, patch_error)
    @test patch_error <= 1e-7

    # H4. CalculiX 비교: 구멍 (400 K) 뚫린 판, 위아래 대류 h = 200 W/m²K, T∞ = 300 K, 옆면 단열, k = 200 W/mK.
    # 기준: CalculiX 2.24 C3D10, Gmsh 1.2 mm 격자 (1.6 mm 격자와 1e-4 K 안에서 같음).
    # 파일: benchmarks/calculix/heat3d_plate_hole/. 허용: 격자 3개에서 최대 오차가 줄고, 가장 고운 격자에서 0.025 K 이하.
    hole = Cylinder((-0.02, 0.005, 0.0), (0.0, 0.0, 1.0), 0.008, 0.02)
    plate_shape = ShapeDifference(Box((0.0, 0.0, 0.0), (0.1, 0.06, 0.01)), hole)
    plate_problem = HeatProblem3D(plate_shape; conductivity_W_mK=200.0, boundary_conditions=[
        TemperatureBC(RegionSelector(Cylinder((-0.02, 0.005, 0.0), (0.0, 0.0, 1.0), 0.0081, 0.02)), 400.0),
        ConvectionBC(RegionSelector(Box((0.0, 0.0, 0.005), (1.0, 1.0, 1e-9))), 200.0, 300.0),
        ConvectionBC(RegionSelector(Box((0.0, 0.0, -0.005), (1.0, 1.0, 1e-9))), 200.0, 300.0)])
    probes = [(0.03, 0.0, 0.0), (0.0, 0.02, 0.0), (0.04, -0.02, 0.004), (-0.02, -0.02, -0.004)]
    calculix_K = [366.3493, 381.5493, 363.8920, 384.6070]
    worst_errors = Float64[]
    for (interior_level, surface_level) in ((1, 2), (2, 3), (3, 4))
        tree = heat_octree(plate_shape; root_size_m=0.01, interior_level=interior_level, surface_level=surface_level,
                           max_level=surface_level + 1)
        space = Q1Space(plate_problem, tree)
        solution = solve_steady(plate_problem, space)
        values = [evaluate_field(space, solution.temperature_K, probe)[1] for probe in probes]
        push!(worst_errors, maximum(abs.(values .- calculix_K)))
        @printf("HEAT3D H4 calculix surface_level=%d elements=%d probes=%s max_error=%.4f K\n",
            surface_level, element_count(space), round.(values; digits=4), worst_errors[end])
    end
    @test worst_errors[2] < worst_errors[1]
    @test worst_errors[3] < worst_errors[2]
    @test worst_errors[3] <= 0.025

    # H6. H4와 같은 판을 STEP CAD 파일로 읽어 푼다 (작업 110). 허용은 H4와 같다: 오차 감소, 가장 고운 격자에서 0.025 K 이하.
    step_plate = read_step(joinpath(@__DIR__, "..", "examples", "step", "plate_hole.step"))
    step_problem = with_shape(plate_problem, step_plate)
    step_errors = Float64[]
    for (interior_level, surface_level) in ((1, 2), (2, 3), (3, 4))
        tree = heat_octree(step_plate; root_size_m=0.01, interior_level=interior_level, surface_level=surface_level,
                           max_level=surface_level + 1)
        space = Q1Space(step_problem, tree)
        solution = solve_steady(step_problem, space)
        values = [evaluate_field(space, solution.temperature_K, probe)[1] for probe in probes]
        push!(step_errors, maximum(abs.(values .- calculix_K)))
        @printf("HEAT3D H6 step_calculix surface_level=%d elements=%d probes=%s max_error=%.4f K\n",
            surface_level, element_count(space), round.(values; digits=4), step_errors[end])
    end
    @test step_errors[2] < step_errors[1]
    @test step_errors[3] < step_errors[2]
    @test step_errors[3] <= 0.025

    # H7. H4와 같은 판의 비정상 열전도. 처음 300 K, t = 0에 구멍이 갑자기 400 K. ρc = 2700 × 900 J/m³K.
    # 기준: CalculiX C3D10, 후진 오일러 0.1 s와 0.05 s 결과를 간격 0으로 외삽한 값 (10, 20, 30 s).
    # 허용: 격자 2개에서 최대 오차가 줄고, 고운 격자에서 0.05 K 이하.
    transient_problem = HeatProblem3D(plate_shape; conductivity_W_mK=200.0, density_heat_capacity_J_m3K=2.43e6,
        initial_temperature_K=300.0, boundary_conditions=plate_problem.boundary_conditions)
    calculix_transient_K = [319.367 357.464 313.357 362.393;
                             338.863 368.562 333.898 375.739;
                             350.652 374.214 346.762 380.102]
    transient_errors = Float64[]
    for (interior_level, surface_level) in ((2, 3), (3, 4))
        tree = heat_octree(plate_shape; root_size_m=0.01, interior_level=interior_level, surface_level=surface_level,
                           max_level=surface_level + 1)
        space = Q1Space(transient_problem, tree)
        history = solve_transient(transient_problem, space; end_time_s=30.0, time_step_s=0.1, save_every=100)
        values = [evaluate_field(space, history.temperatures_K[n + 1], probe)[1] for n in 1:3, probe in probes]
        push!(transient_errors, maximum(abs.(values .- calculix_transient_K)))
        @printf("HEAT3D H7 transient_calculix surface_level=%d elements=%d max_error=%.4f K\n",
            surface_level, element_count(space), transient_errors[end])
    end
    @test transient_errors[2] < transient_errors[1]
    @test transient_errors[2] <= 0.05

    # H8. H7의 판에서 구멍 벽과 주위의 온도가 시간에 따라 변한다. 구멍: 0, 5, 15, 20, 30 s에 300, 400, 400, 320, 320 K. 주위: 0, 30 s에 300, 330 K.
    # 기준: CalculiX (*AMPLITUDE)를 H7처럼 간격 0으로 외삽한 값. 허용: 격자 3개에서 최대 오차가 줄고 관측 차수가 1 이상, 가장 고운 격자에서 0.05 K 이하.
    hole_K = TimedValue(1.0, NuriCore.TableSignal([0.0, 5.0, 15.0, 20.0, 30.0], [300.0, 400.0, 400.0, 320.0, 320.0]))
    ambient_K = TimedValue(1.0, NuriCore.TableSignal([0.0, 30.0], [300.0, 330.0]))
    changing_problem = HeatProblem3D(plate_shape; conductivity_W_mK=200.0, density_heat_capacity_J_m3K=2.43e6, initial_temperature_K=300.0,
        boundary_conditions=[condition isa TemperatureBC ? TemperatureBC(condition.selector, hole_K) :
                             ConvectionBC(condition.selector, condition.coefficient_W_m2K, ambient_K) for condition in plate_problem.boundary_conditions])
    calculix_changing_K = [313.961 352.400 308.550 354.909;
                           335.487 347.375 331.618 355.431;
                           333.335 327.330 334.246 328.407]
    changing_errors = Float64[]
    for (interior_level, surface_level) in ((1, 2), (2, 3), (3, 4))
        tree = heat_octree(plate_shape; root_size_m=0.01, interior_level=interior_level, surface_level=surface_level,
                           max_level=surface_level + 1)
        space = Q1Space(changing_problem, tree)
        history = solve_transient(changing_problem, space; end_time_s=30.0, time_step_s=0.1, save_every=100)
        values = [evaluate_field(space, history.temperatures_K[n + 1], probe)[1] for n in 1:3, probe in probes]
        push!(changing_errors, maximum(abs.(values .- calculix_changing_K)))
        @printf("HEAT3D H8 changing_calculix surface_level=%d elements=%d max_error=%.4f K\n",
            surface_level, element_count(space), changing_errors[end])
    end
    changing_orders = log2.(changing_errors[1:2] ./ changing_errors[2:3])
    @printf("HEAT3D H8 observed orders=%s\n", round.(changing_orders; digits=2))
    @test all(>=(1), changing_orders)
    @test changing_errors[3] <= 0.05

    # H5. 목표 기준 세분화: 판 0.1 × 0.1 × 0.01 m, 아래 칩 1 cm² (열유속 2e5 W/m²), 윗면 대류 h = 500, T∞ = 300 K.
    # 목표 = 칩 아래 2 mm 층의 평균 온도. 기준: 균일 단계 2, 3, 4 (308.5316, 308.5732, 308.5859 K)의
    # Richardson 외삽 308.5915 K. 허용: 수렴 판정, 기준과 차이 ≤ 0.005 × 온도 상승, 칸 수 ≤ 균일 단계 4 (213k)의 1/4.
    chip_plate = Box((0.0, 0.0, 0.0), (0.1, 0.1, 0.01))
    chip_problem = HeatProblem3D(chip_plate; conductivity_W_mK=200.0, boundary_conditions=[
        HeatFluxBC(RegionSelector(Box((0.02, 0.01, -0.005), (0.01, 0.01, 1e-9))), 2e5),
        ConvectionBC(RegionSelector(Box((0.0, 0.0, 0.005), (1.0, 1.0, 1e-9))), 500.0, 300.0)])
    chip_goal = RegionAverageTemperature(Box((0.02, 0.01, -0.004), (0.01, 0.01, 0.002)); name="chip")
    start_tree = heat_octree(chip_plate; root_size_m=0.1 / 8, interior_level=0, surface_level=1)
    adaptive = solve_goal_adaptive(chip_problem, chip_goal, start_tree; tolerance=0.005, max_steps=12)
    reference_goal_K = 308.5915
    final_step = adaptive.steps[end]
    goal_error = abs(final_step.goal_K - reference_goal_K)
    for step in adaptive.steps
        @printf("HEAT3D H5 adaptive elements=%d goal=%.5f K estimated_error=%.2e K\n",
            step.elements, step.goal_K, step.estimated_error_K)
    end
    @printf("HEAT3D H5 converged=%s error_vs_reference=%.4f K\n", adaptive.converged, goal_error)
    @test adaptive.converged
    @test goal_error <= 0.005 * (reference_goal_K - 300.0)
    @test final_step.elements <= 213_000 / 4
end

end
