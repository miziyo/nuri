# 소성: 항복 곡선, 되돌리기 식과 접선, 양수 적분점, 당긴 막대의 해석해, 하중을 없앤 뒤의 변형, 케이스 파일.

@testset "소성 재료" begin
    curve = YieldCurve([(240e6, 0.0), (270e6, 0.025)])
    @test NuriSolid3D.yield_stress(curve, 0.0125)[1] ≈ 255e6
    @test NuriSolid3D.yield_stress(curve, 0.0125)[2] ≈ 1.2e9
    # 마지막 점 뒤에서는 일정하다.
    @test collect(NuriSolid3D.yield_stress(curve, 0.1)) ≈ [270e6, 0.0]
    for points in ([], [(240e6, 0.01)], [(-1.0, 0.0)], [(240e6, 0.0), (250e6, 0.0)])
        @test_throws ArgumentError YieldCurve(points)
    end

    material = LinearElastic(210e9, 0.3)
    fresh = NuriSolid3D.PlasticState()
    # 순수 전단 γ: 항복 뒤 √3 τ = σ_y(p), p = γ_p / √3.
    shear = [0.0 0.01 0.0; 0.0 0.0 0.0; 0.0 0.0 0.0]
    stress, _, state = NuriSolid3D.plastic_stress(material, curve, shear, false, 0.0, fresh)
    @test sqrt(3) * stress[1, 2] ≈ 240e6 + 1.2e9 * state.accumulated
    @test state.accumulated ≈ (0.01 - stress[1, 2] / material.shear_modulus_pa) / sqrt(3)
    @test von_mises_stress(stress) ≈ 240e6 + 1.2e9 * state.accumulated
    # 고른 열팽창은 응력을 만들지 않는다. 고른 압축은 항복시키지 않는다.
    @test maximum(abs, NuriSolid3D.plastic_stress(material, curve, Matrix(1e-3 * I, 3, 3), false, 1e-3, fresh)[1]) < 1.0
    @test NuriSolid3D.plastic_stress(material, curve, Matrix(-0.05 * I, 3, 3), true, 0.0, fresh)[3].accumulated == 0

    # 접선을 응력의 중심 차분과 견준다. 큰 변형에서는 ∂E = Fᵀ∂F의 방향으로 바꾼다.
    slopes = [0.8 0.3 -0.2; 0.1 -0.9 0.4; 0.25 -0.35 0.3]
    for (nonlinear, scale, allowed) in ((false, 0.01, 1e-6), (true, 0.03, 2e-3), (true, 5e-4, 2e-3))
        history = NuriSolid3D.plastic_stress(material, curve, 0.3 * scale * slopes, nonlinear, 1e-3, fresh)[3]
        response(gradient) = NuriSolid3D.plastic_stress(material, curve, gradient, nonlinear, 1e-3, history)
        tangent = response(scale * slopes)[2]
        for (column, (i, j)) in enumerate(NuriSolid3D.VOIGT_PAIRS)
            unit = zeros(3, 3)
            unit[i, j] += 0.5
            unit[j, i] += 0.5
            change = 1e-7 * (nonlinear ? transpose(inv(I + scale * slopes)) * unit : unit)
            difference = (response(scale * slopes + change)[1] - response(scale * slopes - change)[1]) / 2e-7
            @test norm([difference[pair...] for pair in NuriSolid3D.VOIGT_PAIRS] - tangent[:, column]) < allowed * norm(tangent)
        end
    end
end

@testset "소성의 적분점: 가중치가 모두 양수" begin
    cylinder = Cylinder((0.5, 0.0, 0.0), (1.0, 0.0, 0.0), 0.05, 1.0)
    mesh = solid_mesh(cylinder, 0.04)
    exact_rules = mesh_quadrature(mesh; fictitious_weight=1e-6)
    rules = mesh_quadrature(mesh; fictitious_weight=1e-6, has_plasticity=true)
    integral(rule, f) = sum(weight * f(point) for (point, weight) in zip(rule.reference_points, rule.weights_m3))
    @test all(all(>(0), rule.weights_m3) for rule in rules)
    @test maximum(count(rule.is_physical) for rule in rules) <= 125
    for (rule, exact) in zip(rules, exact_rules), f in (x -> 1.0, x -> x[1] * x[2]^2, x -> x[2]^4 * x[3]^2)
        @test integral(rule, f) ≈ integral(exact, f) atol = 1e-4 * 0.04^3
    end
end

@testset "소성 막대" begin
    bar = Box((0.05, 0.005, 0.005), (0.1, 0.01, 0.01))
    mesh = solid_mesh(bar, 0.01; origin=(0.0, 0.0, 0.0))
    curve = YieldCurve([(240e6, 0.0), (270e6, 0.025)])
    supports = [FixedSupport(face_quadrature(mesh, FaceSelector(axis, 0.0)), [axis], (0.0, 0.0, 0.0)) for axis in 1:3]
    end_face = face_quadrature(mesh, FaceSelector(1, 0.1))
    function pulled(stress_pa; options...)
        load = surface_load_from_force(end_face, (stress_pa * 1e-4, 0.0, 0.0))
        return SolidProblem(mesh, LinearElastic(210e9, 0.3; thermal_expansion_1_K=1e-5); supports=supports, loads=[load], yield_curve=curve, options...)
    end
    tip(solution) = displacement_at(solution, (0.1, 0.005, 0.005))[1]
    problem = pulled(255e6)
    @test problem.fictitious_weight == 1e-6

    # 작은 변형: u = L (σ/E + p), p = (σ − 240 MPa) / 1.2 GPa = 0.0125.
    small = solve_plastic(problem; nonlinear=false)
    @test tip(small) ≈ 0.1 * (255e6 / 210e9 + 0.0125) rtol = 1e-5
    @test largest_plastic_strain(small)[1] ≈ 0.0125 rtol = 1e-4
    values = point_values(small, (0.05, 0.004, 0.004))
    @test values.plastic_strain ≈ 0.0125 rtol = 1e-4
    @test values.von_mises_pa ≈ 255e6 rtol = 1e-4
    @test max_von_mises(small) ≈ 255e6 rtol = 1e-4

    # 큰 변형: 진응력 σ = 240 MPa + H p, 단면이 exp(−2ν σ/E − p)배로 준다.
    low, high = 0.0, 0.1
    for _ in 1:60
        middle = (low + high) / 2
        true_stress_pa = 240e6 + 1.2e9 * middle
        nominal_pa = true_stress_pa * exp(-0.6 * true_stress_pa / 210e9 - middle)
        low, high = nominal_pa < 255e6 ? (middle, high) : (low, middle)
    end
    large = solve_plastic(problem)
    @test tip(large) ≈ 0.1 * (exp((240e6 + 1.2e9 * low) / 210e9 + low) - 1) rtol = 1e-4
    @test largest_plastic_strain(large)[1] ≈ low rtol = 1e-3

    # 하중을 없애면 소성 변형률만큼 늘어난 채로 남고 응력은 없다.
    unloaded = solve_plastic(problem; nonlinear=false, load_factors=[1.0, 0.0])
    @test tip(unloaded) ≈ 0.1 * 0.0125 rtol = 1e-4
    @test max_von_mises(unloaded) < 1e-3 * 255e6
    @test unloaded.history.load_factors[end] == 0

    # 항복하지 않는 하중에서는 탄성 해와 같다. 온도 변화는 응력 없이 늘린다.
    warm = pulled(100e6; temperature_rise=TemperatureRise(; rise_K=50.0))
    warm_solution = solve_plastic(warm; nonlinear=false)
    @test tip(warm_solution) ≈ 0.1 * (100e6 / 210e9 + 5e-4) rtol = 2e-5
    @test largest_plastic_strain(warm_solution)[1] == 0
    elastic = solve_linear(pulled(100e6))[1]
    @test largest_plastic_strain(elastic)[1] == 0

    # 버틸 수 있는 응력 (270 MPa)을 넘으면 오류다.
    @test_throws "plastic collapse" solve_plastic(pulled(280e6); nonlinear=false, max_cuts=4)
    @test_throws ArgumentError solve_plastic(problem; load_factors=Float64[])
    @test_throws ArgumentError solve_plastic(problem; first_step=0.0)
    @test_throws ArgumentError solve_plastic(SolidProblem(mesh, LinearElastic(210e9, 0.3); supports=supports))
end

@testset "소성의 접선과 하중 단계" begin
    mesh = solid_mesh(Box((0.05, 0.05, 0.05), (0.1, 0.1, 0.07)), 0.1; origin=(0.0, 0.0, 0.0))
    support = FixedSupport(face_quadrature(mesh, FaceSelector(1, 0.0)), [1], (0.0, 0.0, 0.0))
    problem = SolidProblem(mesh, LinearElastic(210e9, 0.3); supports=[support], yield_curve=YieldCurve([(240e6, 0.0), (270e6, 0.025)]))
    states = [NuriSolid3D.PlasticState() for _ in problem.rules[1].weights_m3]
    displacement = [2e-4 * sin(7.0 * a + 3.0 * i) for a in 1:27, i in 1:3]
    for (nonlinear, allowed) in ((false, 1e-5), (true, 5e-3))
        force_of(u) = NuriSolid3D.plastic_element(problem, 1, u, nonlinear, 1.0, states)[1]
        tangent = NuriSolid3D.plastic_element(problem, 1, displacement, nonlinear, 1.0, states)[2]
        @test tangent ≈ transpose(tangent) rtol = 1e-10
        for (a, i) in ((1, 1), (14, 2), (22, 3))
            step = zeros(27, 3)
            step[a, i] = 1e-9
            difference = (force_of(displacement + step) - force_of(displacement - step)) / 2e-9
            @test norm(difference - tangent[:, 3 * (a - 1) + i]) < allowed * norm(tangent[:, 3 * (a - 1) + i])
        end
    end
end

@testset "소성 케이스" begin
    params(material, analysis) = Dict{String, Any}(
        "geometry" => Dict{String, Any}("shapes" => [Dict{String, Any}("type" => "box", "center" => [0.05, 0.005, 0.005], "size" => [0.1, 0.01, 0.01])]),
        "material" => merge(Dict{String, Any}("youngs_modulus" => 210e9, "poisson_ratio" => 0.3), material),
        "mesh" => Dict{String, Any}("element_size" => 0.01),
        "fixed" => [Dict{String, Any}("face" => "$(axis)_min", "components" => [axis]) for axis in ("x", "y", "z")],
        "load" => [Dict{String, Any}("face" => "x_max", "force" => [25.5e3, 0.0, 0.0])],
        "analysis" => merge(Dict{String, Any}("buckling_check" => "off"), analysis))
    steel = Dict{String, Any}("plastic_stress" => [240e6, 270e6], "plastic_strain" => [0.0, 0.025])
    solve(material, analysis=Dict{String, Any}(); solver="solid3d_static") = run_case(NuriCore.Case("bar", solver, params(material, analysis)))

    result = solve(steel, Dict{String, Any}("load_factors" => [1.0, 0.0], "geometric_nonlinearity" => "off"))
    @test largest_plastic_strain(result.solution)[1] ≈ 0.0125 rtol = 1e-3
    @test result.solution.history.load_factors[end] == 0
    text = result_summary(NuriCore.Case("bar", "solid3d_static", params(steel, Dict{String, Any}())), result)
    @test occursin("Analysis: linear, plastic", text)
    @test occursin("Max plastic strain: 0.0125", text)
    # 적지 않으면 큰 변형으로 푼다.
    result = solve(steel, Dict{String, Any}("load_steps" => 5))
    @test result.solution.nonlinear
    @test result.solution.history.load_factors[1] ≈ 0.2
    @test occursin("소성", last(filter(entry -> entry.name == "analysis.geometric_nonlinearity", result.decisions.decisions)).reason)

    @test_throws "plastic_strain" solve(Dict{String, Any}("plastic_stress" => [240e6, 270e6]))
    @test_throws "plastic_stress" solve(Dict{String, Any}("plastic_strain" => [0.0]))
    @test_throws "plastic_stress" solve(Dict{String, Any}(), Dict{String, Any}("load_factors" => [1.0, 0.0]))
    @test_throws "solid3d_static" solve(merge(steel, Dict{String, Any}("density" => 7800.0)); solver="solid3d_modal")
end
