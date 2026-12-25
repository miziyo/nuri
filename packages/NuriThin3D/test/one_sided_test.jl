# 한쪽으로만 버티는 층과 껍질끼리의 접촉, 필요한 철근.

@testset "한쪽으로만 버티는 재료의 응력과 접선" begin
    material = LinearElastic(1.0, 0.3)
    layer = ShellLayer(1.0, material; behavior=:tension_only)
    @test membrane_response(layer, [1.0, 0.5, 0.2])[1] == membrane_response(ShellLayer(1.0, material), [1.0, 0.5, 0.2])[1]
    # 한 방향으로 당기고 옆으로 많이 줄면 옆 응력이 없다: σ₁ = E e₁
    @test membrane_response(layer, [1.0, -0.9, 0.0])[1] ≈ [1.0, 0.0, 0.0] atol = 2e-6
    @test maximum(abs, membrane_response(layer, [-1.0, -0.5, 0.1])[1]) < 2e-6
    crushed = ShellLayer(1.0, material; behavior=:compression_only)
    @test membrane_response(crushed, [-1.0, 0.9, 0.0])[1] ≈ [-1.0, 0.0, 0.0] atol = 2e-6
    for behavior in (layer, crushed), strain in ([1.0, -0.9, 0.4], [-0.3, 0.5, 1.2], [-1.0, -0.4, 0.3], [0.8, 0.6, -0.1])
        _, tangent = membrane_response(behavior, strain)
        step = 1e-6
        difference = reduce(hcat, [(membrane_response(behavior, strain .+ step .* (1:3 .== k))[1] .- membrane_response(behavior, strain .- step .* (1:3 .== k))[1]) ./ (2 * step) for k in 1:3])
        @test tangent ≈ difference atol = 1e-6
        @test tangent ≈ transpose(tangent)
    end
end

@testset "자기 무게를 버티는 철근 콘크리트 보" begin
    # 콘크리트는 밀 때만 버틴다. 금 간 단면의 이론: n A_s (d − x) = b x² / 2, I = b x³ / 3 + n A_s (d − x)²
    concrete, steel = LinearElastic(14e9, 0.0; density_kg_m3=2350.0), LinearElastic(210e9, 0.0; density_kg_m3=7800.0)
    layers = [ShellLayer(0.09, concrete; behavior=:compression_only), ShellLayer(0.01, steel), ShellLayer(0.9, concrete; behavior=:compression_only)]
    ratio_area, depth = 15 * 0.01, 0.905
    neutral = -ratio_area + sqrt(ratio_area^2 + 2 * ratio_area * depth)
    inertia = neutral^3 / 3 + ratio_area * (depth - neutral)^2
    weight = 9.81 * (0.99 * 2350 + 0.01 * 7800)
    moment = weight * 10^2 / 2
    deflection = weight * 10^4 / (8 * 14e9 * inertia) + weight * 10^2 / 2 / (5 / 6 * 7e9)
    for size in (1.0, 0.5)
        model = ThinModel([(0, 0, 0), (10, 0, 0), (10, 1, 0), (0, 1, 0)]; shells=[ShellPart("beam", [(1, 2, 3, 4)], layers)],
                          supports=[ThinSupport(ThinPlace(; edges=[(1, 4)]))], gravity_m_s2=(0, 0, -9.81))
        solution = solve_thin(model; mesh=thin_mesh(model; element_size_m=size))
        @test solution.iterations > 1
        @test -node_displacement(solution, 2)[3] ≈ deflection rtol = 5e-3
        root = first(stress for stress in shell_node_stresses(solution) if stress.node == 1)
        @test (root.layers[2][1][1, 1] + root.layers[2][2][1, 1]) / 2 ≈ 15 * moment * (depth - neutral) / inertia rtol = 5e-3
        @test root.layers[3][2][1, 1] ≈ -moment * neutral / inertia rtol = 5e-3
    end
end

@testset "처진 막에는 힘이 없다" begin
    film = LinearElastic(1e9, 0.0)
    pulled(behavior, stretch) = begin
        model = ThinModel([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)]; shells=[ShellPart("film", [(1, 2, 3, 4)], [ShellLayer(1e-4, film; behavior=behavior)])],
                          supports=[ThinSupport(ThinPlace(; edges=[(1, 4)])), ThinSupport(ThinPlace(; edges=[(2, 3)]), (stretch, 0.0, 0.0, 0.0, 0.0, 0.0))])
        return support_reactions(solve_thin(model; mesh=thin_mesh(model; element_size_m=0.5)))[2].force_n[1]
    end
    @test pulled(:tension_only, 1e-3) ≈ 1e9 * 1e-4 * 1e-3 rtol = 1e-4
    @test abs(pulled(:tension_only, -1e-3)) < 1e-3
    @test pulled(:compression_only, -1e-3) ≈ -1e9 * 1e-4 * 1e-3 rtol = 1e-4
end

# 틈을 두고 겹친 두 외팔 판. 위의 판을 끝에서 누른다.
function stacked_plates(force_n; divisions=4)
    plate(z) = [(0.0, 0.0, z), (1.0, 0.0, z), (1.0, 0.2, z), (0.0, 0.2, z)]
    strip = LinearElastic(200e9, 0.0)
    model = ThinModel([plate(0.0); plate(0.012)]; shells=[ShellPart("lower", [(1, 2, 3, 4)], 0.01, strip), ShellPart("upper", [(5, 6, 7, 8)], 0.01, strip)],
                      supports=[ThinSupport(ThinPlace(; edges=[(1, 4)])), ThinSupport(ThinPlace(; edges=[(5, 8)]))],
                      loads=[ThinLoad(ThinPlace(; edges=[(6, 7)]), (0.0, 0.0, -force_n))], contacts=[ShellContact("lower", "upper")])
    return solve_thin(model; mesh=thin_mesh(model; element_size_m=0.2 / divisions * 2))
end

@testset "두 껍질의 접촉" begin
    stiffness = 3 * 200e9 * 0.2 * 0.01^3 / 12
    # 틈 2 mm를 닫기 전에는 위의 판만 휜다.
    apart = stacked_plates(0.9 * stiffness * 0.002)
    @test -node_displacement(apart, 6)[3] ≈ 0.0018 rtol = 2e-3
    @test node_displacement(apart, 2) == (0.0, 0.0, 0.0)
    # 닿으면 끝에서 서로 밀어, 두 판이 힘을 나눈다: 아래의 판이 받는 힘 F₂ = (F − k g) / 2
    force_n = 5 * stiffness * 0.002
    together = stacked_plates(force_n)
    shared = (force_n - stiffness * 0.002) / 2
    lower, upper = support_reactions(together)
    @test lower.force_n[3] ≈ shared rtol = 0.03
    @test lower.force_n[3] + upper.force_n[3] ≈ force_n
    contact = only(NuriThin3D.contact_results(together))
    @test contact.force_n[3] ≈ lower.force_n[3]
    @test contact.center_m[1] > 0.9
    # 뚫고 들어간 깊이는 틈에 견주어 작다.
    @test minimum(point -> NuriThin3D.contact_gap(point, together.u), together.contact_points) > -1e-3 * 0.002
    @test_throws "two different shells" ThinModel(SQUARE; shells=[ShellPart("a", [(1, 2, 3, 4)], 0.01, SHELL_STEEL)], contacts=[ShellContact("a", "a")])
end

@testset "필요한 철근의 비율" begin
    bars = ShellReinforcement("wall", 315.0, 15.75)
    # FreeCAD의 calculate_rho로 얻은 ρ f_y (MPa)
    for (stress, expected) in (((3, 1, 0.5), (3.5, 1.5)), ((-5, 2, 1), (0, 2.2)), ((-2, -3, 4), (2, 1)), ((2, -6, 1), (13 / 6, 0)), ((-5, -4, 1), (0, 0)), ((-1, 0.2, -0.7), (0, 0.69)))
        x, y, shear = stress
        need = reinforcement_need(bars, [x shear 0.0; shear y 0.0; 0.0 0.0 0.0], (0.0, 0.0, 1.0))
        @test collect((need.along, need.across)) .* 315 ≈ collect(expected) atol = 1e-12
        # 콘크리트에 남은 당김이 없다: 두 주응력의 합이 남은 응력의 합이므로, 가장 작은 주응력은 합보다 작지 않다.
        @test need.concrete_pa >= x + y - 315 * (need.along + need.across) - 1e-9
        @test need.excess_pa == 0
    end
    # 한 방향으로만 누르면 Mohr–Coulomb 식은 누르는 응력이 강도를 넘은 만큼의 (1 − sin φ)배다.
    crushed = reinforcement_need(bars, [-20.0 0 0; 0 0 0; 0 0 0], (0.0, 0.0, 1.0))
    @test crushed.excess_pa ≈ (20 - 15.75) * 0.5
    turned = ShellReinforcement("wall", 315.0, 15.75; direction=(0.0, 1.0, 0.0))
    @test reinforcement_need(turned, [3.0 0 0; 0 1 0; 0 0 0], (0.0, 0.0, 1.0)).along ≈ 1 / 315
    @test_throws "perpendicular" reinforcement_need(ShellReinforcement("wall", 1.0, 1.0; direction=(0, 0, 1)), zeros(3, 3), (0.0, 0.0, 1.0))
end
