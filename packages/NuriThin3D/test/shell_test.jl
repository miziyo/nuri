# 껍질 요소를 판, 원통, 네모 관의 이론값과 견준다.

const SHELL_STEEL = LinearElastic(200e9, 0.3; density_kg_m3=7800.0)
const SQUARE = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 1.0, 0.0), (0.0, 1.0, 0.0)]
const SQUARE_EDGES = [(1, 2), (2, 3), (3, 4), (4, 1)]

@testset "비뚤어진 격자에서 고른 변형률" begin
    # 가운데 점을 옮겨 비뚤어진 사각형 넷. 가장자리의 변위와 회전을 고른 변형의 값으로 묶고 안쪽을 푼다.
    points = [(0.0, 0.0, 0.0), (0.4, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.6, 0.0), (0.55, 0.45, 0.0), (1.0, 0.3, 0.0), (0.0, 1.0, 0.0), (0.7, 1.0, 0.0), (1.0, 1.0, 0.0)]
    faces = [(1, 2, 5, 4), (2, 3, 6, 5), (4, 5, 8, 7), (5, 6, 9, 8)]
    model = ThinModel(points; shells=[ShellPart("plate", faces, 0.01, SHELL_STEEL)])
    # 면 안: u = (1e-3 x + 2e-4 y, 3e-4 y). 굽힘: w = −½ (a x² + b y² + 2 c x y)와 거기에 맞는 회전
    a, b, c = 0.02, -0.01, 0.015
    exact_at((x, y, _)) = [1e-3 * x + 2e-4 * y, 3e-4 * y, -(a * x^2 + b * y^2 + 2 * c * x * y) / 2, -(b * y + c * x), a * x + c * y, -1e-4]
    errors = map((2.0, 0.25)) do size
        mesh = thin_mesh(model; element_size_m=size)
        exact = reduce(vcat, exact_at.(mesh.coordinates_m))
        border = [node for (node, place) in enumerate(mesh.coordinates_m) if any(value -> value in (0.0, 1.0), place[1:2])]
        prescribed = Dict(dof => exact[dof] for node in border for dof in NuriThin3D.node_dofs(node))
        found = NuriThin3D.solve_reduced(NuriThin3D.thin_system(model, mesh).linear, zeros(length(exact)), prescribed)
        return maximum(abs, found .- exact) / maximum(abs, exact)
    end
    @test errors[1] < 1e-4
    @test errors[2] < errors[1] / 3
end

@testset "가장자리를 잡은 판의 처짐: 격자를 줄이면 얇은 판의 값에 다가간다" begin
    thickness_m = 1e-3
    rigidity = 200e9 * thickness_m^3 / (12 * (1 - 0.3^2))
    errors = map((4, 8, 16)) do divisions
        model = ThinModel(SQUARE; shells=[ShellPart("plate", [(1, 2, 3, 4)], thickness_m, SHELL_STEEL)], supports=[ThinSupport(ThinPlace(; edges=SQUARE_EDGES))],
                          pressures=[ShellPressure("plate", 1.0)])
        mesh = thin_mesh(model; element_size_m=1 / divisions)
        solution = solve_thin(model; mesh=mesh)
        center = findfirst(place -> all(isapprox.(place, (0.5, 0.5, 0.0); atol=1e-9)), mesh.coordinates_m)
        @test sum(reaction.force_n[3] for reaction in support_reactions(solution)) ≈ 1.0
        return abs(-node_displacement(solution, center)[3] * rigidity - 0.00126532) / 0.00126532
    end
    @test errors[1] > errors[2] > errors[3]
    @test errors[3] < 1e-3
end

@testset "두 끝이 막힌 원통을 마주 누름" begin
    # 고전 문제: 반지름 300, 길이 600, 두께 3, E = 3e6. 얇은 껍질의 이론값은 눌린 점에서 1.8248e-5다.
    radius = 300.0
    material = LinearElastic(3e6, 0.3)
    points = [(300.0, 0.0, radius), (300.0, 0.0, -radius)]
    values = map((80.0, 40.0, 25.0)) do size
        model = ThinModel(points; shells=[ShellPart("tube", CylinderFace((0, 0, 0), (600, 0, 0), radius), 3.0, material)],
                          supports=[ThinSupport(ThinPlace(; ends=[("tube", :start), ("tube", :stop)]), (nothing, 0.0, 0.0, nothing, nothing, nothing)),
                                    ThinSupport([1], (0.0, nothing, nothing, nothing, nothing, nothing))],
                          loads=[ThinLoad([1], (0, 0, -1.0)), ThinLoad([2], (0, 0, 1.0))])
        solution = solve_thin(model; mesh=thin_mesh(model; element_size_m=size))
        return -node_displacement(solution, 1)[3]
    end
    # 가로로 밀리는 변형을 함께 보므로 이론값보다 1 % 남짓 크다.
    @test abs(values[3] - values[2]) < abs(values[2] - values[1])
    @test values[3] ≈ 1.8248e-5 rtol = 0.02
end

# 네모 관의 외팔보: 한 변 0.1 m, 벽 2 mm, 길이 2 m
function box_tube(load_forces)
    side, length_m = 0.1, 2.0
    corners(z) = [(0.0, 0.0, z), (side, 0.0, z), (side, side, z), (0.0, side, z)]
    points = [corners(0.0); corners(length_m)]
    sides = [(k, mod1(k + 1, 4)) for k in 1:4]
    faces = [(first_point, last_point, last_point + 4, first_point + 4) for (first_point, last_point) in sides]
    model = ThinModel(points; shells=[ShellPart("tube", faces, 0.002, SHELL_STEEL)], supports=[ThinSupport(ThinPlace(; edges=sides))],
                      loads=[ThinLoad(ThinPlace(; edges=[sides[k] .+ 4]), load_forces[k]) for k in 1:4])
    return solve_thin(model; mesh=thin_mesh(model; element_size_m=0.05))
end

@testset "네모 관의 굽힘과 비틀림" begin
    side, wall, length_m = 0.1, 0.002, 2.0
    E, G = 200e9, 200e9 / 2.6
    bending = box_tube(fill((250.0, 0.0, 0.0), 4))
    inertia = 2 * (side^3 * wall / 12 + side * wall * (side / 2)^2)
    tip = sum(node_displacement(bending, k)[1] for k in 5:8) / 4
    @test tip ≈ 1000 * length_m^3 / (3 * E * inertia) + 1000 * length_m / (G * 0.436 * 4 * side * wall) rtol = 5e-3
    twisting = box_tube([(200.0, 0.0, 0.0), (0.0, 200.0, 0.0), (-200.0, 0.0, 0.0), (0.0, -200.0, 0.0)])
    twist = (node_displacement(twisting, 5)[1] - node_displacement(twisting, 8)[1]) / side
    # Bredt: θ = T L / (G b³ t)
    @test twist ≈ 4 * 200 * side / 2 * length_m / (G * side^3 * wall) rtol = 5e-3
    @test only(support_reactions(twisting)).torque_n_m[3] ≈ -4 * 200 * side / 2 rtol = 1e-6
    stresses = shell_node_stresses(bending)
    middle = [stress for stress in stresses if abs(twisting.mesh.coordinates_m[stress.node][3] - 1.0) < 1e-6 && abs(twisting.mesh.coordinates_m[stress.node][1]) < 1e-9]
    @test maximum(stress -> stress.layers[1][1][3, 3], middle) ≈ 1000 * 1.0 * side / 2 / inertia rtol = 0.02
end

@testset "층을 쌓은 띠의 굽힘" begin
    # 푸아송 비 0인 두 층 (E와 3E)의 외팔보: 합친 단면의 중립축과 굽힘 강성
    lower, upper = LinearElastic(210e9, 0.0), LinearElastic(70e9, 0.0)
    model = ThinModel([(0, 0, 0), (1, 0, 0), (1, 0.1, 0), (0, 0.1, 0)]; shells=[ShellPart("strip", [(1, 2, 3, 4)], [ShellLayer(0.01, upper), ShellLayer(0.01, lower)])],
                      supports=[ThinSupport(ThinPlace(; edges=[(1, 4)]))], loads=[ThinLoad(ThinPlace(; edges=[(2, 3)]), (0, 0, -10.0))])
    solution = solve_thin(model; mesh=thin_mesh(model; element_size_m=0.1))
    neutral = (70e9 * 0.005 - 210e9 * 0.005) / 280e9
    rigidity = 0.1 * sum(E * (0.01^3 / 12 + 0.01 * (center - neutral)^2) for (E, center) in ((70e9, 0.005), (210e9, -0.005)))
    @test -node_displacement(solution, 2)[3] ≈ 10 / (3 * rigidity) rtol = 1e-3
    root = first(stress for stress in shell_node_stresses(solution) if stress.node == 1)
    @test root.layers[1][1][1, 1] ≈ 10 * 1.0 * 70e9 * (0.01 - neutral) / rigidity rtol = 5e-3
    @test root.layers[2][2][1, 1] ≈ 10 * 1.0 * 210e9 * (-0.01 - neutral) / rigidity rtol = 5e-3
end

@testset "막대와 껍질이 변을 함께 쓴다" begin
    # 판의 한 변에 붙인 보는 껍질의 절점을 함께 쓴다.
    model = ThinModel(SQUARE; shells=[ShellPart("plate", [(1, 2, 3, 4)], 0.01, SHELL_STEEL)], beams=[BeamPart("rib", [(2, 3)], rectangle_section(0.02, 0.05), SHELL_STEEL)],
                      supports=[ThinSupport(ThinPlace(; edges=[(1, 4)]))], loads=[ThinLoad(ThinPlace(; surfaces=["plate"]), (0, 0, -100.0))])
    mesh = thin_mesh(model; element_size_m=0.25)
    @test all(beam -> all(node -> any(shell -> node in shell.nodes, mesh.shells), beam.nodes), mesh.beams)
    with_rib = solve_thin(model; mesh=mesh)
    plain_model = ThinModel(SQUARE; shells=model.shells, supports=model.supports, loads=model.loads)
    plain = solve_thin(plain_model; mesh=thin_mesh(plain_model; element_size_m=0.25))
    @test sum(reaction.force_n[3] for reaction in support_reactions(with_rib)) ≈ 100
    # 자유로운 변은 판의 푸아송 효과로 휜다. 보를 붙이면 덜 휜다.
    sag(solution) = (nodes = solution.mesh.edge_nodes[(2, 3)]; height(node) = node_displacement(solution, node)[3];
                     abs(height(nodes[(end + 1) ÷ 2]) - (height(first(nodes)) + height(last(nodes))) / 2))
    @test 0 < sag(with_rib) < sag(plain) / 2
end

@testset "잘못된 껍질" begin
    plate(faces) = ShellPart("plate", faces, 0.01, SHELL_STEEL)
    @test_throws "four different points" plate([(1, 2, 3)])
    @test_throws "no area" ThinModel([(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0)]; shells=[plate([(1, 2, 3, 4)])])
    split = [SQUARE; [(0.5, 0.0, 0.0), (0.5, -1.0, 0.0), (0.0, -1.0, 0.0)]]
    @test_throws "lies inside the edge" thin_mesh(ThinModel(split; shells=[plate([(1, 2, 3, 4), (1, 5, 6, 7)])]))
    @test_throws "the shells are" ThinModel(SQUARE; shells=[plate([(1, 2, 3, 4)])], pressures=[ShellPressure("roof", 1.0)])
    @test_throws "not an edge" solve_thin(ThinModel(SQUARE; shells=[plate([(1, 2, 3, 4)])], supports=[ThinSupport(ThinPlace(; edges=[(1, 3)]))]))
    @test_throws "exactly one" ThinPlace()
end
