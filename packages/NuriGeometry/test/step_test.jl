# STEP CAD 가져오기를 검증한다: 글자 형식, 곡선·곡면, OpenCASCADE 기준값, 조립품, 오류.
# 시험 파일과 기준값은 benchmarks/opencascade/step_reference.py로 만든다.

using Test
using NuriGeometry
using NuriCore: DecisionLog

const STEP_DATA = joinpath(@__DIR__, "data")

# 본문 기록만 주면 앞뒤를 붙여 임시 STEP 파일로 쓴다. 단위는 #1 문맥 (mm)이다.
function write_step_text(path, body)
    write(path, """
        ISO-10303-21;
        HEADER;
        FILE_DESCRIPTION(('hand; written'),'2;1');
        ENDSEC;
        DATA;
        #1=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#2)) REPRESENTATION_CONTEXT('',''));
        #2=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
        $(body)
        ENDSEC;
        END-ISO-10303-21;
        """)
    return path
end

# 이음선 없는 원기둥 (R = 5 mm, H = 20 mm): 옆면의 경계가 원 두 개다. Parasolid 계열 CAD가 쓰는 꼴이다.
const SEAMLESS_CYLINDER = """
    #10=CARTESIAN_POINT('',(0.,0.,0.)); #11=CARTESIAN_POINT('',(0.,0.,20.));
    #12=DIRECTION('',(0.,0.,1.)); #13=DIRECTION('',(1.,0.,0.));
    #14=AXIS2_PLACEMENT_3D('',#10,#12,#13); #15=AXIS2_PLACEMENT_3D('',#11,#12,#13);
    #16=CARTESIAN_POINT('',(5.,0.,0.)); #17=CARTESIAN_POINT('',(5.,0.,20.));
    #18=VERTEX_POINT('',#16); #19=VERTEX_POINT('',#17);
    #20=CIRCLE('',#14,5.); #21=CIRCLE('',#15,5.);
    #22=EDGE_CURVE('',#18,#18,#20,.T.); #23=EDGE_CURVE('',#19,#19,#21,.T.);
    #24=ORIENTED_EDGE('',*,*,#22,.T.); #25=ORIENTED_EDGE('',*,*,#23,.F.);
    #26=ORIENTED_EDGE('',*,*,#22,.F.); #27=ORIENTED_EDGE('',*,*,#23,.T.);
    #28=EDGE_LOOP('',(#24)); #29=EDGE_LOOP('',(#25)); #30=EDGE_LOOP('',(#26)); #31=EDGE_LOOP('',(#27));
    #32=FACE_BOUND('',#28,.T.); #33=FACE_BOUND('',#29,.T.); #34=FACE_OUTER_BOUND('',#30,.T.); #35=FACE_OUTER_BOUND('',#31,.T.);
    #36=CYLINDRICAL_SURFACE('',#14,5.); #37=PLANE('',#14); #38=PLANE('',#15);
    #39=ADVANCED_FACE('',(#32,#33),#36,.T.); #40=ADVANCED_FACE('',(#34),#37,.F.); #41=ADVANCED_FACE('',(#35),#38,.T.);
    #42=CLOSED_SHELL('',(#39,#40,#41)); #43=MANIFOLD_SOLID_BREP('pin',#42);
    #44=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#43),#1);
    """

# 평면 다각형으로만 된 사면체 (꼭짓점 0, 10 mm)
const FACETED_TETRAHEDRON = """
    #10=CARTESIAN_POINT('',(0.,0.,0.)); #11=CARTESIAN_POINT('',(10.,0.,0.));
    #12=CARTESIAN_POINT('',(0.,10.,0.)); #13=CARTESIAN_POINT('',(0.,0.,10.));
    #20=POLY_LOOP('',(#10,#12,#11)); #21=POLY_LOOP('',(#10,#11,#13));
    #22=POLY_LOOP('',(#11,#12,#13)); #23=POLY_LOOP('',(#12,#10,#13));
    #30=FACE_OUTER_BOUND('',#20,.T.); #31=FACE_OUTER_BOUND('',#21,.T.);
    #32=FACE_OUTER_BOUND('',#22,.T.); #33=FACE_OUTER_BOUND('',#23,.T.);
    #40=FACE('',(#30)); #41=FACE('',(#31)); #42=FACE('',(#32)); #43=FACE('',(#33));
    #50=CLOSED_SHELL('',(#40,#41,#42,#43)); #51=FACETED_BREP('tetra',#50);
    #52=FACETED_BREP_SHAPE_REPRESENTATION('',(#51),#1);
    """

@testset "STEP 가져오기" begin
    @testset "글자 형식" begin
        text = "ISO-10303-21; HEADER; FILE_NAME('a;b'); ENDSEC; DATA; /* 주석 #9=X(1); */ " *
               "#1 = POINT_A('it''s', (1., -2.5E-1, 3), .T., \$, *, #7); #2=(B(1) C(LENGTH_MEASURE(2.))); ENDSEC;"
        instances = NuriGeometry.parse_step_text(Vector{UInt8}(text))
        @test sort(collect(keys(instances))) == [1, 2]
        arguments = instances[1][1].arguments
        @test arguments[1] == "it's"
        @test arguments[2] == [1.0, -0.25, 3]
        @test arguments[3] == NuriGeometry.StepEnumeration("T")
        @test arguments[4] isa NuriGeometry.StepOmitted
        @test arguments[6] == NuriGeometry.StepReference(7)
        @test [record.name for record in instances[2]] == ["B", "C"]
        @test_throws ArgumentError NuriGeometry.parse_step_text(Vector{UInt8}("solid stl"))
        @test_throws ArgumentError NuriGeometry.parse_step_text(Vector{UInt8}("ISO-10303-21; DATA; #1=A((1,2); ENDSEC;"))
        @test_throws ArgumentError NuriGeometry.parse_step_text(Vector{UInt8}("ISO-10303-21; DATA; ENDSEC;"))
    end

    @testset "유리 B-스플라인" begin
        # 1/4 원: 2차, 가중치 (1, 1/√2, 1). 모든 점의 반지름이 1이다 (해석해).
        knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0]
        arc = NuriGeometry.BSplineCurve(2, knots, [(1.0, 0.0, 0.0), (1.0, 1.0, 0.0), (0.0, 1.0, 0.0)], [1.0, 1 / sqrt(2.0), 1.0])
        for t in 0.0:0.1:1.0
            point, slope = NuriGeometry.curve_derivatives(arc, t)
            @test hypot(point...) ≈ 1.0 atol=1e-14
            # 원의 접선은 반지름에 수직이다.
            @test sum(point .* slope) ≈ 0.0 atol=1e-13
            @test NuriGeometry.curve_parameter(arc, point) ≈ t atol=1e-10
        end
        @test_throws ArgumentError NuriGeometry.BSplineCurve(2, [0.0, 0.0, 1.0, 1.0], [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)], ones(2))
    end

    @testset "곡면 곡률" begin
        frame = NuriGeometry.AxisFrame((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), nothing)
        torus = NuriGeometry.TorusSurface(frame, 2.0, 0.5)
        # 바깥쪽 1/r + 1/(R + r), 안쪽 1/r − 1/(R − r)
        @test NuriGeometry.surface_curvature(torus, 0.3, 0.0) ≈ 2.0 + 1 / 2.5
        @test NuriGeometry.surface_curvature(torus, 0.3, Float64(pi)) ≈ 2.0 - 1 / 1.5
        # 일반 식 (차분)이 해석식과 맞는지: 원환을 돌린 곡면으로 본다. 차분 오차 수준 1e-3.
        circle = NuriGeometry.EllipseCurve((2.0, 0.0, 0.0), (0.5, 0.0, 0.0), (0.0, 0.0, 0.5))
        generic = NuriGeometry.RevolutionSurface(circle, frame)
        @test NuriGeometry.surface_curvature(generic, 0.3, 0.7) ≈ NuriGeometry.surface_curvature(torus, 0.3, 0.7) rtol=1e-3
        simplified, _ = NuriGeometry.simplify_revolution(generic)
        @test simplified isa NuriGeometry.TorusSurface
    end

    @testset "OpenCASCADE 기준값: $(split(line, " | ")[1])" for line in readlines(joinpath(STEP_DATA, "step_reference.txt"))
        name, numbers = split(line, " | ")
        values = parse.(Float64, split(numbers))
        model = read_step_model(joinpath(STEP_DATA, name * ".step"))
        shape = step_shape(model)
        tolerance = maximum(placed.solid.tolerance_m for placed in model.solids)
        area = sum(surface_area, model.solids)
        # 표면이 tolerance 안에 있으므로 부피 차이는 넓이 × tolerance 이하다.
        @test abs(sum(enclosed_volume, model.solids) - values[1]) <= area * tolerance
        for start in 2:4:length(values)
            point = Tuple(values[start:(start + 2)])
            reference = values[start + 3]
            @test abs(signed_distance(shape, point) - reference) <= 2 * tolerance
        end
        @test all(placed -> NuriGeometry.count_open_edges(placed.solid.mesh.triangles) == 0, model.solids)
    end

    @testset "허용 오차와 부피 수렴" begin
        # 모깎기 상자 40 × 30 × 20 mm, r = 3 mm의 정확한 부피
        a, b, c, r = 34e-3, 24e-3, 14e-3, 3e-3
        exact = a * b * c + 2 * r * (a * b + b * c + c * a) + pi * r^2 * (a + b + c) + 4 / 3 * pi * r^3
        path = joinpath(STEP_DATA, "fillet_box.step")
        for tolerance in (4e-5, 1e-5, 2.5e-6)
            solid = read_step(path; tolerance_m=tolerance)
            @test solid.tolerance_m == tolerance
            @test abs(enclosed_volume(solid) - exact) <= surface_area(solid) * tolerance
        end
        box = read_step(joinpath(STEP_DATA, "box_inch.step"))
        # 평면만 있으면 정확하다. 인치 파일도 m로 바뀐다.
        exact_box = Box((0.05, 0.03, 0.02), (0.1, 0.06, 0.04))
        for point in ((0.05, 0.03, 0.02), (0.12, 0.07, 0.05), (0.01, 0.03, -0.01))
            @test signed_distance(box, point) ≈ signed_distance(exact_box, point) atol=1e-14
        end
        @test_throws ArgumentError read_step(path; tolerance_m=0.0)
    end

    @testset "조각 수와 곡률" begin
        solid = read_step(joinpath(STEP_DATA, "fillet_box.step"))
        r = 3e-3
        on_edge = r * (1 - 1 / sqrt(2.0))
        # x 방향 모서리의 모깎기 가운데: 접하는 평면과 한 조각, 곡률 1/r
        @test surface_patch_count(solid, (0.02, on_edge, on_edge), 1e-4) == 1
        @test patch_curvature(solid, (0.02, on_edge, on_edge), 1e-4) ≈ 1 / r rtol=1e-6
        # 모깎기와 평면이 접하는 선: 꺾임이 없으므로 한 조각
        @test surface_patch_count(solid, (0.02, r, 0.0), 1e-4) == 1
        # 꼭짓점의 구 조각: 곡률 2/r
        corner = r * (1 - 1 / sqrt(3.0))
        @test patch_curvature(solid, (corner, corner, corner), 1e-4) ≈ 2 / r rtol=1e-6
        @test patch_curvature(solid, (0.02, 0.015, 0.0), 1e-4) == 0.0
        box = read_step(joinpath(STEP_DATA, "box_inch.step"))
        @test surface_patch_count(box, (0.05, 0.0, 0.0), 1e-4) == 2
        @test surface_patch_count(box, (0.0, 0.0, 0.0), 1e-4) == 3
        @test surface_patch_count(box, (0.05, 0.03, 0.02), 1e-4) == 0
    end

    @testset "조립품" begin
        model = read_step_model(joinpath(STEP_DATA, "assembly.step"))
        @test length(model.solids) == 3
        @test model.length_unit_m == 1e-3
        # 두 번 놓인 같은 부품은 표면을 한 번만 만든다.
        @test length(unique(objectid(placed.solid) for placed in model.solids)) == 2
        @test step_shape(model) isa ShapeUnion
        motion = first(placed.motion for placed in model.solids if placed.motion != NuriGeometry.IDENTITY_MOTION)
        round_trip = NuriGeometry.move_point(NuriGeometry.inverse_motion(motion), NuriGeometry.move_point(motion, (0.1, -0.2, 0.3)))
        @test all(isapprox.(round_trip, (0.1, -0.2, 0.3); atol=1e-14))
    end

    @testset "이음선 없는 면, 평면 다각형 입체, 오류" begin
        mktempdir() do directory
            path = write_step_text(joinpath(directory, "cylinder.step"), SEAMLESS_CYLINDER)
            pin = read_step(path)
            @test pin.name == "pin"
            exact = Cylinder((0.0, 0.0, 0.01), (0.0, 0.0, 1.0), 0.005, 0.02)
            for point in ((0.0, 0.0, 0.01), (0.007, 0.001, 0.004), (-0.002, 0.003, 0.03), (0.004, 0.0, 0.0199))
                @test abs(signed_distance(pin, point) - signed_distance(exact, point)) <= 2 * pin.tolerance_m
            end
            # 면 방향 표시를 모두 뒤집어도 입체의 안쪽은 같다.
            flipped = replace(SEAMLESS_CYLINDER, "#36,.T.)" => "#36,.F.)", "#37,.F.)" => "#37,.T.)", "#38,.T.)" => "#38,.F.)",
                              "FACE_BOUND('',#28,.T.)" => "FACE_BOUND('',#28,.F.)", "FACE_BOUND('',#29,.T.)" => "FACE_BOUND('',#29,.F.)",
                              "#30,.T.)" => "#30,.F.)", "#31,.T.)" => "#31,.F.)")
            inside_out = read_step(write_step_text(joinpath(directory, "flipped.step"), flipped))
            @test enclosed_volume(inside_out) ≈ enclosed_volume(pin)

            tetrahedron = read_step(write_step_text(joinpath(directory, "tetra.step"), FACETED_TETRAHEDRON))
            @test enclosed_volume(tetrahedron) ≈ 1e-6 / 6 rtol=1e-12
            @test signed_distance(tetrahedron, (0.001, 0.001, 0.001)) ≈ -0.001 atol=1e-14

            # 뚜껑이 없는 표면은 안과 밖을 정할 수 없으므로 거절한다.
            open_shell = replace(SEAMLESS_CYLINDER, "(#39,#40,#41)" => "(#39,#40)")
            error_text = try
                read_step(write_step_text(joinpath(directory, "open.step"), open_shell))
                ""
            catch error
                sprint(showerror, error)
            end
            @test occursin("not closed", error_text)
            unsupported = replace(SEAMLESS_CYLINDER, "CYLINDRICAL_SURFACE('',#14,5.)" => "BLOB_SURFACE('',#14)")
            @test_throws ArgumentError read_step(write_step_text(joinpath(directory, "blob.step"), unsupported))
            no_solid = "#10=CARTESIAN_POINT('',(0.,0.,0.));"
            @test_throws ArgumentError read_step(write_step_text(joinpath(directory, "empty.step"), no_solid))
        end
    end

    @testset "케이스 형상 표" begin
        log = DecisionLog()
        hole = Dict{String, Any}("type" => "cylinder", "center" => [0.05, 0.03, 0.02], "axis" => [0, 0, 1],
                                 "radius" => 0.01, "length" => 0.1, "operation" => "difference")
        geometry = Dict{String, Any}("step" => "box_inch.step", "shapes" => Any[hole])
        shape = shape_from_table(geometry; base_directory=STEP_DATA, log=log)
        @test signed_distance(shape, (0.05, 0.03, 0.02)) > 0
        @test signed_distance(shape, (0.02, 0.03, 0.02)) < 0
        decisions = Dict(decision.name => decision for decision in log)
        @test occursin("0.0254 m", decisions["geometry.step"].reason)
        @test decisions["geometry.step_tolerance"].mode == :auto
        @test decisions["geometry.step_tolerance"].value > 0
        user = Dict{String, Any}("step" => "cone_cut.step", "step_tolerance" => 1e-4)
        user_log = DecisionLog()
        shape_from_table(user; base_directory=STEP_DATA, log=user_log)
        @test user_log.decisions[2].mode == :user
        @test_throws ArgumentError shape_from_table(Dict{String, Any}("step" => "a.step", "stl" => "b.stl"))
    end
end

@testset "상자 트리" begin
    # 삼각형을 모두 보는 정확한 값과 비교한다.
    mesh = read_step(joinpath(STEP_DATA, "nurbs_torus_cut.step"); tolerance_m=3e-4).mesh
    for i in 0:4, j in 0:4, k in 0:2
        point = (-0.028 + 0.0077 * i, -0.028 + 0.0137 * j, -0.007 + 0.0068 * k)
        nearest = minimum(mesh.triangles) do triangle
            closest = NuriGeometry.closest_point_on_triangle(point, (mesh.vertices[vertex] for vertex in triangle)...)
            sqrt(sum(abs2, point .- closest))
        end
        @test abs(signed_distance(mesh, point)) ≈ nearest atol=1e-15
        @test NuriGeometry.fast_winding_number(mesh, point) ≈ winding_number(mesh, point) atol=0.05
        @test (signed_distance(mesh, point) < 0) == (winding_number(mesh, point) > 0.5)
    end
end
