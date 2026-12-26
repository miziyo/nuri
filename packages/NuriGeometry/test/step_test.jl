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

# 경기장 모양 기둥: 반지름 5 mm 반원 두 개와 길이 20 mm 직선 두 개, 높이 10 mm.
# 밑면과 윗면의 모서리가 이어 붙인 곡선 하나이고, 옆면은 그 곡선을 민 곡면 하나다.
function stadium_text(; second_arc="#25=TRIMMED_CURVE('',#34,(PARAMETER_VALUE(1.5707963267948966)),(PARAMETER_VALUE(4.71238898038469)),.T.,.PARAMETER.);",
                      second_sense=".T.")
    loop(first, z) = replace("""
        #20=CARTESIAN_POINT('',(0.,-5.,Z)); #21=CARTESIAN_POINT('',(20.,-5.,Z)); #22=CARTESIAN_POINT('',(20.,5.,Z)); #23=CARTESIAN_POINT('',(0.,5.,Z));
        #24=TRIMMED_CURVE('',#33,(#21),(#22),.T.,.CARTESIAN.);
        $(second_arc)
        #26=POLYLINE('',(#20,#21)); #27=TRIMMED_CURVE('',#35,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(10.)),.T.,.PARAMETER.);
        #28=VECTOR('',#13,2.); #29=DIRECTION('',(-1.,0.,0.)); #30=VECTOR('',#29,2.);
        #31=CARTESIAN_POINT('',(20.,0.,Z)); #32=CARTESIAN_POINT('',(0.,0.,Z));
        #33=CIRCLE('',#36,5.); #34=CIRCLE('',#37,5.); #35=LINE('',#22,#30);
        #36=AXIS2_PLACEMENT_3D('',#31,#12,#13); #37=AXIS2_PLACEMENT_3D('',#32,#12,#13);
        #38=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#26); #39=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#24);
        #40=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#27); #41=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,$(second_sense),#25);
        #42=COMPOSITE_CURVE('',(#38,#39,#40,#41),.F.);
        #43=VERTEX_POINT('',#20); #44=EDGE_CURVE('',#43,#43,#42,.T.);
        """, r"#(2\d|3\d|4\d)\b" => reference -> "#$(first + parse(Int, reference[2:end]))", "Z" => "$(z).")
    return """
        #12=DIRECTION('',(0.,0.,1.)); #13=DIRECTION('',(1.,0.,0.));
        $(loop(100, 0)) $(loop(200, 10))
        #50=ORIENTED_EDGE('',*,*,#144,.T.); #51=ORIENTED_EDGE('',*,*,#244,.F.);
        #52=ORIENTED_EDGE('',*,*,#144,.F.); #53=ORIENTED_EDGE('',*,*,#244,.T.);
        #54=EDGE_LOOP('',(#50)); #55=EDGE_LOOP('',(#51)); #56=EDGE_LOOP('',(#52)); #57=EDGE_LOOP('',(#53));
        #58=FACE_BOUND('',#54,.T.); #59=FACE_BOUND('',#55,.T.); #60=FACE_OUTER_BOUND('',#56,.T.); #61=FACE_OUTER_BOUND('',#57,.T.);
        #62=VECTOR('',#12,1.); #63=SURFACE_OF_LINEAR_EXTRUSION('',#142,#62); #64=PLANE('',#137); #65=PLANE('',#237);
        #66=ADVANCED_FACE('',(#58,#59),#63,.T.); #67=ADVANCED_FACE('',(#60),#64,.F.); #68=ADVANCED_FACE('',(#61),#65,.T.);
        #69=CLOSED_SHELL('',(#66,#67,#68)); #70=MANIFOLD_SOLID_BREP('stadium',#69);
        #71=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#70),#1);
        """
end

# 부품 두 개를 다른 파일에 둔 조립품. 첫 부품은 문서와 표현을 바로 잇고, 둘째 부품은 부품 정의로 잇는다.
external_assembly_text(first_name, second_name) = """
    #10=CARTESIAN_POINT('',(0.,0.,0.)); #11=CARTESIAN_POINT('',(0.,200.,0.)); #12=DIRECTION('',(0.,0.,1.)); #13=DIRECTION('',(1.,0.,0.));
    #14=AXIS2_PLACEMENT_3D('',#10,#12,#13); #15=AXIS2_PLACEMENT_3D('',#11,#12,#13);
    #20=SHAPE_REPRESENTATION('top',(#14,#15),#1); #21=SHAPE_REPRESENTATION('a',(#14),#1); #22=SHAPE_REPRESENTATION('b',(#14),#1);
    #23=ITEM_DEFINED_TRANSFORMATION('','',#14,#14); #24=ITEM_DEFINED_TRANSFORMATION('','',#14,#15);
    #25=(REPRESENTATION_RELATIONSHIP('','',#21,#20) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#23) SHAPE_REPRESENTATION_RELATIONSHIP());
    #26=(REPRESENTATION_RELATIONSHIP('','',#22,#20) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#24) SHAPE_REPRESENTATION_RELATIONSHIP());
    #30=DOCUMENT_TYPE(''); #31=DOCUMENT_FILE('$(first_name)','','',#30,'',''); #32=PROPERTY_DEFINITION('external definition','',#31);
    #33=PROPERTY_DEFINITION_REPRESENTATION(#32,#21);
    #40=DOCUMENT_FILE('17','','',#30,'',''); #41=IDENTIFICATION_ROLE('external document id and location','');
    #42=EXTERNAL_SOURCE(IDENTIFIER('')); #43=APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT('$(second_name)',#41,#42,(#40));
    #44=APPLIED_DOCUMENT_REFERENCE(#40,'',(#45)); #45=PRODUCT_DEFINITION('','',\$,\$);
    #46=PRODUCT_DEFINITION_SHAPE('','',#45); #47=SHAPE_DEFINITION_REPRESENTATION(#46,#22);
    """

function step_error_text(path)
    try
        read_step(path)
        return ""
    catch error
        return error isa ArgumentError ? sprint(showerror, error) : rethrow()
    end
end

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

    @testset "닫힌 유리 B-스플라인의 시작 꼭짓점" begin
        # 0.01 × 3 × (1/3)은 0.01과 다르다. 역계산으로 시작 매듭이 밀리면 끝에 길이 0인 변이 생긴다.
        start_m = (0.01, 0.0, 0.0)
        poles_m = [start_m, (0.02, 0.0, 0.0), (0.01, 0.01, 0.0), start_m]
        for (left, right) in ((0.0, 1.0), (-0.1, 0.3), (-0.7, 0.2))
            knots = vcat(fill(left, 4), fill(right, 4))
            curve = NuriGeometry.BSplineCurve(3, knots, poles_m, [3.0, 1.0, 1.0, 3.0])
            points = NuriGeometry.curve_polyline(curve, start_m, start_m, true, 1e-6)
            @test first(points) == last(points) == start_m
            @test length(points) > 3
            @test allunique(points[1:(end - 1)])
            @test all(i -> points[i] != points[i + 1], 1:(length(points) - 1))

            # 첫 제어점과 첫 표본이 반올림으로 다를 때도 정의역의 끝을 넘지 않는다.
            sampled_m = NuriGeometry.curve_point(curve, left)
            sampled = NuriGeometry.curve_polyline(curve, sampled_m, sampled_m, true, 1e-6)
            @test first(sampled) == last(sampled) == sampled_m
            @test all(i -> sampled[i] != sampled[i + 1], 1:(length(sampled) - 1))

            # 닫힌 곡선이라도 모서리가 중간에서 시작하면 그 자리에서 한 바퀴 돈다.
            middle = (left + right) / 2
            cuts = NuriGeometry.initial_breaks(curve, middle, middle + NuriGeometry.curve_period(curve))
            @test length(cuts) == 5
            @test all(diff(cuts) .> 0)
            middle_m = NuriGeometry.curve_point(curve, middle)
            shifted = NuriGeometry.curve_polyline(curve, middle_m, middle_m, true, 1e-6)
            @test first(shifted) == last(shifted) == middle_m
            @test any(point -> all(isapprox.(point, start_m)), shifted)
        end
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

    @testset "거꾸로 적힌 면의 경계" begin
        # 판 80 × 50 × 10 mm에 선 지름 32 mm의 축. 밑동을 두른 둥글기 (3 mm)의 부피는 파푸스 정리로 구한다.
        solid = read_step(joinpath(STEP_DATA, "boss_fillet.step"); tolerance_m=2e-5)
        ring = pi * (19^2 - 16^2) * 3 - 2 * pi * (pi * 3^2 / 4) * (19 - 4 * 3 / (3 * pi))
        @test enclosed_volume(solid) ≈ (80 * 50 * 10 + pi * 16^2 * 22 + ring) * 1e-9 rtol = 1e-3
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

    @testset "CAD 곡면의 정확한 점과 법선" begin
        tube = read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "quarter_tube.step"); tolerance_m=2e-5)
        # 바깥 원기둥 (반지름 40 mm) 가까이의 점. 삼각형은 20 µm까지 벗어나지만 곡면은 정확하다.
        for angle in (0.3, 0.7, 1.2)
            outward = (cos(angle), sin(angle), 0.0)
            point, normal = exact_surface_plane(tube, (0.03999 * outward[1], 0.03999 * outward[2], 0.004), outward)
            @test hypot(point[1], point[2]) ≈ 0.04 rtol=1e-12
            @test collect(normal) ≈ collect(outward) atol=1e-6
        end
        # 모서리에서는 방향과 맞는 면을 고른다.
        edge = (0.04 * cos(0.7), 0.04 * sin(0.7), 0.01)
        @test exact_surface_plane(tube, edge, (0.0, 0.0, 1.0))[2] == (0.0, 0.0, 1.0)
        @test exact_surface_plane(tube, edge, (cos(0.7), sin(0.7), 0.0))[2][3] ≈ 0 atol=1e-12
        # 곡면에서 멀거나 CAD 곡면이 없으면 nothing이다.
        @test exact_surface_plane(tube, (0.02, 0.022, 0.005), (1.0, 0.0, 0.0)) === nothing
        @test exact_surface_plane(Sphere((0, 0, 0), 0.5), (0.5, 0.0, 0.0), (1.0, 0.0, 0.0)) === nothing
        # 빼낸 도형의 표면은 법선이 반대다. 안쪽을 판 관의 바깥 원기둥이 구멍 벽이 된다.
        block = ShapeDifference(Box((0.02, 0.02, 0.005), (0.1, 0.1, 0.01)), tube)
        inward = (-cos(0.7), -sin(0.7), 0.0)
        @test collect(exact_surface_plane(block, (edge[1], edge[2], 0.005), inward)[2]) ≈ collect(inward) atol=1e-6
        # 옮긴 조립품
        placed = NuriGeometry.PlacedSolid(tube, NuriGeometry.RigidMotion(((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0)), (0.1, 0.0, 0.0)))
        outward = (-sin(0.7), cos(0.7), 0.0)
        point, normal = exact_surface_plane(placed, (0.1 - 0.04 * sin(0.7), 0.04 * cos(0.7), 0.004), outward)
        @test hypot(point[1] - 0.1, point[2]) ≈ 0.04 rtol=1e-12
        @test collect(normal) ≈ collect(outward) atol=1e-6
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

    @testset "거울 배치" begin
        model = read_step_model(joinpath(STEP_DATA, "mirrored_pair.step"))
        @test count(placed -> NuriGeometry.is_mirrored(placed.motion), model.solids) == 1
        mirrored = first(placed for placed in model.solids if NuriGeometry.is_mirrored(placed.motion))
        # 거울에 비춰도 삼각형은 바깥에서 볼 때 반시계 방향이다: 부피가 양수다.
        @test enclosed_volume(NuriGeometry.placed_mesh(mirrored)) ≈ enclosed_volume(mirrored) rtol=1e-12
        @test enclosed_volume(NuriGeometry.patched_surface(mirrored).mesh) > 0
        # 면 목록의 바깥 법선: x = 100 mm 면은 +x를 본다.
        end_face = first(face for face in boundary_faces(mirrored).faces if face.kind == "plane" && abs(face.center[1] - 0.1) < 1e-9)
        @test end_face.direction[1] ≈ 1.0
        stretched = replace(read(joinpath(STEP_DATA, "mirrored_pair.step"), String),
                            "OPERATOR_3D('','',#9007,#9008,#9006,1.,#9002)" => "OPERATOR_3D_NON_UNIFORM('','',#9007,#9008,#9006,1.,#9002,2.,1.)")
        path = joinpath(mktempdir(), "stretched.step")
        write(path, stretched)
        @test occursin("only one scale", step_error_text(path))
    end

    @testset "이어 붙인 곡선과 간격 띄운 곡선" begin
        directory = mktempdir()
        exact_volume = (0.02 * 0.01 + pi * 0.005^2) * 0.01
        core = Box((0.01, 0.0, 0.005), (0.02, 0.01, 0.01))
        exact = ShapeUnion([core, Cylinder((0.0, 0.0, 0.005), (0.0, 0.0, 1.0), 0.005, 0.01), Cylinder((0.02, 0.0, 0.005), (0.0, 0.0, 1.0), 0.005, 0.01)])
        backward = "#25=TRIMMED_CURVE('',#34,(PARAMETER_VALUE(4.71238898038469)),(PARAMETER_VALUE(1.5707963267948966)),.F.,.PARAMETER.);"
        for text in (stadium_text(), stadium_text(; second_arc=backward, second_sense=".F."))
            solid = read_step(write_step_text(joinpath(directory, "stadium.step"), text))
            @test abs(enclosed_volume(solid) - exact_volume) <= surface_area(solid) * solid.tolerance_m
            for point in ((0.027, 0.002, 0.004), (-0.004, 0.006, 0.005), (0.012, 0.009, 0.007), (0.01, 0.0, 0.013))
                @test abs(signed_distance(solid, point) - signed_distance(exact, point)) <= 2 * solid.tolerance_m
            end
        end
        unbounded = replace(stadium_text(), "#38=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#26)" => "#38=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#33)",
                            "#138=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#126)" => "#138=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#133)")
        @test occursin("unbounded curve segment", step_error_text(write_step_text(joinpath(directory, "unbounded.step"), unbounded)))

        # 반시계 방향 원에서 V × T는 안쪽이다 (ISO 10303-42). 반지름 7에서 2만큼 띄우면 5다.
        circle = NuriGeometry.EllipseCurve((0.0, 0.0, 0.0), (7.0, 0.0, 0.0), (0.0, 7.0, 0.0))
        offset = NuriGeometry.OffsetCurve(circle, 2.0, (0.0, 0.0, 1.0))
        @test all(isapprox.(NuriGeometry.curve_point(offset, 0.4), (5 * cos(0.4), 5 * sin(0.4), 0.0); atol=1e-9))
        @test NuriGeometry.curve_parameter(offset, (5 * cos(0.4), 5 * sin(0.4), 0.0)) ≈ 0.4 atol=1e-6
        pin = read_step(write_step_text(joinpath(directory, "cylinder.step"), SEAMLESS_CYLINDER))
        # 부호를 반대로 쓴 파일도 꼭짓점이 놓인 쪽을 고른다.
        for distance in ("2.", "-2.")
            text = replace(SEAMLESS_CYLINDER, "#20=CIRCLE('',#14,5.);" => "#120=CIRCLE('',#14,7.); #20=OFFSET_CURVE_3D('',#120,$(distance),.F.,#12);",
                           "#21=CIRCLE('',#15,5.);" => "#121=CIRCLE('',#15,7.); #21=OFFSET_CURVE_3D('',#121,$(distance),.F.,#12);")
            solid = read_step(write_step_text(joinpath(directory, "offset.step"), text))
            @test enclosed_volume(solid) ≈ enclosed_volume(pin) rtol=2e-4
            @test signed_distance(solid, (0.008, 0.001, 0.01)) ≈ hypot(0.008, 0.001) - 0.005 atol=2 * solid.tolerance_m
        end
    end

    @testset "다른 파일을 가리키는 조립품" begin
        directory = mktempdir()
        cp(joinpath(STEP_DATA, "box_inch.step"), joinpath(directory, "box_inch.step"))
        cp(joinpath(STEP_DATA, "cone_cut.step"), joinpath(directory, "Cone.STP"))
        # 폴더 이름은 버리고, 큰 글자와 작은 글자는 구별하지 않는다. 부품마다 자기 단위를 쓴다.
        path = write_step_text(joinpath(directory, "top.step"), external_assembly_text("box_inch.step", "C:\\\\parts\\\\cone.stp"))
        model = read_step_model(path)
        @test length(model.solids) == 2
        parts = [read_step(joinpath(STEP_DATA, name)) for name in ("box_inch.step", "cone_cut.step")]
        @test sum(enclosed_volume, model.solids) ≈ sum(enclosed_volume, parts) rtol=1e-9
        shape = step_shape(model)
        @test signed_distance(shape, (0.05, 0.03, 0.02)) ≈ signed_distance(parts[1], (0.05, 0.03, 0.02))
        @test signed_distance(shape, (-0.003, 0.201, 0.004)) ≈ signed_distance(parts[2], (-0.003, 0.001, 0.004)) atol=1e-12
        # 조립품 안의 조립품
        nested = read_step_model(write_step_text(joinpath(directory, "nested.step"), external_assembly_text("top.step", "box_inch.step")))
        @test length(nested.solids) == 3
        rm(joinpath(directory, "Cone.STP"))
        @test occursin("needs the part file \"cone.stp\"", step_error_text(path))
        loop = write_step_text(joinpath(directory, "loop.step"), external_assembly_text("loop.step", "box_inch.step"))
        @test occursin("refers to itself", step_error_text(loop))
    end

    @testset "곡면만 있는 모형" begin
        directory = mktempdir()
        surface_text(shells) = replace(FACETED_TETRAHEDRON, "#50=CLOSED_SHELL('',(#40,#41,#42,#43)); #51=FACETED_BREP('tetra',#50);" => shells)
        # 껍질 둘로 나뉘고 한 면이 뒤집혔다.
        split_shells = "#50=OPEN_SHELL('',(#40,#41)); #53=OPEN_SHELL('',(#42,#44)); #51=SHELL_BASED_SURFACE_MODEL('skin',(#50,#53));
                        #45=POLY_LOOP('',(#13,#10,#12)); #46=FACE_OUTER_BOUND('',#45,.T.); #44=FACE('',(#46));"
        skin = read_step(write_step_text(joinpath(directory, "skin.step"), surface_text(split_shells)))
        @test skin.name == "skin"
        @test enclosed_volume(skin) ≈ 1e-6 / 6 rtol=1e-12
        @test signed_distance(skin, (0.001, 0.001, 0.001)) ≈ -0.001 atol=1e-14
        missing_face = "#50=OPEN_SHELL('',(#40,#41,#42)); #51=SHELL_BASED_SURFACE_MODEL('skin',(#50));"
        path = write_step_text(joinpath(directory, "missing.step"), surface_text(missing_face))
        @test occursin("a face is missing or a gap is open", step_error_text(path))
        # 입체가 따로 있으면 닫히지 않은 곡면은 빼고 알린다.
        both = replace(surface_text("#50=CLOSED_SHELL('',(#40,#41,#42,#43)); #51=FACETED_BREP('tetra',#50);
                                     #54=OPEN_SHELL('',(#40,#41)); #55=SHELL_BASED_SURFACE_MODEL('sketch',(#54));"), "(#51),#1)" => "(#51,#55),#1)")
        write_step_text(joinpath(directory, "both.step"), both)
        model = read_step_model(joinpath(directory, "both.step"))
        @test length(model.solids) == 1
        @test model.skipped_surfaces == ["sketch"]
        log = DecisionLog()
        shape_from_table(Dict{String, Any}("step" => "both.step"); base_directory=directory, log=log)
        @test "geometry.skipped_surfaces" in [decision.name for decision in log]
        # 떨어진 면으로 만든 입체의 면 법선은 모두 바깥을 본다.
        loose = read_step(joinpath(STEP_DATA, "loose_faces.step"))
        faces = boundary_faces(loose).faces
        @test first(face for face in faces if face.kind == "plane" && abs(face.center[1] - 0.04) < 1e-9).direction[1] ≈ 1.0
        for face in loose.faces
            triangle = findfirst(==(findfirst(==(face), loose.faces)), loose.triangle_face)
            a, b, c = (loose.mesh.vertices[vertex] for vertex in loose.mesh.triangles[triangle])
            outward = NuriGeometry.cross3(b .- a, c .- a)
            uv = loose.triangle_parameters[triangle]
            middle = (uv[1] .+ uv[2] .+ uv[3]) ./ 3
            normal = NuriGeometry.surface_normal(face.surface, middle...)
            @test sum(outward .* normal) * (face.same_normal ? 1 : -1) > 0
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

@testset "상자 트리의 나누기" begin
    # 앞쪽 절반이 모두 뒤쪽 절반보다 크지 않아야 상자가 반씩 줄어든다. 같은 값이 많아도 된다.
    for values in ([mod(sin(12.9898 * k) * 43758.5453, 1.0) for k in 1:5000], [Float64(mod(k * k, 7)) for k in 1:1000], collect(1.0:999.0), [2.0, 1.0])
        order = collect(eachindex(values))
        for middle in unique((1, length(values) ÷ 3 + 1, (1 + length(values)) ÷ 2, length(values) - 1))
            NuriGeometry.put_smaller_first!(order, item -> values[item], 1, length(values), middle)
            @test sort(order) == eachindex(values)
            @test maximum(values[order[1:middle]]) <= minimum(values[order[(middle + 1):end]])
        end
    end
end
