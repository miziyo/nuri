SetFactory("OpenCASCADE");
// 격자는 m (scale = 1), STEP 파일은 mm (scale = 1000)로 만든다.
If (!Exists(scale)) scale = 1; EndIf
// 넓은 부분 60 × 60 mm, 좁은 부분 60 × 30 mm, 두께 10 mm. 만나는 자리 x = 0에 둥글기가 없다.
Point(1) = {-0.06 * scale, -0.03 * scale, -0.005 * scale};
Point(2) = {0, -0.03 * scale, -0.005 * scale};
Point(3) = {0, -0.015 * scale, -0.005 * scale};
Point(4) = {0.06 * scale, -0.015 * scale, -0.005 * scale};
Point(5) = {0.06 * scale, 0.015 * scale, -0.005 * scale};
Point(6) = {0, 0.015 * scale, -0.005 * scale};
Point(7) = {0, 0.03 * scale, -0.005 * scale};
Point(8) = {-0.06 * scale, 0.03 * scale, -0.005 * scale};
For i In {1:8}
  Line(i) = {i, i % 8 + 1};
EndFor
Curve Loop(1) = {1:8};
Plane Surface(1) = {1};
Extrude {0, 0, 0.01 * scale} { Surface{1}; }
Cylinder(2) = {-0.03 * scale, 0.005 * scale, -0.01 * scale, 0, 0, 0.02 * scale, 0.008 * scale};
BooleanDifference(5) = { Volume{1}; Delete; }{ Volume{2}; Delete; };
hole() = Surface In BoundingBox{-0.039, -0.004, -0.006, -0.021, 0.014, 0.006};
corner() = Curve In BoundingBox{-0.0001, -0.016, -0.006, 0.0001, 0.016, 0.006};
If (!Exists(h)) h = 0.001; EndIf
Field[1] = Distance;
Field[1].SurfacesList = {hole()};
Field[1].Sampling = 100;
Field[2] = Threshold;
Field[2].InField = 1;
Field[2].SizeMin = h / 2;
Field[2].SizeMax = 3 * h;
Field[2].DistMin = 0.001;
Field[2].DistMax = 0.015;
Field[3] = Distance;
Field[3].CurvesList = {corner()};
Field[3].Sampling = 100;
Field[4] = Threshold;
Field[4].InField = 3;
Field[4].SizeMin = h / 2;
Field[4].SizeMax = 3 * h;
Field[4].DistMin = 0.001;
Field[4].DistMax = 0.015;
Field[5] = Min;
Field[5].FieldsList = {2, 4};
Background Field = 5;
Mesh.MeshSizeExtendFromBoundary = 0;
Mesh.ElementOrder = 2;
Mesh.SecondOrderLinear = 0;
Physical Volume("solid") = {5};
