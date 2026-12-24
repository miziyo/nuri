// 구멍 뚫린 강철판 (3)의 끝에 알루미늄 토막 (4)을 이은 형상. 두 부품이 맞닿은 면의 절점을 함께 쓴다.
SetFactory("OpenCASCADE");
Box(1) = {-0.05, -0.03, -0.005, 0.1, 0.06, 0.01};
Cylinder(2) = {-0.02, 0.005, -0.01, 0, 0, 0.02, 0.008};
BooleanDifference(3) = { Volume{1}; Delete; }{ Volume{2}; Delete; };
Box(4) = {0.05, -0.03, -0.005, 0.03, 0.06, 0.01};
BooleanFragments{ Volume{3}; Delete; }{ Volume{4}; Delete; }
hole() = Surface In BoundingBox{-0.029, -0.004, -0.006, -0.011, 0.014, 0.006};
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
Background Field = 2;
Mesh.MeshSizeExtendFromBoundary = 0;
Mesh.ElementOrder = 2;
Mesh.SecondOrderLinear = 0;
