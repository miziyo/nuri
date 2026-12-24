// 길이로 이은 판 두 장 (각각 60 × 30 × 8 mm, 구멍 하나씩). 이은 면 (x = 60)의 절점을 함께 쓴다 (붙임). 길이는 mm다.
SetFactory("OpenCASCADE");
If (!Exists(h))
  h = 2.5;
EndIf
If (!Exists(fine))
  fine = 1; // 구멍 표면의 요소 크기. 구멍에서 멀어지면 h까지 커진다.
EndIf
Box(1) = {0, -15, 0, 60, 30, 8};
Cylinder(2) = {30, 0, -1, 0, 0, 10, 5};
BooleanDifference(3) = { Volume{1}; Delete; }{ Volume{2}; Delete; };
Box(4) = {60, -15, 0, 60, 30, 8};
Cylinder(5) = {80, 0, -1, 0, 0, 10, 4};
BooleanDifference(6) = { Volume{4}; Delete; }{ Volume{5}; Delete; };
Coherence;
Field[1] = MathEval;
Field[1].F = Sprintf("Min(%g, %g + 0.25 * Min(Fabs(Sqrt((x - 30)^2 + y^2) - 5), Fabs(Sqrt((x - 80)^2 + y^2) - 4)))", h, fine);
Background Field = 1;
Mesh.MeshSizeExtendFromBoundary = 0;
Mesh.MeshSizeFromPoints = 0;
Mesh.MeshSizeFromCurvature = 0;
Mesh.ElementOrder = 2;
Mesh.SaveAll = 1;
Physical Volume("solid") = Volume{:};
