// 볼트로 조인 판의 평면 격자 (y ≥ 0인 절반, mm). make_inp.py가 이 격자를 z로 쌓는다.
// 쓰임: gmsh -2 -order 2 -format msh2 -setnumber h 1.0 plan.geo -o plan.msh
DefineConstant[h = 1.0];
radii[] = {5, 5.5, 8, 8.5};
Point(1) = {0, 0, 0, 3 * h};
Point(2) = {100, 0, 0, 3 * h};
Point(3) = {100, 20, 0, 3 * h};
Point(4) = {0, 20, 0, 3 * h};
around = Ceil(Pi * 6.5 / 2 / h);
layers[] = {1, Ceil(2.5 / h), 1};
For hole In {0:1}
  center = 100 + 20 * hole;
  middle = 20 + 60 * hole;
  Point(center) = {middle, 0, 0, h};
  For ring In {0:3}
    first = center + 1 + 3 * ring;
    Point(first) = {middle + radii[ring], 0, 0, h};
    Point(first + 1) = {middle, radii[ring], 0, h};
    Point(first + 2) = {middle - radii[ring], 0, 0, h};
    Circle(first) = {first, center, first + 1};
    Circle(first + 1) = {first + 1, center, first + 2};
    Transfinite Curve {first, first + 1} = around + 1;
  EndFor
  For ring In {0:2}
    first = center + 1 + 3 * ring;
    For side In {0:2}
      Line(200 + first + side) = {first + side, first + 3 + side};
      Transfinite Curve {200 + first + side} = layers[ring] + 1;
    EndFor
    For half In {0:1}
      Curve Loop(first + half) = {200 + first + half, first + 3 + half, -(200 + first + half + 1), -(first + half)};
      Plane Surface(first + half) = {first + half};
      Transfinite Surface {first + half};
    EndFor
  EndFor
  Line(400 + center) = {center + 3, center};
  Line(401 + center) = {center, center + 1};
  Curve Loop(center) = {center + 1, center + 2, 400 + center, 401 + center};
  Plane Surface(center) = {center};
EndFor
Line(1) = {1, 112};
Line(2) = {110, 132};
Line(3) = {130, 2};
Line(4) = {2, 3};
Line(5) = {3, 4};
Line(6) = {4, 1};
Curve Loop(1) = {1, -111, -110, 2, -131, -130, 3, 4, 5, 6};
Plane Surface(1) = {1};
Recombine Surface {:};
Mesh.Algorithm = 6;
Mesh.SecondOrderIncomplete = 1;
Mesh.MeshSizeExtendFromBoundary = 1;
