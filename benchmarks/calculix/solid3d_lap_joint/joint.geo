// 겹쳐 이은 판 두 장 (examples/step/lap_joint.step). 두 격자가 이은 면의 절점을 함께 쓴다 (붙임). 길이는 mm다.
SetFactory("OpenCASCADE");
If (!Exists(h))
  h = 1.5;
EndIf
Merge "../../../examples/step/lap_joint.step";
Coherence;
Mesh.MeshSizeMin = h;
Mesh.MeshSizeMax = h;
Mesh.ElementOrder = 2;
Mesh.SaveAll = 1;
Physical Volume("solid") = Volume{:};
