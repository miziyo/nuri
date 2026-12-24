// 두 겹의 띠 (examples/step/two_layer_strip.step): 100 × 10 × 2 mm 두 장을 겹쳤다. 두 격자가 이은 면의 절점을 함께 쓴다 (붙임). 길이는 mm다.
SetFactory("OpenCASCADE");
If (!Exists(h))
  h = 1;
EndIf
Merge "../../../examples/step/two_layer_strip.step";
Coherence;
Mesh.MeshSizeMin = h;
Mesh.MeshSizeMax = h;
Mesh.ElementOrder = 2;
Mesh.SaveAll = 1;
