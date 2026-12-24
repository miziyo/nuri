# NuriGeometry의 공개 API와 주제별 구현 파일을 연결한다.
# 구현은 아래 include 순서대로 정의된다.
module NuriGeometry

import NuriCore

export Point3, point3, BoundingBox, box_extent, expand_box
export Shape, signed_distance, bounding_box, is_inside
export Sphere, Box, Cylinder, Translated, ShapeUnion, ShapeIntersection, ShapeDifference
export TriangleMesh, read_stl, write_stl, winding_number, box_triangle_mesh
export enclosed_volume, surface_area
export read_step, read_step_model, step_shape, StepModel, StepSolid, PlacedSolid
export SmoothPatch, PatchedSurface, patched_surface, patch_distance
export BoundaryFace, FaceCatalog, boundary_faces, face_table, face_numbers, faces_text, FaceRegion, FaceNeighborhood
export SampleGrid, grid_point, sample_signed_distance, distance_to_set, SampledShape, shape_from_mask
export FeatureRecord, ProtectedRegion, FeatureScan, detect_features, defeature
export DEFEATURING_MODES, AUTO_DEFEATURING_VALIDATED, FeatureImpact, plan_defeaturing!
export shape_from_table, surface_patch_count, patch_curvature, exact_surface_plane

include("vec3.jl")
include("shapes.jl")
include("csg.jl")
include("triangle_tree.jl")
include("surface_signs.jl")
include("stl.jl")
include("sample_grid.jl")
include("distance_transform.jl")
include("sampled_sdf.jl")
include("surface_patches.jl")
include("features.jl")
include("step/part21.jl")
include("step/bspline.jl")
include("step/curves.jl")
include("step/surfaces.jl")
include("step/planar_triangulation.jl")
include("step/face_mesh.jl")
include("step/step_reader.jl")
include("step/step_solid.jl")
include("step/step_model.jl")
include("step/assembly.jl")
include("surface_tolerance.jl")
include("step/exact_surface.jl")
include("smooth_patches.jl")
include("boundary_faces.jl")
include("shape_table.jl")
include("precompile_workload.jl")

end
