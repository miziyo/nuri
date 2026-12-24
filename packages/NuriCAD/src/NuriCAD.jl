# NuriCAD의 공개 API와 주제별 구현 파일을 연결한다.
# 형상 만들기: 치수와 만드는 순서를 적은 모델 파일을 읽고, 형상 엔진 (지금은 OpenCASCADE)으로 STEP을 만들고, 결과를 검사한다.
module NuriCAD

using NuriGeometry: BoundaryFace, StepModel, boundary_faces, bounding_box, enclosed_volume, read_step_model, step_shape
using LinearAlgebra: I, cross, dot, norm, nullspace, rank, svd, tr
import TOML

export ModelError, Quantity, evaluate_expression, evaluate_parameters
export FeatureKey, FeatureType, feature_types, feature_description
export CadModel, read_model, model_from_text
export Sketch, SolvedSketch, RuleKind, read_sketch, solve_sketch, sketch_rules
export BuildPlan, plan_model
export face_axes
export has_shape, active_features, feature_users, sketch_curves
export AbstractShapeEngine, OpenCascade, find_cad_python, run_engine
export ModelFace, ModelBuild, build_model
export MateType, mate_types, AssemblyPart, Mate, CadAssembly, read_assembly, assembly_from_text
export MateFace, MatePart, MateEquation, PartPose, solve_mates
export PartPiece, PlacedPart, AssemblyPlan, AssemblyBuild, PartOverlap, place_parts, placed_pieces, build_assembly

include("model_error.jl")
include("expressions.jl")
include("feature_types.jl")
include("model_file.jl")
include("build_plan.jl")
include("sketch_table.jl")
include("sketch_solver.jl")
include("smooth_curve.jl")
include("formula_curve.jl")
include("sketch_profile.jl")
include("face_axes.jl")
include("assembly_file.jl")
include("mate_solver.jl")
include("shape_engine.jl")
include("place_parts.jl")
include("open_cascade.jl")
include("build_model.jl")
include("build_assembly.jl")

end
