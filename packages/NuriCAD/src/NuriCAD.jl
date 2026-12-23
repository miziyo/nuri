# NuriCAD의 공개 API와 주제별 구현 파일을 연결한다.
# 형상 만들기: 치수와 만드는 순서를 적은 모델 파일을 읽고, 형상 엔진 (지금은 OpenCASCADE)으로 STEP을 만들고, 결과를 검사한다.
module NuriCAD

using NuriGeometry: boundary_faces, enclosed_volume, read_step_model, step_shape
using Printf
import TOML

export ModelError, Quantity, evaluate_expression, evaluate_parameters
export FeatureKey, FeatureType, feature_types, feature_description
export CadModel, read_model, set_parameter!
export BuildPlan, plan_model
export AbstractShapeEngine, OpenCascade, find_cad_python, run_engine
export ModelFace, ModelBuild, build_model, build_summary

include("model_error.jl")
include("expressions.jl")
include("feature_types.jl")
include("model_file.jl")
include("build_plan.jl")
include("shape_engine.jl")
include("open_cascade.jl")
include("build_model.jl")

end
