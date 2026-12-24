# NuriOperations의 공개 API와 주제별 구현 파일을 연결한다.
# 에이전트, CLI, 화면이 함께 부르는 조작 목록 하나를 둔다. 조작은 케이스 파일과 실행 폴더만 다룬다.
module NuriOperations

using Base64: base64encode
using Dates
using FileWatching.Pidfile: mkpidlock
using LinearAlgebra
using Random
using SHA
using TOML
import NuriCAD
import NuriCore
import NuriFlow3D
import NuriGeometry
import NuriHeat3D
import NuriNetwork
import NuriSolid3D
import NuriSystem
import NuriThin3D

export OperationError, Project, project_path
export JsonRecord, record, json_text, parse_json
export KeySpec, CaseSchema, register_case_schemas!, case_schemas, case_schema, schema_record
export edit_toml, toml_line_of
export check_case_text
export result_record
export SurfaceMesh, surface_mesh, mesh_bytes
export Operation, InputField, register_operation!, available_operations, find_operation, call_operation, error_record
export run_worker, operations_cli, mcp_cli, connect_cli, connect_agents

include("errors.jl")
include("json.jl")
include("project.jl")
include("schema.jl")
include("schema_shared.jl")
include("schema_solid3d.jl")
include("schema_heat3d.jl")
include("schema_thin3d.jl")
include("schema_flow3d.jl")
include("toml_statements.jl")
include("toml_edit.jl")
include("case_check.jl")
include("case_faces.jl")
include("old_shapes.jl")
include("case_files.jl")
include("case_history.jl")
include("shape_ops.jl")
include("material_ops.jl")
include("surface_mesh.jl")
include("model_ops.jl")
include("assembly_ops.jl")
include("contact_ops.jl")
include("solver_ops.jl")
include("block_keys.jl")
include("block_ops.jl")
include("result_record.jl")
include("fatigue.jl")
include("judgement.jl")
include("thin_results.jl")
include("random_shaking.jl")
include("runs.jl")
include("inner_samples.jl")
include("surface_field.jl")
include("result_probe.jl")
include("setting_ops.jl")
include("run_worker.jl")
include("operations.jl")
include("operation_list.jl")
include("cli.jl")
include("mcp.jl")
include("agent_config.jl")
include("precompile_workload.jl")

end
