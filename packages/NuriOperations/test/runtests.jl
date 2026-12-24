# 조작 목록 시험: JSON, 케이스 고치기, 키 검사, 파일 지키기, 풀이 실행과 결과, 명령줄.

using Test
using TOML
import NuriCore
import NuriFlow3D
import NuriGeometry
import NuriSystem
using NuriOperations
import NuriOperations: toml_statements, parse_path, path_text, edit_distance, redirect_output!, KeySpec, serve_mcp, mcp_tool

const REPOSITORY = normpath(joinpath(@__DIR__, "..", "..", ".."))
const EXAMPLES = Project(REPOSITORY)

example_text(path) = read(joinpath(REPOSITORY, "examples", path), String)

# 조작이 던진 오류의 code.
function failure_code(project, name, input)
    try
        call_operation(project, name, input)
        return "no error"
    catch exception
        return exception isa OperationError ? exception.code : rethrow()
    end
end

include("json_tests.jl")
include("edit_tests.jl")
include("check_tests.jl")
include("file_tests.jl")
include("describe_tests.jl")
include("run_tests.jl")
include("mcp_tests.jl")
include("model_tests.jl")
include("assembly_tests.jl")
include("setting_tests.jl")
include("feature_tests.jl")
include("result_view_tests.jl")
include("random_tests.jl")
include("contact_tests.jl")
include("thin_tests.jl")
include("flow_view_tests.jl")
include("old_shape_tests.jl")
