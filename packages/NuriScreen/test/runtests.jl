# 화면 시험: 형상 그물, 형상 그림, 화면 모양 바꾸기, 파일 목록과 감시, 로컬 서버. 브라우저 시험은 test/browser/에 따로 있다.

using Sockets
using Test
import NuriGeometry
using NuriOperations
using NuriScreen

const REPOSITORY = normpath(joinpath(@__DIR__, "..", "..", ".."))

# 예제 형상을 담은 임시 프로젝트에서 시험한다.
function with_project(action)
    mktempdir() do folder
        mkpath(joinpath(folder, "parts"))
        for name in ("stepped_plate.step", "lap_joint.step")
            cp(joinpath(REPOSITORY, "examples", "step", name), joinpath(folder, "parts", name))
        end
        action(Project(folder), folder)
    end
end

input_of(input) = Dict{String, Any}(String(key) => value for (key, value) in input)
call(project, name; input...) = call_operation(project, name, input_of(input))

function failure(project, name; input...)
    try
        call(project, name; input...)
        return ("no error", "")
    catch exception
        return exception isa OperationError ? (exception.code, exception.where) : rethrow()
    end
end

include("mesh_tests.jl")
include("image_tests.jl")
include("look_tests.jl")
include("file_tests.jl")
include("server_tests.jl")
