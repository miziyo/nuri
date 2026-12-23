# NuriScreen의 공개 API와 주제별 구현 파일을 연결한다.
# 브라우저 화면과, 화면이 더 필요로 하는 조작 (형상 그물, 파일 목록과 감시, 화면 모양)을 둔다.
module NuriScreen

using Dates
using SHA
using Sockets
import NuriGeometry
import NuriOperations
import NuriOperations: InputField, JsonRecord, Operation, OperationError, Project, record

export SurfaceMesh, surface_mesh, mesh_bytes
export ScreenServer, start_screen, stop_screen, screen_url, screen_cli

include("surface_mesh.jl")
include("shape_mesh.jl")
include("png_file.jl")
include("small_text.jl")
include("shape_drawing.jl")
include("shape_image.jl")
include("project_files.jl")
include("theme_text.jl")
include("look_layout.jl")
include("look_files.jl")
include("look_ops.jl")
include("http_message.jl")
include("screen_server.jl")
include("screen_cli.jl")
include("operation_list.jl")

end
