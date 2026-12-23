# NuriDiagram의 공개 API와 주제별 구현 파일을 연결한다.
# 1D 케이스 (solver = "system")를 블록과 선의 그림으로 읽고 고치는 조작, 블록 목록, 시간 그래프를 둔다.
module NuriDiagram

import NuriCore
import NuriNetwork
import NuriOperations
import NuriOperations: InputField, JsonRecord, Operation, OperationError, Project, record
import NuriSystem
import TOML

export block_catalog, block_shape, DiagramTerminal, BlockShape

include("block_shape.jl")
include("block_names.jl")
include("block_catalog.jl")
include("diagram_model.jl")
include("diagram_read.jl")
include("diagram_edit.jl")
include("diagram_result.jl")
include("operation_list.jl")

end
