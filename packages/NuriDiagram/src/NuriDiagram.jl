# NuriDiagram의 공개 API와 주제별 구현 파일을 연결한다.
# 1D 케이스 (solver = "system")를 블록과 선의 그림으로 읽고 고치는 조작, 블록 목록, 시간 그래프를 둔다.
module NuriDiagram

import NuriCore
import NuriNetwork
import NuriOperations
import NuriOperations: InputField, JsonRecord, Operation, OperationError, Project, edit_toml, json_text, record
import NuriSystem
import TOML

export block_catalog, catalog_entry, block_shape, DiagramTerminal, BlockShape

include("block_shape.jl")
include("block_source.jl")
include("block_choices.jl")
include("block_units.jl")
include("block_text.jl")
include("block_values.jl")
include("block_signals.jl")
include("block_signal_names.jl")
include("block_names.jl")
include("block_labels.jl")
include("block_groups.jl")
include("block_catalog.jl")
include("precompile_catalog.jl")
include("diagram_model.jl")
include("diagram_names.jl")
include("diagram_layout.jl")
include("diagram_problems.jl")
include("diagram_read.jl")
include("diagram_draft.jl")
include("diagram_changes.jl")
include("diagram_edit.jl")
include("diagram_result.jl")
include("operation_list.jl")
include("precompile_diagram.jl")

end
