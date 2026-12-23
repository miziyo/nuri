# 1D 케이스를 블록, 선, 자리, 문제의 목록으로 답한다 (조작 diagram_read).

"""
    diagram_read(project, input) -> JsonRecord

`input["path"]`의 케이스를 그림으로 읽는다. 답의 모양은 `docs/tasks/170-diagram-screen.md`에 있다.
"""
function diagram_read(project::Project, input)
    full = NuriOperations.case_file(project, input["path"])
    text = NuriOperations.read_case_text(full)
    params = diagram_params(text, input["path"])
    return diagram_record(project, full, text, diagram_model(params))
end

function diagram_params(text::AbstractString, path::AbstractString)
    params = TOML.tryparse(text)
    if isa(params, TOML.ParserError)
        throw(OperationError("invalid_toml", "TOML 문법이 틀렸습니다: $(first(split(sprint(showerror, params), '\n')))"; where=String(path),
                             hint="case_check로 틀린 줄을 보십시오."))
    end
    case_table = get(params, "case", nothing)
    solver = case_table isa AbstractDict ? get(case_table, "solver", nothing) : nothing
    if solver != "system"
        throw(OperationError("not_a_diagram", "1D 케이스 (solver = \"system\")가 아닙니다"; where=String(path), hint="diagram_create로 새 1D 케이스를 만드십시오."))
    end
    return params
end

function diagram_record(project::Project, full, text, model::DiagramModel)
    stored = stored_places(model.params)
    places = complete_places(model, stored)
    simulation = get(model.params, "simulation", Dict{String, Any}())
    return record("path" => NuriOperations.shown_path(project, full), "revision" => NuriOperations.revision_of(text),
                  "name" => get(model.params["case"], "name", ""),
                  "blocks" => [block_record(block, places[block.id], haskey(stored, block.id)) for block in model.blocks],
                  "wires" => wire_records(model), "grounds" => ground_records(model), "simulation" => simulation,
                  "problems" => [problem_record(problem) for problem in diagram_problems(model)])
end

function block_record(block::DiagramBlock, place::Place, is_placed::Bool)
    entry = entry_of_block(block)
    return record("id" => block.id, "name" => block.name, "type" => block.type, "model" => block.model, "kind" => block.kind,
                  "label" => entry === nothing ? block.type : entry["label"], "place" => place_values(place), "placed" => is_placed,
                  "values" => value_record(block, entry), "ports" => port_records(block.shape),
                  "inputs" => signal_records(block.shape.inputs), "outputs" => signal_records(block.shape.outputs),
                  "problem" => block_problem(block))
end

# 케이스에 적힌 값만 담는다. 차례는 블록 목록의 차례이고, 목록에 없는 키는 뒤에 온다.
function value_record(block::DiagramBlock, entry)
    hidden = ["name", "type", "nodes"]
    if get(block.params, "model", nothing) == block.model
        push!(hidden, "model")
    end
    listed = entry === nothing ? String[] : String[value["key"] for value in entry["values"]]
    written = [key for key in listed if haskey(block.params, key)]
    others = sort!(setdiff(collect(keys(block.params)), written, hidden))
    return record((key => block.params[key] for key in [setdiff(written, hidden); others])...)
end

port_records(shape::BlockShape) = [record("name" => port.name, "domain" => port.domain) for port in shape.ports]
signal_records(signals) = [record("name" => signal.name, "unit" => signal.unit) for signal in signals]

terminal_record(terminal::TerminalRef) = record("block" => terminal.block, "side" => String(terminal.side), "index" => terminal.index)

function wire_records(model::DiagramModel)
    wires = JsonRecord[]
    for network in model.networks
        for (node, ends) in node_ends(network)
            if node != GROUND_NODE && length(ends) > 1
                push!(wires, record("kind" => "port", "domain" => node_domain(model, ends), "node" => node, "network" => network.name,
                                    "ends" => terminal_record.(ends)))
            end
        end
    end
    for (from, to) in signal_wires(model)
        push!(wires, record("kind" => "signal", "from" => terminal_record(from), "to" => terminal_record(to)))
    end
    return wires
end

# 모양을 모르는 블록의 포트는 분야가 비어 있다. 같은 절점의 다른 포트에서 알아낸다.
function node_domain(model::DiagramModel, ends)
    for terminal in ends
        domain = terminal_of(model, terminal).domain
        if !isempty(domain)
            return domain
        end
    end
    return ""
end

function ground_records(model::DiagramModel)
    return [terminal_record(terminal) for network in model.networks for (node, ends) in node_ends(network) if node == GROUND_NODE for terminal in ends]
end
