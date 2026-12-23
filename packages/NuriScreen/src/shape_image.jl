# 조작 shape_image: 형상을 PNG 그림으로 그린다. 에이전트가 만든 형상을 눈으로 확인할 때 쓴다.

const VIEW_SHEETS = Dict("main" => ["corner", "front", "right", "top"], "opposite" => ["far_corner", "back", "left", "bottom"])
const VIEW_CHOICES = ["main", "opposite", "corner", "far_corner", "front", "back", "right", "left", "top", "bottom"]
const IMAGE_SIZE = (1200, 900)
# 답에 적는 면의 가장 많은 수. STL에는 면이 아주 많을 수 있다.
const MANY_IMAGE_FACES = 200

function shape_image(project::Project, input)
    mesh = shape_mesh(project, Dict{String, Any}(key => input[key] for key in ("path", "stl_scale") if haskey(input, key)))
    if isempty(mesh["shapes"])
        throw(OperationError("not_built", "아직 STEP을 만들지 않은 모델입니다"; where="path", hint="model_build를 먼저 부르십시오."))
    end
    shapes = [shape for shape in mesh["shapes"] if haskey(shape, "arrays")]
    if isempty(shapes)
        throw(OperationError("no_surface", mesh["shapes"][1]["faces_note"]; where="path"))
    end
    faces = labeled_faces(shapes)
    chosen = Set(chosen_labels(faces, get(input, "faces", String[])))
    surface = drawn_surface(project, shapes)
    views = get(VIEW_SHEETS, get(input, "view", "main"), [get(input, "view", "main")])
    pixels, shown_in = draw_sheet(surface, shapes, views, chosen, get(input, "numbers", true))
    file = write_image(project, pixels)
    result = record("path" => mesh["path"], "image_file" => file, "size_px" => collect(IMAGE_SIZE), "views" => views,
                    "size_mm" => [1000 * (maximum(shape["upper_m"][axis] for shape in shapes) - minimum(shape["lower_m"][axis] for shape in shapes)) for axis in 1:3])
    if get(input, "numbers", true)
        numbered = [push!(face, "views" => shown_in[face["label"]]) for face in faces if haskey(shown_in, face["label"])]
        push!(result, "faces" => first(numbered, MANY_IMAGE_FACES), "numbered_count" => length(numbered), "face_count" => length(faces))
        push!(result, "note" => "그림의 번호는 faces의 label이다. 보이지 않거나 좁은 면에는 번호가 없다. 반대쪽은 view = \"opposite\"로 본다.")
    end
    warnings = String[shape["faces_note"] for shape in mesh["shapes"] if haskey(shape, "faces_note")]
    builder = get(mesh, "is_model", false) ? "model_build" : get(mesh, "is_assembly", false) ? "assembly_build" : ""
    if !isempty(builder) && NuriOperations.step_record(project, NuriOperations.existing_file(project, input["path"]))["state"] == "old"
        push!(warnings, "파일을 고친 뒤 STEP을 다시 만들지 않았습니다. 그림은 앞의 형상입니다. $(builder)를 부르십시오.")
    end
    return push!(result, "warnings" => warnings)
end

# 그림에 적을 번호 (label). 형상이 하나면 면 번호와 같고, 여럿이면 이어서 센다.
function labeled_faces(shapes)
    faces = JsonRecord[]
    for shape in shapes, face in shape["faces"]
        entry = record("label" => length(faces) + 1, "number" => face["number"], "name" => get(face, "name", ""))
        push!(faces, length(shapes) == 1 ? entry : push!(entry, "shape" => shape["name"]))
    end
    return faces
end

# 면 이름이나 그림에 적힌 번호 (label)로 강조할 면을 찾는다. 나뉜 면은 이름이 같으므로 모두 고른다.
function chosen_labels(faces, names)
    labels = Int[]
    for name in names
        found = [face["label"] for face in faces if face["name"] == name || string(face["label"]) == name]
        if isempty(found)
            throw(OperationError("not_found", "그 이름이나 번호의 면이 없습니다: $(name)"; where="faces", hint="면 이름은 shape_inspect에 있습니다."))
        end
        append!(labels, found)
    end
    return labels
end

# shape_mesh가 저장한 배열을 읽어 형상 여러 개를 표면 하나로 잇는다.
function drawn_surface(project::Project, shapes)
    parts = map(shapes) do shape
        bytes = read(NuriOperations.project_path(project, shape["data_file"]))
        Dict(entry["name"] => stored_array(bytes, entry) for entry in shape["arrays"])
    end
    vertex_counts = [length(part["vertex_face"]) for part in parts]
    vertices_before = cumsum([0; vertex_counts[1:(end - 1)]])
    faces_before = cumsum([0; [length(shape["faces"]) for shape in shapes[1:(end - 1)]]])
    joined(make) = reduce(hcat, [make(index) for index in eachindex(parts)])
    return DrawnSurface(joined(index -> reshape(Float64.(parts[index]["positions"]), 3, :) .+ Float64.(shapes[index]["origin_m"])),
                        joined(index -> reshape(Float64.(parts[index]["normals"]), 4, :)[1:3, :]),
                        reduce(vcat, [Int.(parts[index]["vertex_face"]) .+ faces_before[index] for index in eachindex(parts)]),
                        joined(index -> reshape(Int.(parts[index]["triangles"]), 3, :) .+ 1 .+ vertices_before[index]),
                        joined(index -> reshape(Int.(parts[index]["edges"]), 2, :) .+ 1 .+ vertices_before[index]))
end

const STORED_TYPES = Dict("float32" => Float32, "int8" => Int8, "uint32" => UInt32)

function stored_array(bytes, entry)
    type = STORED_TYPES[entry["type"]]
    start = entry["offset"]
    return ltoh.(reinterpret(type, bytes[(start + 1):(start + entry["length"] * sizeof(type))]))
end

# 그림 한 장을 그린다. 방향이 넷이면 2 × 2로 나눈다. 번호마다 그 번호가 적힌 방향의 목록도 돌려준다.
function draw_sheet(surface, shapes, views, chosen, has_numbers)
    lower = Tuple(minimum(Float64(shape["lower_m"][axis]) for shape in shapes) for axis in 1:3)
    upper = Tuple(maximum(Float64(shape["upper_m"][axis]) for shape in shapes) for axis in 1:3)
    across = length(views) == 1 ? 1 : 2
    width, height = IMAGE_SIZE .÷ across
    sheet = zeros(UInt8, 3, IMAGE_SIZE...)
    shown_in = Dict{Int, Vector{String}}()
    for (index, view) in enumerate(views)
        camera = ViewCamera(view, lower, upper, width, height)
        pixels, labels = draw_view(surface, camera, chosen)
        if has_numbers
            for label in draw_labels!(pixels, labels)
                push!(get!(() -> String[], shown_in, label), view)
            end
        end
        draw_axes!(pixels, camera)
        draw_text!(pixels, view, 12, 12, INK_COLOR)
        column, row = (index - 1) % across, (index - 1) ÷ across
        sheet[:, (column * width + 1):((column + 1) * width), (row * height + 1):((row + 1) * height)] = pixels
    end
    if across == 2
        fill_box!(sheet, width:(width + 1), 1:IMAGE_SIZE[2], INK_COLOR)
        fill_box!(sheet, 1:IMAGE_SIZE[1], height:(height + 1), INK_COLOR)
    end
    return sheet, shown_in
end

# 내용으로 이름을 지어 .nuri/view/에 둔다.
function write_image(project::Project, pixels)
    bytes = png_bytes(pixels)
    folder = mesh_folder(project)
    drop_old_views(folder, ".png")
    name = "$(NuriOperations.revision_of(bytes)).png"
    NuriOperations.write_whole(joinpath(folder, name), bytes)
    return ".nuri/view/$(name)"
end
