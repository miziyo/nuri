# 잘린 칸 격자를 VTK legacy ASCII 파일로 쓴다 (ParaView 등에서 열린다).

const STATE_CODES = Dict(:outside => 0, :inside => 1, :cut => 2)

"""
    write_vtk(path, grid; include_outside=false)

잎 칸을 육면체 (VTK 형식 번호 12)로 쓴다. 칸 자료: `level`, `state` (0 밖, 1 안, 2 경계),
`volume_fraction`, `aggregate_root` (0부터 센 칸 번호, 없으면 −1). 기본으로 밖 칸은 뺀다.
"""
function write_vtk(path::AbstractString, grid::CutCellGrid; include_outside::Bool=false)
    selected = Int[]
    for cell_number in eachindex(grid.cells)
        if include_outside || grid.state[cell_number] != :outside
            push!(selected, cell_number)
        end
    end
    output_number = Dict{Int, Int}()
    for (position, cell_number) in enumerate(selected)
        output_number[cell_number] = position - 1
    end
    # 육면체 꼭짓점 순서: 아래 면 (0,0,0) (1,0,0) (1,1,0) (0,1,0), 위 면 같은 순서
    corner_offsets = ((0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1))
    open(path, "w") do io
        println(io, "# vtk DataFile Version 3.0")
        println(io, "Nuri cut-cell grid")
        println(io, "ASCII")
        println(io, "DATASET UNSTRUCTURED_GRID")
        println(io, "POINTS $(8 * length(selected)) double")
        for cell_number in selected
            key = grid.cells[cell_number]
            h = cell_size(grid.tree, key)
            corner = cell_lower_corner(grid.tree, key)
            for offset in corner_offsets
                println(io, corner[1] + offset[1] * h, " ", corner[2] + offset[2] * h, " ", corner[3] + offset[3] * h)
            end
        end
        println(io, "CELLS $(length(selected)) $(9 * length(selected))")
        for position in 0:(length(selected) - 1)
            first_point = 8 * position
            println(io, "8 ", join(first_point:(first_point + 7), " "))
        end
        println(io, "CELL_TYPES $(length(selected))")
        for _ in selected
            println(io, 12)
        end
        println(io, "CELL_DATA $(length(selected))")
        println(io, "SCALARS level int 1")
        println(io, "LOOKUP_TABLE default")
        for cell_number in selected
            println(io, grid.cells[cell_number].level)
        end
        println(io, "SCALARS state int 1")
        println(io, "LOOKUP_TABLE default")
        for cell_number in selected
            println(io, STATE_CODES[grid.state[cell_number]])
        end
        println(io, "SCALARS volume_fraction double 1")
        println(io, "LOOKUP_TABLE default")
        for cell_number in selected
            println(io, grid.volume_fraction[cell_number])
        end
        println(io, "SCALARS aggregate_root int 1")
        println(io, "LOOKUP_TABLE default")
        for cell_number in selected
            root = grid.aggregate_root[cell_number]
            println(io, root == 0 ? -1 : get(output_number, root, -1))
        end
    end
    return nothing
end
