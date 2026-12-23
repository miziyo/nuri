# 갈라진 관 STEP 파일의 면을 OpenFOAM이 읽을 STL 4개 (wall, inlet, run, branch, 단위 m)로 쓴다.
# 쓰임: julia --project=. benchmarks/openfoam/write_tee_stl.jl <출력 폴더>
using NuriGeometry
using Printf

const PORT_FACES = Dict(2 => "inlet", 3 => "run", 5 => "branch")

function write_tee_stl(directory)
    mkpath(directory)
    shape = read_step(joinpath(@__DIR__, "..", "..", "examples", "step", "pipe_tee.step"); tolerance_m=2e-6)
    catalog = boundary_faces(shape)
    for name in ("wall", "inlet", "run", "branch")
        open(joinpath(directory, name * ".stl"), "w") do io
            println(io, "solid ", name)
            for (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
                if get(PORT_FACES, face, "wall") != name
                    continue
                end
                println(io, "facet normal 0 0 0\nouter loop")
                for vertex in triangle
                    @printf(io, "vertex %.12g %.12g %.12g\n", catalog.vertices[vertex]...)
                end
                println(io, "endloop\nendfacet")
            end
            println(io, "endsolid ", name)
        end
    end
    return directory
end

write_tee_stl(ARGS[1])
