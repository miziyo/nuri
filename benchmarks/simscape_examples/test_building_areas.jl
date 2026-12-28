# 236. 처음에 계산하는 방의 넓이와 작업 공간·마스크의 우선순위를 검사한다.
module RoomAreaTests

using Test
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function room(root, model; height="3", extra="", workspace="")
    folder = joinpath(root, model)
    mkpath(folder)
    open(joinpath(folder, model * ".netlist.txt"), "w") do io
        println(io, "## 블록")
        println(io, "### room")
        println(io, "  zone_length: span/2")
        println(io, "  zone_width: 4")
        println(io, "  zone_height: $height")
        print(io, extra)
        println(io, "### room/outer")
        println(io, "  area: wall_area [m^2]")
        println(io, "## 기본 작업 공간 변수")
        println(io, "span = 16")
        print(io, workspace)
    end
    return Examples.read_netlist(folder)
end

@testset "환기 예제의 방마다 계산하는 면적" begin
    mktempdir() do folder
        model = "BuildingVentilation"
        input = room(folder, model)
        names = Examples.block_names(input, "room/outer")
        @test names["floor_area"] == 32
        @test names["roof_area"] == 32
        @test names["wall_area"] == 36
        @test !haskey(input.workspace, "wall_area")
        block = input.blocks["room/outer"]
        @test Examples.physical_value(input, block, block.parameters["area"]).value == 36

        explicit = room(folder, model; extra="  floor_area: 21\n", workspace="roof_area = 42\n")
        fields = Examples.block_names(explicit, "room/outer")
        @test fields["floor_area"] == 21
        @test fields["roof_area"] == 42
        @test fields["wall_area"] == 36
        other = room(folder, "Other")
        @test !haskey(Examples.block_names(other, "room/outer"), "wall_area")
        for height in ("-3", "no_height", "[1 2]")
            invalid = room(folder, model; height, workspace="zone_height = 8\n")
            @test !haskey(Examples.block_names(invalid, "room/outer"), "wall_area")
        end
        missing = room(folder, model)
        delete!(missing.blocks["room"].parameters, "zone_width")
        @test !haskey(Examples.block_names(missing, "room/outer"), "floor_area")
    end
end

end
