# 한글 이름과 원소 번호를 직접 정해 경로 구분과 열 우선 배열 순서를 확인한다.
module SignalTableTests

using Test
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

@testset "신호 포트와 이름에 쓰인 화살표 구분" begin
    source = "모형/입력: 토크 -> 전압"
    destination = "모형/출력 rpm -> rad//s"
    for first_name in (source, "모형/단순 입력"), last_name in (destination, "모형/단순 출력")
        line = first_name * ":12 -> " * last_name * ":3"
        @test Examples.signal_connection(line, "모형") == ((first_name, 12), (last_name, 3))
    end
    @test Examples.signal_connection(source * ":2 -> 모형/신호:1 (trigger)", "모형") ==
        ((source, 2), ("모형/신호", 0))
    @test Examples.signal_connection(source * ":3 (enable) -> " * destination * ":7", "모형") ==
        ((source, 0), (destination, 7))
    @test_throws ArgumentError Examples.signal_connection("모형/가:1 -> 모형/나:2 -> 모형/다:3", "모형")
    @test_throws ArgumentError Examples.signal_connection("모형/가 -> 나 -> 모형/다:3", "모형")
    @test_throws ArgumentError Examples.signal_connection("모형/입력 -> 모형/출력:4", "모형")
    @test_throws ArgumentError Examples.signal_end("모형/블록:")
    @test_throws ArgumentError Examples.signal_end(":5")
end

function write_table(folder, dims, content)
    path = joinpath(folder, "data", "grid.csv")
    open(path, "w") do io
        println(io, "# 크기 [$dims], 아래는 (첫 차원) x (나머지)")
        write(io, content)
    end
    return path
end

@testset "작업 공간과 블록의 3차원·4차원 자료" begin
    mktempdir() do folder
        mkdir(joinpath(folder, "data"))
        model = basename(folder)
        input = model * "/왼쪽 -> 앞"
        output = model * "/뒤 -> 오른쪽"
        body = "1,3,5,7,9,11\n2,4,6,8,10,12\n"
        path = write_table(folder, "2 3 2", body)
        declaration = "크기 [2 3 2], 값은 data/grid.csv"
        open(joinpath(folder, model * ".netlist.txt"), "w") do io
            println(io, "## 기본 작업 공간 변수")
            println(io, "grid = $declaration")
            println(io, "scaled = 2*grid")
            println(io, "## 블록")
            println(io, "### $input")
            println(io, "  T: grid = $declaration [degC]")
            println(io, "### $output")
            println(io, "## 신호")
            println(io, "$input:7 -> $output:1")
        end
        netlist = Examples.read_netlist(folder)
        @test netlist.sources == Dict((output, 1) => (input, 7))
        grid = netlist.workspace["grid"]
        @test size(grid) == (2, 3, 2)
        for index in CartesianIndices(grid)
            row, column, page = Tuple(index)
            @test grid[index] == row + 2 * (column - 1) + 6 * (page - 1)
        end
        @test netlist.workspace["scaled"] == 2 .* grid
        block = netlist.blocks[input]
        temperature = Examples.physical_value(netlist, block, block.parameters["T"])
        @test temperature.value == grid .+ 273.15
        @test Examples.evaluate_expression("grid .* grid", netlist.workspace) == grid .^ 2
        for expression in ("grid * grid", "grid'", "[grid 2]")
            @test_throws ArgumentError Examples.evaluate_expression(expression, netlist.workspace)
        end
        write_table(folder, "2 1 3 2", body)
        values = Examples.try_value("크기 [2 1 3 2], 값은 data/grid.csv", netlist.workspace, folder)
        @test size(values) == (2, 1, 3, 2)
        @test values[:, 1, :, :] == grid
        @test_throws ArgumentError Examples.try_value(declaration, netlist.workspace, folder)
        @test_throws ArgumentError Examples.read_multidimensional_table(path, [2, 0, 2])
        @test_throws ArgumentError Examples.read_multidimensional_table(path, [2, 6])
        write_table(folder, "2 3 2", "1,3,5\n2,4,6\n")
        @test_throws DimensionMismatch Examples.try_value(declaration, netlist.workspace, folder)
        write_table(folder, "2 3 2", "1,2,3,4\n5,6,7,8\n9,10,11,12\n")
        @test_throws DimensionMismatch Examples.try_value(declaration, netlist.workspace, folder)
        write(path, "1,2,3,4,5,6\n7,8,9,10,11,12\n")
        @test_throws ArgumentError Examples.try_value(declaration, netlist.workspace, folder)
        write_table(folder, "1 1 1", "4\n")
        @test size(Examples.read_multidimensional_table(path, [1, 1, 1])) == (1, 1, 1)
        write(path, "1,3\n2,4\n")
        @test Examples.try_value("크기 [2 2], 값은 data/grid.csv", netlist.workspace, folder) == [1 3; 2 4]
    end
end

end
