# JSON 읽기와 쓰기.

@testset "JSON" begin
    @testset "쓴 것을 읽으면 같다" begin
        value = Dict{String, Any}("수" => 1.5e-300, "정수" => 9007199254740993, "글" => "따옴표 \" \\ \n\t\u0001 한글 😀", "목록" => Any[1, nothing, true, Any[], Dict{String, Any}()])
        for indent in (0, 2)
            @test isequal(parse_json(json_text(value; indent=indent)), value)
        end
    end
    @testset "순서와 특별한 값" begin
        @test json_text(record("b" => 1, "a" => (0.1, NaN, Inf))) == "{\"b\": 1, \"a\": [0.1, null, null]}"
        @test json_text([1.0 2.0; 3.0 4.0]) == "[[1.0, 2.0], [3.0, 4.0]]"
        @test json_text(:auto) == "\"auto\""
        @test parse_json("\"\\ud83d\\ude00\\u00e9\\/\"") == "😀é/"
        @test parse_json(" [ 1 , -2.5e3 , 1e2 ] ") == [1, -2500.0, 100.0]
        @test parse_json("1") isa Int && parse_json("1.0") isa Float64
    end
    @testset "틀린 JSON: $(repr(text))" for text in ("", "{", "[1,]", "{\"a\" 1}", "{a: 1}", "01", "1 2", "\"\\x\"", "\"\\ud800\"", "\"a", "tru", "[1 2]", "\"\n\"", "-", "[" ^ 300)
        @test_throws OperationError parse_json(text)
    end
end
