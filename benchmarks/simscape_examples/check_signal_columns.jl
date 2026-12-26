# 236 후속. 같은 자료를 두 경로로 풀어 비교한 열의 수, 이름과 오차를 확인한다.
# 사용: julia --project=. benchmarks/simscape_examples/check_signal_columns.jl <기본 예제 폴더>
# SIMSCAPE_LIBRARY에 라이브러리의 .ssc 폴더를 준다. 모델과 결과는 저장소에 넣지 않는다.
module SignalColumnCheck

using Test
include("SimscapeExamples.jl")
using .SimscapeExamples: run_example, relative, smooth_relative

function solve_columns(folder, together, minimum_count, total)
    example = mktempdir() do destination
        run_example(folder; inline_signals=together, case_path=joinpath(destination, "check.toml"))
    end
    names = Set(error.name for error in example.errors)
    @test example.columns == total
    @test length(names) == length(example.errors)
    @test length(names) >= minimum_count
    @test all(error -> isfinite(error.scale) && error.scale > 0, example.errors)
    @test all(error -> isfinite(relative(error)), example.errors)
    @test maximum(smooth_relative, example.errors) < 1e-4
    label = together ? "신호를 함께 풂" : "기본"
    println(example.model, " ", label, " ", length(names), "/", example.columns,
        " 경고 ", length(example.warnings), " 전체 ", maximum(relative, example.errors),
        " 사건 처리 뒤 ", maximum(smooth_relative, example.errors))
    return names
end

function compare_model(root, name, basic_count, joint_count, total)
    folder = joinpath(root, name)
    @testset "$name" begin
        basic = solve_columns(folder, false, basic_count, total)
        joint = solve_columns(folder, true, joint_count, total)
        @test issubset(basic, joint)
        println("공통 ", length(intersect(basic, joint)), " 기본에만 ", length(setdiff(basic, joint)),
            " 함께 풀 때만 ", length(setdiff(joint, basic)))
        flush(stdout)
    end
end

function main(root)
    if isempty(get(ENV, "SIMSCAPE_LIBRARY", ""))
        throw(ArgumentError("SIMSCAPE_LIBRARY에 Simscape 라이브러리의 .ssc 폴더를 지정하십시오."))
    end
    @testset "회로와 신호를 함께 풀 때의 비교 열" begin
        compare_model(root, "NonlinearInductor", 7, 38, 53)
        compare_model(root, "CircuitBreakerWithProbeBlock", 11, 15, 33)
        compare_model(root, "OpAmpCircuitDifferentiator", 12, 16, 34)
        compare_model(root, "SimpleMotorArmatureWindingFault", 14, 18, 42)
    end
end

main(only(ARGS))

end
