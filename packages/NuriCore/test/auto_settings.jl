# 자동 설정 층: "auto" 값, 사용자 값, 기록 형식을 검증한다.

using Test
using NuriCore

@testset "자동 설정 층" begin
    log = DecisionLog()
    params = Dict{String, Any}("a" => "auto", "b" => 3)
    value_a = decide_setting!(log, params, "a"; name="grid.a") do
        (5, "이유 A")
    end
    value_b = decide_setting!(log, params, "b") do
        error("사용자 값이면 자동 규칙을 부르지 않는다")
    end
    value_c = decide_setting!(log, params, "c") do
        (7, "없는 키는 기본값 auto")
    end
    @test value_a == 5
    @test value_b == 3
    @test value_c == 7
    @test [decision.mode for decision in log] == [:auto, :user, :auto]
    @test log.decisions[1].name == "grid.a"
    push!(log, SettingDecision("feature.1", "remove", :suggest, "후보"; estimate=0.004))
    report = decision_report(log)
    @test occursin("[auto] grid.a = 5 — 이유 A", report)
    @test occursin("[user] b = 3", report)
    @test occursin("(추정 영향 0.4%)", report)
    @test is_auto_value("auto")
    @test !is_auto_value(1)
    @test_throws ArgumentError SettingDecision("x", 1, :maybe, "잘못된 방식")
end
