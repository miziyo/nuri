# 세 복사실 기준표를 동시에 만족시킬 수 있는지 검사한다. 장시간 해석과 별개로 실행한다.
using Test
include("radiation_room_limits.jl")
using .RadiationRoomLimits: common_interval, examine

@testset "벽의 복사량 허용 구간" begin
    @test common_interval([1.0, 1.0]).unavoidable == 0
    @test common_interval([-9.0, -11.0]).gap_W == 0
    @test common_interval([-9.0, -11.0]).unavoidable == 0
    @test common_interval([9.0, 11.01]).gap_W == 0.009
    @test common_interval([1.0, 50.0, 70.0]).unavoidable == 2
    @test common_interval([-7.1, -7.12]) == common_interval([7.1, 7.12])
    for inputs in (Float64[], [NaN], [0.0, 1.0], [-1.0, 1.0], [1.111])
        @test_throws ArgumentError common_interval(inputs)
    end
    bounds = examine()
    @test [bound.unavoidable for bound in bounds] == [0, 0, 1, 1]
    @test [bound.gap_W for bound in bounds] == [0, 0, 19.082, 220.192]
end
