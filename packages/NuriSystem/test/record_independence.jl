# 내부 상태를 쓰지 않는 블록의 출력 기록 인터페이스를 검사한다.

@testset "출력 기록의 기본 저장·복원" begin
    @test save_recording_state!(nothing) === nothing
    @test restore_recording_state!(nothing) === nothing
end
