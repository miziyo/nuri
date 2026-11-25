# jl_generating_output은 패키지 캐시를 만드는 동안에만 1이다.
# 공통 시뮬레이션 준비 코드의 컴파일 결과를 캐시에 넣어 다음 세션에서 재사용한다.
# 코드를 바꾼 뒤 캐시를 다시 만드는 데 드는 시간은 시제품 측정에서 약 3초 늘었다.
if ccall(:jl_generating_output, Cint, ()) == 1
    let system = BlockSystem()
        # 상수와 게인이 양의 입력을 만들고 적분기 출력이 음의 되먹임을 만든다.
        add_block!(system, "source", Constant(1.0))
        add_block!(system, "gain", Gain(2.0))
        add_block!(system, "state", Integrator(0.0))
        add_block!(system, "sum", Sum([1, -1]))
        connect!(system, ("source", 1), ("gain", 1))
        connect!(system, ("gain", 1), ("sum", 1))
        connect!(system, ("state", 1), ("sum", 2))
        connect!(system, ("sum", 1), ("state", 1))

        # dx/dt = 2 - x를 두 가변 간격 풀이기로 각각 1초까지 적분한다.
        simulate(system, DormandPrince(; relative_tolerance=1e-6, absolute_tolerance=1e-6);
            t_end=1.0, n_steps=2)
        simulate(system, BDF(; relative_tolerance=1e-6, absolute_tolerance=1e-6);
            t_end=1.0, n_steps=2)
    end
end
