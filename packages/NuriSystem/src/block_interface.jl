# 신호 블록의 상태와 입출력 인터페이스를 정의한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
상태와 입출력을 갖는 신호 블록의 공통 타입이다.

수식: `dx/dt = f(x,u,t), y = g(x,u,t).`

인자와 단위: t는 [s], x, u, y는 블록별 SI 단위를 쓴다.
반환값: 구체적인 블록의 상위 타입이며 직접 생성하지 않는다.
오류: 추상 타입에는 생성자가 없다.
"""
abstract type Block end

"""
블록의 스칼라 입력 포트 수를 반환한다.

수식: `u ∈ ℝⁿ에서 n = n_inputs(block).`

인자와 단위: block은 Block 객체이며 포트 수는 무차원 정수다.
반환값: 입력 포트 수를 반환한다.
오류: 사용자 정의 블록에 구현이 없으면 MethodError가 발생한다.
"""
function n_inputs end

"""
블록의 스칼라 출력 포트 수를 반환한다.

수식: `y = g(x,u,t) ∈ ℝⁿ에서 n = n_outputs(block).`

인자와 단위: block은 Block 객체이며 포트 수는 무차원 정수다.
반환값: 출력 포트 수를 반환한다.
오류: 사용자 정의 블록에 구현이 없으면 MethodError가 발생한다.
"""
function n_outputs end

"""
블록의 상태 수를 반환한다.

수식: `dx/dt = f(x,u,t) ∈ ℝⁿ에서 n = n_states(block).`

인자와 단위: Block 객체를 받으며 상태 수는 무차원 정수다.
반환값: 기본값은 0이며 적분기는 1을 반환한다.
오류: 기본 메서드에는 별도의 오류 조건이 없다.
"""
function n_states(::Block)
    return 0
end

"""
블록의 초기 상태 벡터를 반환한다.

수식: `x(0) = initial_state(block).`

인자와 단위: Block 객체를 받으며 상태는 블록별 SI 단위를 사용한다.
반환값: 기본값은 빈 Float64 벡터, 적분기는 [x0]를 반환한다.
오류: 기본 메서드에는 별도의 오류 조건이 없다.
"""
function initial_state(::Block)
    return Float64[]
end

"""
현재 입력이 현재 출력에 직접 영향을 주는지 반환한다.

수식: `y = g(x,u,t)가 u에 직접 의존하는지를 나타낸다.`

인자와 단위: block은 Block 객체이며 반환값에는 물리 단위가 없다.
반환값: 직접 의존하면 true, 상태나 시간만으로 출력이 정해지면 false다.
오류: 사용자 정의 블록에 구현이 없으면 MethodError가 발생한다.
"""
function has_direct_feedthrough end

"""
블록의 상태 시간 미분을 주어진 벡터에 쓴다.

수식: `dx/dt = f(x,u,t); 적분기는 dx[1] = u[1].`

인자와 단위: dx는 미분 저장소, x는 상태, u는 입력이며 t는 [s]다.
반환값: nothing을 반환한다. 기본 무상태 블록은 저장소를 바꾸지 않는다.
오류: 포트나 상태 크기가 맞지 않으면 배열 접근 오류가 발생할 수 있다.
"""
function derivatives!(dx, ::Block, x, u, t)
    return nothing
end

"""
블록의 현재 출력을 주어진 벡터에 쓴다.

수식: `y = g(x,u,t).`

인자와 단위: y는 출력 저장소, x는 상태, u는 입력이며 t는 [s]다.
반환값: nothing을 반환하며 y를 블록별 SI 단위로 갱신한다.
오류: 미구현 사용자 블록은 MethodError, 잘못된 배열 크기는 배열 접근 오류를 발생시킨다.
"""
function outputs! end
