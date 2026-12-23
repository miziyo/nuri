# 블록의 겉모양: 포트, 신호 입력, 신호 출력. 그림, 선 검사, 그래프 이름이 모두 이것을 쓴다.

"""
    DiagramTerminal(name, domain, unit)

블록에서 선을 잇는 자리 하나. 물리 포트는 `domain`이 분야 이름 (예: `"electrical"`)이고 `unit`은 비어 있다.
신호 입력과 출력은 `domain`이 `"signal"`이고 `unit`은 SI 단위 글이다 (모르면 빈 글).
"""
struct DiagramTerminal
    name::String
    domain::String
    unit::String
end

"""
    BlockShape(ports, inputs, outputs)

블록 하나의 물리 포트, 신호 입력, 신호 출력. 차례는 케이스의 `nodes`와 풀이의 입출력 번호와 같다.
"""
struct BlockShape
    ports::Vector{DiagramTerminal}
    inputs::Vector{DiagramTerminal}
    outputs::Vector{DiagramTerminal}
end
