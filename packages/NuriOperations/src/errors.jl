# 조작이 실패했을 때 에이전트가 스스로 고칠 수 있게 하는 오류.

"""
    OperationError(code, message; where="", hint="")

조작의 오류. 네 칸을 모두 글로 담는다.

- `code`: 바뀌지 않는 짧은 이름 (`"conflict"`, `"not_found"`, `"unknown_key"` …). 프로그램은 이 값으로 가른다.
- `message`: 무엇이 틀렸는지.
- `where`: 틀린 자리 (케이스 키의 경로, 파일, 입력 칸).
- `hint`: 다음에 할 일.
"""
struct OperationError <: Exception
    code::String
    message::String
    where::String
    hint::String
end

OperationError(code::AbstractString, message::AbstractString; where::AbstractString="", hint::AbstractString="") =
    OperationError(code, message, where, hint)

function Base.showerror(io::IO, exception::OperationError)
    print(io, exception.code, ": ", exception.message)
    if !isempty(exception.where)
        print(io, " (", exception.where, ")")
    end
    if !isempty(exception.hint)
        print(io, "\n", exception.hint)
    end
end
