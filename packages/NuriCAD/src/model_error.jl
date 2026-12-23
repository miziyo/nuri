# 모델 파일의 오류를 에이전트와 화면이 읽을 수 있는 꼴로 알린다.

"""
    ModelError(code, message; where="", hint="")

모델을 읽거나 만들 때의 오류.

- `code`: 짧은 영어 이름 (예: `"unknown_key"`).
- `where`: 틀린 자리 (예: `"feature.bolt.diameter"`).
- `hint`: 고치는 방법. 없으면 빈 글자.
"""
struct ModelError <: Exception
    code::String
    message::String
    where::String
    hint::String
end

ModelError(code, message; where="", hint="") = ModelError(code, message, where, hint)

function Base.showerror(io::IO, error::ModelError)
    print(io, "ModelError (", error.code, ")")
    if !isempty(error.where)
        print(io, " at ", error.where)
    end
    print(io, ": ", error.message)
    if !isempty(error.hint)
        print(io, "\nHint: ", error.hint)
    end
end
