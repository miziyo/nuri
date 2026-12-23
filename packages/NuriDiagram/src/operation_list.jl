# 1D 그림의 조작을 등록한다. 화면과 에이전트가 같은 조작을 부른다.

const DIAGRAM_PATH_FIELD = InputField("path", :string, "1D 케이스 파일 (solver = \"system\")의 경로 (프로젝트 폴더 기준)"; required=true)

function diagram_operations()
    return [
        Operation("block_catalog", "1D 그림에 놓을 수 있는 모든 블록을 묶음마다 본다: 이름, 포트, 신호 입출력, 값의 기본값과 단위. 하나만 자세히 보려면 block_describe를 쓴다.",
            [InputField("search", :string, "이름이나 설명에 든 글")], block_catalog_operation; read_only=true),
        Operation("diagram_read", "1D 케이스를 블록과 선으로 읽는다: 블록마다 자리, 값, 포트, 신호. diagram_edit을 쓰기 전에 부른다.",
            [DIAGRAM_PATH_FIELD], diagram_read; read_only=true),
        Operation("diagram_edit", "1D 케이스의 블록과 선을 고친다. 신호 번호와 절점 이름은 저절로 맞춘다. $(DIAGRAM_EDIT_HINT)",
            [DIAGRAM_PATH_FIELD, InputField("revision", :string, "읽었을 때의 revision. 그 뒤에 파일이 바뀌었으면 conflict 오류가 난다"; required=true),
             InputField("changes", :objects, "차례대로 적용할 바꾸기. 하나라도 틀리면 아무것도 바꾸지 않는다"; required=true),
             InputField("author", :string, "누가 바꾸는지 (예: claude, codex, gui)"; default="")], diagram_edit; read_only=false),
        Operation("diagram_create", "빈 1D 케이스를 새로 만든다.",
            [DIAGRAM_PATH_FIELD, InputField("name", :string, "케이스 이름. 적지 않으면 파일 이름"), InputField("author", :string, "누가 만드는지"; default="")],
            diagram_create; read_only=false),
    ]
end

__init__() = foreach(NuriOperations.register_operation!, diagram_operations())
