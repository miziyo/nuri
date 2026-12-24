# 화면이 더하는 조작을 등록한다. 에이전트도 명령줄과 MCP로 같은 조작을 부른다.

const SHAPE_PATH_FIELD = InputField("path", :string, "STEP, STL, 케이스, CAD 모델, 조립품 파일의 경로 (프로젝트 폴더 기준)"; required=true)

function screen_operations()
    return [
        Operation("shape_mesh", "형상을 화면에 그릴 삼각형과 모서리로 바꾼다. 큰 배열은 data_file (이진 파일)에 쓰고, 답에는 면 목록과 배열의 자리만 있다. 형상을 알고 싶으면 shape_inspect를 쓴다.",
            [SHAPE_PATH_FIELD, InputField("stl_scale", :number, "STL의 길이에 곱할 값 (mm로 쓴 파일이면 0.001)"; default=1.0)], shape_mesh; read_only=true),
        Operation("shape_image", "형상을 그림 (PNG)으로 그린다. 면마다 번호가 적히고, 답의 faces가 번호와 면 이름을 잇는다. model_build 뒤에 형상이 뜻대로인지 눈으로 확인할 때 쓴다.",
            [SHAPE_PATH_FIELD, InputField("view", :string, "보는 방향. main은 corner, front, right, top의 네 장이고 opposite는 그 반대쪽 네 장이다"; default="main", choices=VIEW_CHOICES),
             InputField("faces", :strings, "주황색으로 강조할 면의 이름이나 그림에 적힌 번호 (label)"), InputField("numbers", :boolean, "면 번호를 적는다"; default=true),
             InputField("stl_scale", :number, "STL의 길이에 곱할 값 (mm로 쓴 파일이면 0.001)"; default=1.0)], shape_image; read_only=true),
        Operation("file_list", "프로젝트 폴더에서 열 수 있는 형상 파일, 케이스 파일, CAD 모델 파일, 조립품 파일을 찾는다.",
            [InputField("kind", :string, "한 종류만 볼 때"; choices=["shape", "case", "model", "assembly"]), InputField("search", :string, "경로에 든 글"),
             InputField("limit", :integer, "보일 개수"; default=MANY_FILES)], file_list; read_only=true),
        Operation("file_watch", "파일들이 바뀔 때까지 기다린다. 처음에는 token 없이 불러 token을 받는다.",
            [InputField("paths", :strings, "볼 파일 (프로젝트 폴더 기준)"; required=true), InputField("token", :string, "앞에서 받은 token"),
             InputField("wait_s", :number, "기다릴 시간 (s, $(NuriOperations.LONGEST_WAIT_S)까지)"; default=20)], file_watch; read_only=true),
        Operation("ui_read", "화면의 모양을 읽는다: 패널의 배치, 색과 글자, 저장한 모양. ui_edit을 쓰기 전에 부른다.",
            [InputField("default", :boolean, "사용자가 바꾼 것 대신 처음 모양을 본다"; default=false)], ui_read; read_only=true),
        Operation("ui_edit", "화면의 모양을 바꾼다. 열린 화면에 바로 나타난다. undo로 되돌릴 수 있다.",
            [InputField("layout", :object, "바꿀 배치만. 예: {\"panels\": {\"faces\": {\"area\": \"right\", \"hidden\": false}}, \"areas\": {\"left\": {\"size\": 320}}}"),
             InputField("theme", :object, "바꿀 색과 글자만. 예: {\"accent\": \"#0a7\", \"font-size\": \"16px\"}. null은 처음 값"),
             InputField("css", :string, "변수로 안 되는 것을 바꾸는 CSS. 전에 쓴 CSS를 통째로 바꾼다"),
             InputField("save_as", :string, "이 모양을 저장할 이름"), InputField("use", :string, "저장한 모양을 쓴다"),
             InputField("remove_preset", :string, "저장한 모양을 지운다"), InputField("reset", :boolean, "처음 모양으로 바꾼다"; default=false),
             InputField("undo", :boolean, "마지막 바꾸기를 되돌린다"; default=false), InputField("author", :string, "누가 바꾸는지 (예: claude, codex, gui)"; default="")],
            ui_edit; read_only=false),
    ]
end

__init__() = foreach(NuriOperations.register_operation!, screen_operations())
