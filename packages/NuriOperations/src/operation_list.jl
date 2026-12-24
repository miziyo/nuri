# 처음부터 있는 조작. 다른 패키지는 `register_operation!`으로 더한다.

const PATH_FIELD = InputField("path", :string, "케이스 파일의 경로 (프로젝트 폴더 기준)"; required=true)
const REVISION_FIELD = InputField("revision", :string, "읽었을 때의 revision. 그 뒤에 파일이 바뀌었으면 conflict 오류가 난다"; required=true)
const AUTHOR_FIELD = InputField("author", :string, "누가 바꾸는지 (예: claude, codex, gui)"; default="")
const RUN_FIELD = InputField("run_id", :string, "실행 번호"; required=true)

function register_solver_operations!()
    register_operation!(Operation("solver_list", "풀 수 있는 해석의 목록을 본다. 무엇을 쓸지 모르면 여기서 시작한다.", InputField[], solver_list; read_only=true))
    register_operation!(Operation("solver_describe", "솔버의 케이스 키를 모두 본다: 뜻, 단위, 기본값, 고를 수 있는 값, 예제 케이스. 케이스를 쓰기 전에 부른다.",
        [InputField("solver", :string, "솔버 이름"; required=true),
         InputField("variant", :string, "갈래. flow3d는 external, internal, free_surface, compressible, zones 가운데 하나")], solver_describe; read_only=true))
    register_operation!(Operation("block_list", "1D 해석 (solver = \"system\")의 블록과 회로망 부품을 찾는다.",
        [InputField("search", :string, "이름이나 설명에 든 글"), InputField("limit", :integer, "보일 개수"; default=100)], block_list; read_only=true))
    register_operation!(Operation("block_describe", "1D 블록이나 회로망 부품 하나의 키와 식을 본다.",
        [InputField("name", :string, "블록 이름"; required=true)], block_describe; read_only=true))
    register_operation!(Operation("shape_inspect", "STEP, STL, 케이스 파일의 형상을 본다: 크기, 부피, 면 번호, 면 이름, 면의 가운데와 방향. 길이는 m다.",
        [InputField("path", :string, "파일의 경로 (프로젝트 폴더 기준)"; required=true), InputField("max_faces", :integer, "보일 면의 수"; default=100),
         InputField("stl_scale", :number, "STL의 길이에 곱할 값 (mm로 쓴 파일이면 0.001)"; default=1.0)], shape_inspect; read_only=true))
    register_operation!(Operation("material_list", "재질 표를 본다: 영률, 푸아송 비, 밀도, 항복 강도, 열전도율, 비열, 값의 출처. 케이스에 적을 재질을 모르면 여기서 고른다.",
        [InputField("search", :string, "이름이나 설명에 든 글")], material_list; read_only=true))
    register_operation!(Operation("fluid_list", "유체 표를 본다: 밀도, 동점성 계수, 열전도율, 비열과 값의 출처. 유동 케이스에 적을 유체를 모르면 여기서 고른다.",
        [InputField("search", :string, "이름이나 설명에 든 글")], fluid_list; read_only=true))
end

function register_case_operations!()
    register_operation!(Operation("case_create", "케이스 파일 (.toml)을 새로 만들고 검사한다. 단위는 모두 SI다.",
        [PATH_FIELD, InputField("text", :string, "파일에 쓸 TOML 글. 주석을 쓸 수 있어 이쪽을 권한다"),
         InputField("data", :object, "text 대신 객체로 줄 때"), InputField("overwrite", :boolean, "있는 파일을 통째로 바꾼다"; default=false), AUTHOR_FIELD],
        case_create; read_only=false))
    register_operation!(Operation("case_read", "케이스 파일의 글, 내용, revision을 읽는다.", [PATH_FIELD], case_read; read_only=true))
    register_operation!(Operation("case_edit", "케이스 파일의 일부를 고치고 검사한다. 주석과 순서는 그대로 둔다. $(EDIT_HINT). 경로의 번호는 1부터다.",
        [PATH_FIELD, REVISION_FIELD, InputField("edits", :objects, "차례대로 적용할 고치기. 하나라도 틀리면 아무것도 바꾸지 않는다"; required=true), AUTHOR_FIELD],
        one_at_a_time(case_edit); read_only=false))
    register_operation!(Operation("case_undo", "마지막 고치기를 되돌린다. 여러 번 부르면 더 앞으로 간다.", [PATH_FIELD, REVISION_FIELD], one_at_a_time(case_undo); read_only=false))
    register_operation!(Operation("case_redo", "case_undo로 되돌린 고치기를 다시 한다. 그 사이에 새로 고쳤으면 할 수 없다.", [PATH_FIELD, REVISION_FIELD], one_at_a_time(case_redo); read_only=false))
    register_operation!(Operation("case_history", "케이스를 누가 언제 어떻게 고쳤는지 최근 것부터 본다. 고친 줄도 보인다.",
        [PATH_FIELD, InputField("limit", :integer, "보일 개수"; default=20)], one_at_a_time(case_history); read_only=true))
    register_operation!(Operation("case_settings", "자동으로 둘 수 있는 설정을 모두 본다: 툴이 고른 값, 이유, 사용자가 정했는지. 끄려면 case_edit으로 값을 적고, 다시 켜려면 \"auto\"를 적는다.",
        [PATH_FIELD], case_settings; read_only=true))
    register_operation!(Operation("case_check", "풀지 않고 케이스를 검사한다: 모르는 키, 빠진 키, 값의 종류와 범위, 없는 파일, 없는 면.", [PATH_FIELD], case_check; read_only=true))
    register_operation!(Operation("case_watch", "케이스나 그 형상 파일이 바뀔 때까지 기다린다. 처음에는 token 없이 불러 token을 받는다.",
        [PATH_FIELD, InputField("token", :string, "앞에서 받은 token"), InputField("wait_s", :number, "기다릴 시간 (s, $(LONGEST_WAIT_S)까지)"; default=20)],
        case_watch; read_only=true))
end

function register_run_operations!()
    register_operation!(Operation("run_start", "케이스를 검사하고 풀이를 시작한다. 끝나기를 기다리지 않고 실행 번호를 돌려준다.",
        [PATH_FIELD, InputField("revision", :string, "이 내용일 때만 푼다"), InputField("threads", :integer, "쓸 스레드의 수. 적지 않으면 4까지")],
        run_start; read_only=false))
    register_operation!(Operation("run_status", "풀이의 상태와 기록의 끝을 본다. 상태는 $(join(RUN_STATES, ", ")) 가운데 하나다.",
        [RUN_FIELD, InputField("wait_s", :number, "끝나기를 기다릴 시간 (s, $(LONGEST_WAIT_S)까지)"; default=0), InputField("log_lines", :integer, "보일 기록의 줄 수"; default=20)],
        run_status; read_only=true))
    register_operation!(Operation("run_stop", "도는 풀이를 멈춘다.", [RUN_FIELD], run_stop; read_only=false))
    register_operation!(Operation("run_list", "실행 목록을 최근 것부터 본다. path를 주면 그 케이스의 실행만 보고, 지금 내용을 푼 것인지 (is_current)도 알린다.",
        [InputField("path", :string, "케이스 파일의 경로"), InputField("limit", :integer, "보일 개수"; default=20)], run_list; read_only=true))
    register_operation!(Operation("result_read", "끝난 풀이의 결과를 읽는다: 판정 (항복 강도와 견준 여유, 허용 온도까지 남은 온도), 믿을 근거, 값, 단위, 위치, 경고, 툴이 정한 설정과 이유, 결과 파일. 경고가 있으면 사용자에게 꼭 알린다.",
        [RUN_FIELD, InputField("names", :strings, "이 이름의 값만"), InputField("series", :strings, "함께 볼 목록의 이름 (series_names에 있다)"),
         InputField("decisions", :boolean, "툴이 정한 설정과 이유도 보인다"; default=true), InputField("summary", :boolean, "사람이 읽는 요약 글도 보인다"; default=false)],
        result_read; read_only=true))
    register_operation!(Operation("result_field", "표면의 값 (응력과 변위, 온도, 진동 모양)을 화면에 그릴 배열로 준다. 큰 배열은 data_file (이진 파일)에 있다. 숫자를 알고 싶으면 result_read를 쓴다.",
        [RUN_FIELD], result_field; read_only=true))
    register_operation!(Operation("result_probe", "끝난 풀이의 정한 자리에서 값을 읽는다. 구조는 응력과 변위 (방향도), 열전도는 온도, 진동은 모양의 크기, 관 속 흐름은 속도와 압력. 이름이 _inside로 끝나는 값은 부품 안의 그 자리에서, 나머지 고체의 값은 가장 가까운 표면의 점에서 읽는다. 표면까지의 거리도 알린다. 시간에 따라 변하는 열전도면 시각 (times_s)마다의 값 (history)도 준다.",
        [RUN_FIELD, InputField("points", :objects, "읽을 자리. 예: [{\"point_m\": [0.01, 0.0, 0.005]}]. $(LARGEST_PROBE_COUNT)곳까지"; required=true)],
        result_probe; read_only=true))
end

function register_model_operations!()
    model_field = InputField("path", :string, "CAD 모델 파일 (.toml)의 경로 (프로젝트 폴더 기준)"; required=true)
    register_operation!(Operation("feature_describe", "CAD 모델에 쓸 수 있는 작업 (돌출, 회전, 구멍, 둥글기, 모따기, 껍질, 되풀이, 거울)의 키와 만드는 면의 이름, 모델 예제를 본다. 형상을 만들기 전에 부른다.",
        [InputField("type", :string, "작업 하나만 볼 때"; choices=[entry.name for entry in NuriCAD.feature_types()])], feature_describe; read_only=true))
    users_field = InputField("with_users", :boolean, "이 작업에 기대는 뒤 작업도 함께 한다"; default=false)
    register_operation!(Operation("model_create", "CAD 모델 파일을 새로 만들고 검사한다. 길이에는 단위를 쓴다 (\"80 mm\"). STEP은 model_build가 만든다.",
        [model_field, InputField("text", :string, "파일에 쓸 TOML 글"; required=true),
         InputField("overwrite", :boolean, "있는 파일을 통째로 바꾼다"; default=false), AUTHOR_FIELD], model_create; read_only=false))
    register_operation!(Operation("model_read", "CAD 모델 파일의 글, 계산한 치수 (mm), 작업의 순서, revision, 옆에 있는 STEP의 상태를 읽는다.",
        [model_field, InputField("data", :boolean, "파일의 내용을 객체로도 보인다"; default=false)], model_read; read_only=true))
    register_operation!(Operation("parameter_set", "CAD 모델의 치수 하나를 바꾼다. 없는 이름이면 새로 만든다. 형상은 model_build를 불러야 바뀐다.",
        [model_field, InputField("name", :string, "치수의 이름"; required=true), InputField("value", :string, "값이나 식 (예: 90 mm, length / 2)"; required=true),
         InputField("revision", :string, "이 내용일 때만 바꾼다"), AUTHOR_FIELD], one_at_a_time(parameter_set); read_only=false))
    register_operation!(Operation("feature_set", "CAD 모델에 작업을 더한다. 같은 id가 있으면 그 작업을 통째로 바꾸고, 없으면 끝에 더한다. model_rewind로 돌아가 있으면 그 자리 뒤에 끼운다.",
        [model_field, REVISION_FIELD, InputField("feature", :object, "작업 하나 (feature_describe의 키)"; required=true), AUTHOR_FIELD], one_at_a_time(feature_set); read_only=false))
    register_operation!(Operation("feature_remove", "CAD 모델에서 작업 하나를 지운다. 이 작업에 기대는 작업은 model_read의 used_by에 있다.",
        [model_field, REVISION_FIELD, InputField("id", :string, "지울 작업의 id"; required=true), users_field, AUTHOR_FIELD], one_at_a_time(feature_remove); read_only=false))
    register_operation!(Operation("feature_switch", "CAD 모델의 작업을 끄거나 켠다. 끈 작업은 파일에 남고 형상에서는 빠진다.",
        [model_field, REVISION_FIELD, InputField("id", :string, "작업의 id"; required=true), InputField("off", :boolean, "true면 끄고 false면 켠다"; required=true),
         users_field, AUTHOR_FIELD], one_at_a_time(feature_switch); read_only=false))
    register_operation!(Operation("feature_move", "CAD 모델에서 작업의 차례를 바꾼다. 기대는 작업보다 앞으로 옮기면 검사가 알려 준다.",
        [model_field, REVISION_FIELD, InputField("id", :string, "옮길 작업의 id"; required=true),
         InputField("after", :string, "이 작업의 바로 뒤로 옮긴다. 빈 글이면 맨 앞이다"; required=true), AUTHOR_FIELD], one_at_a_time(feature_move); read_only=false))
    register_operation!(Operation("model_rewind", "CAD 모델을 고른 작업까지만 만들게 한다. 뒤의 작업은 파일에 남는다. 이때 더한 작업은 그 자리에 들어간다.",
        [model_field, REVISION_FIELD, InputField("id", :string, "마지막으로 만들 작업의 id. 빈 글이면 다시 끝까지 만든다"; required=true), AUTHOR_FIELD],
        one_at_a_time(model_rewind); read_only=false))
    register_operation!(Operation("sketch_solve", "스케치의 조건을 풀어 점의 자리, 남은 자유도, 넘치는 조건, 닫힌 윤곽인지를 알려 준다. 파일은 바꾸지 않는다. feature_set으로 넣기 전에 확인할 때 쓴다.",
        [model_field, InputField("sketch", :object, "작업의 sketch 표 (feature_describe의 sketch_example)"; required=true),
         InputField("held", :string, "되도록 움직이지 않을 점의 이름")], sketch_solve; read_only=true))
    register_operation!(Operation("model_build", "CAD 모델로 STEP을 만든다. 부피, 크기, 면 이름을 돌려준다. 부피와 크기가 뜻한 값인지 꼭 확인한다. 실패하면 앞의 STEP을 그대로 둔다.",
        [model_field, InputField("output", :string, "STEP 파일의 경로. 적지 않으면 모델 파일 옆의 같은 이름")], model_build; read_only=false))
end

function register_assembly_operations!()
    path_field = InputField("path", :string, "조립품 파일 (.toml)의 경로 (프로젝트 폴더 기준)"; required=true)
    register_operation!(Operation("assembly_describe", "조립품 파일에 쓸 수 있는 키, 부품을 맞추는 방법 (맞대기, 나란히, 축 맞추기, 각도), 예제를 본다. 조립품을 만들기 전에 부른다.",
        InputField[], assembly_describe; read_only=true))
    register_operation!(Operation("assembly_create", "조립품 파일을 새로 만들고 검사한다. 부품은 CAD 모델 (.toml)이나 STEP이다.",
        [path_field, InputField("text", :string, "파일에 쓸 TOML 글"; required=true),
         InputField("overwrite", :boolean, "있는 파일을 통째로 바꾼다"; default=false), AUTHOR_FIELD], assembly_create; read_only=false))
    register_operation!(Operation("assembly_read", "조립품 파일의 글, 부품과 맞춤, 부품마다의 자리와 아직 움직일 수 있는 방향의 수, revision, 옆에 있는 STEP의 상태를 읽는다.",
        [path_field, InputField("data", :boolean, "파일의 내용을 객체로도 보인다"; default=false)], assembly_read; read_only=true))
    register_operation!(Operation("part_set", "조립품에 부품을 더한다. 같은 id가 있으면 그 부품을 통째로 바꾼다. 첫 부품은 저절로 고정된다.",
        [path_field, REVISION_FIELD, InputField("part", :object, "부품 하나: {id, file, fixed, at, turn}"; required=true), AUTHOR_FIELD],
        one_at_a_time(part_set); read_only=false))
    register_operation!(Operation("mate_set", "조립품에 맞춤을 더한다. 같은 id가 있으면 통째로 바꾼다. 다른 맞춤과 어긋나면 파일을 바꾸지 않고, 어느 맞춤과 어긋나는지 알려 준다.",
        [path_field, REVISION_FIELD, InputField("mate", :object, "맞춤 하나 (assembly_describe의 키)"; required=true), AUTHOR_FIELD],
        one_at_a_time(mate_set); read_only=false))
    register_operation!(Operation("assembly_remove", "조립품에서 부품이나 맞춤 하나를 지운다. 부품을 지우면 그 부품의 맞춤도 함께 지운다.",
        [path_field, REVISION_FIELD, InputField("id", :string, "지울 부품이나 맞춤의 id"; required=true), AUTHOR_FIELD],
        one_at_a_time(assembly_remove); read_only=false))
    register_operation!(Operation("assembly_build", "맞춤을 풀어 부품마다 입체가 하나씩 있는 STEP을 만들고, 서로 파고든 부품과 겹친 부피를 알려 준다. 접촉 해석 (solid3d_contact)이 이 STEP을 읽는다. 모델 파일을 고친 부품은 먼저 다시 만든다.",
        [path_field, InputField("output", :string, "STEP 파일의 경로. 적지 않으면 조립품 파일 옆의 같은 이름"),
         InputField("find_overlaps", :boolean, "겹친 부품을 찾는다. 부품이 많으면 오래 걸린다"; default=true)], assembly_build; read_only=false))
    register_operation!(Operation("contact_find", "조립품에서 맞닿은 (touching), 겹친 (overlapping, 억지 끼움), 가까운 (near) 부품의 쌍과 그 면, 틈, 넓이를 찾는다. 접촉 해석의 [[contact]]를 적기 전에 부른다. automatic은 [[contact]]에 적지 않으면 툴이 하는 일이다 (bonded: 붙임, none: 잇지 않음). 겹친 쌍을 붙이면 조이는 압력이 생기지 않는다.",
        [InputField("path", :string, "입체가 여럿인 STEP이나 접촉 해석의 케이스 파일"; required=true)], contact_find; read_only=true))
end

function __init__()
    empty!(OPERATIONS)
    empty!(CASE_SCHEMAS)
    register_solid_schemas!()
    register_heat_schemas!()
    register_thin_schemas!()
    register_flow_schemas!()
    register_solver_operations!()
    register_model_operations!()
    register_assembly_operations!()
    register_case_operations!()
    register_run_operations!()
end
