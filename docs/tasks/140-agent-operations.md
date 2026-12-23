# 140. 에이전트용 조작 목록과 CLI

## 목표

Codex, Claude, agy 같은 에이전트가 저장소의 코드를 읽지 않고 Nuri를 조작하게 한다. 이 작업은 그 1단계다: 조작 목록 하나와 CLI. 2단계 (MCP)는 같은 목록을 부른다.

지금은 두 가지가 막는다. 결과가 글로만 나온다. 케이스 파일의 틀린 키를 대부분의 솔버가 조용히 무시한다.

## 구현할 것

새 패키지 `NuriOperations`.

- 조작 등록표: 이름, 설명, 입력 칸, 읽기만 하는지, 처리 함수. CLI와 MCP가 이 표만 본다. 다른 패키지는 `register_operation!`으로 조작을 더한다.
- 솔버와 블록: `solver_list`, `solver_describe`, `block_list`, `block_describe`.
- 형상: `shape_inspect` (크기, 부피, 면 번호와 면 이름).
- 케이스: `case_create`, `case_read`, `case_edit`, `case_undo`, `case_check`, `case_watch`. 케이스 파일 (.toml)이 원본이다. 고칠 때 주석과 순서를 지킨다. 읽은 뒤에 다른 쪽이 고친 파일은 덮어쓰지 않는다 (`conflict`).
- 풀이: `run_start`, `run_status`, `run_stop`, `run_list`, `result_read`. 풀이는 따로 켠 프로세스에서 돈다. 결과는 `runs/<번호>/result.json`에 값, 단위, 위치, 자동 설정의 이유, 경고로 남는다.
- 케이스 키 표: `solid3d_static`, `solid3d_modal`, `solid3d_harmonic`, `solid3d_contact`, `heat3d_steady`, `heat3d_transient`, `flow3d` (외부, 내부, 자유 수면).
- CLI: `nuri.jl case check <파일>`처럼 조작 이름을 띄어 쓴다. 기존 명령은 그대로 둔다.

허용 의존성: 표준 라이브러리만.

## 합격 기준

- 조작으로 돌린 풀이의 값이 `nuri.jl run`이 찍는 값과 같다 (구조, 열, 유동 예제 하나씩).
- 저장소의 구조, 열, 유동 예제가 모두 `case_check`를 통과한다.
- 예제의 키 이름을 하나씩 틀리게 바꾸면 `case_check`가 모두 잡고 맞는 이름을 알려 준다.
- 없는 면 번호, 없는 면 이름, 없는 파일을 잡는다.
- 솔버 코드가 읽는 키가 키 표에 모두 있다 (코드에 새 키가 생기면 시험이 알려 준다).
- 고쳐도 주석이 남는다. 옛 `revision`으로 고치면 파일이 바뀌지 않는다.
- 프로젝트 폴더 밖의 파일은 읽거나 쓰지 않는다.

## 범위 밖

- MCP 서버 (2단계), 솔버 바꾸기와 비교 (3단계), 그림 (`result_image`), 나머지 솔버의 키 표.
