# rby1-mcp

RB-Y1을 Claude 같은 Agent가 조회할 수 있게 하는 MCP 서버. **1단계: 조회 전용** (2026-12-03).

이 서버는 로봇을 움직이지 않는다. 전원, 서보, 브레이크, 제어 관리자, 파라미터 쓰기, 툴 플랜지 출력도 바꾸지 않는다.
`tests/test_readonly.py`가 소스에 이런 SDK 호출이 없는지 검사하고, 도구를 모두 호출한 뒤 로봇 상태가 그대로인지 확인한다.

## 도구
도구 설계는 Anthropic 공식 가이드를 따랐다: [Writing effective tools for agents](https://www.anthropic.com/engineering/writing-tools-for-agents), [mcp-builder](https://github.com/anthropics/skills/tree/main/skills/mcp-builder).
- 이름은 `rby1_<동작>_<대상>`, 설명에 언제 쓰는지와 반환 내용을 적는다.
- `response_format`은 기본 `concise`(요약)다. `detailed`는 약 3배 길다(1.80 관절 전체: 2,756자 대 8,294자).
- 실패하면 `isError` 결과로 다음에 할 일을 알려 준다.

| 도구 | 내용 |
|---|---|
| `rby1_check_health` | 한 번에 점검: 전원, 서보, 제어 관리자(고장), EMO, 배터리, 가장 뜨거운 관절 3개, 최근 경고 로그, 최신 고장 로그 |
| `rby1_get_robot_info` | 모델(A/M), 모델 버전, RPC·SDK 버전, 펌웨어 버전별 관절 |
| `rby1_get_status` | 전원별 상태, 서보, 제어 관리자·제어 상태(다른 프로그램이 제어 중인지), EMO, 배터리, 준비 안 된 관절, 가까운 링크 쌍 |
| `rby1_get_joint_states(group)` | 위치(deg), 전류(A), 온도(°C), 서보. detailed: 모터 종류, 목표(제어 중일 때만), 속도, 토크, 상태 |
| `rby1_get_wrist_sensors` | 손목 IMU 자이로(rad/s)·가속도(m/s²), FT 힘(N)·토크(N·m). 토크 환산값이 RPC(raw/2000)와 AIDIN 매뉴얼(raw/1000)에서 달라 확인 필요 |
| `rby1_search_logs(min_level, contains, scan, limit)` | 최근 RPC 로그 검색 |
| `rby1_list_fault_logs(limit, offset)` | 고장 로그 파일 목록(최신순, 페이지 나눔) |
| `rby1_get_parameters(name_contains)` | RPC 파라미터 값. 이름에 pass/secret/token/key가 들어가면 `<redacted>` |
| `rby1_read_gripper_motors` | 그리퍼 XM430 레지스터(전류 한계, shutdown 비트 해석 등). UPC에서, 툴 플랜지 12 V가 이미 켜져 있고 포트를 쓰는 프로그램이 없을 때만 읽는다 |

## 구조
```
Claude (로컬 PC)
  │ MCP stdio
  ├─ 시뮬레이터:  python -m rby1_mcp --address 127.0.0.1:50051
  └─ 실물:        ssh -p 2222 nvidia@<UPC> ~/rby1-mcp/.venv/bin/python -m rby1_mcp
                        └─ RPC 192.168.30.1:50051 (UPC에서만 닿음)
```
모델(A/M)은 지정하지 않는다. 접속할 때 로봇이 보고하는 `robot_model_name`으로 정한다.

## 설치
로컬 PC:
```bash
cd ~/workspace/sdk-tools/rby1-mcp && python3 -m venv .venv && .venv/bin/pip install -e . pytest
```
UPC (소스를 복사한 뒤 UPC에서 실행):
```bash
cd ~/rby1-mcp && python3 -m venv .venv && .venv/bin/pip install -e .
```

## Claude Code에 등록
`.mcp.json` (이 폴더에서 Claude Code를 열 때 적용, 사용 전에 승인 창이 뜬다):
```json
{
  "mcpServers": {
    "rby1-sim": {"command": ".venv/bin/python", "args": ["-m", "rby1_mcp", "--address", "127.0.0.1:50051"]},
    "rby1-180": {"command": "ssh", "args": ["-o", "BatchMode=yes", "-p", "2222", "nvidia@192.168.1.80",
                  "~/rby1-mcp/.venv/bin/python -m rby1_mcp --address 192.168.30.1:50051"]}
  }
}
```

## 시뮬레이터
```bash
docker run -d --rm --name rby1mcp-sim -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -p 127.0.0.1:50051:50051 rainbowroboticsofficial/rby1-sim:0.10.6-m_v1.2
```
X 화면이 없으면 시작 직후 종료된다.

## 평가
가이드 방식대로 답이 정해진 실제 질문 10개를 Agent에게 풀게 한다. 질문마다 `claude -p` 세션을 따로 열고, 이 MCP 도구만 쓸 수 있게 한다.
```bash
.venv/bin/python eval/run_eval.py eval/evaluation_1.80.xml eval/mcp.180.json
```
2026-12-03 1.80: 10/10 정답, 도구 호출 평균 1.2회, 도구 오류 0, 평균 9.3초 (`eval/evaluation_1.80.result_*.json`).

## 테스트
```bash
.venv/bin/python -m pytest -q tests                       # 시뮬레이터
RBY1_ADDRESS=192.168.30.1:50051 .venv/bin/python -m pytest -q tests   # UPC에서 실물
```

## 주의
- 주 전원이 꺼져 있으면 툴 플랜지·FT 값이 쓰레기 값으로 나온다(시뮬레이터에서 확인). `robot_status`가 `note`로 알린다.
- 2단계(모션)는 아직 없다. 추가할 때는 서버 내부 한계 검사, 호출마다 승인, 다른 사람이 제어 중이면 거부, 연결이 끊기면 cancel을 넣는다.
