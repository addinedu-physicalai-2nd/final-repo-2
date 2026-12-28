# final-repo-2
Physical AI 프로젝트 2조 저장소. 팩토메이트

# 🏭 팩토메이트 (FACTO MATE)

**말 한마디에, 공구와 부품이 손으로 — 로봇 3종이 한 팀으로 움직이는 공장 작업 보조 시스템**

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)
![C++17](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![LeRobot](https://img.shields.io/badge/LeRobot-ACT-FFD21E)
![MoveIt · Nav2](https://img.shields.io/badge/MoveIt_·_Nav2-0A7BBB)
![Ollama](https://img.shields.io/badge/Ollama-EXAONE_3.5_7.8B-000000?logo=ollama&logoColor=white)
![faster-whisper](https://img.shields.io/badge/faster--whisper-STT-74AA9C)
![MySQL](https://img.shields.io/badge/MySQL-4479A1?logo=mysql&logoColor=white)

[[발표자료](https://docs.google.com/presentation/d/150M7UZ9ReyNDbqbtL8HByI-mAyBGIbYAsFLA8pyAxxs)]

![부품 배달 시연](./assets/demo_parts_delivery.gif)

> 작업자가 무선 마이크로 "핑키야, 부품 두 개 작업장으로 갖다줘"라고 하면, 모바일 로봇이 조립 셀 앞에 정밀 도킹하고 조립 셀이 완성품을 실어 준 뒤 작업장까지 가져옵니다. (GIF는 빨리 감기, 실제 약 188초)
> 말은 모바일 하나에게 하고, **어느 로봇이 언제 무엇을 할지는 C++ 관제 서버가 계획을 세워 정합니다.**

| 로봇 | ROS 도메인 | 관제 서버 | 공용 메시지 | 음성 해석 | 서버 테스트 |
|:---:|:---:|:---:|:---:|:---:|:---:|
| OpenArm 양팔 · OMX 양팔 조립 셀 · 빅핑키 + OMX | 서버 50 · 로봇 51 ~ 53 | C++17 약 2.7k줄 | `factory_interfaces` 5개 | 규칙 ∥ LLM, 정답 표 66문장 | gtest 48 · pytest 82 (ROS 없이 실행) |

# 📚 목차

- [1. 프로젝트 개요](#1-프로젝트-개요)
- [2. 기술 스택](#2-기술-스택)
- [3. 시스템 설계](#3-시스템-설계)
- [4. 주요 기능](#4-주요-기능)
- [5. 통신 인터페이스](#5-통신-인터페이스)
- [6. 핵심 기술과 설계 선택](#6-핵심-기술과-설계-선택)
- [7. 기술적 문제 및 해결](#7-기술적-문제-및-해결)
- [8. 실물 결과](#8-실물-결과)
- [9. 실행 방법](#9-실행-방법)
- [10. 한계와 다음 단계](#10-한계와-다음-단계)

---

# 1. 프로젝트 개요

> ⏰ 프로젝트 기간: 2026.11.17 ~ 2026.12.22 (Physical AI Engineer 부트캠프 최종 프로젝트, 로봇팔 · 모방학습)

## 문제

작은 공장의 작업자는 공구를 찾으러 자리를 비우고, 부품을 가지러 왕복하고, 같은 조립을 반복합니다. 이 세 가지를 로봇 3종이 나눠 맡습니다.

| 문제 | 팩토메이트의 답 |
|---|---|
| **공구를 찾으러 자리를 비운다** | **OpenArm 양팔**이 타공판에서 공구를 꺼내 트레이로 모바일에 실어 주고, 반납 공구는 다시 고리에 겁니다 |
| **부품을 가지러 왕복한다** | **빅핑키 + OMX** 모바일이 말 한마디에 조립 셀 · OpenArm에 도킹해 싣고 작업자에게 옵니다 |
| **같은 조립을 반복한다** | **OMX 양팔 조립 셀**이 IK와 모방학습(ACT)을 나눠 써서 소켓 + 플러그 조립을 계속 반복하고, 배달 요청은 사이클 사이에 끼워 넣습니다 |

## 설계 원칙: 판단은 서버, 동작은 모듈

- **음성은 모바일 하나에게.** 호출어는 `핑키야` 하나이고, OpenArm · 조립 셀은 서버가 모바일 작업 흐름 안에서 시킵니다.
- **서버**(main_service)가 장부와 위치를 보고 계획을 세우고, 한 줄씩 명령을 보내고, 결과를 기다립니다.
- **모듈**은 서로를 모릅니다. 받은 명령만 수행하고 진행 · 결과를 보고합니다. 조립 셀은 모바일이 도킹했는지 모르고, 서버가 순서를 맞춥니다.
- 모듈 밖으로 나가는 메시지는 공용 패키지 **`factory_interfaces` 하나**입니다. 모듈 안쪽 메시지는 밖으로 나가지 않습니다.

## 메인 시나리오

| 시나리오 | 말 | 흐름 |
|---|---|---|
| **A. 부품 배달** | "핑키야, 부품 두 개 작업장으로 갖다줘" | 조립 셀 앞 도킹 → 조립 셀이 완성품 싣기 → 작업장으로 |
| **B. 공구 가져오기** | "핑키야, 망치 가져와" | OpenArm 공구 꺼내기 ∥ 모바일 도킹 → 트레이에서 받기 → 작업자에게 건네기 |
| **C. 공구 갖다놓기** | "핑키야, 망치 반납해" | OpenArm 앞 도킹 → 보조슬롯으로 옮기기 → OpenArm이 고리에 걸기 |
| A + B 한 번에 | "핑키야, 부품 두 개랑 망치 가져와" | 한 작업으로 조립 셀과 OpenArm을 모두 들러 옴 |
| 모바일 단독 | 받쳐줘 · 됐어 · 이리 와 · 지금 뭐 실려 있어 · 멈춰 | 모바일 혼자 |

## 팀 구성

| 이름 | 담당 |
|---|---|
| **문상민** (팀장) | 시스템 설계 · 관제 서버(main_service, C++) · 음성 서버(ai_service) · 공용 메시지(factory_interfaces) · **OMX 양팔 조립 셀**(IK · ACT) |
| 이준엽 | 모듈 공통 구조 설계 · 모바일(빅핑키 + OMX) · 정밀 도킹 · 음성 · 사람 인식 |
| 홍유수 | OpenArm 양팔 공구 적재 |
| 구본학 | OpenArm 양팔 공구 적재 · 맵 구성 |

---

# 2. 기술 스택

| 구분 | 사용 기술 |
|---|---|
| 로봇 | OpenArm 1.0 양팔 · OMX-F × 2 (조립 셀) · 빅핑키(VicPinky) + OMX-F · 카메라(탑캠 · 손목 캠) |
| ROS | ROS 2 Jazzy · `domain_bridge` (50 ↔ 51 · 52 · 53) · ros2_control · MoveIt · Nav2 · 모듈별 4층 패키지 |
| 관제 서버 | C++17 · rclcpp · cpp-httplib · MySQL |
| 음성 | 무선 마이크 · faster-whisper(받아쓰기) · Ollama EXAONE 3.5 7.8B(명령 해석) · edge-tts(모바일 스피커) |
| 모방학습 | LeRobot ACT · PyTorch (RTX 5090에서 학습, 각 로봇 노트북에서 추론) |
| 비전 | OpenCV(탑캠 칸 판정) · ArUco 마커(정밀 도킹) · YOLO11-pose(손 든 사람 찾기) |
| 웹 UI | HTML · CSS · JavaScript (관제 UI 1개 + 현장 HMI 3개) |
| 협업 | GitHub(모듈별 브랜치 → main) · Confluence · Jira |

---

# 3. 시스템 설계

## 시스템 아키텍처

![시스템 아키텍처](./assets/architecture.png)

| 계층 | 구성 | 연결 |
|---|---|---|
| **Input (원격)** | 작업자 음성(무선 마이크) · 관제 UI(브라우저 · 버튼) | USB 오디오 · HTTP `:8090` |
| **Service (RTX 5090)** | ai_service(Whisper → 규칙 → LLM) · main_service(C++) · MySQL · `domain_bridge` | ROS 2 도메인 50 |
| **Input (현장)** | 모듈마다 현장 HMI (서버를 거치지 않는 로컬 조작) | HTTP (모듈 노트북) |
| **Robots** | OpenArm 51 · 조립 셀 52 · 모바일 53, 로봇마다 노트북 한 대 | ROS 2 도메인 51 ~ 53 |

- 로봇마다 **도메인을 나눴습니다.** 팔 · 카메라 · Nav2 토픽이 한 도메인에 섞이지 않게 하고, `domain_bridge`가 서버와 주고받는 토픽(`factory_interfaces` 명령 · 보고 · 상태)만 골라 넘깁니다.
- 추론(ACT)은 각 로봇 노트북에서 돌고, 5090은 음성 · LLM · 관제 · 학습을 맡습니다.

## 관제 서버 (main_service, C++)

```
 ai_service ──HTTP POST :8090/voice_intent──┐        관제 UI ──HTTP :8090──┐
                                           ▼                              ▼
                                ClientLinkManager (HTTP, 자기 스레드)
                                           │ 의도를 줄에 넣기만
 MainNode (50 ms 타이머: 의도 꺼내기 → submit → tick → 상태 JSON)
        │                                  │                         │
   JobManager                       FleetLinkManager             DBManager
   작업 큐 · 계획 · 장부              TaskCommand 송신               MySQL 기록
   (ROS · HTTP 모름 → gtest)          TaskEvent · ModuleState 수신   (큐 + 쓰기 스레드)
```

| 클래스 | 역할 |
|---|---|
| `JobManager` | 의도 → 작업(job) → **계획(줄 목록)**. 한 줄의 명령을 같이 보내고 모두 성공하면 다음 줄. 다시 보내기 · 시간 제한 · 멈춰 · 모바일 칸 장부 |
| `FleetLinkManager` | 모듈별 `TaskCommand` 발행, `TaskEvent` · `ModuleState` · `/assembly/tray` · `/mobile/slots` 구독 |
| `ClientLinkManager` | `POST /voice_intent` · `GET /api/state` · `/api/db/*` · 관제 UI 정적 파일 |
| `DBManager` | 들은 말 · 작업 · 명령 · 이벤트 · 상태 변화 기록, DB 관리 API(조회 · 정리 · 삭제) |
| `MainNode` | 파라미터를 읽고 네 객체를 콜백으로 잇기만 함 |

ROS를 아는 건 `FleetLinkManager`와 `MainNode`뿐입니다. 판단(`JobManager`)은 통신을 몰라서 **로봇 없이 gtest로 시험**합니다.

## 로봇 모듈: 모두 같은 4층 구조

| 층 | 패키지 | 하는 일 |
|---|---|---|
| ① 입구 | `*_link` | 서버 명령(`TaskCommand`)을 받아 안쪽 액션으로 바꾸고, 진행 · 결과 보고 + 현장 HMI |
| ② 임무 | `*_mission` | 모듈 작업 상태기계 (조립 셀: 판정 → 집기 → 결합 → 놓기 → 다음 준비 · 배달) |
| ③ 기술 | `*_arm` · `*_policy` · `*_perception` | IK 이동 · ACT 정책 실행 · 카메라 판정 |
| ④ 장치 | `*_arm_control` · `*_bringup` | ros2_control 드라이버 · launch · 조정값 |

위층은 아래층을 부르기만 하고 아래층은 위층을 모릅니다. 모듈 안쪽 메시지는 `*_interfaces`에 두고, 서버와 주고받는 것만 `factory_interfaces`를 씁니다.

## 작업 계획: 한 줄에 명령 1 ~ 2개, 다 끝나야 다음 줄

```
부품 배달 (D)   mobile go_area(assembly) → assembly deliver(2) → mobile go_area(workspace)
공구 (TB)       [openarm pick_tool(hammer) ∥ mobile go_area(openarm)]
                → openarm tray_out → mobile take_from_tray(hammer, 1) (+ openarm tray_home · confirm)
                → mobile come_to_person → mobile fetch_tool(hammer, 1)
반납 (TR)       mobile go_area(openarm) → mobile move_to_aux(hammer, 2) → openarm hang_tool(hammer, 2)
```

- 계획은 **작업을 받을 때가 아니라 시작하는 순간** 세웁니다. 앞 작업이 끝난 뒤의 모바일 칸 장부와 위치를 봐야 맞기 때문입니다.
- 다른 공구가 실려 있으면 반납 줄부터, 이미 그 공구가 실려 있으면 OpenArm을 거치지 않고, 이미 OpenArm 앞이면 도킹 줄을 뺍니다.
- 관제 UI는 이 계획을 그대로 상자로 그리고, 지금 줄을 칠합니다.

## 데이터베이스

**판단은 메모리, DB는 기록과 조회용**입니다. MySQL이 없거나 끊겨도 서버는 돌고, 다시 붙으면 쓰기 큐를 이어서 씁니다.

| 테이블 | 내용 |
|---|---|
| `voice_intents` | 들은 말 · 해석 결과 · 규칙/LLM 출처 |
| `jobs` | 작업(D12, TB3 …) · 계획 문자열 · 결과 · 걸린 시간 |
| `task_commands` | 모듈 명령 · 보냄 · 수락 · 끝 시각 · 다시 보낸 횟수 |
| `task_events` | 모듈 보고 (RUNNING stage · 끝 상태 · 실패 이유) |
| `module_states` · `mobile_slots` | 바뀔 때만 기록 |

뷰 `v_daily_jobs`(날짜 · 종류별 성공/실패/평균) · `v_step_stats`(명령 type별 성공률 · 평균 시간)로 통계를 봅니다. 서버를 켜면 마지막 작업 번호에서 이어 갑니다.

---

# 4. 주요 기능

## 부품 배달: 조립 셀 → 모바일 → 작업장

1. "핑키야, 부품 두 개 작업장으로 갖다줘" → `fetch_product(2, workspace)`, 작업 `D12`
2. 모바일이 조립 셀 앞에 **정밀 도킹** (천장 마커로 다가가고 테이블 아래 마커로 넘겨받아 곧게 진입)
3. 조립 셀이 `deliver(2)`를 **사이클 사이에 끼워 넣어** 완성품 칸 5 → 1 순서로 꺼내 빅핑키 트레이에 실음
4. 작업장으로 이동, 작업 성공 · 걸린 시간 MySQL 기록

| 조립 셀 단독 반복 (2배속) | 모바일 적재 (2배속) |
|:---:|:---:|
| <img src="./assets/assembly_cell_2x.gif" width="420"> | <img src="./assets/mobile_load_from_cell_2x.gif" width="420"> |

## 공구 가져오기 · 갖다놓기: OpenArm ↔ 모바일

- **가져오기**: OpenArm 왼팔이 ACT로 타공판 고리에서 공구를 빼는 동안 오른팔은 IK로 트레이를 집고, 그 사이 모바일이 OpenArm 앞에 도킹합니다. 도킹이 끝나면 트레이를 모바일 쪽으로 내밀고, 모바일 OMX가 공구를 집어 들면 트레이를 치운 뒤 주슬롯에 넣고 작업자에게 갑니다.
- **갖다놓기**: 모바일이 OpenArm 앞에 도킹해 공구를 주슬롯에서 보조슬롯(OpenArm 오른팔이 닿는 칸)으로 옮기면, OpenArm이 IK로 집어 ACT로 빈 고리에 겁니다.
- 공구 하나를 가져오고 반납하는 데 약 363초.

## 조립 셀: IK와 모방학습을 나눠 쓴다

소켓(남색)과 플러그(파랑)를 공중에서 자석으로 결합해 완성품 트레이에 꽂는 셀입니다.

| 구간 | 방법 | 이유 |
|---|---|---|
| 집기 (왼팔 소켓 · 오른팔 플러그) | IK | 칸 위치가 정해져 있어 재현성 우선 |
| 공중 결합 | **ACT** (카메라 3 · 시연 50회) | 두 팔이 겹치는 구간 |
| 완성품 꽂기 | **ACT** (카메라 2 · 시연 100회) | 결합할 때 자력에 밀려 쥔 높이가 매번 다름 |
| 마무리 · 배달 | IK | 마지막 mm와 빅핑키 적재 |

- 결합 48 / 50, 꽂기 47 / 48 성공. 한 사이클 **40초 → 24초**.
- 탑캠이 칸마다 소켓 · 플러그 · 완성품이 남았는지 판정해 다음에 집을 칸을 정합니다.

## 화면

| 관제 UI `:8090` (5090) | 조립 셀 현장 HMI `:8080` | 모바일 현장 HMI |
|:---:|:---:|:---:|
| <img src="./assets/ui_control.png" width="420"> | <img src="./assets/ui_assembly_hmi.png" width="420"> | <img src="./assets/ui_mobile_hmi.png" width="420"> |
| 상태 바 · 음성 없이 명령 버튼 · 계획 상자(부품 / 공구 두 구역) · 모듈 · 작업 · 로그, DB 관리 탭 | 탑캠 칸 판정 · 지금 하는 일(IK / ACT 단계별 시간) · 트레이 칸 · 조립 요청 · 자동 반복 · 정지 | 노드 연결 상태 · 동작 순서 · 지도 위 위치 · 상판 칸 |

> 화면은 부품 배달(D12) 실물 시연 녹화에서 잘라 왔습니다.

---

# 5. 통신 인터페이스

## 구간별 프로토콜

| 구간 | 방식 | 주소 · 토픽 | 내용 |
|---|---|---|---|
| 마이크 → ai_service | USB 오디오 | 5090에 연결 | "핑키야" 뒤 명령 녹음, 0.8초 조용하면 끝 |
| ai_service → main | HTTP (POST) | `:8090/voice_intent` | VoiceIntent 하나, 2xx = 성공. main → ai로 오는 것 없음 |
| 관제 UI ↔ main | HTTP (GET · POST) | `:8090/api/state` (0.5초) · `/api/db/*` | 상태 · 계획 표시, 버튼 명령, DB 조회 · 정리 |
| main ↔ MySQL | TCP | `3306` (5090 로컬) | 기록 · 조회 · 켤 때 작업 번호 이어받기 |
| main ↔ 모듈 | ROS 2 토픽 | `domain_bridge` 50 ↔ 51 · 52 · 53 | `factory_interfaces` 타입만 통과 |
| 현장 HMI ↔ 모듈 | HTTP (GET · POST) | 모듈 노트북 `/api/state` · `/api/command` · 카메라 MJPEG | 서버를 거치지 않는 로컬 조작. 조립 셀은 `/events`(SSE)로 즉시 갱신 |
| main → 모바일 스피커 | ROS 2 토픽 | `/robot/say` (50 → 53) | "뭐 실려 있어?" 같은 대답을 모바일 스피커로 |

## factory_interfaces (서버 ↔ 모듈 규약)

| 메시지 | 방향 | 토픽 | 내용 |
|---|---|---|---|
| `TaskCommand` | 서버 → 모듈 | `/<module>/task/command` | `task_id`(명령마다) · `job_id`(사람 명령 하나) · `type` · `tool` · `slot` · `area` · `count` |
| `TaskEvent` | 모듈 → 서버 | `/<module>/task/event` | `ACCEPTED → RUNNING(stage) → SUCCEEDED / FAILED / CANCELED / REJECTED` |
| `ModuleState` | 모듈 → 서버 | `/<module>/state` (1초) | `IDLE · RUNNING · WAITING · ERROR · PAUSED` · 지금 작업 · 대기 수 |
| `AssemblyTrayState` | 조립 → 서버 · 관제 | `/assembly/tray` | 소켓 · 플러그 · 완성품 칸, 지금 단계, 사이클 · 성공 · 실패 |
| `MobileSlotState` | 모바일 → 서버 · 관제 | `/mobile/slots` | 칸마다 실린 공구 · 완성품 개수 |

**명령이 빠지지 않게**: 구독자가 붙은 걸 확인하고 보내고, `ACCEPTED`가 없으면 1초마다 **같은 `task_id`** 로 다시 보냅니다(5번 넘으면 실패). 모듈은 같은 `task_id`를 한 번만 실행하고, `ModuleState`가 5초 끊기면 실패로 봅니다.

## 시퀀스 다이어그램

실선 = 명령(`TaskCommand`), 점선 = 보고(`TaskEvent`). 명령마다 `ACCEPTED → RUNNING → 끝 상태`이고, 모듈끼리는 서로를 모르며 서버가 순서를 맞춥니다.

### 시나리오 A. 부품 배달

```mermaid
sequenceDiagram
    participant W as 작업자 · 마이크
    participant AI as ai_service
    participant M as main_service
    participant MB as Mobile 53
    participant AS as Assembly 52
    W->>AI: "핑키야, 부품 두 개 작업장으로 가져다줘" (17:20:40)
    AI->>M: POST /voice_intent fetch_product(2, workspace)
    Note over M: D12 계획 3줄: 도킹 → 싣기 → 작업장
    M->>MB: go_area(assembly)
    MB-->>M: SUCCEEDED 도킹 완료 (17:21:28)
    M->>AS: deliver(2)
    Note over AS: 사이클 사이에 끼워 넣음
    AS-->>M: RUNNING 칸 5 → 1 꺼내기
    AS-->>M: SUCCEEDED 적재 완료 (17:22:03)
    M->>MB: go_area(workspace)
    MB-->>M: SUCCEEDED 도착 (17:23:48)
    Note over M: D12 성공 188초 · MySQL 기록
```

> 시각은 12-20 실물 로그(서버 시각). 조립 셀 입장에서는 `deliver`를 받는 것이 곧 도킹 완료입니다.

### 시나리오 B. 공구 가져오기

```mermaid
sequenceDiagram
    participant W as 작업자 · 마이크
    participant AI as ai_service
    participant M as main_service
    participant MB as Mobile 53
    participant OA as OpenArm 51
    W->>AI: "핑키야, 망치 가져와"
    AI->>M: POST /voice_intent fetch · hammer
    Note over M: TB 계획 (모바일이 빈 상태 기준)
    par 꺼내기 ∥ 도킹
        M->>MB: go_area(openarm)
    and
        M->>OA: pick_tool(hammer)
    end
    MB-->>M: SUCCEEDED 도킹
    OA-->>M: SUCCEEDED 트레이 들고 대기 (right_receive)
    M->>OA: tray_out(hammer)
    OA-->>M: SUCCEEDED 트레이를 모바일 쪽으로
    M->>MB: take_from_tray(hammer, 1)
    MB-->>M: RUNNING WAIT_CLEAR (집어 들고 대기)
    M->>OA: tray_home
    OA-->>M: RUNNING stage cleared
    M->>MB: confirm (트레이가 빠지자마자)
    MB-->>M: SUCCEEDED 주슬롯에 넣음
    OA-->>M: SUCCEEDED 받침대 · standby
    M->>MB: come_to_person
    MB-->>M: SUCCEEDED 사람 앞 도착
    M->>MB: fetch_tool(hammer, 1)
    MB-->>M: SUCCEEDED 사람에게 들어 줌
```

> 한 줄의 명령이 모두 SUCCEEDED여야 다음 줄로 가고, 하나라도 실패하면 같은 줄 나머지는 `cancel`. 다른 공구가 실려 있으면 시나리오 C의 반납 줄이 먼저, 이미 OpenArm 앞에 도킹해 있으면 `go_area`는 빠집니다.

### 시나리오 C. 공구 갖다놓기

```mermaid
sequenceDiagram
    participant W as 작업자 · 마이크
    participant AI as ai_service
    participant M as main_service
    participant MB as Mobile 53
    participant OA as OpenArm 51
    W->>AI: "핑키야, 망치 반납해"
    AI->>M: POST /voice_intent return · hammer
    Note over M: 장부: 망치 = 주슬롯(1) → 계획 3줄
    M->>MB: go_area(openarm)
    MB-->>M: SUCCEEDED OpenArm 앞 도킹
    M->>MB: move_to_aux(hammer, 2)
    MB-->>M: SUCCEEDED 주슬롯 → 보조슬롯
    M->>OA: hang_tool(hammer, 2)
    OA-->>M: SUCCEEDED 타공판에 걸음
    Note over M: 장부에서 망치 지움 · 모바일은 OpenArm 칸(홈)
```

> 이미 OpenArm 앞이면 도킹, 보조슬롯에 있으면 옮기기가 빠지고, 공구를 말하지 않으면 실린 것마다 옮기기 · 걸기를 반복합니다.

전체 명령 이름과 필드는 [`factory_interfaces/README.md`](./ros_ws/src/factory_interfaces/README.md), 계획 규칙과 HTTP API는 [`main_service/README.md`](./ros_ws/src/main_service/README.md), VoiceIntent는 [`ai_service/README.md`](./ai_service/README.md)에 있습니다.

---

# 6. 핵심 기술과 설계 선택

## 1) 계획은 '줄'로: 두 로봇을 동시에, 실패는 같은 줄에서 멈춘다

- 한 줄에 명령 1 ~ 2개를 **같이** 보내고(`∥`), **모두 SUCCEEDED** 여야 다음 줄로 갑니다. "OpenArm 공구 꺼내기 ∥ 모바일 도킹"처럼 기다리는 시간을 겹칩니다.
- 한 줄 안에서 하나라도 실패 · 거절 · 취소면 같은 줄의 나머지에 `cancel`을 보내고 작업을 끝냅니다. 다음 작업은 그대로 진행합니다.
- 명령 type별 시간 제한(`step_timeout`, 모바일 이동 300초 등), 모듈 침묵 5초, `PAUSED` 동안은 시간을 세지 않습니다.

## 2) 사람 단위와 명령 단위를 나눈다 + 칸 장부

- 사람이 보는 작업(`D12`, `TB3`, `DT1`)과 모듈에 보내는 명령(`task_id`)을 나눴습니다. "부품 두 개랑 망치 가져와"처럼 세 로봇을 거쳐도 사람에게는 작업 하나입니다.
- 서버가 **모바일 주슬롯 · 보조슬롯 장부**를 들고 성공한 명령으로 맞춥니다. 이미 실려 있으면 OpenArm을 건너뛰고, 다른 공구가 있으면 반납부터 합니다. 무슨 공구인지 모르는 칸(`?`)이 있으면 반납할 수 없어 작업을 실패로 끝냅니다.
- 순서도 위치로 정합니다. 부품 + 공구를 함께 시키면 보통 조립 셀부터 가지만, **모바일이 OpenArm 칸에 주차돼 있으면 공구부터** 받습니다. 맵의 경로 길이로 재 보니 OpenArm 칸에서 나가는 길이 조립 셀을 지나서 약 2.7 m 짧고 도킹이 한 번 줄었습니다.

## 3) 두 로봇의 손 넘김: 메시지로 맞춘 핸드셰이크

OpenArm 트레이에서 모바일 OMX가 공구를 집는 순간은 두 팔이 같은 공간에 들어갑니다.

```
pick_tool(트레이 든 채 right_receive에서 대기) ∥ go_area(openarm)
→ 도킹이 끝나면 tray_out (트레이를 모바일 쪽으로)
→ take_from_tray: 모바일이 집어 들고 RUNNING "WAIT_CLEAR"
→ 서버가 같은 줄에 tray_home 추가 → OpenArm이 트레이를 빼다 stage "cleared"
→ 서버가 모바일에 confirm → 모바일이 주슬롯에 넣고 SUCCEEDED
```

두 모듈은 서로를 모르고, **트레이가 비켜났다는 사실(stage)만 서버를 거쳐 전달**됩니다. OpenArm이 도킹보다 먼저 트레이를 내밀지 않도록, 집기와 내밀기를 별도 명령으로 나눴습니다.

## 4) 음성: 규칙이 먼저, LLM은 해석만

- 받아쓴 문장을 **규칙 해석과 LLM(Ollama, JSON 스키마 강제)이 동시에** 처리합니다. 규칙이 아는 말은 규칙대로, 규칙이 모르는 말만 LLM 결과를 쓰고, LLM이 1.5초를 넘거나 형식이 깨지면 버립니다.
- LLM은 정해진 작업 이름 중 하나를 고르기만 합니다. **칸 번호 · 개수 · 공구는 말에서 직접 읽은 값으로 덮어써** 지어내기를 막고, 모르는 말은 `unknown`으로 버립니다.
- 모델은 같은 정답 표 66문장(받아쓰기 오류 · 되묻기 · 잡담 포함)으로 5090에서 비교해 골랐습니다.

| 모델 | 크기 | 실제 동작 정답 | 지연 중앙 | 최대 | 1.5초 넘음 |
|---|---|---|---|---|---|
| **exaone3.5:7.8b (선택)** | 7.8B | 65 / 66 | **0.15 s** | 0.17 s | 0 |
| qwen3:14b (생각 모드 끔) | 14B | 66 / 66 | 0.22 s | 0.25 s | 0 |
| qwen3:8b (생각 모드 끔) | 8B | 64 / 66 | 0.15 s | 1.37 s | 0 |
| exaone3.5:2.4b | 2.4B | 63 / 66 | 0.12 s | 0.14 s | 0 |
| gemma3:12b | 12B | 65 / 66 | 0.36 s | 4.08 s | 2 |

규칙이 먼저 판단하므로 정답은 가장 좋은 qwen3:14b와 한 문장 차이이고, 지연은 약 1.5배 짧고 모델은 절반 크기라 Whisper와 같은 GPU에 함께 올리기 가벼워 **EXAONE 3.5 7.8B**를 골랐습니다. (평가: `python -m ai_service --eval tests/cases.tsv --model <모델>`)

## 5) 조립 셀: 정책 위에 안전 규칙, 배달은 끼워 넣기

- **녹화를 추론과 같게**: 준비 자세까지는 IK로 가고, 리더 팔을 20° 안에 맞춰야 연결되며 1.5초 동안 천천히 따라붙습니다. 꽂기는 IK가 목표 칸 위 15 mm(±6 mm 무작위)까지 데려간 뒤 꽂는 순간만 텔레옵으로 가르쳤습니다.
- **정책 위에 안전 규칙**: 결합 확인 전에는 정책이 놓으려 해도 왼팔을 유지하고, 두 팔 사이가 45 mm 미만이면 일시정지, 단계마다 25초 제한을 둡니다.
- **마지막 mm는 IK로**: 성공 시연 48개에서 결합 순간 두 손끝 차이의 중앙값을 구해 두고, 12 mm 안에 들어오면 IK가 그 자리로 마무리합니다.
- **배달 우선순위**: 결합 전에 배달이 오면 플러그를 도로 내려놓고, 결합 중이면 트레이에 꽂지 않고 바로 빅핑키에 싣고, 완성품이 모자라면 조립을 멈추지 않고 채우다가 마지막 하나가 결합되는 순간부터 싣습니다. 꺼내는 순서는 5 → 1로, 든 팔이 남은 칸 위를 지나지 않게 했습니다.

## 6) 판단은 통신을 모른다: 로봇 없이 먼저 돌린다

- `JobManager`는 ROS · HTTP를 몰라 **gtest 48개**로 흐름 · 실패 · 다시 보내기 · 멈춰 · 장부 · 순서 결정을 시험합니다.
- `fake_modules.py`가 mobile · assembly · openarm을 흉내 내서(`fake:=true`, 지연 · 실패 · 침묵 · 실린 공구 설정) 관제 UI와 계획을 실물 없이 끝까지 돌릴 수 있습니다. 한 모듈만 가짜로 두고 나머지는 실물로 붙이는 것(`fake_only:=mobile`)도 됩니다.
- 6개 브랜치를 시험 병합하고 가짜 `go_area`로 전 구간을 먼저 돌린 뒤 실물 부품 배달에 성공했습니다.

---

# 7. 기술적 문제 및 해결

## 1) 상태는 오는데 명령 토픽만 연결 안 됨

**문제**: 서버에서 모듈 상태(`ModuleState`)는 보이는데, 서버가 보낸 명령은 모듈에 닿지 않았습니다.

**원인**: 모듈마다 인터페이스 패키지를 복사해 따로 확장하면서 `TaskCommand` 정의가 갈라졌습니다. ROS 2 Jazzy는 타입이 다르면 그 토픽만 매칭하지 않습니다.

**해결**: 인터페이스를 **단일 패키지(`factory_interfaces`)로 통합**하고 "필드는 추가만, 지우거나 뜻을 바꾸지 않음, 바꾸면 팀 전체가 pull · 빌드" 규칙을 정했습니다. 그 뒤 실물 배달에 성공했습니다.

## 2) 노드는 살아 있는데 서로 안 보임

**문제**: 같은 와이파이로 맞춰 놓았는데 시연 중 갑자기 서버와 모듈이 서로를 찾지 못했습니다.

**원인**: 노트북 NetworkManager가 저장된 **다른 와이파이에 자동 재접속**해 5090과 네트워크가 달라졌습니다.

**해결**: 팀 와이파이 하나만 자동 접속하도록 프로필을 고정하고 나머지 자동 접속을 껐습니다.

## 3) 탑캠 칸 판정이 갑자기 틀림 (조립 셀)

**문제**: 잘 되던 칸 판정이 어느 날부터 빈 칸을 찬 칸으로 봤습니다.

**원인**: 칸마다 정한 원 안의 색 비율(남색 = 소켓, 하늘색 = 플러그)로 판정하는데, 카메라가 약 **80 px** 밀려 원이 엉뚱한 곳을 보고 있었습니다.

**해결**: 기준 화면과 겹쳐 맞추는 도구(`topcam_align`)를 만들어 **2 ~ 3 px**까지 복구하고 카메라 고정을 보강했습니다.

## 4) 집지 못한 채 결합에 들어감 (조립 셀)

**문제**: IK 집기가 빈손으로 끝났는데 다음 단계(결합)로 넘어갔습니다.

**원인**: 트레이가 밀려 칸 위치가 티칭 때와 달라졌고, 칸마다 쥐는 높이도 달랐습니다(91.0 ~ 73.6 mm).

**해결**: 칸별 티칭 보정(mm 단위로 옮겨 IK 다시 계산)을 넣고 가장 깊은 칸 높이로 통일했습니다.

## 5) 완성품을 트레이에 못 꽂음 (조립 셀)

**문제**: 처음 꽂기 성공률이 약 20% 미만이었습니다.

**원인**: 결합할 때 자력에 밀려 쥔 높이가 매번 달랐고, 트레이가 흔들렸습니다.

**해결**: 트레이를 보강하고 꽂는 순간만 다시 녹화 · 재학습해 **꽂기 47 / 48**. 이후 결합 끝을 IK가 기준 깊이까지 눌러 맞춰 더 안정됐습니다.

## 6) 한 사이클이 너무 느림 (조립 셀)

**문제**: 한 사이클이 40초로 사람 손보다 훨씬 느렸습니다.

**원인**: IK 이동이 느리고 두 팔이 차례로 움직였습니다.

**해결**: 공중 이동 2.2배 · 닿는 구간 1.5배로 속도를 나누고, 올라가기 · 내려가기 경로를 합치고, 두 팔 경로가 안 부딪히면 동시에 집고, 완성품을 놓는 동안 왼팔이 다음 소켓을 미리 집게 했습니다 → **24초**.

## 개선 결과

| 대상 | 개선 | 효과 |
|---|---|---|
| 조립 셀 사이클 | 속도 분리 · 경로 합치기 · 두 팔 동시 집기 · 미리 집기 | 40초 → **24초 (-40%)** |
| 완성품 꽂기 | 트레이 보강 + 꽂는 순간만 재학습 | 약 20% 미만 → **47 / 48** |
| 탑캠 칸 판정 | 기준 화면 겹쳐 맞추기 | 80 px 어긋남 → **2 ~ 3 px** |
| 공용 메시지 | 단일 패키지 + 필드는 추가만 | 명령 토픽 매칭 실패 해결 → 실물 배달 성공 |

모바일 · OpenArm 쪽 문제와 해결(카메라 단계별 켜기, 문 통과 경유점, 칸별 ACT, ACT 실행 파라미터 실험 등)은 [`mobile_robot`](./ros_ws/src/mobile_robot/README.md) · [`openarm_robot`](./ros_ws/src/openarm_robot/README.md)과 발표자료에 있습니다.

---

# 8. 실물 결과

| 항목 | 결과 |
|---|---|
| 부품 배달 한 번 (시나리오 A) | 약 **188초** |
| 공구 가져오고 반납 한 번 (시나리오 B + C) | 약 **363초** |
| 조립 셀 결합 · 꽂기 | 결합 48 / 50 · 꽂기 47 / 48 (둘 다 성공 47 / 50) |
| 조립 셀 한 사이클 | 40 → **24초** |
| 모바일 정밀 도킹 | 위치 오차 −0.4 / +0.4 cm |
| OpenArm 공구 집기 (왼팔 ACT, 30회) | 망치 27 / 30 · 도끼 20 / 30 · 드라이버 24 / 30 |
| OpenArm 망치 걸기 (오른팔 ACT, 30회) | 20 / 30 |
| 음성 해석 (정답 표 66문장) | 65 / 66 |

---

# 9. 실행 방법

## 폴더 구조

```
final-repo-2/
├── ai_service/                 음성 → 의도 (Python, ROS 없음, 5090)
├── ros_ws/                     ROS 2 워크스페이스 (여기서 colcon build)
│   └── src/
│       ├── factory_interfaces/ 서버 ↔ 모듈 공용 메시지
│       ├── main_service/       관제 서버 (C++) · 관제 UI(web/) · MySQL 스키마(db/) · 가짜 모듈(tools/)
│       ├── assembly_robot/     조립 셀 · 도메인 52 (link · mission · arm · policy · perception · voice …)
│       ├── mobile_robot/       모바일 · 도메인 53 (link · mission · docking · navigation · arm · hmi …)
│       └── openarm_robot/      OpenArm · 도메인 51 (link · mission · arm · policy · perception · tools …)
└── assets/                     README 이미지 · GIF
```

## 로봇 없이 관제 서버 · UI 확인 (가짜 모듈)

```bash
sudo apt install -y ros-jazzy-domain-bridge libmysqlclient-dev   # MySQL 서버가 없으면 기록만 꺼지고 그대로 돎
cd ~/projects/final-repo-2/ros_ws
colcon build --packages-up-to main_service && source install/setup.bash
ros2 launch main_service main_service.launch.py fake:=true        # 가짜 mobile · assembly · openarm

# 다른 터미널: 음성 대신 글로
cd ~/projects/final-repo-2/ai_service && source ~/venvs/ai_service/bin/activate
python -m ai_service --text "핑키야, 부품 두 개 작업장으로 갖다줘"
```

화면: `http://<5090 IP>:8090/` (관제 탭 · DB 관리 탭)

## 실제 로봇

```bash
# 5090 (ROS_DOMAIN_ID=50): 관제 서버 + domain_bridge, 음성
ros2 launch main_service main_service.launch.py
python -m ai_service --mic                       # ai_service venv, Ollama 실행 중

# 조립 셀 노트북 (ROS_DOMAIN_ID=52)
colcon build --packages-up-to assembly_robot && source install/setup.bash
ros2 launch assembly_robot_bringup assembly.launch.xml

# OpenArm 노트북 (ROS_DOMAIN_ID=51)
ros2 launch openarm_robot_bringup openarm.launch.xml

# 모바일 노트북 (ROS_DOMAIN_ID=53, 빅핑키 bringup은 빅핑키에서 따로)
ros2 launch mobile_robot_bringup robot.launch.xml
```

5090과 모듈 노트북은 같은 네트워크(서브넷)에 있어야 합니다. 처음 한 번 MySQL 설정(`main_service/db/setup_mysql.sh`), Ollama 모델(`ollama pull exaone3.5:7.8b`), 모듈별 venv · 학습 모델 위치는 각 README에 있습니다.

## 테스트 (로봇 없이)

```bash
cd ros_ws && colcon test --packages-select main_service && colcon test-result --verbose   # gtest 48
cd ai_service && python -m pytest tests                                                   # pytest 82
python -m ai_service --eval tests/cases.tsv                                               # 정답 표 66문장
```

---

# 10. 한계와 다음 단계

| 현재 한계 | 다음 단계 |
|---|---|
| 조립 셀 소켓 · 플러그 칸은 사람이 채움 | 모바일이 부품을 보급해 리필까지 자동으로 |
| 통합 시나리오는 실물로 성공했지만 반복 성공률은 아직 재지 못함 | 시나리오를 여러 번 돌려 성공 횟수 · 실패 단계를 DB 통계(`v_step_stats`)로 집계 |
| OpenArm이 고리에 거는 공구는 망치 하나 | 반납 공구 늘리기 (공구별 걸기 정책 녹화) |
| OpenArm 시연 환경이 너무 통일돼 공구 자리가 바뀌면 경로를 외운 대로 감 | 공구 자리와 잡는 자세를 섞어 다시 녹화 |
| 모바일 칸 장부는 서버가 성공한 명령으로 추정 (`/mobile/slots` 미발행) | 모바일 위 카메라로 칸을 확인해 `MobileSlotState`로 보고 |
| 모바일이 한 대라 작업은 한 번에 하나 | 모바일을 늘리면 작업 배정 · 교통 관제 추가 (핑키토랑 관제 경험 적용) |
