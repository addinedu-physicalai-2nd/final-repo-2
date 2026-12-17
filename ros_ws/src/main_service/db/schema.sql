-- main_service 기록 DB (5090 로컬 MySQL 8+, DB 이름 factory)
-- main_service 가 켤 때 이 파일을 그대로 실행한다 (CREATE ... IF NOT EXISTS 라 여러 번 실행해도 됨)
-- 처음 한 번 DB·계정 만들기: db/setup_mysql.sh
--
-- 흐름: 음성·UI 명령(voice_intents) → 작업(jobs, 사람 명령 하나) → 모듈 명령(task_commands, 단계마다 하나)
--       → 모듈 이벤트(task_events). 옆에 모듈 상태 변화(module_states), 모바일 칸 변화(mobile_slots)
-- 시간은 모두 5090 로컬 시각 DATETIME(3) (ms)

-- 음성(ai_service) 또는 관제 UI 에서 들어온 명령 한 번
CREATE TABLE IF NOT EXISTS voice_intents (
  id            BIGINT UNSIGNED NOT NULL AUTO_INCREMENT,
  created_at    DATETIME(3)     NOT NULL,
  utterance_id  VARCHAR(64)     NOT NULL DEFAULT '',
  station_id    VARCHAR(32)     NOT NULL DEFAULT '',
  source        VARCHAR(16)     NOT NULL DEFAULT '',       -- rule / llm / ui
  module        VARCHAR(16)     NOT NULL DEFAULT '',
  action        VARCHAR(32)     NOT NULL DEFAULT '',       -- fetch_product / fetch / return / stop ...
  tool          VARCHAR(32)     NOT NULL DEFAULT '',
  slot          TINYINT         NULL,
  area          VARCHAR(32)     NOT NULL DEFAULT '',
  count         SMALLINT        NULL,
  text          VARCHAR(255)    NOT NULL DEFAULT '',
  job_id        VARCHAR(32)     NULL,                      -- 받은 작업 (무시했으면 NULL)
  PRIMARY KEY (id),
  KEY ix_intent_time (created_at),
  KEY ix_intent_job (job_id)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci;

-- 작업: 사람 명령 하나 (D 부품, TB 공구 가져오기, TR 반납, TS 공구 넣기, A 조립, C 이리 와, G 이동, H 받쳐 주기, R 복귀)
CREATE TABLE IF NOT EXISTS jobs (
  job_id        VARCHAR(32)     NOT NULL,                  -- D12, TB3 ... (main 을 다시 켜도 DB 의 마지막 번호에서 이어감)
  kind          VARCHAR(16)     NOT NULL,                  -- product / tool / return / simple
  title         VARCHAR(128)    NOT NULL DEFAULT '',
  status        ENUM('queued','running','succeeded','failed','canceled') NOT NULL,
  tool          VARCHAR(32)     NOT NULL DEFAULT '',
  slot          TINYINT         NULL,
  count         SMALLINT        NULL,
  dest          VARCHAR(32)     NOT NULL DEFAULT '',
  station_id    VARCHAR(32)     NOT NULL DEFAULT '',
  utterance_id  VARCHAR(64)     NOT NULL DEFAULT '',
  text          VARCHAR(255)    NOT NULL DEFAULT '',
  plan          VARCHAR(1024)   NOT NULL DEFAULT '',       -- 시작할 때 세운 단계 "모바일: 오픈암 앞 도킹 → ..."
  steps_done    TINYINT         NOT NULL DEFAULT 0,        -- 끝난 단계 수 (어디서 멈췄나)
  message       VARCHAR(512)    NOT NULL DEFAULT '',       -- 실패·취소 이유
  created_at    DATETIME(3)     NOT NULL,
  started_at    DATETIME(3)     NULL,
  finished_at   DATETIME(3)     NULL,
  duration_s    DECIMAL(8,1)    NULL,                      -- 받은 때부터 끝날 때까지
  PRIMARY KEY (job_id),
  KEY ix_job_time (created_at),
  KEY ix_job_status (status),
  KEY ix_job_kind (kind)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci;

-- 모듈로 보낸 명령 (단계 하나 = 명령 하나, 같은 줄의 동시 명령은 각각). 됐어·취소 같은 큐 밖 명령도
CREATE TABLE IF NOT EXISTS task_commands (
  task_id        VARCHAR(48)    NOT NULL,                  -- c<켠 시각>-<번호>
  job_id         VARCHAR(32)    NULL,
  module         VARCHAR(16)    NOT NULL,                  -- mobile / assembly / openarm
  type           VARCHAR(32)    NOT NULL,                  -- go_area / deliver / pick_tool / take_tool ...
  tool           VARCHAR(32)    NOT NULL DEFAULT '',
  slot           TINYINT        NULL,
  area           VARCHAR(32)    NOT NULL DEFAULT '',
  count          SMALLINT       NULL,
  target_task_id VARCHAR(48)    NOT NULL DEFAULT '',       -- cancel 의 대상
  tries          TINYINT        NOT NULL DEFAULT 1,        -- 다시 보낸 횟수 포함
  sent_at        DATETIME(3)    NOT NULL,
  accepted_at    DATETIME(3)    NULL,
  finished_at    DATETIME(3)    NULL,
  final_state    ENUM('succeeded','failed','canceled','rejected') NULL,
  final_message  VARCHAR(512)   NOT NULL DEFAULT '',
  PRIMARY KEY (task_id),
  KEY ix_cmd_job (job_id),
  KEY ix_cmd_time (sent_at),
  CONSTRAINT fk_cmd_job FOREIGN KEY (job_id) REFERENCES jobs (job_id) ON DELETE CASCADE
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci;

-- 모듈이 보낸 이벤트 (ACCEPTED·RUNNING·끝). 모듈 HMI 가 직접 시킨 작업 이벤트도 들어올 수 있어 task_commands 와 FK 없음
CREATE TABLE IF NOT EXISTS task_events (
  id            BIGINT UNSIGNED NOT NULL AUTO_INCREMENT,
  created_at    DATETIME(3)     NOT NULL,
  task_id       VARCHAR(48)     NOT NULL,
  module        VARCHAR(16)     NOT NULL,
  state         ENUM('accepted','running','succeeded','failed','canceled','rejected') NOT NULL,
  stage         VARCHAR(64)     NOT NULL DEFAULT '',
  message       VARCHAR(512)    NOT NULL DEFAULT '',
  progress      FLOAT           NULL,
  PRIMARY KEY (id),
  KEY ix_ev_task (task_id),
  KEY ix_ev_time (created_at)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci;

-- 모듈 상태가 바뀔 때만 (IDLE → RUNNING → ...). 오류·멈춤 이력 보기용
CREATE TABLE IF NOT EXISTS module_states (
  id            BIGINT UNSIGNED NOT NULL AUTO_INCREMENT,
  created_at    DATETIME(3)     NOT NULL,
  module        VARCHAR(16)     NOT NULL,
  state         ENUM('idle','running','waiting','error','paused','offline') NOT NULL,
  task_id       VARCHAR(48)     NOT NULL DEFAULT '',
  message       VARCHAR(255)    NOT NULL DEFAULT '',
  PRIMARY KEY (id),
  KEY ix_ms_time (created_at),
  KEY ix_ms_module (module, created_at)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci;

-- 모바일 공구 칸이 바뀔 때만 (1 주슬롯 = 핑키 가운데, 2 보조슬롯 = 바깥)
CREATE TABLE IF NOT EXISTS mobile_slots (
  id            BIGINT UNSIGNED NOT NULL AUTO_INCREMENT,
  created_at    DATETIME(3)     NOT NULL,
  main_slot     VARCHAR(32)     NOT NULL DEFAULT '',       -- '' 빈 칸, '?' 뭔가 있음 (공구 모름)
  aux_slot      VARCHAR(32)     NOT NULL DEFAULT '',
  known         TINYINT(1)      NOT NULL DEFAULT 0,        -- 1 = 모바일 카메라가 본 값, 0 = main 장부
  PRIMARY KEY (id),
  KEY ix_slot_time (created_at)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci;

-- 하루 단위 작업 통계 (관제 UI DB 탭, 포트폴리오 표)
CREATE OR REPLACE VIEW v_daily_jobs AS
SELECT DATE(created_at)                                   AS day,
       kind,
       COUNT(*)                                           AS total,
       SUM(status = 'succeeded')                          AS succeeded,
       SUM(status = 'failed')                             AS failed,
       SUM(status = 'canceled')                           AS canceled,
       ROUND(AVG(CASE WHEN status = 'succeeded' THEN duration_s END), 1) AS avg_s
  FROM jobs
 GROUP BY DATE(created_at), kind;

-- 단계(명령)별 걸린 시간과 결과: 어느 모듈·단계가 느리고 자주 실패하나
CREATE OR REPLACE VIEW v_step_stats AS
SELECT module,
       type,
       COUNT(*)                                           AS sent,
       SUM(final_state = 'succeeded')                     AS succeeded,
       SUM(final_state IN ('failed', 'rejected'))         AS failed,
       SUM(tries > 1)                                     AS resent,
       ROUND(AVG(CASE WHEN final_state = 'succeeded'
                      THEN TIMESTAMPDIFF(MICROSECOND, sent_at, finished_at) / 1e6 END), 1) AS avg_s
  FROM task_commands
 WHERE type <> 'cancel' AND type <> 'confirm'
 GROUP BY module, type;
