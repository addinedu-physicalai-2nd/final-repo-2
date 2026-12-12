#include "main_service/db_manager.hpp"

#include <utility>

namespace main_service
{

DBManager::DBManager(DBConfig cfg, Log log)
: cfg_(std::move(cfg)), log_(std::move(log))
{
}

bool DBManager::connect()
{
  if (!cfg_.enabled) {
    log_("DB 기록 꺼짐 (db_enabled: false)");
    return false;
  }
  // TODO(MySQL): 여기서 연결 (libmysqlclient 또는 mysql-connector-c++), 실패하면 false 를 돌려주고 기록 없이 계속
  log_("DB 기록: 아직 연결 코드 없음 → 기록 없이 계속 (" + cfg_.host + ":" + std::to_string(cfg_.port) + "/" +
    cfg_.database + ")");
  cfg_.enabled = false;
  return false;
}

// 아래는 enabled 일 때만 INSERT 하게 채울 자리. 지금은 아무것도 안 함
void DBManager::record_intent(const Intent &, const std::string &)
{
  if (!cfg_.enabled) {
    return;
  }
}

void DBManager::record_command(const Cmd &)
{
  if (!cfg_.enabled) {
    return;
  }
}

void DBManager::record_event(const Event &)
{
  if (!cfg_.enabled) {
    return;
  }
}

void DBManager::record_job(const Job &)
{
  if (!cfg_.enabled) {
    return;
  }
}

void DBManager::record_slots(const std::vector<std::string> &, bool)
{
  if (!cfg_.enabled) {
    return;
  }
}

}  // namespace main_service
