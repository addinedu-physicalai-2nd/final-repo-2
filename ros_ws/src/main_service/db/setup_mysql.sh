#!/usr/bin/env bash
# 5090 에서 처음 한 번: MySQL 설치 확인 → DB(factory)·계정 만들기 → 표 만들기 (schema.sql)
#   bash ros_ws/src/main_service/db/setup_mysql.sh            # 계정 이름 기본 factory
#   DB_USER=factory DB_NAME=factory bash .../setup_mysql.sh
# 그다음 main_service 켜기 전에: export MAIN_DB_PASSWORD=<여기서 정한 비밀번호>
#   (계속 쓰려면 ~/.bashrc 에 한 줄 추가. 레포에는 넣지 말 것)
set -euo pipefail
DB_NAME=${DB_NAME:-factory}
DB_USER=${DB_USER:-factory}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if ! command -v mysql >/dev/null; then
  echo "MySQL 이 없음 → sudo apt install -y mysql-server libmysqlclient-dev"
  exit 1
fi
if ! dpkg -s libmysqlclient-dev >/dev/null 2>&1; then
  echo "주의: libmysqlclient-dev 가 없으면 main_service 가 DB 없이 빌드됨 → sudo apt install -y libmysqlclient-dev 후 다시 빌드"
fi

read -r -s -p "새 계정 '${DB_USER}' 비밀번호: " PW; echo
[ -n "$PW" ] || { echo "비밀번호가 비었음"; exit 1; }

# Ubuntu 기본 MySQL 은 root 가 sudo(auth_socket) 로 들어감
sudo mysql <<SQL
CREATE DATABASE IF NOT EXISTS \`${DB_NAME}\` DEFAULT CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci;
CREATE USER IF NOT EXISTS '${DB_USER}'@'localhost' IDENTIFIED BY '${PW}';
ALTER USER '${DB_USER}'@'localhost' IDENTIFIED BY '${PW}';
GRANT ALL PRIVILEGES ON \`${DB_NAME}\`.* TO '${DB_USER}'@'localhost';
FLUSH PRIVILEGES;
SQL
MYSQL_PWD="$PW" mysql -u"$DB_USER" -h127.0.0.1 "$DB_NAME" < "$HERE/schema.sql"
echo "완료: ${DB_USER}@localhost/${DB_NAME} 표 $(MYSQL_PWD="$PW" mysql -N -u"$DB_USER" -h127.0.0.1 "$DB_NAME" -e 'SHOW TABLES' | wc -l)개"
echo "config/main_service.yaml: db_enabled: true, db_user: ${DB_USER}  /  export MAIN_DB_PASSWORD=..."
