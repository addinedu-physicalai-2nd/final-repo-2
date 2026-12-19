// marker_core 시험: /dock/markers 형식 (openarm_dock 이 읽는 순서)·화면 글·index.jsonl (파이썬 marker_watch 와 같은 키)
#include <gtest/gtest.h>

#include "mobile_robot_docking/marker_watch.hpp"

using namespace mobile_robot_docking::marker;

namespace
{
Found sq(int id, double x, double y, double s)
{
  Found f;
  f.id = id;
  f.c = {x, y, x + s, y, x + s, y + s, x, y + s};
  return f;
}
}  // namespace

TEST(MarkerCore, MsgSortedById) {
  auto v = to_msg(12.5, {sq(2, 0, 0, 60), sq(1, 100, 0, 40)});
  ASSERT_EQ(v.size(), 2u + 2 * 9);
  EXPECT_EQ(v[0], 12.5);
  EXPECT_EQ(v[1], 2.0);
  EXPECT_EQ(v[2], 1.0);                     // id 1 먼저
  EXPECT_EQ(v[3], 100.0);
  EXPECT_EQ(v[11], 2.0);
  EXPECT_EQ(to_msg(3.0, {}), (std::vector<double>{3.0, 0.0}));
}

TEST(MarkerCore, SideCenterLine) {
  Found f = sq(2, 10, 20, 50);
  EXPECT_DOUBLE_EQ(f.side(), 50.0);
  EXPECT_DOUBLE_EQ(f.u(), 35.0);
  EXPECT_DOUBLE_EQ(f.v(), 45.0);
  EXPECT_EQ(line({sq(0, 0, 0, 60), sq(1, 0, 0, 40), sq(2, 0, 0, 20)}), "✅ id0 60px  🟡 id1 40px  🔴 id2 20px");
}

TEST(MarkerCore, JsonLine) {
  auto s = json_line(3, 100.0, 1.5, {sq(2, 0, 0, 10)});
  EXPECT_EQ(s, "{\"i\": 3, \"t\": 100.000, \"stamp\": 1.500000, \"markers\": [{\"id\": 2, \"px\": 10.0, \"u\": 5.0, "
    "\"v\": 5.0, \"c\": [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]]}]}");
  EXPECT_EQ(json_line(0, 1, 2, {}), "{\"i\": 0, \"t\": 1.000, \"stamp\": 2.000000, \"markers\": []}");
}
