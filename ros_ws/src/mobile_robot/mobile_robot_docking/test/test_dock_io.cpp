// 가르치기 기록 파일: 파이썬이 쓴 것을 C++ 가, C++ 가 쓴 것을 다시 C++ 가 그대로 읽는지 (12-15 D107).
// (C++ 가 쓴 것을 파이썬·dock_make_config 가 읽는지는 tests/test_dock_core.py 가 이 시험이 만든 파일로 봄)
#include <gtest/gtest.h>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

#include "mobile_robot_docking/dock_io.hpp"

namespace md = mobile_robot_docking;

#ifndef TEST_DIR
#define TEST_DIR "test"
#endif

TEST(DockIo, ReadsPythonTeachFile)
{
  const auto f = md::read_teach(std::string(TEST_DIR) + "/teach_py_sample.json");
  EXPECT_NEAR(f.s_mid, 0.2473, 1e-4);
  EXPECT_NEAR(f.s_start, 0.5474, 1e-4);
  ASSERT_TRUE(f.cam.has_value());
  EXPECT_NEAR(f.cam->pitch_deg, 36.0, 1e-9);
  EXPECT_GT(f.final_rec.z, 0.1);
  EXPECT_GT(f.mid.z, f.final_rec.z);           // 중간점은 더 멀리서 봄
  EXPECT_EQ(f.final_rec.n, 30);
  EXPECT_TRUE(f.lidar_final.empty());                  // 예전(파이썬) 기록엔 라이다가 없음 → 비교 없이
}

TEST(DockIo, WritesAndReadsBack)
{
  md::TeachResult r;
  r.final_rec.x = 0.01;
  r.final_rec.z = 0.15;
  r.final_rec.roll = 2.18;
  r.final_rec.n = 30;
  r.final_rec.z_std = 1e-4;
  r.mid = r.final_rec;
  r.mid.z = 0.35;
  r.start_ceiling.z = 3.8;
  r.s_lost = 0.35;
  r.s_mid = 0.2501;
  r.s_start = 0.5499;
  r.lidar_final = {{0.512345, -0.25}, {1.0, 0.75}};
  r.lidar_scans = 15;
  std::vector<md::PathPoint> path{{0.0, 0.0, 0.0, 0.0, "table", 0.0, -0.1, 0.15, 0.0},
    {0.07, 0.002, 0.0, 0.0, "ceiling", 0.1, 0.3, 3.9, -3.1}};
  const std::string dir = TEST_OUT_DIR;
  std::filesystem::create_directories(dir);
  const std::string p = dir + "/dock_teach_cpp_sample.json";
  md::save_text(p, md::teach_json("2026-12-15 15:00:00", "assembly", {0.13, 0.61, 36.0}, 0.03, r, path));
  md::save_text(dir + "/dock_pose_cpp_final.json", md::pose_json(r.final_rec, "2026-12-15 15:00:00", "/dock/marker/table"));
  const auto f = md::read_teach(p);
  EXPECT_EQ(f.t, "2026-12-15 15:00:00");
  EXPECT_DOUBLE_EQ(f.s_mid, 0.2501);
  EXPECT_DOUBLE_EQ(f.final_rec.roll, 2.18);
  EXPECT_DOUBLE_EQ(f.mid.z, 0.35);
  ASSERT_EQ(f.lidar_final.size(), 2u);                 // 라이다 정답 (D108)
  EXPECT_NEAR(f.lidar_final[0][0], 0.51235, 1e-9);
  EXPECT_NEAR(f.lidar_final[1][1], 0.75, 1e-9);
}

TEST(DockIo, FindTeachOrder)
{
  const std::string dir = std::string(TEST_OUT_DIR) + "/home";
  std::filesystem::create_directories(dir + "/dock_snaps");
  setenv("HOME", dir.c_str(), 1);
  EXPECT_FALSE(md::find_teach("", "nowhere", "").has_value());
  std::ofstream(dir + "/dock_snaps/dock_teach_x.json") << "{}";
  EXPECT_EQ(*md::find_teach("", "x", ""), dir + "/dock_snaps/dock_teach_x.json");
  EXPECT_EQ(*md::find_teach("~/dock_snaps/dock_teach_x.json", "y", ""), dir + "/dock_snaps/dock_teach_x.json");
}

TEST(DockIo, RunRowHasOnlyWhatHappened)
{
  md::RunResult r;
  r.run = 2;
  r.ok = false;
  r.why = "천장 정렬 실패 (error 905)";
  const auto j = md::run_json(r, "t", "assembly", "tt");
  EXPECT_NE(j.find("\"why\": \"천장 정렬 실패 (error 905)\""), std::string::npos);
  EXPECT_EQ(j.find("final"), std::string::npos);
  md::RunResult l;
  l.run = 1;
  l.ok = true;
  l.has_lidar = true;
  l.lidar_ok = true;
  l.lidar_lat_mm = -1.5;
  EXPECT_NE(md::run_json(l, "t", "a", "tt").find("\"lidar\": {\"ok\": true"), std::string::npos);
}

TEST(DockIo, YawCalibRoundTrip)
{
  const std::string path = std::string(TEST_OUT_DIR) + "/odom_calib.json";
  std::remove(path.c_str());
  EXPECT_FALSE(md::read_yaw_scale(path).has_value());
  md::save_text(path, md::yaw_calib_json("t", 1.4625, {{{0.1745, 0.2552}}, {{-0.1745, -0.2550}}}));
  ASSERT_TRUE(md::read_yaw_scale(path).has_value());
  EXPECT_NEAR(*md::read_yaw_scale(path), 1.4625, 1e-9);
  md::save_text(path, "{\"yaw_scale\": 7.0}");          // 말이 안 되는 값은 안 씀
  EXPECT_FALSE(md::read_yaw_scale(path).has_value());
}
