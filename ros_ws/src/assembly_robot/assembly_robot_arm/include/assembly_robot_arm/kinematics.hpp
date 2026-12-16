// OMX-F 기구학 (omx_left_pickplace.py 이식). 왼팔·오른팔 같은 모델, 오른팔은 raw↔model 변환(OFF)만 다름.
#pragma once

#include <Eigen/Dense>

#include <array>
#include <string>
#include <utility>
#include <vector>

namespace arm_core
{

using Vec3 = Eigen::Vector3d;
using Vec2 = Eigen::Vector2d;
using Mat3 = Eigen::Matrix3d;
using Vec5 = Eigen::Matrix<double, 5, 1>;
using Vec6 = Eigen::Matrix<double, 6, 1>;

constexpr double kPi = 3.14159265358979323846;

struct Link
{
  Vec3 xyz;
  char axis;
};

// omx_f URDF (ROBOTIS jazzy)
const std::array<Link, 5> & chain();
const Vec3 & tip_offset();             // link5 기준 쥐는 점
const Vec2 & j1_axis();                // base 기준 1축 회전 중심 xy

// 관절 한계 [lo, hi]. 오른팔 티칭을 읽을 때 joint5 를 넓힘 (Python 과 같이 두 팔이 같은 표를 씀)
std::array<std::array<double, 2>, 5> & limits();
void reset_limits();

extern const std::array<std::string, 5> kArmJoints;   // joint1..joint5
extern const std::string kGripJoint;                  // gripper_joint_1

Mat3 rot(char axis, double a);

struct Fk
{
  Vec3 tip;      // 쥐는 점
  Vec3 x;        // 공구 방향 (link5 x 축)
};
Fk fk(const Vec5 & q);
void link5_frame(const Vec5 & q, Mat3 & R, Vec3 & p);

struct IkResult
{
  Vec5 q;
  double err;    // 위치 오차 (m)
  double ang;    // 방향 오차 (deg)
};
// 손끝을 pt 에, 공구 방향을 d 에 (감쇠 최소제곱, 수치 야코비안)
IkResult ik(const Vec3 & pt, const Vec3 & d, const Vec5 & q0, double roll = 0.0, int iters = 200);
// 위치만 (공구 방향 자유)
std::pair<Vec5, double> ik_pos(const Vec3 & pt, const Vec5 & q0, double roll = 0.0, int iters = 300);

double minjerk(double u);
Vec3 unit(const Vec3 & v);
Vec3 d_mix(const Vec3 & d0, const Vec3 & d1, double u);
Vec3 radial(const Vec3 & p);
std::pair<double, double> polar(const Vec3 & p);      // (r, th) 1축 기준
Vec3 xyz(double r, double th, double z);
Vec3 dvec(double th, double pitch);                   // 수평 각도 th, 아래로 숙인 각 pitch
double wrap_pi(double a);                             // (-pi, pi]
inline Vec3 down() {return Vec3(0.0, 0.0, -1.0);}

// 두 팔 거리 감시 (cell_infer.chain_points / arm_distance)
std::vector<Vec3> chain_points(const Vec5 & q, const Vec3 & base = Vec3::Zero());
extern const Vec3 kTRight;                            // 오른팔 베이스 (왼팔 기준)
double arm_distance(const Vec5 & q_left, const Vec5 & q_right_model);

}  // namespace arm_core
