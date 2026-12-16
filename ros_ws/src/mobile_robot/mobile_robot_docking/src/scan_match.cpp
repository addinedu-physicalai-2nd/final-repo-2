// 라이다 점-선 ICP (ROS 없음) — 파이썬 scan_match.py (numpy) 를 한 줄씩 (12-15 D108). 정답 비교: test/test_dock_core.cpp
#include "mobile_robot_docking/scan_match.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <numeric>
#include <utility>

namespace mobile_robot_docking
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
const double kSchedule[] = {0.08, 0.08, 0.08, 0.08, 0.08, 0.08, 0.04, 0.04, 0.04, 0.04, 0.04, 0.04, 0.04, 0.04,
  0.025, 0.025, 0.025, 0.025, 0.025, 0.025, 0.025, 0.025};

// 파이썬 wrap: (a + π) % 2π − π  (% 는 나누는 수 부호를 따름)
double pywrap(double a)
{
  double m = std::fmod(a + kPi, 2 * kPi);
  if (m < 0) {m += 2 * kPi;}
  return m - kPi;
}

// 3x3 풀기 (부분 피벗 가우스). numpy lstsq 와 1e-15 수준 차이
std::array<double, 3> solve3(std::array<std::array<double, 3>, 3> A, std::array<double, 3> b)
{
  for (int c = 0; c < 3; ++c) {
    int piv = c;
    for (int r = c + 1; r < 3; ++r) {if (std::fabs(A[r][c]) > std::fabs(A[piv][c])) {piv = r;}}
    std::swap(A[c], A[piv]);
    std::swap(b[c], b[piv]);
    for (int r = c + 1; r < 3; ++r) {
      const double f = A[r][c] / A[c][c];
      for (int k = c; k < 3; ++k) {A[r][k] -= f * A[c][k];}
      b[r] -= f * b[c];
    }
  }
  std::array<double, 3> x{};
  for (int r = 2; r >= 0; --r) {
    double s = b[r];
    for (int k = r + 1; k < 3; ++k) {s -= A[r][k] * x[k];}
    x[r] = s / A[r][r];
  }
  return x;
}

std::string fmt(const char * f, double a, double b = 0, double c = 0)
{
  char buf[160];
  std::snprintf(buf, sizeof(buf), f, a, b, c);
  return buf;
}
}  // namespace

Pts trim(const Pts & pts, double r, int n, double cell)
{
  Pts p;
  for (const auto & q : pts) {if (std::hypot(q[0], q[1]) < r) {p.push_back(q);}}
  if (!p.empty() && cell > 0) {
    // np.unique(axis=0) = 칸 번호를 사전순으로, 합은 들어온 순서대로 (np.bincount 와 같음)
    std::map<std::pair<int64_t, int64_t>, std::array<double, 3>> acc;
    for (const auto & q : p) {
      const auto key = std::make_pair(static_cast<int64_t>(std::floor(q[0] / cell)),
          static_cast<int64_t>(std::floor(q[1] / cell)));
      auto & a = acc[key];
      a[0] += q[0];
      a[1] += q[1];
      a[2] += 1.0;
    }
    p.clear();
    for (const auto & kv : acc) {p.push_back({kv.second[0] / kv.second[2], kv.second[1] / kv.second[2]});}
  }
  if (static_cast<int>(p.size()) > n) {
    // np.linspace(0, len−1, n).astype(int)
    Pts out;
    const double step = static_cast<double>(p.size() - 1) / static_cast<double>(n - 1);
    for (int i = 0; i < n; ++i) {
      const double v = i == n - 1 ? static_cast<double>(p.size() - 1) : i * step;
      out.push_back(p[static_cast<size_t>(v)]);
    }
    p = out;
  }
  return p;
}

void normals(const Pts & B, int k, Pts & centers, Pts & norms)
{
  const size_t n = B.size();
  centers.assign(n, {0, 0});
  norms.assign(n, {0, 0});
  std::vector<double> d2(n);
  std::vector<size_t> idx(n);
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = 0; j < n; ++j) {
      const double dx = B[i][0] - B[j][0], dy = B[i][1] - B[j][1];
      d2[j] = dx * dx + dy * dy;
    }
    std::iota(idx.begin(), idx.end(), 0);
    const size_t kk = std::min<size_t>(static_cast<size_t>(k), n);
    std::partial_sort(idx.begin(), idx.begin() + kk, idx.end(), [&](size_t a, size_t b) {return d2[a] < d2[b];});
    double cx = 0, cy = 0;
    for (size_t t = 0; t < kk; ++t) {cx += B[idx[t]][0]; cy += B[idx[t]][1];}
    cx /= static_cast<double>(kk);
    cy /= static_cast<double>(kk);
    double sxx = 0, sxy = 0, syy = 0;
    for (size_t t = 0; t < kk; ++t) {
      const double qx = B[idx[t]][0] - cx, qy = B[idx[t]][1] - cy;
      sxx += qx * qx;
      sxy += qx * qy;
      syy += qy * qy;
    }
    // 2x2 대칭의 가장 작은 고윳값 방향 = 법선 (부호는 아무거나: ICP 에선 r·J 가 같이 뒤집혀 결과 같음)
    const double tr = 0.5 * (sxx + syy), dd = std::sqrt(0.25 * (sxx - syy) * (sxx - syy) + sxy * sxy);
    const double lam = tr - dd;
    double vx = sxy, vy = lam - sxx;
    if (std::hypot(vx, vy) < 1e-15) {vx = lam - syy; vy = sxy;}
    if (std::hypot(vx, vy) < 1e-15) {vx = 1; vy = 0;}
    const double nn = std::hypot(vx, vy);
    norms[i] = {vx / nn, vy / nn};
    centers[i] = {cx, cy};
  }
}

ScanRef prep(const Pts & ref, const ScanParams & p)
{
  ScanRef out;
  out.B = trim(ref, p.r, p.max_ref, p.cell);
  if (out.B.size() < 30) {
    out.BC = out.NB = out.B;
    return out;
  }
  normals(out.B, p.normal_k, out.BC, out.NB);
  return out;
}

IcpResult icp(const Pts & cur, const ScanRef & ref, const ScanParams & p, double th0)
{
  IcpResult res;
  const Pts A0 = trim(cur, p.r, p.max_pts, p.cell);
  const Pts & B = ref.B;
  if (A0.size() < 30 || B.size() < 30) {
    res.why = "점이 모자람 (지금 " + std::to_string(A0.size()) + ", 정답 " + std::to_string(B.size()) + ")";
    return res;
  }
  double x[3] = {0.0, 0.0, th0};
  std::vector<double> r;
  size_t n_in = 0;
  for (double d_max : kSchedule) {
    const double c = std::cos(x[2]), s = std::sin(x[2]);
    std::array<std::array<double, 3>, 3> JtJ{};
    std::array<double, 3> Jtr{};
    r.clear();
    n_in = 0;
    for (const auto & a : A0) {
      const double px = c * a[0] - s * a[1] + x[0], py = s * a[0] + c * a[1] + x[1];
      size_t jb = 0;
      double best = 1e300;
      for (size_t j = 0; j < B.size(); ++j) {
        const double dx = px - B[j][0], dy = py - B[j][1];
        const double d2 = dx * dx + dy * dy;
        if (d2 < best) {best = d2; jb = j;}     // np.argmin = 처음 나온 가장 작은 것
      }
      if (!(std::sqrt(best) < d_max)) {continue;}
      ++n_in;
      const auto & q = ref.BC[jb];
      const auto & nv = ref.NB[jb];
      const double ri = (px - q[0]) * nv[0] + (py - q[1]) * nv[1];
      const double J[3] = {nv[0], nv[1], nv[1] * px - nv[0] * py};
      for (int u = 0; u < 3; ++u) {
        for (int v = 0; v < 3; ++v) {JtJ[u][v] += J[u] * J[v];}
        Jtr[u] += J[u] * ri;
      }
      r.push_back(ri);
    }
    if (n_in < 20) {
      res.why = "겹치는 점이 모자람 (" + std::to_string(n_in) + ")";
      return res;
    }
    for (int u = 0; u < 3; ++u) {JtJ[u][u] += 1e-9;}
    const auto dx = solve3(JtJ, {-Jtr[0], -Jtr[1], -Jtr[2]});
    // 작은 회전 dth 를 지금 변환 앞에 붙임: P' = Rd P + td
    const double cd = std::cos(dx[2]), sd = std::sin(dx[2]);
    const double nx = cd * x[0] - sd * x[1] + dx[0], ny = sd * x[0] + cd * x[1] + dx[1];
    x[0] = nx;
    x[1] = ny;
    x[2] = pywrap(x[2] + dx[2]);
  }
  double ss = 0;
  for (double v : r) {ss += v * v;}
  res.has_pose = true;
  res.x = x[0];
  res.y = x[1];
  res.th = x[2];
  res.inlier = static_cast<double>(n_in) / static_cast<double>(A0.size());
  res.rms = std::sqrt(ss / static_cast<double>(r.size()));
  res.n = static_cast<int>(A0.size());
  std::vector<std::string> why;
  if (res.inlier < p.min_inlier) {why.push_back(fmt("겹침 %.0f%% (사람 · 물건?)", res.inlier * 100));}
  if (res.rms > p.max_rms) {why.push_back(fmt("오차 %.1f mm", res.rms * 1000));}
  if (std::hypot(x[0], x[1]) > p.max_t || std::fabs(x[2]) > p.max_th_deg * kPi / 180) {
    why.push_back(fmt("너무 멀리 벗어남 (%+.1f, %+.1f cm, %+.1f°)", x[0] * 100, x[1] * 100, x[2] * 180 / kPi));
  }
  for (size_t i = 0; i < why.size(); ++i) {res.why += (i ? ", " : "") + why[i];}
  res.ok = why.empty();
  return res;
}

}  // namespace mobile_robot_docking
