// 오픈암 도킹 판단 (ROS 없음). 설명은 include/mobile_robot_navigation/openarm.hpp
#include "mobile_robot_navigation/openarm.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <fstream>
#include <limits>
#include <map>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace openarm {

namespace {
constexpr double DEG = M_PI / 180.0;
inline double clamp(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
std::string fmt(const char* f, ...) __attribute__((format(printf, 1, 2)));
std::string fmt(const char* f, ...) {
  char b[512];
  va_list ap;
  va_start(ap, f);
  vsnprintf(b, sizeof(b), f, ap);
  va_end(ap);
  return b;
}
}  // namespace

double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

Pose compose(const Pose& a, const Pose& b) {
  const double c = std::cos(a.th), s = std::sin(a.th);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.th + b.th)};
}

Pose inverse(const Pose& a) {
  const double c = std::cos(a.th), s = std::sin(a.th);
  return {-c * a.x - s * a.y, s * a.x - c * a.y, -a.th};
}

Pts apply_pose(const Pose& p, const Pts& pts) {
  const double c = std::cos(p.th), s = std::sin(p.th);
  Pts o;
  o.reserve(pts.size());
  for (const auto& q : pts) o.push_back({p.x + c * q[0] - s * q[1], p.y + s * q[0] + c * q[1]});
  return o;
}

Pose blend(const Pose& T, const Pose& M, double g) {
  return {T.x + g * (M.x - T.x), T.y + g * (M.y - T.y), wrap(T.th + g * wrap(M.th - T.th))};
}

namespace {
inline long long key(long long i, long long j) { return (i << 32) ^ (j & 0xffffffffLL); }
}  // namespace

Pts vox(const Pts& P, double cell) {
  std::unordered_map<long long, std::array<double, 3>> m;
  std::vector<long long> order;
  m.reserve(P.size());
  for (const auto& q : P) {
    const long long k = key(static_cast<long long>(std::floor(q[0] / cell)), static_cast<long long>(std::floor(q[1] / cell)));
    auto it = m.find(k);
    if (it == m.end()) {
      m.emplace(k, std::array<double, 3>{q[0], q[1], 1});
      order.push_back(k);
    } else {
      it->second[0] += q[0];
      it->second[1] += q[1];
      it->second[2] += 1;
    }
  }
  Pts o;
  o.reserve(order.size());
  for (auto k : order) {
    const auto& v = m[k];
    o.push_back({v[0] / v[2], v[1] / v[2]});
  }
  return o;
}

// ---------- 몸 ----------
double side_gap(const Pts& p) {
  double m = std::numeric_limits<double>::infinity();
  for (const auto& q : p)
    if (std::abs(q[0]) < HALF_L) m = std::min(m, std::abs(q[1]) - HALF_W);
  return m;
}

double front_gap(const Pts& p, double margin) {
  double m = std::numeric_limits<double>::infinity();
  for (const auto& q : p)
    if (q[0] > HALF_L && std::abs(q[1]) < HALF_W + margin) m = std::min(m, q[0] - HALF_L);
  return m;
}

double back_gap(const Pts& p, double margin) {
  double m = std::numeric_limits<double>::infinity();
  for (const auto& q : p)
    if (q[0] < -HALF_L && std::abs(q[1]) < HALF_W + margin) m = std::min(m, -q[0] - HALF_L);
  return m;
}

double turn_gap(const Pts& p) {
  double m = std::numeric_limits<double>::infinity();
  for (const auto& q : p) m = std::min(m, std::hypot(q[0], q[1]));
  return m - std::hypot(HALF_L, HALF_W);
}

std::array<double, 2> fwd_cmd(double U, double V, double h, double yaw, double goal, double v_prev, double v_max,
                              double dt, double k_lat, double steer_max, double w_max, double acc) {
  const double mot = clamp(-std::atan(k_lat * V), -steer_max, steer_max);
  const double v = std::max(0.0, std::min({v_max, v_prev + acc * dt, 0.02 + 1.5 * (goal - U)}));
  const double w = clamp(2.5 * wrap(wrap(h + mot) - yaw), -w_max, w_max) * std::min(1.0, v / 0.03);
  return {v, w};
}

Pts scan_pts(double angle_min, double angle_inc, const std::vector<float>& ranges, double laser_yaw, double laser_x,
             double r_min, double r_max) {
  static const double mask[][3] = {{154.0, 173.0, 0.9}, {-161.0, -145.0, 0.9}};
  Pts o;
  o.reserve(ranges.size());
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r <= r_min || r >= r_max) continue;
    const double a = angle_min + angle_inc * static_cast<double>(i) + laser_yaw;
    const double deg = std::fmod(std::fmod(a / DEG + 180.0, 360.0) + 360.0, 360.0) - 180.0;
    bool masked = false;
    for (const auto& m : mask)
      if (deg >= m[0] && deg <= m[1] && r < m[2]) masked = true;
    if (masked) continue;
    o.push_back({laser_x + r * std::cos(a), r * std::sin(a)});
  }
  return o;
}

// ---------- 지도 ----------
MapRef::MapRef(const Pts& pts, double cell, int k) {
  B = vox(pts, cell);
  const size_t n = B.size();
  C.assign(n, {0, 0});
  N.assign(n, {1, 0});
  if (n < 3) return;
  k = std::min<int>(k, static_cast<int>(n));
  // 이웃 찾기: 10 cm 격자 칸 묶음 (전부 비교하면 n² )
  const double g = 0.10;
  std::unordered_map<long long, std::vector<int>> grid;
  for (size_t i = 0; i < n; ++i)
    grid[key(static_cast<long long>(std::floor(B[i][0] / g)), static_cast<long long>(std::floor(B[i][1] / g)))].push_back(
        static_cast<int>(i));
  std::vector<std::pair<double, int>> cand;
  for (size_t i = 0; i < n; ++i) {
    const long long gi = static_cast<long long>(std::floor(B[i][0] / g)), gj = static_cast<long long>(std::floor(B[i][1] / g));
    for (int rad = 1; rad <= 4; ++rad) {
      cand.clear();
      for (long long di = -rad; di <= rad; ++di)
        for (long long dj = -rad; dj <= rad; ++dj) {
          auto it = grid.find(key(gi + di, gj + dj));
          if (it == grid.end()) continue;
          for (int j : it->second) {
            const double dx = B[j][0] - B[i][0], dy = B[j][1] - B[i][1];
            cand.push_back({dx * dx + dy * dy, j});
          }
        }
      // rad 칸 안 이웃이 k 개 넘고 k 번째가 rad*g 안이면 확정
      if (static_cast<int>(cand.size()) >= k) {
        std::nth_element(cand.begin(), cand.begin() + (k - 1), cand.end());
        if (cand[k - 1].first <= (rad * g) * (rad * g) || rad == 4) break;
      }
    }
    const int m = std::min<int>(k, static_cast<int>(cand.size()));
    if (m < 2) continue;
    std::nth_element(cand.begin(), cand.begin() + (m - 1), cand.end());
    double cx = 0, cy = 0;
    for (int q = 0; q < m; ++q) {
      cx += B[cand[q].second][0];
      cy += B[cand[q].second][1];
    }
    cx /= m;
    cy /= m;
    double sxx = 0, sxy = 0, syy = 0;
    for (int q = 0; q < m; ++q) {
      const double dx = B[cand[q].second][0] - cx, dy = B[cand[q].second][1] - cy;
      sxx += dx * dx;
      sxy += dx * dy;
      syy += dy * dy;
    }
    // 2×2 대칭: 가장 작은 고윳값 방향 = 법선
    const double tr = sxx + syy, det = sxx * syy - sxy * sxy;
    const double lmin = tr / 2 - std::sqrt(std::max(0.0, tr * tr / 4 - det));
    double nx = sxy, ny = lmin - sxx;
    if (std::hypot(nx, ny) < 1e-12) {
      nx = lmin - syy;
      ny = sxy;
    }
    if (std::hypot(nx, ny) < 1e-12) {
      nx = 1;
      ny = 0;
    }
    const double L = std::hypot(nx, ny);
    C[i] = {cx, cy};
    N[i] = {nx / L, ny / L};
  }
}

std::vector<int> MapRef::crop(double cx, double cy, double r) const {
  std::vector<int> o;
  const double r2 = r * r;
  for (size_t i = 0; i < B.size(); ++i) {
    const double dx = B[i][0] - cx, dy = B[i][1] - cy;
    if (dx * dx + dy * dy < r2) o.push_back(static_cast<int>(i));
  }
  return o;
}

IcpRes icp(const Pts& cur, const MapRef& ref, const Pose& guess, double r, int nmax, bool fix_th) {
  static const double SCHED[] = {0.15, 0.15, 0.15, 0.15, 0.08, 0.08, 0.08, 0.08, 0.08, 0.04, 0.04,
                                 0.04, 0.04, 0.04, 0.04, 0.025, 0.025, 0.025, 0.025, 0.025, 0.025};
  const double HUBER = 0.01;
  Pts in;
  for (const auto& q : cur)
    if (std::hypot(q[0], q[1]) < r) in.push_back(q);
  Pts A = vox(in, 0.02);
  if (static_cast<int>(A.size()) > nmax) {
    Pts s;
    for (int i = 0; i < nmax; ++i)
      s.push_back(A[static_cast<size_t>(std::llround(static_cast<double>(i) * (A.size() - 1) / (nmax - 1)))]);
    A.swap(s);
  }
  const auto idx = ref.crop(guess.x, guess.y, r + 0.5);
  IcpRes out;
  if (A.size() < 30 || idx.size() < 30) return out;
  double x = guess.x, y = guess.y, th = guess.th;
  std::vector<int> J(A.size());
  std::vector<double> D(A.size());
  Pts P(A.size());
  auto match = [&]() {
    const double c = std::cos(th), s = std::sin(th);
    for (size_t i = 0; i < A.size(); ++i) {
      P[i] = {c * A[i][0] - s * A[i][1] + x, s * A[i][0] + c * A[i][1] + y};
      double bd = 1e18;
      int bj = -1;
      for (int j : idx) {
        const double dx = P[i][0] - ref.B[j][0], dy = P[i][1] - ref.B[j][1];
        const double d2 = dx * dx + dy * dy;
        if (d2 < bd) {
          bd = d2;
          bj = j;
        }
      }
      J[i] = bj;
      D[i] = std::sqrt(bd);
    }
  };
  for (double dm : SCHED) {
    match();
    double H[3][3] = {{0}}, g[3] = {0};
    int cnt = 0;
    for (size_t i = 0; i < A.size(); ++i) {
      if (D[i] >= dm) continue;
      const auto& q = ref.C[J[i]];
      const auto& n = ref.N[J[i]];
      const double res = (P[i][0] - q[0]) * n[0] + (P[i][1] - q[1]) * n[1];
      const double w = std::abs(res) < HUBER ? 1.0 : HUBER / std::max(std::abs(res), 1e-9);
      const double jj[3] = {n[0], n[1], n[1] * P[i][0] - n[0] * P[i][1]};
      for (int a = 0; a < 3; ++a) {
        g[a] += w * jj[a] * res;
        for (int b = 0; b < 3; ++b) H[a][b] += w * jj[a] * jj[b];
      }
      ++cnt;
    }
    if (cnt < 20) return out;
    if (fix_th) {  // 방향 고정: 앞뒤·옆 2×2 만
      const double d2 = H[0][0] * H[1][1] - H[0][1] * H[1][0];
      if (std::abs(d2) < 1e-18) return out;
      x += (-g[0] * H[1][1] + g[1] * H[0][1]) / d2;
      y += (-g[1] * H[0][0] + g[0] * H[1][0]) / d2;
      continue;
    }
    for (int a = 0; a < 3; ++a) H[a][a] += 1e-9;
    // 3×3 풀기 (크라머)
    auto det3 = [](const double M[3][3]) {
      return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
             M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
    };
    const double dH = det3(H);
    if (std::abs(dH) < 1e-18) return out;
    double dx[3];
    for (int c = 0; c < 3; ++c) {
      double M[3][3];
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) M[a][b] = (b == c) ? -g[a] : H[a][b];
      dx[c] = det3(M) / dH;
    }
    const double cd = std::cos(dx[2]), sd = std::sin(dx[2]);
    const double nx = cd * x - sd * y + dx[0], ny = sd * x + cd * y + dx[1];
    x = nx;
    y = ny;
    th = wrap(th + dx[2]);
  }
  match();
  // 겹침 비율 = 벽 조각까지 점-선 거리 1.5 cm 안 (12-16 검토: 칸 대표점 거리로 세면 잡음 1 cm 에도 0.5)
  int good = 0, ng = 0;
  double ss = 0;
  for (size_t i = 0; i < A.size(); ++i) {
    const auto& q = ref.C[J[i]];
    const auto& n = ref.N[J[i]];
    const double res = std::abs((P[i][0] - q[0]) * n[0] + (P[i][1] - q[1]) * n[1]);
    if (D[i] < 0.06 && res < 0.015) ++good;
    if (D[i] < 0.025 && res < 0.05) {
      ss += res * res;
      ++ng;
    }
  }
  out.valid = true;
  out.pose = {x, y, th};
  out.inlier = static_cast<double>(good) / A.size();
  out.rms = ng ? std::sqrt(ss / ng) : 1.0;
  out.n = static_cast<int>(A.size());
  return out;
}

IcpRes locate(const Pts& cur, const MapRef& ref, const Pose& guess, double r, int rounds, bool fix_th) {
  IcpRes out;
  Pose g = guess;
  for (int i = 0; i < rounds; ++i) {
    IcpRes o = icp(cur, ref, g, r, 450, fix_th);
    if (!o.valid) return out;
    out = o;
    g = o.pose;
  }
  return out;
}

std::pair<Pose, double> coarse(const Pts& cur, const MapRef& ref, const Pose& guess, double xy, double xy_step,
                               double th, double th_step, double r, double cell) {
  Pts in;
  for (const auto& q : vox(cur, 0.04))
    if (std::hypot(q[0], q[1]) < r) in.push_back(q);
  Pts A;
  const size_t na = std::min<size_t>(250, in.size());
  for (size_t i = 0; i < na; ++i) A.push_back(in[na > 1 ? i * (in.size() - 1) / (na - 1) : 0]);
  const auto idx = ref.crop(guess.x, guess.y, r + xy + 0.5);
  if (A.empty() || idx.empty()) return {guess, 0.0};
  std::unordered_map<long long, char> occ;
  for (int j : idx) {
    const long long i0 = static_cast<long long>(std::floor(ref.B[j][0] / cell)), j0 = static_cast<long long>(std::floor(ref.B[j][1] / cell));
    for (int di = -1; di <= 1; ++di)
      for (int dj = -1; dj <= 1; ++dj) occ[key(i0 + di, j0 + dj)] = 1;
  }
  Pose best = guess;
  double bs = -1;
  const int nth = static_cast<int>(std::round(2 * th / th_step));
  const int nxy = static_cast<int>(std::round(2 * xy / xy_step));
  for (int it = 0; it <= nth; ++it) {
    const double t = guess.th - th + it * th_step;
    const double c = std::cos(t), s = std::sin(t);
    Pts R(A.size());
    for (size_t i = 0; i < A.size(); ++i) R[i] = {c * A[i][0] - s * A[i][1], s * A[i][0] + c * A[i][1]};
    for (int ix = 0; ix <= nxy; ++ix)
      for (int iy = 0; iy <= nxy; ++iy) {
        const double ox = guess.x - xy + ix * xy_step, oy = guess.y - xy + iy * xy_step;
        int hit = 0;
        for (const auto& q : R)
          if (occ.count(key(static_cast<long long>(std::floor((q[0] + ox) / cell)), static_cast<long long>(std::floor((q[1] + oy) / cell)))))
            ++hit;
        const double sc = static_cast<double>(hit) / R.size();
        if (sc > bs) {
          bs = sc;
          best = {ox, oy, wrap(t)};
        }
      }
  }
  return {best, bs};
}

// ---------- 마커 ----------
double marker_yaw(const std::array<P2, 4>& corners, const CamModel& cam) {
  const double c = std::cos(cam.tilt), s = std::sin(cam.tilt);
  // 카메라 축: 앞 d=(c,0,s), 거꾸로 달려 화면 오른쪽 r=(0,1,0), 화면 아래 u=(-s,0,c)
  P2 q[2];
  for (int k = 0; k < 2; ++k) {
    const double a = (corners[k][0] - cam.cx) / cam.fx, b = (corners[k][1] - cam.cy) / cam.fy;
    const double rx = -s * b + c, ry = a, rz = c * b + s;
    if (rz < 1e-6) return std::nan("");
    const double lam = (cam.ceil - cam.h) / rz;
    q[k] = {cam.fwd + lam * rx, lam * ry};
  }
  return std::atan2(q[1][1] - q[0][1], q[1][0] - q[0][0]);
}

// ---------- 길 ----------
double Leg::length() const {
  double L = 0;
  for (size_t i = 1; i < path.size(); ++i) L += std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
  return L;
}

double heading_at(const Pts& path, double s) {
  // 5 mm 보다 짧은 조각은 방향을 안 믿음 (글 파일 0.1 mm 반올림: 1.8 mm 끝 조각이 90.9° 를 90.0° 로 → 칸 끝 방향 −0.9°, 12-16)
  if (path.size() < 2) return 0;
  double acc = 0, h = 0;
  bool have = false;
  for (size_t i = 1; i < path.size(); ++i) {
    const double L = std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
    if (L >= 0.005 || !have) {
      h = std::atan2(path[i][1] - path[i - 1][1], path[i][0] - path[i - 1][0]);
      have = L >= 0.005;
    }
    if (acc + L >= s && have) return h;
    acc += L;
  }
  return h;
}

P2 point_at(const Pts& path, double s) {
  double acc = 0;
  for (size_t i = 1; i < path.size(); ++i) {
    const double L = std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
    if (acc + L >= s || i + 1 == path.size()) {
      const double t = L > 1e-9 ? (s - acc) / L : 0.0;  // 끝 넘으면 마지막 방향으로 늘림
      return {path[i - 1][0] + (path[i][0] - path[i - 1][0]) * t, path[i - 1][1] + (path[i][1] - path[i - 1][1]) * t};
    }
    acc += L;
  }
  return path.back();
}

double Leg::start_heading() const {
  // 처음 10 cm 끝점 쪽 방향 (점 하나 방향은 흔들림)
  double acc = 0;
  for (size_t i = 1; i < path.size(); ++i) {
    acc += std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
    if (acc >= 0.10 || i + 1 == path.size()) return std::atan2(path[i][1] - path[0][1], path[i][0] - path[0][0]);
  }
  return 0;
}

Walls pocket_walls(const Pts& p, double x0, double x1) {
  Walls w;
  double d[2];
  for (int side = 0; side < 2; ++side) {
    const double sg = side == 0 ? 1.0 : -1.0;
    Pts Q;
    for (const auto& q : p)
      if (q[0] > x0 && q[0] < x1 && sg * q[1] > 0.42 && sg * q[1] < 1.0) Q.push_back(q);
    if (Q.size() < 15) return w;
    std::vector<char> keep(Q.size(), 1);
    double a = 0, b = 0;
    for (int it = 0; it < 3; ++it) {  // 직선 맞추기, 2 cm 넘게 벗어난 점은 빼고 다시
      double sx = 0, sy = 0, sxx = 0, sxy = 0, n = 0;
      for (size_t i = 0; i < Q.size(); ++i)
        if (keep[i]) {
          sx += Q[i][0];
          sy += Q[i][1];
          sxx += Q[i][0] * Q[i][0];
          sxy += Q[i][0] * Q[i][1];
          n += 1;
        }
      if (n < 15) return w;
      const double den = n * sxx - sx * sx;
      b = std::abs(den) > 1e-9 ? (n * sxy - sx * sy) / den : 0.0;
      a = (sy - b * sx) / n;
      for (size_t i = 0; i < Q.size(); ++i) keep[i] = std::abs(Q[i][1] - (a + b * Q[i][0])) < 0.02;
    }
    if (std::abs(std::atan(b)) > 8.0 * DEG) return w;  // 칸 벽은 거의 나란함 (앞 벽 모서리 등 빼기)
    d[side] = std::abs(a) * std::cos(std::atan(b));
  }
  w.ok = true;
  w.left = d[0];
  w.right = d[1];
  w.offset = (d[0] - d[1]) / 2;
  return w;
}

Along along(const Pts& path, double x, double y) {
  Along best;
  double bd = 1e18, acc = 0;
  for (size_t i = 1; i < path.size(); ++i) {
    const double ax = path[i - 1][0], ay = path[i - 1][1];
    const double dx = path[i][0] - ax, dy = path[i][1] - ay;
    const double L = std::hypot(dx, dy);
    if (L < 1e-9) continue;
    const double ux = dx / L, uy = dy / L;
    double t = (x - ax) * ux + (y - ay) * uy;
    // 처음·끝 구간은 바깥으로도 늘려 잼 (출발 전·끝 넘음도 앞뒤 거리로)
    if (i > 1) t = std::max(t, 0.0);
    if (i + 1 < path.size()) t = std::min(t, L);
    const double qx = ax + ux * t, qy = ay + uy * t;
    const double d = std::hypot(x - qx, y - qy);
    if (d < bd) {
      bd = d;
      best.s = acc + t;
      best.lat = -uy * (x - qx) + ux * (y - qy);
      best.heading = std::atan2(uy, ux);
    }
    acc += L;
  }
  return best;
}

// ---------- 길 파일 ----------
Route load_route(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("길 파일을 못 엶: " + path);
  Route R;
  std::string line;
  auto read_pts = [&](Pts& P, int n) {
    P.reserve(n);
    for (int i = 0; i < n && std::getline(f, line); ++i) {
      std::istringstream s(line);
      double a, b;
      s >> a >> b;
      P.push_back({a, b});
    }
  };
  auto read_leg_pts = [&](Leg& L, int n) {
    for (int i = 0; i < n && std::getline(f, line); ++i) {
      std::istringstream s(line);
      double a, b, c = 0;
      s >> a >> b;
      if (!(s >> c)) c = 0;
      L.path.push_back({a, b});
      L.vcap.push_back(c);
    }
  };
  bool got_start = false, got_final = false;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream s(line);
    std::string k;
    s >> k;
    if (k == "start") {
      s >> R.start.x >> R.start.y >> R.start.th;
      got_start = true;
    } else if (k == "final") {
      s >> R.final_pose.x >> R.final_pose.y >> R.final_pose.th >> R.front_gap;
      got_final = true;
    } else if (k == "leg") {  // v3: leg <이름> <관문> <최종> <앞 회전> <돈 뒤 서서 맞춤> <점 수> (v2 는 서서 맞춤 없음)
      Leg L;
      std::vector<int> v;
      int x;
      s >> L.name;
      while (s >> x) v.push_back(x);
      if (v.size() < 4) throw std::runtime_error("구간 줄이 모자람: " + L.name);
      L.gate = v[0];
      L.final = v[1];
      L.turn = v[2];
      L.fix = v.size() >= 5 ? v[3] : true;
      const int n = v.back();
      read_leg_pts(L, n);
      if (L.path.size() < 2) throw std::runtime_error("구간 점이 모자람: " + L.name);
      R.legs.push_back(L);
    } else if (k == "human") {
      int n;
      s >> n;
      for (int i = 0; i < n && std::getline(f, line); ++i) {
        std::istringstream q(line);
        Pose p;
        q >> p.x >> p.y >> p.th;
        R.human.push_back(p);
      }
    } else if (k == "map" || k == "fpts" || k == "static") {
      int n;
      s >> n;
      read_pts(k == "map" ? R.map : k == "fpts" ? R.fpts : R.stat, n);
    }
  }
  if (!got_start || !got_final || R.legs.empty() || R.map.size() < 100 || R.fpts.size() < 30)
    throw std::runtime_error("길 파일이 모자람: " + path);
  if (!R.legs.back().final) throw std::runtime_error("마지막 구간에 final 표시가 없음");
  return R;
}

// ---------- 도킹 ----------
Docker::Docker(const Route& route, const Params& p, Say say)
    : p_(p), say_(std::move(say)), legs_(route.legs), map_(route.map), fref_(route.fpts), final_(route.final_pose),
      start_(route.start), map_pts_(route.stat.size() > 100 ? route.stat : route.map), fpts_raw_(route.fpts) {  // 몸 여유 검사는 사람 뺀 지도 (12-17 14:02: 사람 점에 막힘)
  front_stop_ = std::min(p_.front_stop, std::max(0.03, route.front_gap - 0.05));
  front_gap_ = route.front_gap;
  wall_ref_ = pocket_walls(route.fpts, -0.30, route.front_gap + HALF_L - 0.10);
}

void Docker::apply_final_offset(double dx, double dy) {
  dx = clamp(dx, -p_.learn_max, p_.learn_max);
  dy = clamp(dy, -p_.learn_max, p_.learn_max);
  const Pose nf = compose(final_, {dx - off_x_, dy - off_y_, 0});
  const double mx = nf.x - final_.x, my = nf.y - final_.y;
  for (auto& L : legs_)
    if (L.final)
      for (auto& q : L.path) q = {q[0] + mx, q[1] + my};
  for (size_t i = 0; i + 1 < legs_.size(); ++i)
    if (legs_[i + 1].final && legs_[i].path.size() >= 2 && legs_[i + 1].path.size() >= 2) {
      // 새 관문 = 앞 구간 끝 방향 직선과 옮긴 칸 직선이 만나는 곳 → 앞 구간은 곧게 늘이거나 줄이고 꺾임 없음
      // (12-17 13:12 실기: 끝 점만 옮겨 끝이 뒤로 꺾여 관문을 지나쳐 기어감)
      Pts& P = legs_[i].path;
      Pts& Q = legs_[i + 1].path;
      const P2 e = P.back(), b0 = point_at(P, std::max(0.0, legs_[i].length() - 0.10));
      double dx = e[0] - b0[0], dy = e[1] - b0[1];
      const double dn = std::max(1e-6, std::hypot(dx, dy));
      dx /= dn;
      dy /= dn;
      const double fx = std::cos(final_.th), fy = std::sin(final_.th);
      const double den = dx * fy - dy * fx;  // 두 직선이 거의 나란하면 그냥 칸 직선 시작으로
      P2 g = Q.front();
      if (std::abs(den) > 0.2) {
        const double t = ((Q.front()[0] - e[0]) * fy - (Q.front()[1] - e[1]) * fx) / den;
        g = {e[0] + t * dx, e[1] + t * dy};
      }
      while (P.size() > 2 && ((g[0] - P.back()[0]) * dx + (g[1] - P.back()[1]) * dy) < 0.01) P.pop_back();
      P.push_back(g);
      if (legs_[i].vcap.size()) legs_[i].vcap.resize(P.size(), 0.0);
      while (Q.size() > 2 && ((Q[1][0] - g[0]) * fx + (Q[1][1] - g[1]) * fy) < 0.01) Q.erase(Q.begin() + 1);
      Q.front() = g;
      if (legs_[i + 1].vcap.size()) legs_[i + 1].vcap.resize(Q.size(), 0.0);
    }
  final_ = nf;
  off_x_ = dx;
  off_y_ = dy;
  if (std::abs(dx) + std::abs(dy) > 1e-4) say_("📐", fmt("칸 자리 학습값: 앞 %+.1f cm, 왼 %+.1f cm (칸 직선·관문 같이 옮김)", dx * 100, dy * 100));
}

std::array<double, 2> Docker::learned_offset() const {
  if (!final_err_) return {off_x_, off_y_};
  const Pose& e = *final_err_;
  // 끝 방향이 1° 넘게 틀리면 옆 오차는 방향 탓 (1.3 m × 1.8° = 4 cm) → 칸 자리는 안 고침 (12-17 14:00)
  if (std::abs(e.th) > p_.learn_head_max) return {off_x_, off_y_};  // 로봇이 칸 기준 (앞 e.x, 왼 e.y) 에 섬 → 칸 자리를 그 반대로 덜 옮김
  const double sx = clamp(-p_.learn_gain * e.x, -p_.learn_step, p_.learn_step);
  const double sy = clamp(-p_.learn_gain * e.y, -p_.learn_step, p_.learn_step);
  return {clamp(off_x_ + sx, -p_.learn_max, p_.learn_max), clamp(off_y_ + sy, -p_.learn_max, p_.learn_max)};
}

std::array<double, 2> Docker::fail(const std::string& why) {
  if (!has_result_) {
    has_result_ = true;
    ok_ = false;
    text_ = why;
    say_("⛔", why);
  }
  return {0, 0};
}

void Docker::lane(int i, const Pose& pm, double& U, double& V, double& H, double& L) const {
  const Leg& g = legs_[i];
  const Along a = along(g.path, pm.x, pm.y);
  U = a.s;
  V = a.lat;
  L = g.length();
  H = heading_at(g.path, std::min(L, std::max(0.0, U) + p_.look));  // 조금 앞 방향 (굽은 길에서 늦지 않게)
}

bool Docker::collect(const Pts* pts, int k, Pts& out, const std::string& tag) {
  if (still_t_ < 0 || now_ - still_t_ < p_.settle) {  // 바퀴가 settle 초 서 있은 뒤부터 (도는 끝이 번지지 않게)
    buf_.clear();
    mk_.clear();
    collect_t0_ = -1;
    return false;
  }
  if (collect_t0_ < 0) collect_t0_ = now_;
  if (pts) buf_.push_back(*pts);
  if (static_cast<int>(buf_.size()) < k) return false;
  // 이 자리에 마커 기준값이 있으면 마커 사진을 marker_min 장 모을 때까지 (최대 marker_wait 초)
  bool want = false;
  for (const auto& kv : marker_ref)
    if (kv.first.rfind(tag + ":", 0) == 0) want = true;
  if (want && now_ - collect_t0_ < p_.marker_wait) {
    std::map<int, int> n;
    int best = 0;
    for (const auto& m : mk_)
      if (marker_ref.count(tag + ":" + std::to_string(m.id))) best = std::max(best, ++n[m.id]);
    if (best < p_.marker_min) return false;
  }
  out.clear();
  for (const auto& b : buf_) out.insert(out.end(), b.begin(), b.end());
  buf_.clear();
  collect_t0_ = -1;
  return true;
}

void Docker::add_marker(double t, int id, double yaw) {
  // 바퀴가 서고 settle 초 지난 뒤 찍힌 사진만 (카메라 0.4~0.6 초 늦음 → 도는 중 사진은 버림)
  if (!std::isfinite(yaw) || still_t_ < 0 || t < still_t_ + p_.settle) return;
  mk_.push_back({t, id, yaw});
}

double Docker::fuse_heading(const std::string& tag, double h_lidar, std::string& info, double& marker_w) {
  // 마커마다: 로봇 방향 = 기준값 − 마커 방향. 사진 장수·흔들림으로 무게, 라이다(±lidar_sd)와 섞음
  std::map<int, std::vector<double>> by;
  for (const auto& m : mk_) by[m.id].push_back(m.yaw);
  double sw = 1.0 / (p_.lidar_sd * p_.lidar_sd), sx = 0;  // 라이다를 기준(0)으로 차이를 섞음
  info = fmt("라이다 %+.2f°", h_lidar / DEG);
  marker_w = 0;
  for (auto& kv : by) {
    auto& v = kv.second;
    std::sort(v.begin(), v.end());
    const double med = v[v.size() / 2];
    double ss = 0;
    for (double y : v) ss += wrap(y - med) * wrap(y - med);
    const double sd = std::sqrt(ss / v.size());
    auto it = marker_ref.find(tag + ":" + std::to_string(kv.first));
    if (it == marker_ref.end() || static_cast<int>(v.size()) < p_.marker_min) {
      // 기준값 없는 마커도 기록 (여러 번 모아 기준값 만들기: 마커 방향 + 로봇 방향)
      info += fmt(", [기록] id%d 마커 %+.2f° (%zu장 ±%.1f°)", kv.first, med / DEG, v.size(), sd / DEG);
      continue;
    }
    const double h_m = wrap(it->second - med);
    if (std::abs(wrap(h_m - h_lidar)) > p_.marker_gate) {  // 기준값이 자리와 안 맞음 (길·찍는 자리 바뀜, 12-17 id1 3°) → 안 쓰고 라이다 쪽으로 고침
      const double old = it->second;
      // 관문 기준값은 끝 방향 오차(정답)로만 고침 — 라이다로 고치면 라이다 흔들림이 들어감 (12-17 14:00: 관문 라이다 +92.1° 로 고쳐 끝 −1.8°)
      if (!(legs_[leg_].gate && tag == legs_[leg_].name)) it->second = wrap(old + p_.marker_learn * wrap(med + h_lidar - old));
      info += fmt(", [불일치] id%d %+.2f° (라이다와 %+.1f°) → 기준값 %+.2f° → %+.2f°", kv.first, h_m / DEG, wrap(h_m - h_lidar) / DEG,
                  old / DEG, it->second / DEG);
      continue;
    }
    const double se = sd / std::sqrt(static_cast<double>(v.size())) + p_.marker_sd_model;
    const double w = 1.0 / (se * se);
    sw += w;
    sx += w * wrap(h_m - h_lidar);
    marker_w += w;
    info += fmt(", id%d %+.2f° (%zu장 ±%.1f°)", kv.first, h_m / DEG, v.size(), sd / DEG);
  }
  marker_w /= sw;
  const double h = wrap(h_lidar + sx / sw);
  info += fmt(" → %+.2f° (마커 무게 %.0f%%)", h / DEG, marker_w * 100);
  return h;
}

void Docker::goto_(St s, double t) {
  st_ = s;
  t0_ = t;
  v_prev_ = w_prev_ = 0;
}

Pose Docker::corr(const Pose& raw) const {
  if (!has_raw_) return raw;
  Pose d = compose(inverse(raw_last_), raw);
  d.th *= p_.drive_yaw_scale;
  return compose(c_last_, d);
}

std::array<double, 2> Docker::step(double t, const Pose& raw, const Pts* pts) {
  if (has_result_) return {0, 0};
  {  // 바퀴 odom → 회전을 고친 odom (이후 모든 판단은 이 odom)
    const Pose c = corr(raw);
    c_last_ = c;
    raw_last_ = raw;
    has_raw_ = true;
  }
  const Pose odom = c_last_;
  if (t0_ < 0) t0_ = t;
  now_ = t;
  if (has_prev_) {
    const double dt = std::max(1e-3, t - prev_t_);
    const double mv = std::hypot(odom.x - prev_odom_.x, odom.y - prev_odom_.y) / dt;
    const double rv = std::abs(wrap(odom.th - prev_odom_.th)) / dt;
    if (mv < p_.still_v && rv < p_.still_w) {
      if (still_t_ < 0) still_t_ = t;
    } else {
      still_t_ = -1;
    }
  }
  has_prev_ = true;
  prev_t_ = t;
  prev_odom_ = odom;
  if (pts && side_gap(*pts) < p_.side_stop) return fail(fmt("옆 %.2f m 까지 가까움", side_gap(*pts)));
  switch (st_) {
    case St::StartFix: return p_.undock ? st_undock_start(t, odom, pts) : st_start(t, odom, pts);
    case St::Back: return st_back(t, odom, pts);
    case St::Turn: return st_turn(t, odom, pts);
    case St::Fix: return st_fix(t, odom, pts);
    case St::Drive: return st_drive(t, odom, pts);
    case St::Final: return st_final(t, odom, pts);
  }
  return {0, 0};
}

std::array<double, 2> Docker::st_start(double t, const Pose& odom, const Pts* pts) {
  Pts P;
  if (!collect(pts, p_.fix_scans, P, "start")) return {0, 0};
  if (resume_) {
    if (try_resume(t, odom, P)) return {0, 0};
    resume_.reset();  // 못 찾으면 예전처럼 입구(START) 에서
  }
  auto [g, sc] = coarse(P, map_, start_, p_.start_xy, 0.05, p_.start_th);
  IcpRes res = locate(P, map_, g);
  if (dump_) dump_("start", P, g, res);
  if (!res.valid || sc < p_.start_score || res.inlier < p_.fix_inlier || res.rms > p_.fix_rms) {
    std::string why = "점 모자람";
    if (res.valid) {
      const Pose d = compose(inverse(start_), res.pose);
      why = fmt("겹침 %.0f%% (기준 %.0f%%), %.0f mm, 격자 %.0f%%, 찾은 자리: START 에서 앞 %+.0f cm 왼 %+.0f cm %+.1f°", res.inlier * 100,
                p_.fix_inlier * 100, res.rms * 1000, sc * 100, d.x * 100, d.y * 100, d.th / DEG);
    }
    return fail("시작 자리를 지도에서 못 찾음 (" + why + ") → 통로 입구에 안쪽을 보게 두기");
  }
  const Pose d = compose(inverse(start_), res.pose);
  say_("🎯", fmt("시작 자리: 길 START 에서 앞 %+.0f cm, 왼 %+.0f cm, 방향 %+.1f° (겹침 %.0f%%, %.0f mm)", d.x * 100, d.y * 100,
                 d.th / DEG, res.inlier * 100, res.rms * 1000));
  T_ = compose(res.pose, inverse(odom));
  has_T_ = true;
  leg_ = 0;
  if (!legs_[0].gate && !legs_[0].final && !join(res.pose)) return {0, 0};
  if (p_.transit && p_.exit_len > 0) {  // 출구: 관문 앞 구간을 그 방향 그대로 exit_len 더 → 거기서 끝 (Nav2 로 넘김)
    for (size_t i = 0; i + 1 < legs_.size(); ++i)
      if (legs_[i + 1].final) {
        Pts& P = legs_[i].path;
        const P2 e = P.back(), b = point_at(P, std::max(0.0, legs_[i].length() - 0.10));
        const double dx = e[0] - b[0], dy = e[1] - b[1], n = std::max(1e-6, std::hypot(dx, dy));
        Pts ext;
        double deg = 0;
        if (!exit_path(e, std::atan2(dy, dx), ext, deg)) {
          fail(fmt("출구 직진 %.1f m: 오른쪽으로 25° 까지 비껴도 몸 여유 %.0f cm 가 안 됨 → exit_len 줄이기", p_.exit_len, p_.exit_margin * 100));
          return {0, 0};
        }
        P.insert(P.end(), ext.begin(), ext.end());
        if (legs_[i].vcap.size()) legs_[i].vcap.resize(P.size(), 0.0);
        say_("🚪", fmt("출구: 관문에서 %.1f m 더 곧게 (L2 방향 %+.0f°, 몸 여유 %.0f cm 이상) 가서 섬 (Nav2 로 넘김)", p_.exit_len, deg, p_.exit_margin * 100));
        break;
      }
  }  // 칸 길로 바로 시작하는 짧은 시험 길은 합류 없음
  goto_(St::Turn, t);
  return {0, 0};
}

// 이어 가기 (12-22): 저장한 자리 주변 ±start_xy·±start_th 에서 찾고 → 가장 가까운 구간·지점 → 거기서 이어 감
bool Docker::try_resume(double t, const Pose& odom, const Pts& P) {
  const ResumePt r = *resume_;
  auto [g, sc] = coarse(P, map_, r.pose, p_.start_xy, 0.05, p_.start_th);
  IcpRes res = locate(P, map_, g);
  if (dump_) dump_("resume", P, g, res);
  if (!res.valid || sc < p_.start_score || res.inlier < p_.fix_inlier || res.rms > p_.fix_rms) {
    say_("↪️", res.valid ? fmt("이어 가기: 멈춘 자리 주변에서 못 찾음 (겹침 %.0f%%) → 입구에서 처음부터", res.inlier * 100)
                         : std::string("이어 가기: 멈춘 자리 주변에서 못 찾음 → 입구에서 처음부터"));
    return false;
  }
  // 멈춘 구간부터 (한 구간 앞까지) 가장 가까운 구간: 길 안(앞뒤 5 cm 여유)이고 옆이 가장 작은 곳
  int best = -1;
  double bv = 1e9, bu = 0;
  for (int i = std::max(0, r.leg - 1); i < static_cast<int>(legs_.size()); ++i) {
    const Along a = along(legs_[i].path, res.pose.x, res.pose.y);
    if (a.s < -0.05 || a.s > legs_[i].length() + 0.05) continue;
    if (std::abs(a.lat) < bv) {
      bv = std::abs(a.lat);
      best = i;
      bu = a.s;
    }
  }
  if (best < 0 || bv > p_.resume_lat) {
    fail(fmt("이어 가기: 길에서 옆으로 %.0f cm 벗어난 자리 (기준 %.0f cm) → 입구로 빼고 다시", bv * 100, p_.resume_lat * 100));
    return true;
  }
  T_ = compose(res.pose, inverse(odom));
  has_T_ = true;
  leg_ = best;
  const double L = legs_[best].length();
  if (bu < 0.05) {  // 구간 시작(꺾는 점·관문 앞)에 섬 → 예전처럼 돌고 서서 맞춤 (관문 검사 포함)
    say_("↪️", fmt("이어 가기: %s 시작에서 (옆 %+.1f cm, 겹침 %.0f%%)", legs_[best].name.c_str(), bv * 100, res.inlier * 100));
    goto_(St::Turn, t);
    return true;
  }
  const double h = heading_at(legs_[best].path, std::min(L, bu + p_.look));
  const double herr = wrap(res.pose.th - h);
  if (std::abs(herr) > p_.resume_turn) {
    fail(fmt("이어 가기: %s 중간에서 길 방향과 %+.0f° 틀어짐 (기준 %.0f°) → 좁은 곳에서 돌지 않음, 입구로 빼고 다시", legs_[best].name.c_str(),
             herr / DEG, p_.resume_turn / DEG));
    return true;
  }
  say_("↪️", fmt("이어 가기: %s %.0f%% 지점에서 (옆 %+.1f cm, 방향 %+.1f°, 겹침 %.0f%%)", legs_[best].name.c_str(), 100 * bu / std::max(1e-6, L),
                 bv * 100, herr / DEG, res.inlier * 100));
  resume_mid_ = true;
  resume_h_ = h;
  goto_(St::Turn, t);
  return true;
}

std::optional<Docker::ResumePt> Docker::resume_point() const {
  if (ok_ || !has_T_ || p_.undock || p_.transit || !has_raw_) return std::nullopt;  // 성공 전에 섬 (실패·Ctrl+C 둘 다)
  return ResumePt{compose(T_, c_last_), leg_};
}

bool Docker::body_hits(const Pts& jp, double margin) const {
  const Pts fw = apply_pose(final_, fpts_raw_);  // 칸 판 (사람 뺀 지도에는 없음, 12-17)
  for (size_t i = 0; i < jp.size(); ++i) {
    const double th = heading_at(jp, std::min(0.02 * i, 0.02 * (jp.size() - 1)));
    const double c = std::cos(th), s = std::sin(th);
    int hit = 0;
    for (const Pts* set : {&map_pts_, &fw})
      for (const auto& q : *set) {
        const double dx = q[0] - jp[i][0], dy = q[1] - jp[i][1];
        if (std::abs(dx) > 1.0 || std::abs(dy) > 1.0) continue;
        const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
        if (std::abs(lx) < HALF_L + margin && std::abs(ly) < HALF_W + margin) ++hit;
      }
    if (hit >= 2) return true;
  }
  return false;
}

// 출구 직진: L2 방향(dir) 부터 오른쪽으로 5° 씩 (최대 25°) 비껴 몸 여유 exit_margin 이 되는 첫 방향
bool Docker::exit_path(const P2& g, double dir, Pts& out, double& used_deg) {
  for (int k = 0; k <= 5; ++k) {
    const double h = dir - k * 5.0 * DEG;
    out.clear();
    for (double d = 0.02; d <= p_.exit_len + 1e-9; d += 0.02) out.push_back({g[0] + std::cos(h) * d, g[1] + std::sin(h) * d});
    if (!body_hits(out, p_.exit_margin)) {
      used_deg = -k * 5.0;
      return true;
    }
  }
  return false;
}

// 대기 자리에서 가르친 길로 붙는 곡선 (3차 Hermite): 지금 자리·방향 → join 앞 길 위 점·그 방향.
// 몸 상자(0.70×0.60 + join_margin)가 지도 점에 닿으면 안 감 (재시도 없이 멈춤). 넓은 곳에서만 쓰는 이유: 녹화 시작 = 통로 밖
bool Docker::join(const Pose& p0) {
  Leg& g = legs_[0];
  const Along a = along(g.path, p0.x, p0.y);
  const double L = g.length();
  const double dth0 = wrap(p0.th - heading_at(g.path, std::max(0.0, a.s)));
  // 붙는 점은 길이 아직 곧은 곳 (12-17 12:10 실기: 0.6 m 앞이 1번 코너 시작이라 붙자마자 꺾임 → 입구 검사에서 방향 −4.7°)
  auto cdir = [&](double x) {
    x = std::min(std::max(x, 0.06), std::max(0.06, L - 0.06));
    const P2 p = point_at(g.path, x - 0.06), q = point_at(g.path, std::min(L, x + 0.06));
    return std::atan2(q[1] - p[1], q[0] - p[0]);
  };
  const double s0 = std::max(0.0, a.s);
  double straight = s0;
  while (straight < L - 0.1 && std::abs(wrap(cdir(straight + 0.02) - cdir(s0 + 0.06))) < 3.0 * DEG) straight += 0.02;
  const double len = std::min({std::max(p_.join_len, 4.0 * std::abs(a.lat)), 1.2, L - 0.2, std::max(0.3, straight - 0.05 - s0)});
  const double sm = std::min(s0 + len, L - 0.1);
  const P2 pm = point_at(g.path, sm);
  const double hm = heading_at(g.path, sm);
  const double chord = std::hypot(pm[0] - p0.x, pm[1] - p0.y);
  const double hc = std::atan2(pm[1] - p0.y, pm[0] - p0.x);
  // 몸 방향이 붙을 점 쪽과 join_turn 넘게 다르면 제자리에서 그쪽을 먼저 봄 (12-17 15:03 실기: 14° 로 곡선 합류 → 입구에서 −5.7° 로 아직 돌던 중)
  const double h0 = std::abs(wrap(p0.th - hc)) > p_.join_turn ? hc : p0.th;
  Pts jp;
  const int n = std::max(2, static_cast<int>(chord / 0.02));
  for (int i = 0; i < n; ++i) {
    const double u = static_cast<double>(i) / n, u2 = u * u, u3 = u2 * u;
    const double a0 = 2 * u3 - 3 * u2 + 1, b0 = u3 - 2 * u2 + u, a1 = -2 * u3 + 3 * u2, b1 = u3 - u2;
    jp.push_back({a0 * p0.x + b0 * chord * std::cos(h0) + a1 * pm[0] + b1 * chord * std::cos(hm),
                  a0 * p0.y + b0 * chord * std::sin(h0) + a1 * pm[1] + b1 * chord * std::sin(hm)});
  }
  if (body_hits(jp, p_.join_margin)) {  // 몸 여유 (지도)
    fail(fmt("대기 자리에서 길로 붙는 곡선에서 몸이 지도 벽에 닿음 (길에서 옆 %+.0f cm, 방향 %+.0f°) → 통로 밖 넓은 곳(녹화 시작 자리)에 두기",
             a.lat * 100, dth0 / DEG));
    return false;
  }
  // 새 0 번 구간 = 합류 곡선 + 길의 sm 뒤
  Pts np = jp;
  std::vector<double> nv(jp.size(), 0.0);
  double acc = 0;
  for (size_t i = 0; i < g.path.size(); ++i) {
    if (i) acc += std::hypot(g.path[i][0] - g.path[i - 1][0], g.path[i][1] - g.path[i - 1][1]);
    if (acc >= sm - 1e-6) {
      if (np.empty() || std::hypot(g.path[i][0] - np.back()[0], g.path[i][1] - np.back()[1]) > 0.005) {
        np.push_back(g.path[i]);
        nv.push_back(g.vcap.empty() ? 0.0 : g.vcap[i]);
      }
    }
  }
  if (std::hypot(np.back()[0] - pm[0], np.back()[1] - pm[1]) < 1e-9 && np.size() == jp.size()) np.push_back(pm);
  double jl = 0;
  for (size_t i = 1; i < jp.size(); ++i) jl += std::hypot(jp[i][0] - jp[i - 1][0], jp[i][1] - jp[i - 1][1]);
  jl += std::hypot(pm[0] - jp.back()[0], pm[1] - jp.back()[1]);
  g.path = np;
  g.vcap = nv;
  join_end_ = jl;
  say_("↪", fmt("길에 붙기: 지금 길에서 옆 %+.1f cm, 방향 %+.1f° → %.2f m 곡선으로 붙음", a.lat * 100, dth0 / DEG, jl));
  return true;
}

std::array<double, 2> Docker::st_turn(double t, const Pose& odom, const Pts* pts) {
  const double H = resume_mid_ ? resume_h_ : legs_[leg_].start_heading();
  const Pose pm = compose(T_, odom);
  if (!has_turn_tgt_) {  // 회전 시작: odom 으로 얼마 돌지 (실제가 odom 보다 turn_scale 배 더 돎)
    turn_tgt_ = wrap(odom.th + wrap(H - pm.th) * p_.drive_yaw_scale / p_.turn_scale);  // odom 은 이미 drive_yaw_scale 로 고침
    has_turn_tgt_ = true;
  }
  const double err = wrap(turn_tgt_ - odom.th);
  if (pts && std::abs(err) > 1.0 * DEG) {  // 도는 동안에도 매 스캔 (사람이 들어오면 멈춤, 라이다 잡음·가림으로 ±3 cm 흔들려 6 cm 줄면)
    const double g = turn_gap(*pts);
    if (turn_gap0_ < -0.5) turn_gap0_ = g;
    if (g < p_.turn_room || g < turn_gap0_ - 0.06)
      return fail(fmt("%s 앞에서 돌 때 몸 원 안 여유 %.2f m (처음 %.2f) → 멈춤", legs_[leg_].name.c_str(), g, turn_gap0_));
  }
  if (std::abs(err) < 0.25 * DEG + std::abs(w_prev_) * 0.15) {  // 서는 데 0.15 초 더 돎 (12-17: 2.3° 고치려다 4.4° 돎)
    turn_gap0_ = -1;
    has_turn_tgt_ = false;
    if (resume_mid_) {  // 구간 중간에서 이어 감: 서서 맞추는 곳(꺾는 점)이 아니므로 바로 달림 (달리며 겹치기가 고침)
      resume_mid_ = false;
      rejects_ = 0;
      goto_(St::Drive, t);
    } else if (legs_[leg_].fix) {
      goto_(St::Fix, t);
    } else {  // 작은 꺾임: 서서 맞추지 않고 바로 감 (사람이 키보드로 돌고 곧게 가던 곳)
      rejects_ = 0;
      goto_(St::Drive, t);
    }
    return {0, 0};
  }
  if (t - t0_ > 40.0) return fail("회전 시간 초과");
  double w = clamp(1.5 * err, -p_.turn_speed, p_.turn_speed);
  if (std::abs(w) < p_.turn_min) w = std::copysign(p_.turn_min, err);
  w = clamp(w, w_prev_ - 0.04, w_prev_ + 0.04);
  w_prev_ = w;
  return {0, w};
}

std::array<double, 2> Docker::st_fix(double t, const Pose& odom, const Pts* pts) {
  Pts P;
  if (!collect(pts, legs_[leg_].gate ? std::max(p_.fix_scans, 5) : p_.fix_scans, P, legs_[leg_].name)) return {0, 0};  // 관문은 5장
  IcpRes res = locate(P, map_, compose(T_, odom));
  if (res.valid) {  // 방향은 마커와 섞고, 그 방향으로 앞뒤·옆만 다시 (D136)
    std::string info;
    double mw = 0;
    const double h = fuse_heading(legs_[leg_].name, res.pose.th, info, mw);
    if (mw > 0) {
      IcpRes r2 = locate(P, map_, {res.pose.x, res.pose.y, h}, 3.0, 2, true);
      if (r2.valid && r2.rms <= p_.fix_rms) res = r2;
    }
    if (!mk_.empty()) say_("🧭", legs_[leg_].name + " 방향: " + info);
    if (legs_[leg_].gate) {
      gate_key_.clear();
      gate_w_ = mw;
      for (const auto& kv : marker_ref)
        if (kv.first.rfind(legs_[leg_].name + ":", 0) == 0) gate_key_ = kv.first;
    }
  }
  if (dump_) dump_("fix_" + legs_[leg_].name, P, compose(T_, odom), res);
  const std::string& name = legs_[leg_].name;
  if (!res.valid || res.inlier < p_.fix_inlier || res.rms > p_.fix_rms) {
    const std::string why = !res.valid ? "점 모자람" : fmt("겹침 %.0f%% (기준 %.0f%%), %.0f mm", res.inlier * 100, p_.fix_inlier * 100, res.rms * 1000);
    return fail(name + " 앞 위치 겹치기를 못 믿음 (" + why + ") → 사람·물건 비키고 다시");
  }
  T_ = compose(res.pose, inverse(odom));
  double U, V, H, L;
  lane(leg_, res.pose, U, V, H, L);
  H = legs_[leg_].start_heading();
  const double herr = wrap(res.pose.th - H);
  say_("📍", fmt("%s 출발 전: 선에서 옆 %+.1f cm, 방향 %+.2f°, 앞 %+.1f cm (겹침 %.0f%%)", name.c_str(), V * 100, herr / DEG,
                 U * 100, res.inlier * 100));
  if (std::abs(herr) > (legs_[leg_].gate ? p_.head_tol : std::max(p_.head_tol, p_.head_tol_mid)) && turns_ < p_.reheading) {  // 칸 밖, 한 번만
    ++turns_;
    goto_(St::Turn, t);
    return {0, 0};
  }
  turns_ = 0;
  if (legs_[leg_].gate) {
    if (std::abs(V) > p_.gate_lat || std::abs(herr) > p_.gate_head)
      return fail(fmt("칸 앞 관문: 옆 %+.1f cm / 방향 %+.1f° → 칸에 안 들어감", V * 100, herr / DEG));
    say_("🚪", "칸 앞 관문 통과");
  }
  rejects_ = 0;
  goto_(St::Drive, t);
  return {0, 0};
}

std::optional<LiveReq> Docker::live_request(double t, const Pose& odom_at_scan) {
  if (st_ != St::Drive || !has_T_ || t - live_t_ < p_.live_period) return std::nullopt;
  live_t_ = t;
  const Pose pm = pose_m(odom_at_scan);
  double U, V, H, L;
  lane(leg_, pm, U, V, H, L);
  if (legs_[leg_].final && L - U < p_.final_near) return LiveReq{compose(inverse(final_), pm), true};
  return LiveReq{pm, false};
}

void Docker::reject(bool final) {
  if (final) return;  // 칸 끝은 못 믿으면 안 고치고 odom 그대로 (멈출 이유는 아님)
  ++rejects_;
  if (rejects_ >= p_.live_reject_max) fail(fmt("달리며 위치 고치기가 %d번 연달아 안 맞음 → 위치를 잃었을 수 있어 멈춤", rejects_));
}

void Docker::live_result(const IcpRes& res, bool final, const Pose& raw_at_scan) {
  if (st_ != St::Drive || has_result_) return;
  const Pose odom_at_scan = corr(raw_at_scan);  // 바퀴 odom → 고친 odom
  const Pose now = compose(T_, odom_at_scan);
  if (final) {
    double U, V, H, L;
    lane(leg_, now, U, V, H, L);
    if (L - U < p_.final_freeze) return;
  }
  const double lim = final ? p_.final_inlier : p_.live_inlier;
  if (!res.valid || res.inlier < lim || res.rms > p_.fix_rms) return reject(final);
  const Pose pose = final ? compose(final_, res.pose) : res.pose;
  const double jl = final ? p_.final_jump : p_.live_jump, jt = final ? p_.final_jump_th : p_.live_jump_th;
  if (std::hypot(pose.x - now.x, pose.y - now.y) > jl || std::abs(wrap(pose.th - now.th)) > jt) {
    // 최종 30장: 한 번 튄 값은 버리되, 연달아 3번 같은 쪽으로 같게 (1 cm·0.5° 안) 나오면 지도와 칸이 그만큼 어긋난 것 → 받아들임 (12-17 12:50)
    const Pose d = compose(inverse(now), pose);
    if (!final || std::hypot(d.x, d.y) > p_.final_jump_max || std::abs(d.th) > jt) {
      fcand_.clear();
      return reject(final);
    }
    fcand_.push_back(d);
    if (fcand_.size() > 3) fcand_.erase(fcand_.begin());
    bool same = fcand_.size() == 3;
    for (const auto& c : fcand_)
      if (std::hypot(c.x - d.x, c.y - d.y) > 0.01 || std::abs(wrap(c.th - d.th)) > 0.5 * DEG) same = false;
    if (!same) return reject(final);
    say_("🎯", fmt("칸 기준(최종 30장)이 연달아 앞 %+.1f cm·왼 %+.1f cm 어긋남 → 받아들임", d.x * 100, d.y * 100));
    fcand_.clear();
  } else {
    fcand_.clear();
  }
  rejects_ = 0;
  if (legs_[leg_].final) {  // 칸 길: 앞뒤·옆은 고치고, 방향은 최종 30장 기준일 때만 아주 조금 (15%) — 칸 안 흔들림 막기
    const double th = final ? wrap(now.th + 0.15 * wrap(pose.th - now.th)) : now.th;
    T_ = blend(T_, compose({pose.x, pose.y, th}, inverse(odom_at_scan)), final ? 0.7 : p_.live_gain);
    return;
  }
  T_ = blend(T_, compose(pose, inverse(odom_at_scan)), final ? 0.7 : p_.live_gain);
}

std::array<double, 2> Docker::st_drive(double t, const Pose& odom, const Pts* pts) {
  const Pose pm = compose(T_, odom);
  double U, V, H, L;
  lane(leg_, pm, U, V, H, L);
  const bool final = legs_[leg_].final;
  if (pts && front_gap(*pts) < front_stop_) return fail(fmt("앞 %.2f m 에 뭐가 있음", front_gap(*pts)));
  // 끝 지남: 끝 점을 끝 방향으로 지나면 끝 (길 끝이 뒤로 꺾여 U 가 L 에 못 닿으면 계속 기어감, 12-17 13:12 실기)
  bool passed = false;
  {
    const Pts& P = legs_[leg_].path;
    if (P.size() >= 2) {
      const P2 e = P.back(), b = point_at(P, std::max(0.0, L - 0.10));
      const double ex = e[0] - b[0], ey = e[1] - b[1], n = std::hypot(ex, ey);
      if (n > 1e-3) passed = ((pm.x - e[0]) * ex + (pm.y - e[1]) * ey) / n > -0.002 - p_.stop_lead;
    }
  }
  if (U >= L - p_.stop_lead - 0.002 || passed) {
    say_("✅", fmt("%s 끝: 옆 %+.1f cm, 방향 %+.2f°", legs_[leg_].name.c_str(), V * 100, wrap(pm.th - H) / DEG));
    end_lat_ = V;
    end_head_ = wrap(pm.th - H);
    if (final) {
      goto_(St::Final, t);
    } else if (p_.undock && leg_ + 1 >= static_cast<int>(legs_.size())) {  // 언도킹 출구 끝
      has_result_ = true;
      ok_ = true;
      text_ = fmt("언도킹 출구 도착 지도 (%.3f, %.3f, %.1f°) — 여기서 Nav2 로", pm.x, pm.y, pm.th / DEG);
      say_("🏁", text_);
      return {0, 0};
    } else if (p_.transit && legs_[leg_ + 1].final) {  // 관문 앞까지만 (작업장 쪽 길 가르치기)
      has_result_ = true;
      ok_ = true;
      text_ = fmt("출구 도착 (transit) 지도 (%.3f, %.3f, %.1f°) — 여기서 Nav2 로", pm.x, pm.y, pm.th / DEG);
      say_("🏁", text_);
      return {0, 0};
    } else {
      ++leg_;
      goto_(legs_[leg_].turn ? St::Turn : St::Fix, t);
    }
    return {0, 0};
  }
  if (t - t0_ > 120.0) return fail("달리기 시간 초과");
  if (leg_ == 0 && join_end_ > 0 && U >= join_end_) {  // 합류 끝 = 통로 들어가기 전 검사 (넓은 곳에서 멈춤)
    const P2 ha = point_at(legs_[0].path, std::max(0.0, U - 0.06)), hb = point_at(legs_[0].path, U + 0.06);
    const double he = wrap(pm.th - std::atan2(hb[1] - ha[1], hb[0] - ha[0]));  // 길 점 지그재그 거른 방향
    if (std::abs(V) > p_.entry_lat || std::abs(he) > p_.entry_head)
      return fail(fmt("통로 들어가기 전: 길에서 옆 %+.1f cm, 방향 %+.1f° → 안 들어감", V * 100, he / DEG));
    say_("🚪", fmt("통로 입구 통과: 옆 %+.1f cm, 방향 %+.1f°", V * 100, he / DEG));
    join_end_ = -1;
  }
  std::array<double, 2> c;
  const double rem = L - p_.stop_lead - U;
  const double vmax = final ? p_.speed_d : p_.speed;
  // 서는 곳(구간 끝)은 decel_stop 으로 스르륵 (12-17 13:34 실기: 0.25 → 0 을 0.6 초에 뚝 섬)
  c[0] = std::max(0.0, std::min({vmax, v_prev_ + p_.accel * p_.dt, 0.015 + std::sqrt(2.0 * p_.decel_stop * std::max(0.0, L - U))}));
  if (final) c[0] = std::min(c[0], 0.012 + 0.4 * std::max(0.0, rem));  // 길게 감속, 끝에서 0.012 m/s 로 섬
  {  // 굽은 곳: 앞 0.6 m 안 곡률마다 v ≤ curve_w/κ, 그 곳까지 decel 로 미리 줄임 (곡선 들어가며 뚝 줄지 않게, 12-17 13:34: 곡선을 0.25·회전 한도로 돎)
    const auto& lg = legs_[leg_];
    const double s0 = std::max(0.0, U);
    auto cdir = [&](double x) {
      x = std::min(std::max(x, 0.06), std::max(0.06, L - 0.06));
      const P2 pa = point_at(lg.path, x - 0.06), pb = point_at(lg.path, std::min(L, x + 0.06));
      return std::atan2(pb[1] - pa[1], pb[0] - pa[0]);
    };
    for (double ds = 0; ds <= 0.6 && s0 + ds <= L; ds += 0.05) {
      const double x = s0 + ds;
      const double kap = std::abs(wrap(cdir(x + 0.10) - cdir(x - 0.10))) / 0.20;
      double vc = kap > 1e-3 ? std::max(0.05, p_.curve_w / kap) : vmax;
      if (p_.use_vcap && !lg.vcap.empty()) {
        const Along a0 = along(lg.path, point_at(lg.path, x)[0], point_at(lg.path, x)[1]);
        double acc = 0;
        for (size_t i = 1; i < lg.path.size(); ++i) {
          acc += std::hypot(lg.path[i][0] - lg.path[i - 1][0], lg.path[i][1] - lg.path[i - 1][1]);
          if (std::abs(acc - a0.s) < 0.03 && lg.vcap[i] > 0) vc = std::min(vc, lg.vcap[i]);
        }
      }
      c[0] = std::min(c[0], std::sqrt(vc * vc + 2.0 * p_.decel * ds));
    }
  }
  if (final && pts && wall_ref_.ok && L - U < 1.0) {  // 칸 벽이 앞·옆에 보이면 옆 어긋남은 벽으로 (지도·최종 30장 차이 5 cm, 12-17 10:38)
    // 칸 벽 = 최종 자리 기준 뒤 0.6 m ~ 앞 벽 10 cm 앞 → 지금 로봇 기준으로 옮긴 창
    const double r = L - U;
    const Walls w = pocket_walls(*pts, std::max(-0.30, r - 0.60), r + front_gap_ + HALF_L - 0.10);
    const double d = wall_ref_.offset - w.offset;  // + = 칸 가운데선(최종 자리)보다 왼쪽
    // 양쪽 벽 거리가 최종 30장 때와 6 cm 안이어야 칸 벽 (다른 것을 벽으로 본 것은 안 씀)
    if (w.ok && std::abs(d) < 0.08 && std::abs(w.left - wall_ref_.left) < 0.06 && std::abs(w.right - wall_ref_.right) < 0.06) {
      if (!has_wall_d_) wall_s0_ = U;
      wall_d_ = has_wall_d_ ? wall_d_ + 0.3 * (d - wall_d_) : d;
      has_wall_d_ = true;
    }
  }
  if (final && has_wall_d_) {  // 처음 본 뒤 wall_ramp 동안 천천히 벽 값으로 (한 번에 바꾸면 꺾임)
    const double g = p_.wall_gain * std::min(1.0, (U - wall_s0_) / std::max(1e-3, p_.wall_ramp));
    V = g * wall_d_ + (1 - g) * V;
  }
  if (final && L - U < p_.pocket_len) {
    // 칸 안 (끝 pocket_len) = 그 방향을 믿고 곧게 (사용자 12-17): 길 방향만 지키고 옆은 1° 까지만 (끝 15 cm 는 방향만).
    // 12-17 10:01 실기: 칸 안에서 길 따라 조향하다 ±6° 흔들림 → 없앰
    const double steer = rem > p_.straight_end ? clamp(-std::atan(1.5 * V), -1.0 * DEG, 1.0 * DEG) : 0.0;
    c[1] = clamp(2.5 * wrap(H + steer - pm.th), -0.08, 0.08);
    v_prev_ = c[0];
    if (std::abs(V) > 0.06) return fail(fmt("칸 길에서 옆으로 %+.0f cm → 멈춤", V * 100));
    return c;
  } else {
    // 사람 길 따라가기: 곡률 미리 넣기 + 방향·옆 되먹임 (12-17 11:23 실기: pure pursuit 만으로 곡선 6~9° 늦음, 곧은 길 ±5~7°)
    const auto& P = legs_[leg_].path;
    const double s0 = std::max(0.0, U);
    const double sf = s0 + c[0] * p_.ff_lag;  // 바퀴가 늦게 따라오는 만큼 조금 앞 곡률
    // 길 점이 2 cm 마다 ±7° 지그재그 (2번 곡선 시작) → 방향은 ±6 cm 현, 곡률은 ±12 cm 현 방향 차로 (잡음 거름)
    auto dir = [&](double x) {  // 구간 끝에서도 현 길이 12 cm 유지 (짧으면 방향 0 이 나옴)
      x = std::min(std::max(x, 0.06), std::max(0.06, L - 0.06));
      const P2 a = point_at(P, x - 0.06), b = point_at(P, std::min(L, x + 0.06));
      return std::atan2(b[1] - a[1], b[0] - a[0]);
    };
    const double kap = wrap(dir(sf + 0.12) - dir(sf - 0.12)) / 0.24;
    const double hd = dir(s0) - std::atan(p_.k_lat * V);  // + V = 길 왼쪽 → 오른쪽으로
    c[1] = clamp(c[0] * kap + p_.k_head * wrap(hd - pm.th), -p_.w_max, p_.w_max);
  }
  if (c[0] < 0.03) c[1] *= std::max(c[0], 0.0) / 0.03;
  if (std::abs(V) > 0.10) return fail(fmt("%s: 길에서 옆으로 %+.0f cm 벗어남 (사람이 안 지나간 곳) → 멈춤", legs_[leg_].name.c_str(), V * 100));
  v_prev_ = c[0];
  return c;
}

// ---------- 언도킹 (12-17) ----------
// 칸(최종 자리 = 충전·home) 에서: 최종 30장으로 자리 찾기 → 칸 직선을 거꾸로 관문까지 뒤로 곧게 (칸 안 회전 없음)
// → 관문에서 L2 방향으로 제자리 회전 → 서서 맞춤 → exit_len 직진 → 끝 (Nav2 로)
std::array<double, 2> Docker::st_undock_start(double t, const Pose& odom, const Pts* pts) {
  Pts P;
  if (!collect(pts, p_.final_scans, P, "undock")) return {0, 0};
  IcpRes res = locate(P, fref_, {0, 0, 0}, 3.0, 3);
  if (dump_) dump_("undock", P, {0, 0, 0}, res);
  if (!res.valid || res.inlier < p_.final_inlier || res.rms > p_.fix_rms || std::hypot(res.pose.x, res.pose.y) > 0.10 ||
      std::abs(res.pose.th) > 6.0 * DEG) {
    const std::string why = !res.valid ? "점 모자람" : fmt("겹침 %.0f%%, %.0f mm, 칸 기준 앞 %+.1f cm 왼 %+.1f cm %+.1f°", res.inlier * 100,
                                                     res.rms * 1000, res.pose.x * 100, res.pose.y * 100, res.pose.th / DEG);
    return fail("칸(충전 자리)에서 자리를 못 찾음 (" + why + ") → 칸 안에 있을 때만 언도킹");
  }
  const Pose pm = compose(final_, res.pose);
  T_ = compose(pm, inverse(odom));
  has_T_ = true;
  int fi = -1;
  for (size_t i = 0; i < legs_.size(); ++i)
    if (legs_[i].final) fi = static_cast<int>(i);
  if (fi < 1) return fail("길에 칸 직선·그 앞 구간이 없음");
  const Pts& Q = legs_[fi].path;  // 관문 → 칸
  back_path_.assign(Q.rbegin(), Q.rend());
  // 12-19 16:32 실기: 칸 안에서 칸 직선보다 4~6 cm 옆에 서 있으면 (손으로 넣었거나 도킹이 옆으로 끝남) 뒤로 가자마자 '옆 6 cm 멈춤'.
  // 칸 안은 지금 선 자리 그대로 곧게 빠지는 게 가장 안전 (지금 자리 = 벽에 안 닿는 자리) → 뒤로 갈 길 전체를 지금 옆 차이만큼 나란히 옮김
  {
    const Along a0 = along(back_path_, pm.x, pm.y);
    const P2 f = back_path_.front(), l = back_path_.back();
    const double len = std::max(1e-6, std::hypot(l[0] - f[0], l[1] - f[1]));
    const double nx = -(l[1] - f[1]) / len, ny = (l[0] - f[0]) / len;  // 길 왼쪽
    for (auto& q : back_path_) q = {q[0] + nx * a0.lat, q[1] + ny * a0.lat};
    if (std::abs(a0.lat) > 0.01) say_("↔️", fmt("칸 직선에서 %+.1f cm 옆 → 그 자리에서 나란히 곧게 뒤로", a0.lat * 100));
  }
  back_path_.front() = {pm.x, pm.y};  // 지금 자리에서
  const Pts& PL = legs_[fi - 1].path;
  const P2 e = Q.front(), b = point_at(PL, std::max(0.0, legs_[fi - 1].length() - 0.10)), a = PL.back();
  double dx = a[0] - b[0], dy = a[1] - b[1];
  const double n = std::max(1e-6, std::hypot(dx, dy));
  dx /= n;
  dy /= n;
  Leg X;
  X.name = "X";
  double deg = 0;
  Pts ext;
  if (!exit_path(e, std::atan2(dy, dx), ext, deg))
    return fail(fmt("출구 직진 %.1f m: 오른쪽으로 25° 까지 비껴도 몸 여유 %.0f cm 가 안 됨", p_.exit_len, p_.exit_margin * 100));
  X.path.push_back(e);
  X.path.insert(X.path.end(), ext.begin(), ext.end());
  {  // 실제 출구 방향 (비낀 만큼)
    const double hx = X.path.back()[0] - e[0], hy = X.path.back()[1] - e[1], hn = std::hypot(hx, hy);
    dx = hx / hn;
    dy = hy / hn;
  }
  X.turn = X.fix = true;
  legs_ = {X};
  leg_ = 0;
  say_("🔋", fmt("언도킹: 칸 기준 앞 %+.1f cm 왼 %+.1f cm %+.2f° (겹침 %.0f%%) → 뒤로 %.2f m 곧게 → %.0f° 돌고 %.1f m 직진 (L2 방향 %+.0f°)",
                 res.pose.x * 100, res.pose.y * 100, res.pose.th / DEG, res.inlier * 100, std::hypot(pm.x - e[0], pm.y - e[1]),
                 wrap(std::atan2(dy, dx) - pm.th) / DEG, p_.exit_len, deg));
  goto_(St::Back, t);
  return {0, 0};
}

std::array<double, 2> Docker::st_back(double t, const Pose& odom, const Pts* pts) {
  const Pose pm = compose(T_, odom);
  const Along a = along(back_path_, pm.x, pm.y);
  double L = 0;
  for (size_t i = 1; i < back_path_.size(); ++i) L += std::hypot(back_path_[i][0] - back_path_[i - 1][0], back_path_[i][1] - back_path_[i - 1][1]);
  const double U = a.s, V = a.lat, rem = std::max(0.0, L - U);
  if (pts && back_gap(*pts, 0.02) < p_.rear_stop) return fail(fmt("뒤 %.2f m 에 뭐가 있음", back_gap(*pts, 0.02)));
  if (U >= L - 0.002) {
    say_("✅", fmt("관문까지 뒤로: 옆 %+.1f cm, 방향 %+.2f°", V * 100, wrap(pm.th - final_.th) / DEG));
    goto_(St::Turn, t);
    return {0, 0};
  }
  if (t - t0_ > 90.0) return fail("뒤로 가기 시간 초과");
  if (std::abs(V) > 0.06) return fail(fmt("칸 직선에서 옆으로 %+.0f cm → 멈춤", V * 100));
  const bool inpocket = U < p_.pocket_len;  // 칸 안은 천천히 (들어올 때와 같게)
  double v = std::min({inpocket ? p_.speed_d : p_.speed_back, v_prev_ + p_.accel * p_.dt, 0.015 + std::sqrt(2.0 * p_.decel_stop * rem)});
  v = std::max(0.0, v);
  // 뒤로 갈 때 옆 고치기 (최대 1°). V 는 길(뒤로 가는 쪽) 기준 왼쪽 = 몸의 오른쪽 → + V 를 줄이려면 몸을 오른쪽(시계)으로.
  // 12-19 16:20 실기: 부호가 거꾸로라 칸 안 4 cm 옆에서 시작하면 옆이 커져 '+6 cm 멈춤' (test UndockFromSideOffsetConverges)
  const double steer = clamp(-std::atan(1.5 * V), -1.0 * DEG, 1.0 * DEG);
  const double w = clamp(2.5 * wrap(final_.th + steer - pm.th), -0.08, 0.08);
  v_prev_ = v;
  return {-v, w};
}

std::array<double, 2> Docker::st_final(double, const Pose& odom, const Pts* pts) {
  Pts P;
  if (!collect(pts, p_.final_scans, P, "final")) return {0, 0};
  IcpRes res = locate(P, fref_, compose(inverse(final_), compose(T_, odom)), 3.0, 3);
  if (dump_) dump_("final", P, compose(inverse(final_), compose(T_, odom)), res);
  if (!res.valid || res.inlier < std::max(p_.final_inlier, p_.final_trust) || res.rms > p_.fix_rms) {
    // 12-20 15:45 실기: 칸 주변 모습이 가르칠 때와 달라 겹침 58% → 앞뒤 -6 cm 로 잘못 재고 실패 (길 끝 옆 -0.6 cm, id2 방향 정확).
    //   못 믿으면 길 끝 값(옆·방향)으로 판정. 학습(칸 자리·마커 기준값)은 안 함
    const std::string why = !res.valid ? "점 모자람" : fmt("겹침 %.0f%%, %.0f mm", res.inlier * 100, res.rms * 1000);
    has_result_ = true;
    ok_ = std::abs(end_lat_) <= p_.tol_y && std::abs(end_head_) <= p_.tol_th;
    text_ = std::string(ok_ ? "도착 " : "도착 (오차 범위 밖) ") + "(최종 겹침 낮음 " + why + " → 길 끝 값으로 판정) " +
            fmt("옆 %+.1f cm, 방향 %+.2f°", end_lat_ * 100, end_head_ / DEG);
    say_(ok_ ? "🏁" : "⚠️", text_);
    return {0, 0};
  }
  final_err_ = res.pose;
  const Pose& e = res.pose;
  ok_ = std::abs(e.x) <= p_.tol_x && std::abs(e.y) <= p_.tol_y && std::abs(e.th) <= p_.tol_th;
  has_result_ = true;
  text_ = std::string(ok_ ? "도착 " : "도착 (오차 범위 밖) ") +
          fmt("앞뒤 %+.1f cm, 옆 %+.1f cm, 방향 %+.2f° (겹침 %.0f%%)", e.x * 100, e.y * 100, e.th / DEG, res.inlier * 100);
  say_(ok_ ? "🏁" : "⚠️", text_);
  {  // 최종 자리 마커 기준값 확인·고침 (진짜 방향 = 최종 방향 + 끝 방향 오차)
    std::string info;
    double mw = 0;
    fuse_heading("final", wrap(final_.th + e.th), info, mw);
    if (mw > 0) say_("🧭", "최종 마커 확인: " + info);
    std::map<int, std::vector<double>> by;
    for (const auto& m : mk_) by[m.id].push_back(m.yaw);
    for (auto& kv : by)
      if (static_cast<int>(kv.second.size()) >= p_.marker_min) {
        auto& v = kv.second;
        std::sort(v.begin(), v.end());
        const double truth = wrap(final_.th + e.th + v[v.size() / 2]);
        const std::string key = "final:" + std::to_string(kv.first);
        const double old = marker_ref.count(key) ? marker_ref[key] : truth;
        marker_ref[key] = wrap(old + p_.marker_learn * wrap(truth - old));
      }
  }
  if (!gate_key_.empty() && gate_w_ > 0.5) {  // 관문에서 마커로 방향을 정했으면: 곧게 와서 끝 방향 오차 = 관문 방향 오차 → 기준값 고침
    const double old = marker_ref[gate_key_];
    marker_ref[gate_key_] = wrap(old + p_.marker_learn * e.th);
    say_("📚", fmt("관문 마커 기준 %s: %+.2f° → %+.2f° (끝 방향 오차 %+.2f°)", gate_key_.c_str(), old / DEG,
                   marker_ref[gate_key_] / DEG, e.th / DEG));
  }
  return {0, 0};
}

}  // namespace openarm
