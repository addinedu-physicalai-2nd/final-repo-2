// 아래 카메라(손 카메라) 클립 경첩 고정 쐐기 — 공구봇 12-10
// 클립의 두 판(앞판·뒷판) 사이 안쪽 각도에 끼워 경첩이 못 움직이게 함. 순간접착제로 두 판에 붙임 (케이블타이 구멍은 tie_holes 로 켬).
// 쓰는 법: 아래 값만 재서 바꾼 뒤 F6(렌더) → STL 내보내기.
//   angle    : 두 판이 벌어진 각도 [도] (카메라를 원하는 각도에 둔 상태에서 각도기·휴대폰 각도계로 잼)
//   width    : 클립 판의 폭 [mm] (경첩 축 방향)
//   leg      : 경첩 축에서 판 끝까지 길이 [mm] (짧은 판 기준, 조금 짧게)
//   hinge_r  : 경첩 축(둥근 부분) 반지름 [mm] + 여유는 clear 로
// 출력: PLA/PETG, 노즐 0.4, 층 0.2, 벽 3줄, 채움 40% 이상, 서포트 없음 (삼각형 면을 바닥에)

angle   = 45;    // [도]
width   = 34;    // [mm]
leg     = 32;    // [mm]
hinge_r = 4.5;    // [mm]
clear   = 1.2;   // 경첩 축 둘레 여유 [mm]
tie_w   = 5.2;   // 케이블타이 폭 4.8mm 용 구멍 [mm]
tie_h   = 2.4;   // 케이블타이 두께 구멍 [mm]
tie_in  = 2.2;   // 면에서 구멍까지 살 두께 [mm]
chamfer = 0.8;
frame   = 3.0;   // 속 비우기: 세 변 두께 [mm] (0 = 꽉 찬 쐐기). 빨리·필라멘트 적게
tie_holes = false; // 케이블타이 구멍 (12-10: 순간접착제로 붙이므로 끔)

module tri2d() {
  polygon([[0,0], [leg,0], [leg*cos(angle), leg*sin(angle)]]);
}

module tie_hole(a, d) {
  // 판 면(각도 a)에서 tie_in 안쪽, 축에서 d 만큼 떨어진 곳에 폭 방향으로 뚫린 구멍
  rotate([0,0,a]) translate([d - tie_w/2, (a==0 ? 1 : -1)*(tie_in) + (a==0 ? 0 : -tie_h), -1])
    cube([tie_w, tie_h, width + 2]);
}

difference() {
  linear_extrude(height = width) tri2d();
  if (frame > 0) translate([0,0,-1]) linear_extrude(height = width + 2) offset(delta = -frame) tri2d();
  translate([0,0,-1]) cylinder(r = hinge_r + clear, h = width + 2, $fn = 64);   // 경첩 축 자리
  if (tie_holes) for (d = [leg*0.47, leg*0.72]) {   // 45° 처럼 좁으면 구멍끼리·빗면과 살이 얇아지지 않게
    tie_hole(0, d);
    tie_hole(angle, d);
  }
}
