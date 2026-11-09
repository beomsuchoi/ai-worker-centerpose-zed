// Isaac ROS CenterPoseVisualizer 의 DrawDetections/DrawAxes 계산을 그대로 옮긴 재현 코드
// 4.6: keypoints3d << mean, points;   5.0: row(0)=mean, block(1,0)=points
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cstdio>
#include <cstdlib>
#include <vector>
using MatrixXfRM = Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

static void draw_axes(const char * tag, const MatrixXfRM & kp, const Eigen::Matrix3f & K) {
  std::vector<Eigen::Vector3f> ax = {Eigen::Vector3f::Zero(),
    kp.block<1, 3>(3, 0) - kp.block<1, 3>(1, 0),
    kp.block<1, 3>(2, 0) - kp.block<1, 3>(1, 0),
    kp.block<1, 3>(5, 0) - kp.block<1, 3>(1, 0)};
  printf("  [%s] origin(kp row0)=(%.3f, %.3f, %.3f)\n", tag, kp(0, 0), kp(0, 1), kp(0, 2));
  const char * name[4] = {"origin", "axis1 ", "axis2 ", "axis3 "};
  for (int i = 0; i < 4; ++i) {
    Eigen::Vector3f v = ax[i].norm() == 0.0f ? Eigen::Vector3f::Zero() : Eigen::Vector3f(ax[i] / ax[i].norm() * 0.5f);
    v += kp.block<1, 3>(0, 0).transpose();
    Eigen::Vector3f pp = K * v;
    if (pp.z() != 0.0f) { pp.x() /= pp.z(); pp.y() /= pp.z(); }
    printf("    %s pixel=(%d, %d)  depth=%.2f\n", name[i], (int)pp.x(), (int)pp.y(), pp.z());
  }
}

int main(int argc, char ** argv) {
  // argv: fx fy cx cy  px py pz  qx qy qz qw  sx sy sz
  float a[14]; for (int i = 0; i < 14; ++i) a[i] = std::atof(argv[i + 1]);
  Eigen::Matrix3f K = Eigen::Matrix3f::Identity();
  K(0, 0) = a[0]; K(1, 1) = a[1]; K(0, 2) = a[2]; K(1, 2) = a[3];
  const float w = a[11], h = a[12], d = a[13];
  // cuboid3d.cpp GenerateVertices (center 0)
  float L = -w / 2, Rr = w / 2, B = -h / 2, T = h / 2, Re = -d / 2, F = d / 2;
  Eigen::Vector3f V[8] = {{L, B, Re}, {L, B, F}, {L, T, Re}, {L, T, F}, {Rr, B, Re}, {Rr, B, F}, {Rr, T, Re}, {Rr, T, F}};
  Eigen::Matrix4f P = Eigen::Matrix4f::Identity();
  P.block<3, 3>(0, 0) = Eigen::Quaternionf(a[10], a[7], a[8], a[9]).normalized().toRotationMatrix();
  P.block<3, 1>(0, 3) = Eigen::Vector3f(a[4], a[5], a[6]);
  Eigen::MatrixXf S(4, 8);
  for (int i = 0; i < 8; ++i) { S.block<3, 1>(0, i) = V[i]; S(3, i) = 1; }
  MatrixXfRM pts = (P * S).block(0, 0, 3, 8).transpose();     // Calculate3DPoints

  Eigen::Vector3f c = pts.colwise().mean().transpose();
  Eigen::Vector3f pc = K * c;
  printf("  box center (정답) pixel=(%d, %d) depth=%.2f\n", (int)(pc.x() / pc.z()), (int)(pc.y() / pc.z()), pc.z());

  {  // ---- 5.0 ----
    MatrixXfRM kp(9, 3);
    kp.row(0) = pts.colwise().mean();
    kp.block(1, 0, 8, 3) = pts;
    draw_axes("5.0 ", kp, K);
  }
  {  // ---- 4.6 (설치된 바이너리와 동일한 코드) ----
    Eigen::Vector3f points_3d_cam_mean = pts.colwise().mean().transpose();
    MatrixXfRM kp(1 + pts.rows(), pts.cols());
    kp.setConstant(-999.0f);   // 초기화 안 된 메모리 표시용 (실제 바이너리는 임의값)
    kp << points_3d_cam_mean, pts;
    draw_axes("4.6 ", kp, K);
    printf("  [4.6] keypoints3d 내용 (row-major):\n");
    for (int r = 0; r < 9; ++r) printf("     row%d: %9.3f %9.3f %9.3f\n", r, kp(r, 0), kp(r, 1), kp(r, 2));
  }
  return 0;
}
