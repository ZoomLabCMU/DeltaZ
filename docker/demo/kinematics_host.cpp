// Host test of the DeltaZ firmware kinematics (Arduino/DeltaZ_communication/DeltaRobot.cpp).
// Prints one CSV line per sample: x,y,z,t1,t2,t3,fx,fy,fz,servo1,servo2,servo3
// for a grid of target positions; IK -> FK round trip using the firmware's own float code.
#include <cstdio>
#include "DeltaRobot.h"

HostSerial Serial;

int main() {
  Delta d;
  d.setupMotors(9, 10, 11);
  std::printf("# goHome():\n");
  d.goHome();
  std::printf("# home FK: %.4f %.4f %.4f\n", static_cast<double>(d.x0), static_cast<double>(d.y0),
              static_cast<double>(d.z0));
  std::printf("x,y,z,t1,t2,t3,fx,fy,fz,s1,s2,s3\n");
  for (int z = -75; z <= -35; z += 5) {
    for (int x = -30; x <= 30; x += 5) {
      for (int y = -30; y <= 30; y += 5) {
        if (!d.testInWorkspace(x, y, z)) continue;
        float t1, t2, t3, fx, fy, fz;
        if (d.delta_calcInverse(x, y, z, t1, t2, t3) != 0) {
          std::printf("%d,%d,%d,nan,nan,nan,nan,nan,nan,-1,-1,-1\n", x, y, z);
          continue;
        }
        d.delta_calcForward(t1, t2, t3, fx, fy, fz);
        std::printf("%d,%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%d,%d\n", x, y, z,
                    static_cast<double>(t1), static_cast<double>(t2), static_cast<double>(t3),
                    static_cast<double>(fx), static_cast<double>(fy), static_cast<double>(fz),
                    static_cast<int>(-t1 + 90), static_cast<int>(-t2 + 90), static_cast<int>(-t3 + 90));
      }
    }
  }
  return 0;
}
