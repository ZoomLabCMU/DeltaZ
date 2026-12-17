// Host-side Servo stub: records the last commanded angle instead of driving a pin.
#pragma once
class Servo {
 public:
  void attach(int p) { pin = p; }
  void write(int a) { angle = a; }
  int read() const { return angle; }
  int pin = -1;
  int angle = 90;
};
