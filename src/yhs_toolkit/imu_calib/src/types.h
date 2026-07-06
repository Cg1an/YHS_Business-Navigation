#ifndef __IMU_CALIB__TYPES_H__
#define __IMU_CALIB__TYPES_H__

struct Data {
  Data() : v(0.0), t(0.0) {}
  Data(double data, double time) : v(data), t(time) {}

  double v;
  double t;
}; // struct Data

struct AccData {
  AccData() : a(0.0), t(0.0) {}
  AccData(double data, double time) : a(data), t(time) {}

  double a;
  double t;
}; // struct AccData

struct GyrData {
  GyrData() : w(0.0), t(0.0) {}
  GyrData(double data, double time) : w(data), t(time) {}

  double w;
  double t;
}; // struct GyrData

#endif // __IMU_CALIB__TYPES_H__
