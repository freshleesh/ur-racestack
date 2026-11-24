// Stand-in for the few OpenCV calls grid_filter.cpp makes. imread returns the bytes that real
// cv2.imread(path, IMREAD_GRAYSCALE) produced (written by gen_perception_fixtures.py), and erode
// is a direct implementation of the rectangular case. gen_perception_fixtures.py compares this
// erode's output with real cv2.erode, so the stub's correctness is itself checked.
#pragma once
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
namespace cv {
typedef unsigned char uchar_;
struct Point { int x, y; Point(int a, int b) : x(a), y(b) {} };
struct Point2d { double x, y; Point2d(double a = 0, double b = 0) : x(a), y(b) {} };
struct Size { int width, height; Size(int w = 0, int h = 0) : width(w), height(h) {} };
struct Scalar { explicit Scalar(double) {} };
enum { MORPH_RECT = 0, IMREAD_GRAYSCALE = 0 };
class Mat {
 public:
  int rows{0}, cols{0};
  std::vector<unsigned char> data;
  bool empty() const { return data.empty(); }
  template <class T> T &at(int y, int x) { return data[static_cast<size_t>(y) * cols + x]; }
};
inline Mat getStructuringElement(int, Size s) { Mat m; m.rows = s.height; m.cols = s.width; m.data.assign(1, 1); return m; }
inline Mat imread(const std::string &, int) {
  Mat m;
  const char *path = std::getenv("CV_STUB_GRAY");
  FILE *f = path ? std::fopen(path, "rb") : nullptr;
  if (!f) return m;
  if (std::fscanf(f, "%d %d\n", &m.cols, &m.rows) != 2) { std::fclose(f); return m; }
  m.data.resize(static_cast<size_t>(m.rows) * m.cols);
  size_t got = std::fread(m.data.data(), 1, m.data.size(), f);
  (void)got;
  std::fclose(f);
  return m;
}
inline void flip(const Mat &src, Mat &dst, int) {
  Mat out = src;
  for (int y = 0; y < src.rows; ++y)
    std::copy_n(src.data.begin() + static_cast<size_t>(src.rows - 1 - y) * src.cols, src.cols,
                out.data.begin() + static_cast<size_t>(y) * src.cols);
  dst = out;
}
inline void erode(const Mat &src, Mat &dst, const Mat &kernel) {
  Mat out = src;
  int ax = kernel.cols / 2, ay = kernel.rows / 2;
  for (int y = 0; y < src.rows; ++y)
    for (int x = 0; x < src.cols; ++x) {
      unsigned char v = 255;
      for (int yy = std::max(0, y - ay); yy < std::min(src.rows, y - ay + kernel.rows); ++yy)
        for (int xx = std::max(0, x - ax); xx < std::min(src.cols, x - ax + kernel.cols); ++xx)
          v = std::min(v, src.data[static_cast<size_t>(yy) * src.cols + xx]);
      out.data[static_cast<size_t>(y) * src.cols + x] = v;
    }
  dst = out;
}
inline void imshow(const std::string &, const Mat &) {}
inline int waitKey(int) { return 0; }
inline void circle(Mat &, Point, int, Scalar, int) {}
}  // namespace cv
using cv::uchar_;
typedef unsigned char uchar;
