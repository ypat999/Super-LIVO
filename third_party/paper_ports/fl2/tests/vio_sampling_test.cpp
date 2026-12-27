#include "vio_sampling.hpp"

#include <iostream>
#include <string>

namespace {
int failures = 0;

void check(bool condition, const std::string &name)
{
  if (!condition) {
    std::cerr << "FAIL: " << name << '\n';
    ++failures;
  }
}

void checkMargin(int u, int v, int scale, bool gradients, int expected,
                 const std::string &name)
{
  int margin = 123456;
  const bool valid = fast_livo_port::fl2::patchSampleRegionValid(
      u, v, scale, 4, 8, 640, 512, gradients, &margin);
  check(margin == expected, name + " margin expected " +
       std::to_string(expected) + " got " + std::to_string(margin));
  check(valid == (expected >= 0), name + " validity");
}
}  // namespace

int main()
{
  // u0=96,last=103; gradient range 95..105.
  checkMargin(100, 100, 1, true, 95, "interior");
  // u0=0, gradient minimum -1; base interpolation itself starts at 0.
  checkMargin(4, 100, 1, true, -1, "left gradient");
  checkMargin(4, 100, 1, false, 0, "left base");
  // u0=630,last=637; final gradient positive index=639, margin=0.
  checkMargin(634, 300, 1, true, 0, "right last valid");
  // u0=631,last=638; final gradient positive index=640, one outside.
  checkMargin(635, 300, 1, true, -1, "right gradient");
  // Base-only inverse path needs only +1, not +2.
  checkMargin(635, 300, 1, false, 0, "right base inverse");
  // scale=16: u0=192,last_u=304,max_u=last+32=336; v0=v-64,
  // last_v=v+48,max_v=v+80.  Left margin=176, right=303.
  // At v=100, top=20 and bottom=511-180=331, so min=20.
  checkMargin(320, 100, 16, true, 20, "pyramid interior");
  // At v=40, top=-40 and bottom=391; reject the negative gradient tap.
  checkMargin(320, 40, 16, true, -40, "pyramid top");
  // v=160: top=80,bottom=511-240=271; right=303, so min=80.
  checkMargin(320, 160, 16, true, 80, "pyramid valid");

  if (failures) {
    std::cerr << failures << " checks failed\n";
    return 1;
  }
  std::cout << "vio_sampling_test passed\n";
  return 0;
}
