#include "minco_controller/input_guard.hpp"
#include <cassert>
#include <limits>

int main()
{
  using minco_guard::inputsFresh;
  assert(inputsFresh(0.0, 0.0, 2, 20));
  assert(inputsFresh(0.199, 0.999, 21, 20));
  assert(!inputsFresh(0.2, 0.0, 21, 20));
  assert(!inputsFresh(0.0, 1.0, 21, 20));
  assert(!inputsFresh(-0.1, 0.0, 21, 20));
  assert(!inputsFresh(0.0, -0.1, 21, 20));
  assert(!inputsFresh(0.0, 0.0, 0, 20));
  assert(!inputsFresh(0.0, 0.0, 1, 20));
  assert(!inputsFresh(0.0, 0.0, 21, 0));
  assert(!inputsFresh(std::numeric_limits<double>::quiet_NaN(), 0.0, 21, 20));
}
