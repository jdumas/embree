// Copyright 2009-2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "kernels/common/stack_item.h"
#include <cstdio>
#include <cstdlib>
#include <cstddef>

using namespace embree;

static void check(bool value)
{
  if (!value) { std::fputs("bit/stack regression failed\n", stderr); std::abort(); }
}

int main()
{
  const unsigned patterns[] = {0, 0x80000000u, 1, 0x007fffffu, 0x3f800000u,
                               0x7f800000u, 0xff800000u, 0x7fc12345u, 0xffc12345u,
                               0x7f812345u, 0xff812345u};
  typedef StackItemT<size_t> Item;
  static_assert(sizeof(Item) == 16, "stack layout changed");
  static_assert(alignof(Item) == 16, "stack alignment changed");
  static_assert(offsetof(Item, dist) == sizeof(size_t), "stack distance offset changed");
  for (unsigned bits : patterns)
  {
    const float value = bit_cast<float>(bits);
    check(bit_cast<unsigned>(asFloat(asInt(value))) == bits);
    check(bit_cast<unsigned>(cast_i2f(cast_f2i(value))) == bits);
    Item item;
    item.ptr = size_t(0x12345678);
    item.setDistance(value);
    check(item.dist == bits && bit_cast<unsigned>(item.distance()) == bits);
    const __m128 native = _mm_set1_ps(value);
    const __m128i nativeBits = bit_cast<__m128i>(native);
    check(unsigned(_mm_cvtsi128_si32(nativeBits)) == bits);
    const vfloat4 vector(native);
    check(unsigned(toScalar(asInt(vector))) == bits);
    check(bit_cast<unsigned>(toScalar(asFloat(asInt(vector)))) == bits);
    const vint4 encoded((long long)item.ptr, (long long)bits);
    Item decoded;
    decoded.set(encoded);
    check(decoded.ptr == item.ptr && decoded.dist == bits);
  }
  Item items[8];
  for (unsigned i = 0; i < 8; ++i) { items[i].ptr = i + 10; items[i].dist = (i * 5) % 8; }
  sort(items, items + 8);
  for (unsigned i = 0; i < 8; ++i)
  {
    check(items[i].dist == 7 - i);
    check(((items[i].ptr - 10) * 5) % 8 == items[i].dist);
  }
  sort(items[0], items[1], items[2], items[3]);
  for (unsigned i = 1; i < 4; ++i) check(items[i-1].dist <= items[i].dist);
  Item::xchg(items[0], items[0]);
  check(items[0].dist == 4);
  BBox3fa bounds[8];
  for (unsigned i = 0; i < 8; ++i)
    bounds[i] = BBox3fa(Vec3fa(float(i), float(i+10), float(i+20)),
                       Vec3fa(float(i+30), float(i+40), float(i+50)));
  const auto bounds4 = transpose<4>(bounds);
  for (unsigned i = 0; i < 4; ++i) {
    check(bounds4.lower.x[i] == float(i) && bounds4.lower.y[i] == float(i+10));
    check(bounds4.lower.z[i] == float(i+20) && bounds4.upper.x[i] == float(i+30));
    check(bounds4.upper.y[i] == float(i+40) && bounds4.upper.z[i] == float(i+50));
  }
#if defined(__AVX__)
  const auto bounds8 = transpose<8>(bounds);
  for (unsigned i = 0; i < 8; ++i) {
    check(bounds8.lower.x[i] == float(i) && bounds8.lower.y[i] == float(i+10));
    check(bounds8.lower.z[i] == float(i+20) && bounds8.upper.x[i] == float(i+30));
    check(bounds8.upper.y[i] == float(i+40) && bounds8.upper.z[i] == float(i+50));
  }
#endif
  const LinearSpace3fa matrix(Vec3fa(1,2,3), Vec3fa(4,5,6), Vec3fa(7,8,9));
  const LinearSpace3fa result = matrix.transposed();
  check(result.vx.x == 1 && result.vx.y == 4 && result.vx.z == 7);
  check(result.vy.x == 2 && result.vy.y == 5 && result.vy.z == 8);
  check(result.vz.x == 3 && result.vz.y == 6 && result.vz.z == 9);
  std::puts("scalar/native-vector representations, typed stack moves and transposes passed");
}
