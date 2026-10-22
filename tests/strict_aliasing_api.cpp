// Copyright 2009-2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <embree4/rtcore.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

static void checkImpl(bool value, int line, const char* expression)
{
  if (!value) { std::fprintf(stderr, "public API aliasing regression failed at line %d: %s\n", line, expression); std::abort(); }
}

#define check(value) checkImpl((value), __LINE__, #value)

static const unsigned side = 16, perLayer = side * side;
struct Vertex { float x, y, z; };
struct Triangle { unsigned a, b, c; };
struct FilterContext { RTCRayQueryContext context; bool rejectAll; unsigned calls; };

static void filter(const RTCFilterFunctionNArguments* args)
{
  FilterContext* context = reinterpret_cast<FilterContext*>(args->context);
  for (unsigned i = 0; i < args->N; ++i)
    if (args->valid[i]) {
      ++context->calls;
      if (context->rejectAll || RTCHitN_primID(args->hit, args->N, i) < perLayer)
        args->valid[i] = 0;
    }
}

struct QueryState
{
  RTCPointQuery* original;
  float sx, sy, sz, tx, ty, tz;
  unsigned calls, geometryCalls;
  float seenRadius;
};

static bool shrink(RTCPointQueryFunctionArguments* args)
{
  QueryState* state = static_cast<QueryState*>(args->userPtr);
  if (state->original) check(args->query == state->original);
  const float scale = args->context->instStackSize == 0 ? 1.f
    : (state->sx == state->sy && state->sy == state->sz ? 1.f/state->sx : 0.f);
  check(std::abs(args->similarityScale - scale) < 1.e-5f);
  const unsigned p = args->primID;
  const float x = state->sx * float(p % side) + state->tx;
  const float y = state->sy * float((p / side) % side) + state->ty;
  const float z = state->sz * float(p / perLayer + 1) + state->tz;
  const float dx = x - args->query->x, dy = y - args->query->y, dz = z - args->query->z;
  const float distance = std::sqrt(dx*dx + dy*dy + dz*dz);
  ++state->calls;
  const bool changed = distance < args->query->radius;
  if (changed) args->query->radius = distance;
  state->seenRadius = args->query->radius;
  return changed;
}

static bool observe(RTCPointQueryFunctionArguments* args)
{
  QueryState* state = static_cast<QueryState*>(args->userPtr);
  check(state->calls == state->geometryCalls + 1);
  check(args->query->radius == state->seenRadius);
  ++state->geometryCalls;
  return false;
}

static RTCScene makeScene(RTCDevice device, RTCSceneFlags flags)
{
  RTCScene scene = rtcNewScene(device);
  rtcSetSceneFlags(scene, flags);
  RTCGeometry geometry = rtcNewGeometry(device, RTC_GEOMETRY_TYPE_TRIANGLE);
  const unsigned count = perLayer * 4;
  Vertex* vertices = static_cast<Vertex*>(rtcSetNewGeometryBuffer(geometry, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT3, sizeof(Vertex), count * 3));
  Triangle* triangles = static_cast<Triangle*>(rtcSetNewGeometryBuffer(geometry, RTC_BUFFER_TYPE_INDEX, 0, RTC_FORMAT_UINT3, sizeof(Triangle), count));
  for (unsigned p = 0; p < count; ++p) {
    const float x = float(p % side), y = float((p / side) % side), z = float(p / perLayer + 1);
    vertices[3*p+0] = {x-0.4f,y-0.4f,z};
    vertices[3*p+1] = {x+0.4f,y-0.4f,z};
    vertices[3*p+2] = {x,y+0.4f,z};
    triangles[p] = {3*p,3*p+1,3*p+2};
  }
  rtcSetGeometryPointQueryFunction(geometry, observe);
  rtcSetGeometryIntersectFilterFunction(geometry, filter);
  rtcSetGeometryOccludedFilterFunction(geometry, filter);
  rtcCommitGeometry(geometry);
  rtcAttachGeometry(scene, geometry);
  rtcReleaseGeometry(geometry);
  rtcCommitScene(scene);
  return scene;
}

static RTCRayHit ray(unsigned p)
{
  RTCRayHit r = {};
  r.ray.org_x = float(p % side);
  r.ray.org_y = float((p / side) % side);
  r.ray.dir_z = 1.f;
  r.ray.tfar = 100.f;
  r.ray.mask = ~0u;
  r.hit.geomID = RTC_INVALID_GEOMETRY_ID;
  return r;
}

static void scalarRays(RTCScene scene)
{
  for (unsigned p = 0; p < perLayer; ++p) {
    FilterContext context = {};
    rtcInitRayQueryContext(&context.context);
    RTCIntersectArguments args; rtcInitIntersectArguments(&args); args.context = &context.context;
    RTCRayHit r = ray(p);
    rtcIntersect1(scene, &r, &args);
    check(r.hit.geomID != RTC_INVALID_GEOMETRY_ID && r.hit.primID == p + perLayer && std::abs(r.ray.tfar - 2.f) < 1.e-5f);
    RTCOccludedArguments occ; rtcInitOccludedArguments(&occ); occ.context = &context.context;
    r = ray(p); rtcOccluded1(scene, &r.ray, &occ); check(r.ray.tfar == -std::numeric_limits<float>::infinity());
    context.rejectAll = true;
    r = ray(p); rtcOccluded1(scene, &r.ray, &occ); check(r.ray.tfar == 100.f);
    check(context.calls > 0);
  }
}

#define PACKET_RAYS(K) \
static void packetRays##K(RTCScene scene) \
{ \
  alignas(64) int valid[K]; \
  for (unsigned start = 0; start < perLayer; start += K) { \
    RTCRayHit##K r = {}; \
    for (unsigned i = 0; i < K; ++i) { \
      valid[i] = i % 3 ? -1 : 0; \
      const RTCRayHit scalar = ray(start+i); \
      r.ray.org_x[i] = scalar.ray.org_x; r.ray.org_y[i] = scalar.ray.org_y; \
      r.ray.dir_z[i] = 1.f; r.ray.tfar[i] = 100.f; r.ray.mask[i] = ~0u; \
      r.hit.geomID[i] = RTC_INVALID_GEOMETRY_ID; \
    } \
    FilterContext context = {}; rtcInitRayQueryContext(&context.context); \
    RTCIntersectArguments args; rtcInitIntersectArguments(&args); args.context = &context.context; \
    rtcIntersect##K(valid, scene, &r, &args); \
    for (unsigned i = 0; i < K; ++i) { \
      check(std::abs(r.ray.tfar[i] - (valid[i] ? 2.f : 100.f)) < 1.e-5f); \
      check(valid[i] ? r.hit.primID[i] == start+i+perLayer : r.hit.geomID[i] == RTC_INVALID_GEOMETRY_ID); \
    } \
    for (unsigned i = 0; i < K; ++i) r.ray.tfar[i] = 100.f; \
    RTCOccludedArguments occ; rtcInitOccludedArguments(&occ); occ.context = &context.context; \
    rtcOccluded##K(valid, scene, &r.ray, &occ); \
    for (unsigned i = 0; i < K; ++i) check(valid[i] ? r.ray.tfar[i] < 0.f : r.ray.tfar[i] == 100.f); \
  } \
}
PACKET_RAYS(4)
PACKET_RAYS(8)
PACKET_RAYS(16)
#undef PACKET_RAYS

#define PACKET_QUERY(K) \
static void packetQuery##K(RTCScene scene, float sx, float sy, float sz, float tx, float ty, float tz) \
{ \
  alignas(64) int valid[K]; RTCPointQuery##K q = {}; QueryState states[K] = {}; void* pointers[K]; \
  for (unsigned i = 0; i < K; ++i) { \
    valid[i] = i % 3 ? -1 : 0; \
    q.x[i] = sx * float(i) + tx; q.y[i] = ty; q.z[i] = tz; q.radius[i] = 30.f; \
    states[i] = {nullptr, sx, sy, sz, tx, ty, tz, 0, 0, 0}; pointers[i] = &states[i]; \
  } \
  RTCPointQueryContext context; rtcInitPointQueryContext(&context); \
  check(rtcPointQuery##K(valid, scene, &q, &context, shrink, pointers)); \
  for (unsigned i = 0; i < K; ++i) { \
    check(q.radius[i] == (valid[i] ? sz : 30.f)); \
    check(valid[i] ? states[i].calls > 0 && states[i].calls == states[i].geometryCalls : states[i].calls == 0); \
  } \
  check(context.instStackSize == 0); \
}
PACKET_QUERY(4)
PACKET_QUERY(8)
PACKET_QUERY(16)
#undef PACKET_QUERY

static void queries(RTCScene scene, float sx, float sy, float sz, float tx, float ty, float tz)
{
  RTCPointQuery q = {sx*7.f+tx,sy*7.f+ty,tz,0.f,30.f};
  QueryState state = {&q,sx,sy,sz,tx,ty,tz,0,0,0};
  RTCPointQueryContext context; rtcInitPointQueryContext(&context);
  check(rtcPointQuery(scene, &q, &context, shrink, &state));
  check(q.radius == sz && state.calls > 0 && state.calls == state.geometryCalls);
  check(context.instStackSize == 0);
  packetQuery4(scene,sx,sy,sz,tx,ty,tz);
  packetQuery8(scene,sx,sy,sz,tx,ty,tz);
  packetQuery16(scene,sx,sy,sz,tx,ty,tz);
}

int main()
{
  RTCDevice device = rtcNewDevice("threads=1"); check(device != nullptr);
  const RTCSceneFlags flags[] = {RTC_SCENE_FLAG_NONE, RTC_SCENE_FLAG_ROBUST, RTC_SCENE_FLAG_DYNAMIC};
  for (RTCSceneFlags f : flags) {
    RTCScene scene = makeScene(device, f);
    scalarRays(scene);
    packetRays4(scene); packetRays8(scene); packetRays16(scene);
    queries(scene,1,1,1,0,0,0);
    for (unsigned nonuniform = 0; nonuniform < 2; ++nonuniform) {
      const float sy = nonuniform ? 1.f : 2.f, sz = nonuniform ? 3.f : 2.f;
      RTCScene instanced = rtcNewScene(device);
      RTCGeometry instance = rtcNewGeometry(device, RTC_GEOMETRY_TYPE_INSTANCE);
      rtcSetGeometryInstancedScene(instance, scene);
      const float transform[] = {2,0,0,0,sy,0,0,0,sz,0.25f,0.5f,0.75f};
      rtcSetGeometryTransform(instance, 0, RTC_FORMAT_FLOAT3X4_COLUMN_MAJOR, transform);
      rtcCommitGeometry(instance); rtcAttachGeometry(instanced, instance); rtcReleaseGeometry(instance);
      rtcCommitScene(instanced);
      queries(instanced,2,sy,sz,0.25f,0.5f,0.75f);
      rtcReleaseScene(instanced);
    }
    rtcReleaseScene(scene);
    check(rtcGetDeviceError(device) == RTC_ERROR_NONE);
  }
  rtcReleaseDevice(device);
  std::puts("synthetic scalar/packet traversal, filters, callback order, shrinking radii and instances passed");
}
