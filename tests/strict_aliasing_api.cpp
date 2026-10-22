// Copyright 2009-2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <embree4/rtcore.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <cstring>
#include <new>
#if defined(_WIN32)
#include <malloc.h>
#endif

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

template<typename T>
struct ExactAllocation {
  T* value;
  ExactAllocation() {
    void* memory = nullptr;
#if defined(_WIN32)
    memory = _aligned_malloc(sizeof(T), 64);
#else
    check(posix_memalign(&memory, 64, sizeof(T)) == 0);
#endif
    check(memory != nullptr);
    value = new (memory) T;
  }
  ~ExactAllocation() {
    value->~T();
#if defined(_WIN32)
    _aligned_free(value);
#else
    std::free(value);
#endif
  }
};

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
      r.ray.id[i] = 123+i; r.ray.flags[i] = i; \
      r.hit.geomID[i] = RTC_INVALID_GEOMETRY_ID; \
      for (unsigned level = 0; level < RTC_MAX_INSTANCE_LEVEL_COUNT; ++level) \
        r.hit.instID[level][i] = RTC_INVALID_GEOMETRY_ID; \
    } \
    const RTCRayHit##K original = r; \
    FilterContext context = {}; rtcInitRayQueryContext(&context.context); \
    RTCIntersectArguments args; rtcInitIntersectArguments(&args); args.context = &context.context; \
    rtcIntersect##K(valid, scene, &r, &args); \
    for (unsigned i = 0; i < K; ++i) { \
      check(std::abs(r.ray.tfar[i] - (valid[i] ? 2.f : 100.f)) < 1.e-5f); \
      check(valid[i] ? r.hit.primID[i] == start+i+perLayer : r.hit.geomID[i] == RTC_INVALID_GEOMETRY_ID); \
      check(r.ray.id[i] == original.ray.id[i] && r.ray.flags[i] == original.ray.flags[i]); \
    } \
    struct alignas(64) Guarded { unsigned before[16]; RTCRay##K rays; unsigned after[16]; }; \
    Guarded guarded; std::memset(&guarded, 0xa5, sizeof(guarded)); guarded.rays = original.ray; \
    Guarded expected = guarded; \
    for (unsigned i = 0; i < K; ++i) if (valid[i]) expected.rays.tfar[i] = -std::numeric_limits<float>::infinity(); \
    RTCOccludedArguments occ; rtcInitOccludedArguments(&occ); occ.context = &context.context; \
    rtcOccluded##K(valid, scene, &guarded.rays, &occ); \
    check(std::memcmp(&guarded, &expected, sizeof(guarded)) == 0); \
    ExactAllocation<RTCRay##K> exact; *exact.value = original.ray; \
    rtcOccluded##K(valid, scene, exact.value, &occ); \
    check(std::memcmp(exact.value, &expected.rays, sizeof(RTCRay##K)) == 0); \
    context.rejectAll = true; \
    guarded.rays = original.ray; expected.rays = original.ray; \
    rtcOccluded##K(valid, scene, &guarded.rays, &occ); \
    check(std::memcmp(&guarded, &expected, sizeof(guarded)) == 0); \
    r = original; rtcIntersect##K(valid, scene, &r, &args); \
    check(std::memcmp(&r, &original, sizeof(r)) == 0); \
    RTCRayHit##K miss; miss.ray = original.ray; \
    for (unsigned i = 0; i < K; ++i) { miss.ray.org_z[i] = 10.f; miss.hit.geomID[i] = RTC_INVALID_GEOMETRY_ID; } \
    rtcIntersect##K(valid, scene, &miss, &args); \
    for (unsigned i = 0; i < K; ++i) check(miss.ray.tfar[i] == 100.f && miss.hit.geomID[i] == RTC_INVALID_GEOMETRY_ID); \
    *exact.value = miss.ray; rtcOccluded##K(valid, scene, exact.value, &occ); \
    check(std::memcmp(exact.value, &miss.ray, sizeof(RTCRay##K)) == 0); \
    for (unsigned i = 0; i < K; ++i) valid[i] = 0; \
    r = original; rtcIntersect##K(valid, scene, &r, &args); \
    check(std::memcmp(&r, &original, sizeof(r)) == 0); \
    *exact.value = original.ray; rtcOccluded##K(valid, scene, exact.value, &occ); \
    check(std::memcmp(exact.value, &original.ray, sizeof(RTCRay##K)) == 0); \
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

#if defined(EMBREE_TEST_USER_GEOMETRY)
static void userBounds(const RTCBoundsFunctionArguments* args) {
  args->bounds_o->lower_x = args->bounds_o->lower_y = args->bounds_o->lower_z = -1;
  args->bounds_o->upper_x = args->bounds_o->upper_y = args->bounds_o->upper_z = 1;
}
static void mutateRay(RTCRayN* ray, unsigned n, unsigned i, bool occluded) {
  RTCRayN_org_x(ray,n,i) = 0.125f;
  RTCRayN_org_y(ray,n,i) = 0.25f;
  RTCRayN_org_z(ray,n,i) = -2.f;
  RTCRayN_tnear(ray,n,i) = 0.25f;
  RTCRayN_dir_x(ray,n,i) = 0.03f;
  RTCRayN_dir_y(ray,n,i) = 0.05f;
  RTCRayN_dir_z(ray,n,i) = 1.f;
  RTCRayN_time(ray,n,i) = 0.375f;
  RTCRayN_tfar(ray,n,i) = occluded ? -std::numeric_limits<float>::infinity() : 3.f;
  RTCRayN_mask(ray,n,i) = 0xfedcba99u;
  RTCRayN_id(ray,n,i) = 0x12345678u;
  RTCRayN_flags(ray,n,i) = 0x76543210u;
}
static void userIntersect(const RTCIntersectFunctionNArguments* args) {
  RTCRayN* ray = RTCRayHitN_RayN(args->rayhit,args->N);
  RTCHitN* hit = RTCRayHitN_HitN(args->rayhit,args->N);
  for (unsigned i=0;i<args->N;i++) if (args->valid[i]) {
    mutateRay(ray,args->N,i,false);
    RTCHitN_Ng_x(hit,args->N,i)=1; RTCHitN_Ng_y(hit,args->N,i)=2; RTCHitN_Ng_z(hit,args->N,i)=3;
    RTCHitN_u(hit,args->N,i)=.25f; RTCHitN_v(hit,args->N,i)=.5f;
    RTCHitN_primID(hit,args->N,i)=0; RTCHitN_geomID(hit,args->N,i)=args->geomID;
    for (unsigned level=0;level<RTC_MAX_INSTANCE_LEVEL_COUNT;level++) {
      RTCHitN_instID(hit,args->N,i,level)=500+level;
#if defined(RTC_GEOMETRY_INSTANCE_ARRAY)
      RTCHitN_instPrimID(hit,args->N,i,level)=700+level;
#endif
    }
  }
}
static void userOccluded(const RTCOccludedFunctionNArguments* args) {
  for (unsigned i=0;i<args->N;i++) if (args->valid[i]) mutateRay(args->ray,args->N,i,true);
}
template<typename Hit> static void checkInstancePrimitives(const Hit& hit, unsigned i, bool active) {
#if defined(RTC_GEOMETRY_INSTANCE_ARRAY)
  for (unsigned level=0;level<RTC_MAX_INSTANCE_LEVEL_COUNT;level++) check(hit.instPrimID[level][i]==(active ? 700+level : 0));
#endif
}
#define COPYBACK(K) \
static void copyback##K(RTCScene scene) { \
  alignas(64) int valid[K]; RTCRayHit##K r = {}; \
  for (unsigned i=0;i<K;i++) { valid[i] = i%2 ? -1 : 0; r.ray.org_z[i]=-2; r.ray.dir_z[i]=1; r.ray.tfar[i]=100; r.ray.mask[i]=~0u; r.hit.geomID[i]=RTC_INVALID_GEOMETRY_ID; } \
  RTCRayHit##K expected = r; \
  for (unsigned i=0;i<K;i++) if (valid[i]) { \
    expected.ray.org_x[i] = 0.125f; \
    expected.ray.org_y[i] = 0.25f; \
    expected.ray.org_z[i] = -2.f; \
    expected.ray.tnear[i] = 0.25f; \
    expected.ray.dir_x[i] = 0.03f; \
    expected.ray.dir_y[i] = 0.05f; \
    expected.ray.dir_z[i] = 1.f; \
    expected.ray.time[i] = 0.375f; \
    expected.ray.tfar[i] = 3.f; \
    expected.ray.mask[i] = 0xfedcba99u; \
    expected.ray.id[i] = 0x12345678u; \
    expected.ray.flags[i] = 0x76543210u; \
    expected.hit.Ng_x[i]=1; expected.hit.Ng_y[i]=2; expected.hit.Ng_z[i]=3; expected.hit.u[i]=.25f; expected.hit.v[i]=.5f; expected.hit.primID[i]=0; expected.hit.geomID[i]=0; \
    for (unsigned level=0;level<RTC_MAX_INSTANCE_LEVEL_COUNT;level++) expected.hit.instID[level][i]=500+level; \
  } \
  rtcIntersect##K(valid,scene,&r,nullptr); \
  check(std::memcmp(&r.ray,&expected.ray,sizeof(r.ray))==0); \
  for (unsigned i=0;i<K;i++) { \
    check(r.hit.geomID[i]==expected.hit.geomID[i] && r.hit.primID[i]==expected.hit.primID[i]); \
    check(r.hit.Ng_x[i]==expected.hit.Ng_x[i] && r.hit.Ng_y[i]==expected.hit.Ng_y[i] && r.hit.Ng_z[i]==expected.hit.Ng_z[i]); \
    check(r.hit.u[i]==expected.hit.u[i] && r.hit.v[i]==expected.hit.v[i]); \
    for (unsigned level=0;level<RTC_MAX_INSTANCE_LEVEL_COUNT;level++) check(r.hit.instID[level][i]==expected.hit.instID[level][i]); \
    checkInstancePrimitives(r.hit,i,valid[i]!=0); \
  } \
  ExactAllocation<RTCRay##K> only; *only.value = r.ray; \
  for (unsigned i=0;i<K;i++) if (valid[i]) { only.value->org_z[i]=-2; only.value->tfar[i]=100; expected.ray.tfar[i]=-std::numeric_limits<float>::infinity(); } \
  rtcOccluded##K(valid,scene,only.value,nullptr); \
  check(std::memcmp(only.value,&expected.ray,sizeof(expected.ray))==0); \
}
COPYBACK(4)
COPYBACK(8)
COPYBACK(16)
#undef COPYBACK
static void callbackCopyback(RTCDevice device) {
  RTCScene scene=rtcNewScene(device); RTCGeometry geometry=rtcNewGeometry(device,RTC_GEOMETRY_TYPE_USER);
  rtcSetGeometryUserPrimitiveCount(geometry,1); rtcSetGeometryBoundsFunction(geometry,userBounds,nullptr);
  rtcSetGeometryIntersectFunction(geometry,userIntersect); rtcSetGeometryOccludedFunction(geometry,userOccluded);
  rtcCommitGeometry(geometry); rtcAttachGeometry(scene,geometry); rtcReleaseGeometry(geometry); rtcCommitScene(scene);
  copyback4(scene); copyback8(scene); copyback16(scene);
  check(rtcGetDeviceError(device)==RTC_ERROR_NONE); rtcReleaseScene(scene);
}
#endif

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
#if defined(EMBREE_TEST_USER_GEOMETRY)
  callbackCopyback(device);
#endif
  rtcReleaseDevice(device);
  std::puts("synthetic scalar/packet traversal, filters, callback order, shrinking radii and instances passed");
}
