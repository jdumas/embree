// Copyright 2009-2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "kernels/subdiv/subdivpatch1base.h"
#include <embree4/rtcore.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace embree;

static void check(bool value) { if (!value) { std::fputs("subdivision aliasing regression failed\n", stderr); std::abort(); } }
static void close(float a, float b) { check(std::abs(a-b) < 3.e-4f * (1.f + std::abs(b))); }
static void close(const Vec3fa& a, const Vec3fa& b) { for (unsigned i=0;i<3;i++) close(a[i],b[i]); }

static GregoryPatch3fa makePatch()
{
  GregoryPatch3fa patch;
  for (unsigned y=0;y<4;y++) for (unsigned x=0;x<4;x++)
    patch.v[y][x] = Vec3fa(float(x)+0.1f*y, float(y)+0.2f*x, 0.1f*x*y+0.03f*x*x);
  for (unsigned y=0;y<2;y++) for (unsigned x=0;x<2;x++)
    patch.f[y][x] = patch.v[y+1][x+1] + Vec3fa(0.07f,-0.09f,0.13f);
  return patch;
}

static void evaluators()
{
  const GregoryPatch3fa ordinary = makePatch();
  const DenseGregoryPatch3fa dense(ordinary);
  static_assert(sizeof(DenseGregoryPatch3fa) == 256, "dense patch layout changed");
  const float coordinates[] = {0.f, 0.17f, 0.5f, 0.83f, 1.f};
  for (float u : coordinates) for (float v : coordinates) {
    close(dense.eval(u,v), ordinary.eval(u,v));
    close(dense.normal(u,v), ordinary.normal(u,v));
    Vec3fa a[6], b[6];
    dense.eval(u,v,&a[0],&a[1],&a[2],&a[3],&a[4],&a[5],1.7f);
    ordinary.eval(u,v,&b[0],&b[1],&b[2],&b[3],&b[4],&b[5],1.7f);
    for (unsigned i=0;i<6;i++) close(a[i],b[i]);
    const vfloat4 uu(u), vv(v);
    const auto pa = dense.eval(uu,vv), pb = ordinary.eval(uu,vv);
    const auto na = dense.normal(uu,vv), nb = ordinary.normal(uu,vv);
    for (unsigned i=0;i<4;i++) { close(pa.x[i],pb.x[i]); close(pa.y[i],pb.y[i]); close(pa.z[i],pb.z[i]); close(na.x[i],nb.x[i]); close(na.y[i],nb.y[i]); close(na.z[i],nb.z[i]); }
    const vbool4 valid(true,false,true,false);
    alignas(64) float da[6][12], db[6][12];
    for (auto& row : da) for (float& x : row) x = -777.f;
    for (auto& row : db) for (float& x : row) x = -777.f;
    dense.eval(valid,uu,vv,da[0],da[1],da[2],1.7f,4,3);
    dense.eval(valid,uu,vv,da[0],da[1],da[2],da[3],da[4],da[5],1.7f,4,3);
    ordinary.eval(valid,uu,vv,db[0],db[1],db[2],db[3],db[4],db[5],1.7f,4,3);
    for (unsigned row=0;row<6;row++) for (unsigned i=0;i<12;i++) close(da[row][i],db[row][i]);
    for (unsigned row=0;row<6;row++) for (unsigned component=0;component<3;component++)
      for (unsigned lane=0;lane<4;lane++) close(db[row][component*4+lane], lane%2 ? -777.f : b[row][component]);
  }
}

static void payloads()
{
  static_assert(!std::is_copy_constructible<SubdivPatch1Base>::value, "payload must not be byte-copied");
  static_assert(!std::is_move_constructible<SubdivPatch1Base>::value, "arena reconstruction is explicit");
  SubdivPatch1Base payload;
  HalfEdge edge;
  payload.beginEvaluation();
  payload.set_edge(&edge); check(payload.edge() == &edge);
  payload.set_subPatch(17); check(payload.subPatch() == 17 && payload.edge() == &edge);
  SubdivPatch1Base reverse;
  reverse.beginEvaluation();
  reverse.set_subPatch(29); check(reverse.subPatch() == 29);
  reverse.set_edge(nullptr); check(reverse.edge() == nullptr && reverse.subPatch() == 29);
  const GregoryPatch3fa ordinary = makePatch();
  const DenseGregoryPatch3fa dense(ordinary);
  BezierPatch3fa bezier; BSplinePatch3fa bspline; BilinearPatch3fa bilinear;
  for (unsigned y=0;y<4;y++) for (unsigned x=0;x<4;x++) {
    bezier.matrix[y][x] = ordinary.v[y][x]; bspline.v[y][x] = ordinary.v[y][x];
  }
  for (unsigned i=0;i<4;i++) bilinear.v[i] = Vec3fa(float(i&1),float(i>>1),0.f);
  for (unsigned iteration=0;iteration<8;iteration++) {
    payload.constructPatch<BezierPatch3fa>(bezier); close(payload.patch<BezierPatch3fa>().eval(.3f,.7f), bezier.eval(.3f,.7f));
    payload.constructPatch<BSplinePatch3fa>(bspline); close(payload.patch<BSplinePatch3fa>().eval(.3f,.7f), bspline.eval(.3f,.7f));
    payload.constructPatch<DenseGregoryPatch3fa>(dense); close(payload.patch<DenseGregoryPatch3fa>().eval(.3f,.7f), dense.eval(.3f,.7f));
    payload.constructPatch<BilinearPatch3fa>(bilinear); close(payload.patch<BilinearPatch3fa>().eval(.3f,.7f), bilinear.eval(.3f,.7f));
    payload.beginEvaluation(); payload.set_subPatch(iteration); check(payload.subPatch() == iteration);
    payload.set_edge(&edge); check(payload.edge() == &edge);
  }
}

static void runtime()
{
  RTCDevice device = rtcNewDevice("threads=1"); check(device != nullptr);
  RTCScene scene = rtcNewScene(device);
  RTCGeometry geometry = rtcNewGeometry(device,RTC_GEOMETRY_TYPE_SUBDIVISION);
  rtcSetGeometryTimeStepCount(geometry,2);
  for (unsigned t=0;t<2;t++) {
    float* vertices = static_cast<float*>(rtcSetNewGeometryBuffer(geometry,RTC_BUFFER_TYPE_VERTEX,t,RTC_FORMAT_FLOAT3,3*sizeof(float),4));
    const float data[] = {-1,-1,float(t)*.1f, 1,-1,float(t)*.1f, 1,1,float(t)*.1f, -1,1,float(t)*.1f};
    std::memcpy(vertices,data,sizeof(data));
  }
  unsigned* indices = static_cast<unsigned*>(rtcSetNewGeometryBuffer(geometry,RTC_BUFFER_TYPE_INDEX,0,RTC_FORMAT_UINT,sizeof(unsigned),4));
  for (unsigned i=0;i<4;i++) indices[i]=i;
  unsigned* face = static_cast<unsigned*>(rtcSetNewGeometryBuffer(geometry,RTC_BUFFER_TYPE_FACE,0,RTC_FORMAT_UINT,sizeof(unsigned),1)); *face=4;
  float* levels = static_cast<float*>(rtcSetNewGeometryBuffer(geometry,RTC_BUFFER_TYPE_LEVEL,0,RTC_FORMAT_FLOAT,sizeof(float),4));
  for (unsigned i=0;i<4;i++) levels[i]=4;
  rtcCommitGeometry(geometry); rtcAttachGeometry(scene,geometry);
  for (unsigned rebuild=0;rebuild<3;rebuild++) {
    rtcCommitScene(scene);
    for (float time : {0.f,.5f,1.f}) {
      RTCRayHit ray = {}; ray.ray.org_z=1; ray.ray.dir_z=-1; ray.ray.tfar=10; ray.ray.mask=~0u; ray.ray.time=time; ray.hit.geomID=RTC_INVALID_GEOMETRY_ID;
      rtcIntersect1(scene,&ray,nullptr); check(ray.hit.geomID != RTC_INVALID_GEOMETRY_ID); close(ray.ray.tfar,1.f-.1f*time);
    }
    for (unsigned i=0;i<4;i++) levels[i] += 1;
    rtcUpdateGeometryBuffer(geometry,RTC_BUFFER_TYPE_LEVEL,0); rtcCommitGeometry(geometry);
    check(rtcGetDeviceError(device)==RTC_ERROR_NONE);
  }
  rtcReleaseGeometry(geometry); rtcReleaseScene(scene); rtcReleaseDevice(device);
}

int main() { evaluators(); payloads(); runtime(); std::puts("Gregory values/derivatives/masks, payload reconstruction and public subdivision passed"); }
