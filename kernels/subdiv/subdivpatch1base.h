// Copyright 2009-2021 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "../geometry/primitive.h"
#include "bspline_patch.h"
#include "bezier_patch.h"
#include "gregory_patch.h"
#include "gregory_patch_dense.h"
#include "tessellation.h"
#include "tessellation_cache.h"
#include "gridrange.h"
#include "patch_eval_grid.h"
#include "feature_adaptive_eval_grid.h"
#include "../common/scene_subdiv_mesh.h"

namespace embree
{
  struct __aligned(64) SubdivPatch1Base
  {
  public:

    enum Type {
      INVALID_PATCH          = 0,
      BSPLINE_PATCH          = 1,  
      BEZIER_PATCH           = 2,  
      GREGORY_PATCH          = 3,
      EVAL_PATCH             = 5,
      BILINEAR_PATCH         = 6,
    };

    enum Flags {
      TRANSITION_PATCH       = 16, 
    };

    /*! Default constructor. */
    __forceinline SubdivPatch1Base () : type(INVALID_PATCH) {}
    SubdivPatch1Base(const SubdivPatch1Base&) = delete;
    SubdivPatch1Base& operator=(const SubdivPatch1Base&) = delete;
    SubdivPatch1Base(SubdivPatch1Base&&) = delete;
    SubdivPatch1Base& operator=(SubdivPatch1Base&&) = delete;
    ~SubdivPatch1Base() = default;

    SubdivPatch1Base (const unsigned int gID,
                      const unsigned int pID,
                      const unsigned int subPatch,
                      const SubdivMesh *const mesh,
                      const size_t time,
                      const Vec2f uv[4],
                      const float edge_level[4],
                      const int subdiv[4],
                      const int simd_width);

    __forceinline bool needsStitching() const {
      return flags & TRANSITION_PATCH;      
    }

    __forceinline Vec2f getUV(const size_t i) const {
      return Vec2f((float)u[i],(float)v[i]) * (8.0f/0x10000);
    }

    static void computeEdgeLevels(const float edge_level[4], const int subdiv[4], float level[4]);
    static Vec2i computeGridSize(const float level[4]);
    bool updateEdgeLevels(const float edge_level[4], const int subdiv[4], const SubdivMesh *const mesh, const int simd_width);

  public:

    __forceinline size_t getGridBytes() const {
      const size_t grid_size_xyzuv = (grid_size_simd_blocks * VSIZEX) * 4;
      return 64*((grid_size_xyzuv+15) / 16);
    }

    __forceinline void write_lock()     { mtx.lock();   }
    __forceinline void write_unlock()   { mtx.unlock(); }
    __forceinline bool try_write_lock() { return mtx.try_lock(); }
    //__forceinline bool try_read_lock()  { return mtx.try_read_lock(); }

    __forceinline void resetRootRef() {
      //assert( mtx.hasInitialState() );
      root_ref = SharedLazyTessellationCache::Tag();
    }

    __forceinline SharedLazyTessellationCache::CacheEntry& entry() {
      return (SharedLazyTessellationCache::CacheEntry&) root_ref;
    }

  public:    
    __forceinline unsigned int geomID() const  {
      return geom;
    } 

    __forceinline unsigned int primID() const  {
      return prim;
    } 

  public:
    SharedLazyTessellationCache::Tag root_ref;
    SpinLock mtx;

    unsigned short u[4];                        //!< 16bit discretized u,v coordinates
    unsigned short v[4];
    float level[4];

    unsigned char flags;
    unsigned char type;
    unsigned short grid_u_res;
    unsigned int geom;                          //!< geometry ID of the subdivision mesh this patch belongs to
    unsigned int prim;                          //!< primitive ID of this subdivision patch
    unsigned short grid_v_res;

    unsigned short grid_size_simd_blocks;
    unsigned int time_;

    struct PatchHalfEdge {
      const HalfEdge* edge;
      unsigned subPatch;
    };

    alignas(16) unsigned char patch_v[256];

    template<typename Patch>
    static constexpr Type patchType() {
      return std::is_same<Patch, BezierPatch3fa>::value ? BEZIER_PATCH
           : std::is_same<Patch, BSplinePatch3fa>::value ? BSPLINE_PATCH
           : std::is_same<Patch, DenseGregoryPatch3fa>::value ? GREGORY_PATCH
           : std::is_same<Patch, BilinearPatch3fa>::value ? BILINEAR_PATCH : INVALID_PATCH;
    }

    template<typename Patch, typename... Args>
    __forceinline void constructPatch(Args&&... args) {
      static_assert(patchType<Patch>() != INVALID_PATCH, "unsupported patch alternative");
      static_assert(sizeof(Patch) <= sizeof(patch_v), "patch exceeds payload");
      static_assert(offsetof(SubdivPatch1Base, patch_v) % alignof(Patch) == 0, "payload offset misaligned");
      static_assert(alignof(SubdivPatch1Base) >= alignof(Patch), "payload base misaligned");
      static_assert(std::is_trivially_destructible<Patch>::value, "arena payload requires trivial destruction");
      endPayload();
      new (patch_v) Patch(std::forward<Args>(args)...);
      type = patchType<Patch>();
    }

    template<typename Patch>
    __forceinline const Patch& patch() const {
      static_assert(patchType<Patch>() != INVALID_PATCH, "unsupported patch alternative");
      assert(type == patchType<Patch>());
      return *reinterpret_cast<const Patch*>(patch_v);
    }

    void endPayload() {
      switch (type) {
      case BEZIER_PATCH: patch<BezierPatch3fa>().~BezierPatch3fa(); break;
      case BSPLINE_PATCH: patch<BSplinePatch3fa>().~BSplinePatch3fa(); break;
      case GREGORY_PATCH: patch<DenseGregoryPatch3fa>().~DenseGregoryPatch3fa(); break;
      case BILINEAR_PATCH: patch<BilinearPatch3fa>().~BilinearPatch3fa(); break;
      default: break;
      }
      type = INVALID_PATCH;
    }
    void beginEvaluation() { endPayload(); type = EVAL_PATCH; }
    const HalfEdge *edge() const {
      assert(type == EVAL_PATCH);
      const HalfEdge* result;
      std::memcpy(&result, patch_v + offsetof(PatchHalfEdge, edge), sizeof(result));
      return result;
    }
    unsigned time() const { return time_; }
    unsigned subPatch() const {
      assert(type == EVAL_PATCH);
      unsigned result;
      std::memcpy(&result, patch_v + offsetof(PatchHalfEdge, subPatch), sizeof(result));
      return result;
    }
    void set_edge(const HalfEdge *h) {
      assert(type == EVAL_PATCH);
      std::memcpy(patch_v + offsetof(PatchHalfEdge, edge), &h, sizeof(h));
    }
    void set_subPatch(unsigned value) {
      assert(type == EVAL_PATCH);
      std::memcpy(patch_v + offsetof(PatchHalfEdge, subPatch), &value, sizeof(value));
    }

  };

  static_assert(sizeof(SubdivPatch1Base) == 320, "patch footprint changed");
  static_assert(alignof(SubdivPatch1Base) == 64, "patch alignment changed");
  static_assert(offsetof(SubdivPatch1Base, patch_v) == 64, "patch payload offset changed");
  static_assert(std::is_trivially_destructible<SubdivPatch1Base>::value, "arena release omits trivial destruction");

  namespace isa
  {
    Vec3fa patchEval(const SubdivPatch1Base& patch, const float uu, const float vv);
    Vec3fa patchNormal(const SubdivPatch1Base& patch, const float uu, const float vv);
    
    template<typename simdf>
      Vec3<simdf> patchEval(const SubdivPatch1Base& patch, const simdf& uu, const simdf& vv); 

    template<typename simdf>
      Vec3<simdf> patchNormal(const SubdivPatch1Base& patch, const simdf& uu, const simdf& vv); 
   

    /* eval grid over patch and stich edges when required */      
    void evalGrid(const SubdivPatch1Base& patch,
                  const unsigned x0, const unsigned x1,
                  const unsigned y0, const unsigned y1,
                  const unsigned swidth, const unsigned sheight,
                  float *__restrict__ const grid_x,
                  float *__restrict__ const grid_y,
                  float *__restrict__ const grid_z,
                  float *__restrict__ const grid_u,
                  float *__restrict__ const grid_v,
                  const SubdivMesh* const geom);

    /* eval grid over patch and stich edges when required */      
    BBox3fa evalGridBounds(const SubdivPatch1Base& patch,
                           const unsigned x0, const unsigned x1,
                           const unsigned y0, const unsigned y1,
                           const unsigned swidth, const unsigned sheight,
                           const SubdivMesh* const geom);
  }
}
