// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// @implements REQ-READ-RESULT-001
// @covers AC-1 AC-2 AC-3 AC-4 AC-5 AC-6

// @implements REQ-ATTACH-EXECUTION-001
// @covers AC-3 AC-4
//
// @implements REQ-INPUT-CORE-001
// @covers AC-16

/**
 * @implements REQ-READ-CORE-001
 * @covers AC-1, AC-2, AC-4, AC-5, AC-6, AC-7, AC-8, AC-11
 *
 * @implements REQ-READ-DEVICE-001
 * @covers AC-1, AC-2, AC-5, AC-9, AC-10, AC-11, AC-12, AC-13
 *
 * @implements REQ-READ-COVERAGE-001
 * @covers AC-1, AC-2, AC-3, AC-4b, AC-4c, AC-4d, AC-5, AC-6
 *
 * @implements REQ-READ-INSTANCER-001
 * @covers AC-5, AC-6, AC-7, AC-8, AC-9
 *
 * @implements REQ-READ-TENDON-001
 * @covers AC-1, AC-2, AC-3, AC-5, AC-6, AC-7
 *
 * @implements REQ-READ-POINTER-001
 * @covers AC-1, AC-2, AC-3, AC-4
 *
 * @implements REQ-READ-ATTRS-001
 * @covers AC-1, AC-2, AC-3, AC-4, AC-6, AC-8, AC-9, AC-10, AC-11, AC-13, AC-15, AC-16, AC-17, AC-19, AC-21, AC-22, AC-23, AC-24, AC-25, AC-26, AC-27, AC-28, AC-29, AC-30
 *
 * @implements REQ-READ-VEHICLE-001
 * @covers AC-2, AC-5, AC-6, AC-7, AC-8, AC-9
 *
 * @implements REQ-READ-ARTICULATION-001
 * @covers AC-1, AC-2, AC-3, AC-4, AC-5, AC-6, AC-7, AC-8, AC-9
 *
 * @implements REQ-READ-INVDYN-001
 * @covers AC-1, AC-2, AC-3, AC-4, AC-5, AC-6, AC-9, AC-11
 *
 * @implements REQ-READ-MATERIAL-001
 * @covers AC-1, AC-2, AC-3, AC-4, AC-5, AC-6, AC-7
 *
 * @implements REQ-READ-POOL-001
 * @covers AC-1, AC-3, AC-4, AC-5, AC-6
 *
 * @implements REQ-READ-SKIN-001
 * @covers AC-1, AC-2, AC-3, AC-4, AC-5, AC-6
 *
 * @implements REQ-READ-SLEEP-001
 * @covers AC-1 AC-3 AC-4
 *
 * @implements REQ-READ-CONTACT-001
 * @covers AC-1, AC-2, AC-3, AC-4, AC-5, AC-6, AC-7, AC-9, AC-10, AC-11, AC-12
 *
 * @implements REQ-READ-CONTACT-002
 * @covers AC-1, AC-2
 *
 * @implements REQ-READ-CONTACT-003
 * @covers AC-1, AC-2, AC-3
 *
 * @implements REQ-READ-CONTACT-004
 * @covers AC-1, AC-2, AC-3, AC-4, AC-5
 *
 * @implements REQ-READ-CONTACT-005
 * @covers AC-1, AC-2, AC-3, AC-4
 *
 * @implements REQ-READ-CONTACT-006
 * @covers AC-1, AC-2, AC-3, AC-4
 *
 * @implements REQ-READ-SELECT-001
 * @covers AC-1, AC-3, AC-5, AC-6, AC-7, AC-9
 *
 * @implements REQ-TENSOR-FK-001
 * @covers AC-1 AC-2 AC-3 AC-4 AC-5 AC-6
 *
 * @implements REQ-READ-CCT-001
 * @covers AC-1 AC-3
 *
 * @implements REQ-READ-SDF-001
 * @covers AC-1 AC-2 AC-3 AC-4 AC-5 AC-6 AC-7 AC-8
 *
 * @implements REQ-LOAD-DEFORMABLE-001
 * @covers AC-7
 */

/**
 * @implements REQ-ATTACH-IO-001
 * @covers AC-2
 */

#include "RuntimeExecution.h"
#include "DebugRenderSession.h"
#include <omni/physx/IOvxPhysicsRead.h>
#include <omni/physx/RuntimeError.h>

#include "OvxPhysicsShared.h" // object enumeration shared with the write
#include "CallerStream.h"
#include "QueryDeviceBuffers.h" // device buffers reused across calls over a held query
#include "AttachmentObjectLookup.h"

#include <OvstageOutput.h> // buildPathList (no-string list); private to omni.physics.ovstage


#include "OmniPhysX.h"
#include "PhysXScene.h"
#include "ObjectDataQuery.h"
#include "ContactReport.h" // per-scene host contact report (getContactHeaderVector / getContactDataVector)
#include "ContactReadReduction.h" // host contact-sensor reductions (net forces, force matrices)

#include <omni/physx/IPhysxSettings.h> // kSettingOvstageReadPoolMaxMB
#include <carb/settings/ISettings.h>
#include "PhysXTools.h" // getWorldTransform, PhysXType
#include "internal/Internal.h"
#include "internal/InternalPhysXDatabase.h"
#include "internal/InternalActor.h"
#include "internal/InternalScene.h"
#include "internal/InternalDeformable.h"
#include "internal/InternalParticle.h"

#include <cudamanager/PxCudaContextManager.h>
#include <cudamanager/PxCudaContext.h>
#include "usdLoad/AttachedStage.h"
#include "usdLoad/LoadUsd.h"
#include "usdInterface/UsdInterface.h" // PhysXUsdPhysicsInterface::finishSetup

// Contact-sensor read (kOvxContactSensor): the raw per-step contact buffers, the schema-API bit that
// marks a body as a contact reporter, and the scene step dt that turns impulses into forces.
#include <omni/physx/IPhysxSimulation.h>
#include <omni/physx/ContactEvent.h>
#include "usdLoad/LoadTools.h"
#include "Setup.h"

#include <unordered_set>

// ADR-0008: source rigid output from the tensor backend's bulk PxDirectGPUAPI
// reads (device-resident, correct under suppressReadback) via a stageless, actor-set view.
#include "tensors/SimulationBackend.h"
#include "tensors/GlobalsAreBad.h"
#include "tensors/OvStageRowsVersion.h"
#include "tensors/gpu/GpuSimulationView.h"
#include "tensors/gpu/GpuArticulationView.h"
#include "tensors/gpu/GpuRigidContactView.h" // device net-force reduction reused for the DirectGPU contact read
#include "tensors/gpu/GpuRigidBodyView.h" // fused ovstage column read (fill + gather, no host block)
#include "tensors/cpu/CpuRigidBodyView.h" // host counterpart of the fused column gather
#include "tensors/cpu/CpuSimulationView.h"
#include "tensors/base/BasePointInstancerView.h" // the one reframe, shared with the kernel
#include "tensors/gpu/GpuPointInstancerView.h" // device reframe for point-instancer columns
#include "tensors/cpu/CpuPointInstancerView.h" // host reframe, the write's scatter target
#include "tensors/gpu/GpuPointSetReadView.h" // device gather for deformable sim-mesh, skin-mesh and particle columns
#include "deformables/PhysXDeformablePost.h" // the skinning events a skin-mesh gather is ordered against
#include "tensors/cpu/CpuArticulationView.h"
#include "tensors/gpu/CudaKernels.h" // fetchArtiDofAttributeOvStage (joint DOF gather)
#include "tensors/base/BaseSimulationView.h"
#include "tensors/base/BaseVehicleView.h" // ovstage vehicle wheel transforms (host-only)
#include "tensors/VehicleWheelOvStageRecord.h"
#include "tensors/CommonTypes.h"
#include <omni/physics/tensors/TensorDesc.h>
#include <omni/physics/tensors/ISimulationView.h>
#include <omni/physics/tensors/IRigidBodyView.h>
#include <omni/physics/tensors/IArticulationView.h>

#include <memory>

#include <omni/physx/IPhysx.h> // PhysXType (ePTActor / ePTLink / ...)

#include <PxPhysicsAPI.h>

#include <carb/logging/Log.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstring>
#include <functional>
#include <iterator>
#include <limits>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using namespace ::physx;
using namespace omni::physx;          // OmniPhysX, OvxAttr, kOvx* scopes, ePT* enum
using namespace omni::physx::internal;
using namespace omni::physx::usdparser;
using omni::physics::parse::IPhysicsSource;
using omni::physics::parse::ObjectKey;
using namespace omni::physx::ovx; // scanRigidRecords / bucketForScene / allPhysicsScenes / ...


namespace
{


// ----------------------------------------------------------------------------
// Session storage
// ----------------------------------------------------------------------------


// DEVICE columns only. They are sub-allocated from one buffer and each start is handed out as a
// DLTensor data pointer, which dlpack.h requires to be 256-byte aligned; padding every column up to
// that keeps each start aligned.
//
// Host columns get no such treatment and are not covered by this: they point into ordinary
// std::vector<float/int32_t/uint8_t> storage in GroupStore, whose alignment is whatever the
// allocator gives.
//
// That is deliberate, not an oversight. dlpack.h states the 256-byte requirement and then says of
// it: "multiple libraries (CuPy, PyTorch, TensorFlow, TVM, perhaps others) do not adhere to this
// 256 byte alignment requirement on CPU/CUDA/ROCm, and always use byte_offset=0 ... it is
// recommended to not rely on the data pointer being correctly aligned." Over-aligning host storage
// would put an over-aligned allocator on every host column to honour a guarantee the spec itself
// tells consumers not to depend on, and that every major consumer already ignores.
//
// So the contract is scoped to the device path rather than the storage widened to meet it. Do not
// restate this invariant as if it held for both.
constexpr size_t kColumnAlignFloats = 64; // 256 bytes
inline size_t alignColumnFloats(size_t floats)
{
    return ((floats + kColumnAlignFloats - 1) / kColumnAlignFloats) * kColumnAlignFloats;
}

// One typed column group, with the scratch the DLTensor aliases living here so it
// outlives the fetch. A fixed group stacks its rows in one tensor; an array group
// carries one tensor per prim.
struct GroupStore
{
    std::vector<float>    floats;  // SoA scratch: rows * comp (host path, float32 columns)
    std::vector<int32_t> ints; // Host scratch for int32 columns such as shapeCount.
    // Byte-wide host scratch for a column whose element type is not float32 -- today the two actor flags, which
    // the tensor API reports as uint8. Exactly one of `floats`, `ints`, `bytes`, `u64s` and `u32s` is filled per
    // group.
    std::vector<uint8_t>  bytes;
    // 64-bit host scratch, for a column whose elements are interned prim-path handles (ovx_primpath_t is
    // uint64) -- dofJointPath. Kept typed rather than folded into `bytes` so the emit writes handles, not
    // raw bytes, and finalizeGroup hands back a genuine uint64 tensor.
    std::vector<uint64_t> u64s;
    // 32-bit unsigned host scratch, for index columns whose "none" value is 0xFFFFFFFF -- the contact events'
    // instancer prototype and face indices.
    std::vector<uint32_t> u32s;
    // Element type of the emitted tensor; lanes are patched from the column width at finalize.
    // Defaults to float32, so a builder that does not care says nothing.
    DLDataType            dtype{ kDLFloat, 32, 1 };
    void*                 deviceData = nullptr; // device SoA buffer (GPU path); owned by the ReadSession
    int deviceOrdinal = -1; // -1 = host scratch; >=0 = kDLCUDA device ordinal
    // CUDA context deviceData was allocated in; selects the completion event this group publishes.
    PxCudaContextManager* ctxMgr = nullptr;
    // The ReadSession::held buffer deviceData lies in, whose event completes it; SIZE_MAX for a column of the
    // per-context pool.
    size_t held = SIZE_MAX;
    // One entry per tensor. A fixed group stacks every prim into one tensor and so has exactly one;
    // an ARRAY group is one tensor per prim (ovstage's shape -- see docs/ovstage_integration.md), so
    // a per-prim attribute belongs in ONE group carrying N of them, not N groups carrying one each.
    //
    // shapes is parallel to tensors and separate from it because each DLTensor::shape must point at
    // storage that outlives the fetch; patched to point into this vector when the group is handed
    // over. A fixed group whose rows carry their own dimensions (elementShape) stores its one tensor's
    // whole shape here, rows first.
    std::vector<int64_t>  shapes;  // [rows] per tensor
    std::vector<DLTensor> tensors;
    // One row's dimensions, published as trailing tensor axes with a single lane, for a value too
    // large or too irregular for DLDataType::lanes -- the inverse dynamics matrices (ADR-0060). Empty for
    // every other group, whose row width is its lane count.
    std::vector<int64_t>  elementShape;
    std::vector<uint32_t> indexMap; // array-slot scatter (instancer active subset); empty = identity
    ovx_primpath_list_t   list = OVX_INVALID_PRIMPATH_LIST;
    uint32_t              primCount = 0; // entries of `list` (fixed: one per row; array: one per tensor)
    ovx_token_t           attribute = OVX_INVALID_TOKEN;
    size_t attributeIndex = SIZE_MAX;
    bool                  isArray = false;
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    // The single column a fetched group points at; filled at fetch, valid until ovxReleaseRead.
    ovstage_read_column_t column{};
};

// A per-CUDA-context pool of released scratch buffers -- output columns (device
// memory) and pinned host staging -- reused across reads instead of freed and re-allocated every time.
// A buffer ENTERS at ovxReleaseRead, after this session's completion event has been waited (the exact
// point it was freed before), or when a query drops a buffer its reads held (QueryDeviceBuffers), after
// that buffer's ready event; no consumer can then still hold it. It LEAVES at the next read whose request
// its size covers.
//
// Both kinds sit under one context entry with ONE manager reference: a pooled pointer is only freeable
// through the manager that produced it, so the pool holds a reference on each manager it has any buffer
// for -- the pointer never outlives the manager, and pinning it also stops its address being recycled
// under a still-pooled entry. The reference drops only when the context's pool is flushed, which
// happens once per read for every pooled context no longer backed by a live scene
// (poolFlushStaleContexts), never on a plain acquire, so a warm read/release cycle keeps exactly one
// reference. A detached or destroyed context is reclaimed on the next read; at process exit the pool
// goes with the other globals.
struct PooledColumn
{
    uintptr_t ptr = 0; // CUdeviceptr for device buffers, host void* for pinned -- both held as uintptr_t
    size_t bytes = 0;
    uint64_t tag = 0; // a read's scratch: the version of the list still at its head; 0 for anything else
};

struct ContextPool
{
    std::vector<PooledColumn> deviceFree; // kDLCUDA output columns, freed with memFree
    std::vector<PooledColumn> pinnedFree; // pinned host staging, freed with memFreeHost
    size_t pooledBytes = 0;               // device + pinned bytes currently retained; bounded by the budget below
    bool refHeld = false;                 // one manager reference, held while this context has pooled anything
};

std::mutex g_poolMutex;
std::unordered_map<::physx::PxCudaContextManager*, ContextPool> g_pool;

// Set while the runtime tears the pool down for shutdown (ovxDrainColumnPools): a session that returns
// a buffer during teardown then FREES it rather than re-pooling into a pool that is about to be
// destroyed and whose managers releasePhysics() is about to release. Reset on the next read.
bool g_poolTeardown = false;

// The memory the pool may RETAIN per context, from /physics/ovstageReadPoolMaxMB (<= 0 DISABLES the
// pool, default 256 MiB). With the pool enabled a read allocates the columns it needs and the pool
// normally hands them back on the next read instead of freeing them -- a large win for the columns read
// every step -- but retaining them costs device memory. Once a context's pooled buffers reach this
// budget a further released buffer is freed rather than kept, which is no worse than before the pool
// existed. A value of 0 or less turns retention off entirely: every column is freed on release and
// allocated fresh on the next read, exactly as before the pool existed. Read per release (a cached
// settings lookup) so a runtime change takes effect immediately.
//
// Returns the retention budget in bytes, or 0 meaning DISABLED -- the release paths read 0 as "retain
// nothing" and free rather than pool.
size_t poolMaxBudgetBytes()
{
    carb::settings::ISettings* const settings = OmniPhysX::getInstance().getISettings();
    const int32_t maxMiB = settings ? settings->getAsInt(kSettingOvstageReadPoolMaxMB) : 256;
    // 0 or negative -> 0 bytes, which the release paths read as "pool disabled" (free, do not retain).
    return maxMiB > 0 ? (static_cast<size_t>(maxMiB) << 20) : 0;
}

// Best-fit over one free list -- the smallest buffer that still covers `bytes`, so a run of same-size
// reads recycles tightly rather than handing a large buffer to a small request and forcing the next
// large one to allocate. A nonzero `tag` prefers a buffer returned with it, whose head need not be
// uploaded again. 0 on a miss (the caller allocates). On a hit `capacityOut` is the buffer's ACTUAL size,
// which the caller must carry forward so it re-enters the pool at its true capacity rather than shrinking
// to whatever request last borrowed it, and `tagOut` the tag it was returned with. Caller holds
// g_poolMutex.
uintptr_t poolAcquireFrom(std::vector<PooledColumn>& freeList,
                          size_t bytes,
                          size_t& capacityOut,
                          uint64_t tag = 0,
                          uint64_t* tagOut = nullptr)
{
    size_t best = freeList.size();
    for (int pass = tag ? 0 : 1; pass < 2 && best == freeList.size(); ++pass)
    {
        for (size_t i = 0; i < freeList.size(); ++i)
            if ((pass == 1 || freeList[i].tag == tag) && freeList[i].bytes >= bytes &&
                (best == freeList.size() || freeList[i].bytes < freeList[best].bytes))
                best = i;
    }
    if (best == freeList.size())
        return 0;
    const uintptr_t ptr = freeList[best].ptr;
    capacityOut = freeList[best].bytes;
    if (tagOut)
        *tagOut = freeList[best].tag;
    freeList[best] = freeList.back();
    freeList.pop_back();
    // The reference is NOT dropped when this empties the list: buffers now checked out to a live read
    // will be returned, and the manager must stay alive until they are. Only flush drops it.
    return ptr;
}

uintptr_t poolAcquireColumn(::physx::PxCudaContextManager* mgr,
                            size_t bytes,
                            size_t& capacityOut,
                            uint64_t tag = 0,
                            uint64_t* tagOut = nullptr)
{
    if (!mgr || bytes == 0)
        return 0;
    std::lock_guard<std::mutex> lock(g_poolMutex);
    std::unordered_map<::physx::PxCudaContextManager*, ContextPool>::iterator it = g_pool.find(mgr);
    if (it == g_pool.end())
        return 0;
    const uintptr_t ptr = poolAcquireFrom(it->second.deviceFree, bytes, capacityOut, tag, tagOut);
    if (ptr)
        it->second.pooledBytes -= capacityOut; // no longer retained
    return ptr;
}

uintptr_t poolAcquirePinned(::physx::PxCudaContextManager* mgr, size_t bytes, size_t& capacityOut)
{
    if (!mgr || bytes == 0)
        return 0;
    std::lock_guard<std::mutex> lock(g_poolMutex);
    std::unordered_map<::physx::PxCudaContextManager*, ContextPool>::iterator it = g_pool.find(mgr);
    if (it == g_pool.end())
        return 0;
    const uintptr_t ptr = poolAcquireFrom(it->second.pinnedFree, bytes, capacityOut);
    if (ptr)
        it->second.pooledBytes -= capacityOut; // no longer retained
    return ptr;
}

// Take the pool's single manager reference on this context's first pooled buffer. Caller holds
// g_poolMutex and the ContextPool reference it passes.
void poolTakeReference(::physx::PxCudaContextManager* mgr, ContextPool& pool)
{
    if (!pool.refHeld)
    {
        mgr->acquireReference(); // the pool now owes this manager a free; keep it alive until flush
        pool.refHeld = true;
    }
}

// Enforce the retention budget on the ALREADY-retained set, not just on admission. The budget is
// read per release, so a budget LOWERED at runtime (256 MiB -> 64 MiB) must trim what earlier releases
// retained under the higher one -- the admit check alone is only a growth limit, which would leave the
// old bytes retained until the context is swept. Frees returned buffers only (the free lists), never a
// checked-out one, so it is safe at any time. Evicts arbitrarily within each list: this enforces the
// bound, it does NOT choose cold vs hot blocks to keep a phase-changed working set warm -- that is a
// separate eviction policy, deliberately out of scope. Caller holds g_poolMutex.
void poolTrimToBudget(ContextPool& pool, ::physx::PxCudaContext* cu, size_t budget)
{
    while (pool.pooledBytes > budget && !pool.deviceFree.empty())
    {
        const PooledColumn c = pool.deviceFree.back();
        pool.deviceFree.pop_back();
        pool.pooledBytes -= c.bytes;
        if (c.ptr)
            cu->memFree(static_cast<CUdeviceptr>(c.ptr));
    }
    while (pool.pooledBytes > budget && !pool.pinnedFree.empty())
    {
        const PooledColumn c = pool.pinnedFree.back();
        pool.pinnedFree.pop_back();
        pool.pooledBytes -= c.bytes;
        if (c.ptr)
            cu->memFreeHost(reinterpret_cast<void*>(c.ptr));
    }
}

// Return a device column to the pool, or free it outright when the pool is full or the context is
// unknown. The caller has already waited on the completion event, so the buffer is idle. `tag` is what
// poolAcquireFrom prefers it by.
bool poolReleaseColumn(::physx::PxCudaContextManager* mgr,
                       ::physx::PxCudaContext* cu,
                       uintptr_t ptr,
                       size_t bytes,
                       uint64_t tag = 0)
{
    if (!ptr)
        return true;
    const size_t budget = poolMaxBudgetBytes();
    if (!mgr || !cu || bytes == 0)
    {
        // Context unusable: free outright -- pooling and trimming both need a live context. A DISABLED
        // pool (budget 0) is deliberately NOT short-circuited here: it flows to the normal path so the
        // trim below empties the already-retained lists ("0 retains nothing"), not just this buffer.
        return cu && cu->memFree(static_cast<CUdeviceptr>(ptr)) == CUDA_SUCCESS;
    }
    std::lock_guard<std::mutex> lock(g_poolMutex);
    if (g_poolTeardown)
    {
        return cu->memFree(static_cast<CUdeviceptr>(ptr)) == CUDA_SUCCESS;
    }
    // find(), not operator[]: a rejected (over-budget or disabled) return must NOT default-insert an
    // empty entry. An entry with refHeld == false is a manager the pool holds a raw pointer to but
    // never took a reference on, so a later stale sweep would dereference it after the manager was
    // destroyed. The insert happens only on the retain path below, together with the reference.
    const std::unordered_map<::physx::PxCudaContextManager*, ContextPool>::iterator it = g_pool.find(mgr);
    // Trim the retained set to the current budget before deciding this release; the admit check below
    // only limits growth. With budget 0 (pool disabled at runtime) this empties the free lists, so a
    // disable frees what earlier releases retained under a higher budget, not just this buffer -- the
    // manager reference is dropped later by the stale sweep, which is the only point that can prove no
    // checked-out buffer still needs the context alive.
    if (it != g_pool.end() && it->second.pooledBytes > budget)
        poolTrimToBudget(it->second, cu, budget);
    const size_t held = (it != g_pool.end()) ? it->second.pooledBytes : 0;
    if (held + bytes > budget)
    {
        return cu->memFree(static_cast<CUdeviceptr>(ptr)) == CUDA_SUCCESS;
    }
    ContextPool& pool = g_pool[mgr];
    poolTakeReference(mgr, pool);
    pool.deviceFree.push_back({ ptr, bytes, tag });
    pool.pooledBytes += bytes;
    return true;
}

// The pinned-host counterpart: same rules, freed with memFreeHost rather than memFree.
bool poolReleasePinned(::physx::PxCudaContextManager* mgr, ::physx::PxCudaContext* cu, uintptr_t ptr, size_t bytes)
{
    if (!ptr)
        return true;
    const size_t budget = poolMaxBudgetBytes();
    if (!mgr || !cu || bytes == 0)
    {
        // Context unusable: free outright. A DISABLED pool (budget 0) flows to the normal path so the
        // trim below empties the already-retained lists -- see poolReleaseColumn.
        return cu && cu->memFreeHost(reinterpret_cast<void*>(ptr)) == CUDA_SUCCESS;
    }
    std::lock_guard<std::mutex> lock(g_poolMutex);
    if (g_poolTeardown)
    {
        return cu->memFreeHost(reinterpret_cast<void*>(ptr)) == CUDA_SUCCESS;
    }
    // find(), not operator[]: see poolReleaseColumn -- a rejected return must not leave an empty,
    // reference-less entry for the stale sweep to dereference after the manager is gone.
    const std::unordered_map<::physx::PxCudaContextManager*, ContextPool>::iterator it = g_pool.find(mgr);
    if (it != g_pool.end() && it->second.pooledBytes > budget)
        poolTrimToBudget(it->second, cu, budget); // enforce a possibly-lowered budget (see poolReleaseColumn)
    const size_t held = (it != g_pool.end()) ? it->second.pooledBytes : 0;
    if (held + bytes > budget)
    {
        return cu->memFreeHost(reinterpret_cast<void*>(ptr)) == CUDA_SUCCESS;
    }
    ContextPool& pool = g_pool[mgr];
    poolTakeReference(mgr, pool);
    pool.pinnedFree.push_back({ ptr, bytes });
    pool.pooledBytes += bytes;
    return true;
}

// A context's pooled buffers, lifted out of the pool so they can be freed after the pool lock is
// dropped. memFree/memFreeHost need the manager's OWN CUDA context current, so they run under that
// manager's CUDA lock; taking that lock under the pool lock would invert the order the read paths use
// (CUDA lock first). Move the free lists out under the pool lock, release it, then free.
struct ReclaimedPool
{
    ::physx::PxCudaContextManager* mgr = nullptr;
    std::vector<PooledColumn> deviceBuffers;
    std::vector<PooledColumn> pinnedBuffers;
    bool refHeld = false;
};

// Free every buffer in each reclaimed pool under its manager's CUDA lock, then drop the reference the
// pool held on that manager. Safe at any time: the pool holds only released buffers, so nothing a
// consumer still holds is freed.
void freeReclaimedPools(std::vector<ReclaimedPool>& reclaimed)
{
    for (ReclaimedPool& r : reclaimed)
    {
        // Dereference the manager only if the pool owned a reference on it. An entry with
        // refHeld == false never pinned the manager (a reference is taken with the first retained
        // buffer, before any buffer is stored), so it may already be destroyed -- getCudaContext()
        // on it would be a use-after-free -- and it holds no buffers to free anyway.
        if (r.refHeld && r.mgr && r.mgr->getCudaContext())
        {
            PxScopedCudaLock _lock(*r.mgr);
            PxCudaContext* cu = r.mgr->getCudaContext();
            for (const PooledColumn& c : r.deviceBuffers)
                if (c.ptr)
                    cu->memFree(static_cast<CUdeviceptr>(c.ptr));
            for (const PooledColumn& c : r.pinnedBuffers)
                if (c.ptr)
                    cu->memFreeHost(reinterpret_cast<void*>(c.ptr));
        }
        if (r.refHeld && r.mgr)
            r.mgr->release(); // matches the acquireReference in poolTakeReference
    }
}

// Reclaim every pooled context NOT in `live` -- one with no live scene keeping it will never serve
// another read, so its pooled memory and the reference pinning its manager are released. An empty
// `live` flushes all. Called once per read with the live context set, so a detached or destroyed
// context is reclaimed on the next read rather than pinned to process exit.
void poolFlushStaleContexts(const std::unordered_set<::physx::PxCudaContextManager*>& live)
{
    std::vector<ReclaimedPool> reclaimed;
    {
        std::lock_guard<std::mutex> lock(g_poolMutex);
        for (std::unordered_map<::physx::PxCudaContextManager*, ContextPool>::iterator it = g_pool.begin();
             it != g_pool.end();)
        {
            if (!it->first || live.find(it->first) == live.end())
            {
                reclaimed.push_back({ it->first, std::move(it->second.deviceFree),
                                  std::move(it->second.pinnedFree), it->second.refHeld });
                it = g_pool.erase(it);
            }
            else
            {
                ++it;
            }
        }
    }
    freeReclaimedPools(reclaimed);
}

// Device columns owned by a session, bucketed by the CUDA context that allocated them. A pointer
// and an event are only meaningful in their own context, so both the free and the completion wait
// must go through the manager the allocation came from.
struct DeviceContextAllocs
{
    // A REFERENCE, not an observer. A borrowed device column can outlive the attach that produced
    // it -- the Python frontend deliberately lets a Warp array keep the read session alive past
    // detach_ovstage() -- and a later attach may build a new PxCudaContextManager when the CUDA
    // launch settings or device count changed. Releasing through the old pointer then locks,
    // synchronises and frees through a destroyed manager.
    //
    // PxCudaContextManager is reference counted for exactly this ("holding a reference guarantees
    // it stays alive", PxCudaContextManager.h): the session acquires one when the context first
    // enters it and releases it in ovxReleaseRead after the frees, so the manager cannot be
    // destroyed while this session still owes it a free.
    PxCudaContextManager* ctxMgr = nullptr;
    // Device columns (kDLCUDA); returned to the per-context pool in ovxReleaseRead. Each carries its
    // byte size so release can hand it back to a size-keyed free list. Held as
    // uintptr_t to keep the CUDA driver types out of the session storage.
    std::vector<PooledColumn> buffers;
    // Pinned host staging buffers: sources for the read's async HtoD copies -- the
    // reframe matrices and the pending-particle patch. Session-owned so a queued copy still has its
    // source when the function that filled it returns; returned to the pinned side of the same pool at
    // ovxReleaseRead, past the SAME completion wait that orders the copies, so no streamSynchronize is
    // needed on the read path.
    std::vector<PooledColumn> pinned;
    // Pageable fallback when pinned staging allocation fails for particle positions/velocities
    // (float32 only) whose upload is still pending. Their CPU values must be copied into the GPU
    // read result; ordinary device gathers need no such temporary host source. Retained until CUDA
    // completion is confirmed, or deliberately left allocated if cleanup cannot confirm it.
    std::vector<std::unique_ptr<float[]>> pageable;
    // Completion event for this context's device work, recorded on its null stream once every column
    // has been gathered and handed to the consumer via ovstage_read_column_t::data.cuda_sync
    // (ADR-0008). Non-zero only once recorded. Destroyed in ovxReleaseRead.
    uintptr_t event = 0;
    // No event AND no successful drain: nothing in the process can say whether this context's
    // gathers finished. Distinct from `event == 0` alone, which also covers the benign case where
    // the event could not be recorded but the blocking fallback drained successfully -- there the
    // columns ARE complete and the buffers ARE safe to free.
    //
    // An unknown completion rejects read creation. Cleanup must not free a copy
    // source or destination until it successfully waits for the work.
    bool completionUnknown = false;
};

// A borrowed view of a query's resolved prim-set selection, carried on the read/plan state so a builder
// gates each enumerated row without a signature change. `keys == nullptr` means "no selection" (whole
// set): admits everything. A non-null but empty set admits nothing (a valid empty query). The pointed-to
// set lives on the QueryState for the call's duration; it is a filter over the returned enumeration only
// and is never folded into the shared per-scene caches (REQ-READ-SELECT-001 AC-5).
struct KeySelection
{
    const std::unordered_set<ObjectKey, ObjectKey::Hash>* keys = nullptr;
    bool active() const
    {
        return keys != nullptr;
    }
    bool admits(const ObjectKey& k) const
    {
        return keys == nullptr || keys->find(k) != keys->end();
    }
};

// A contact query's rows, resolved once at query-open by ovxQueryContacts (ADR-0044): the sensor keys in
// selection order then match order, and for each sensor its `filterCount` filter keys, row-major. The
// kOvxContactSensor row rule is applied to these at each read, not here, so a schema toggle stays live.
// Immutable once built and shared between the query and the reads that borrow it.
struct ContactQuerySpec
{
    std::vector<ObjectKey> sensors;
    std::vector<ObjectKey> filters; // sensors.size() * filterCount
    uint32_t filterCount = 0;
};

// The joints a selected query reads in one scene, packed from the scene's joint records and kept by the query until
// those records or the view they index change, so its reads resolve nothing per joint (ADR-0055): the kept joints'
// records in the order the group emits them, and the joint key and handle of every row.
struct SelectedJointRows
{
    // The scene's record version and view generation these were packed from; 0 for none.
    uint64_t sourceVersion = 0;
    uint64_t sourceGeneration = 0;
    std::vector<omni::physx::tensors::ArticulationDofOvStageRecord> recs;
    uint64_t recsVersion = 0;
    std::vector<ObjectKey> dofKeys;
    std::vector<ovx_primpath_t> dofHandles;
    // DirectGPU: the view rows a partial fetch copies; empty on a CPU scene, or when the joints touch every
    // articulation of the view.
    std::vector<PxU32> fetchRows;
    // The records, each naming its articulation by its position in `fetchRows`, and their content version.
    std::vector<omni::physx::tensors::ArticulationDofOvStageRecord> fetchRecs;
    uint64_t fetchVersion = 0;
    // The head a partial fetch uploads (`fetchRecs`, then the articulations' GPU indices), built by its first read.
    std::shared_ptr<const std::vector<uint8_t>> fetchHead;
};

// One device buffer a stream-ordered read gathers into (ADR-0055): its output columns in `buffer.data`, and in
// `buffer.scratch` the list its view expects at the head, then the view's PhysX staging. Taken from the read's query
// and given back at release with `buffer.ready` recorded after the read's last use, so a held query's reads gather
// into the same device memory, upload a list only when its content changes, and keep their tensor pointers.
struct HeldReadBuffer
{
    QueryDeviceBuffers::Key key;
    PxCudaContextManager* ctxMgr = nullptr; // referenced while held
    size_t bytes = 0; // of `buffer.data`
    QueryDeviceBuffers::Buffer buffer;
    // Where the gathers run: the caller's stream, or the context's legacy default stream when the caller's belongs
    // to another context. `waitEvent` is the caller's event, still to be waited on the device.
    uintptr_t stream = 0;
    uintptr_t waitEvent = 0;
    // The list that heads `buffer.scratch` and its content version, uploaded on `stream` unless the scratch holds it.
    // Owned in `ownedHead`, shared with a view's kept plans in `sharedHead`, or borrowed from a cache that outlives
    // the read's planning and dispatch.
    std::vector<uint8_t> ownedHead;
    std::shared_ptr<const std::vector<uint8_t>> sharedHead;
    const void* head = nullptr;
    size_t headBytes = 0;
    uint64_t version = 0;
    // The device work, queued on `stream` once every builder has planned. Each returns false on failure, having
    // logged it.
    std::vector<std::function<bool(const omni::physx::tensors::OvStageDeviceReadArgs&)>> gathers;
    // The backend's scene view the gathers were planned over, if built, and its generation: a view rebuilt before
    // they are queued freed what they hold.
    const void* sceneView = nullptr;
    uint64_t sceneViewGeneration = 0;
    // False once work was queued into the buffer and its completion could not be recorded: nothing proves when it
    // is idle, so release keeps it rather than parking or freeing it.
    bool settled = true;
};

// A host column kept with its query and refilled in place on the next read of the same tokens and rows.
// Device columns already park this way (QueryDeviceBuffers). A CPU read's columns are ordinary vectors,
// rebuilt (prim list, tensors, view) on every call. The refill still gathers: a revolute DOF is scaled
// and signed, so the parked memory is only storage until getDofStateColumnsOvStage / getRootStateColumnsOvStage
// writes the post-step values into it. The parked groups keep their prim lists, so a replay hands out the
// same valid lists; see ovxReleaseGroup.
struct HostReplayColumn
{
    size_t groupIndex = 0;
    omni::physx::tensors::BaseArticulationView::DofStateQuantity dof =
        omni::physx::tensors::BaseArticulationView::DofStateQuantity::eNone;
    omni::physx::tensors::BaseArticulationView::RootStateQuantity root =
        omni::physx::tensors::BaseArticulationView::RootStateQuantity::eNone;
    uint32_t width = 1;
};

struct HostReplayScene
{
    enum class Kind : uint8_t
    {
        kDofState,
        kRootState
    };
    Kind kind = Kind::kDofState;
    PxScene* scene = nullptr;
    uint64_t viewGeneration = 0;
    // Joint records: the cache version they were packed from. A mismatch means the DOF list moved.
    uint64_t recsVersion = 0;
    bool selected = false;
    uint32_t numRows = 0;
    std::vector<uint32_t> rootRows;
    std::vector<HostReplayColumn> columns;
};

struct HostReplay
{
    // Set before the read is published. While set, releasing a group keeps its prim list; only the end
    // of the session or of its park destroys the lists.
    bool valid = false;
    // Set when this read emitted a column the refill does not know how to refresh. The whole read
    // stays on the rebuild path; a partial refill would publish a stale column next to a fresh one.
    bool disqualified = false;
    // True when every attribute was named by token (string.ptr == null). A string request rebuilds.
    bool tokenKeyed = false;
    bool hasSummary = false;
    uint64_t recordVersion = 0;
    size_t totalPrimCount = 0;
    std::vector<ovx_token_t> tokens;
    std::vector<HostReplayScene> scenes;
};

struct ReadSession
{
    // The attach this read was built against; see QueryState::attach. Release destroys prim lists
    // THROUGH `dict`, so a stale session must drop its entries rather than dereference it.
    uint64_t attach = 0;
    bool debugRender = false;
    ovx_path_dictionary_t* dict = nullptr;
    std::vector<GroupStore> groups;
    size_t cursor = 0;
    std::vector<OvxReadAttributeResult> attributeResults;
    std::unordered_map<std::string, size_t> attributeIndices;

    // An omission also takes the read off the replay path: the omitted scene emitted no group, so a
    // refill would keep publishing its absence after the scene becomes ready.
    void omit(const std::string& name, uint32_t reason)
    {
        disqualifyReplay();
        const auto found = attributeIndices.find(name);
        if (found != attributeIndices.end())
            attributeResults[found->second].omissionReasons |= reason;
    }

    void omit(const std::vector<std::string>& names, uint32_t reason)
    {
        disqualifyReplay();
        for (const std::string& name : names)
            omit(name, reason);
    }

    void omitAll(uint32_t reason)
    {
        disqualifyReplay();
        for (OvxReadAttributeResult& result : attributeResults)
            if (result.attribute != OVX_INVALID_TOKEN)
                result.omissionReasons |= reason;
    }

    void recordGroup(GroupStore& group, const std::string& requestedName)
    {
        const auto found = attributeIndices.find(requestedName);
        if (found != attributeIndices.end())
        {
            group.attributeIndex = found->second;
            ++attributeResults[found->second].groupCount;
        }
    }

    // Borrowed prim-set selection for this read (default: whole set). Set from the query's resolved
    // selection before buildGroups; each builder gates its emitted rows on it via selection.admits(key).
    KeySelection selection;
    // Borrowed from the query with `selection`: the joints it keeps per scene.
    std::unordered_map<const PxScene*, SelectedJointRows>* selectedJoints = nullptr;
    // Borrowed contact-query rows (null for every other query), set with `selection` and valid for the
    // same locked call. `queryId` names the query they belong to, the key of its cached device reducer.
    const ContactQuerySpec* contactSpec = nullptr;
    uint64_t queryId = 0;

    // How many live groups hold each prim list. Groups over one prim set share a list, so a list is destroyed
    // when the last of them is released -- this counts them, so a release is O(1) rather than a scan of `groups`.
    std::unordered_map<ovx_primpath_list_t, uint32_t> listRefs;

    // A known backend failure rejects the entire session before it is published.
    // Expected unavailability is tracked separately in the optional attribute summaries.
    bool backendFailed = false;
    // One bucket per context the read touched. A session spans every scene, and under
    // /physics/sceneMultiGPUMode scenes are handed round-robin context managers, so a single read
    // can own buffers on several devices.
    std::vector<DeviceContextAllocs> deviceAllocs;

    // The caller's producer handoff and its resolved stream (ADR-0055). Stream-ordered gathers run on that stream;
    // everything read on the host or on the legacy default stream first waits for the handoff on the host, which
    // `producerWaited` records.
    ovstage_cuda_sync_t producer{};
    CallerStream caller;
    bool producerWaited = false;
    // The query's reusable device buffers, shared because the read may outlive its query, and the ones this read
    // holds.
    std::shared_ptr<QueryDeviceBuffers> queryBuffers;
    std::vector<HeldReadBuffer> held;
    // Set when the read was refused, its reason already reported: it publishes nothing.
    bool refused = false;
    // Set when the gathers are recorded into a CUDA graph rather than run: the caller's replays run them, each
    // recording the completion event of the buffers it gathers into.
    bool captured = false;
    // The scenes the read held rows in, on the host or the device, which the query keeps for its next read's host
    // wait (readWaitsOnHost).
    std::vector<PxScene*> scenes;
    // Armed by the CPU joint-state and root-state builders, committed once the read's groups are all
    // covered. Release parks the session on the query; the next read refills `scenes` in place.
    HostReplay hostReplay;

    void disqualifyReplay()
    {
        hostReplay.disqualified = true;
        hostReplay.scenes.clear();
    }

    void noteScene(PxScene* scene)
    {
        if (scene && std::find(scenes.begin(), scenes.end(), scene) == scenes.end())
            scenes.push_back(scene);
    }

    // For a captured read that failed: part of its gathers may be recorded, which the caller's graph would still replay
    // into its buffers, and the context cannot be waited for while it captures, so release keeps the buffers from the
    // query rather than reusing them.
    void keepCapturedFromQuery()
    {
        if (captured)
            for (HeldReadBuffer& h : held)
                h.settled = false;
    }

    // Refuses the read, reporting `why` once: the first reason is the one the caller can act on.
    void refuse(const char* why)
    {
        if (!refused)
            OVX_RUNTIME_ERROR("ovxReadAttributes: %s; nothing was read.", why);
        refused = true;
    }

    // Readies data read on the host or gathered on the legacy default stream: waits on the host, once, for the
    // caller's producer. A read on a capturing stream cannot wait, nor record that work, and is refused. `what`
    // names the data in the refusal.
    bool hostReady(const char* what)
    {
        if (caller.capturing)
        {
            const std::string why =
                std::string("the stream is being captured into a CUDA graph, and this read holds ") + what +
                ", which a capture cannot record";
            refuse(why.c_str());
            return false;
        }
        if (producerWaited || refused)
            return !refused;
        producerWaited = waitForCallerProducer(producer, "ovxReadAttributes", "nothing was read");
        refused = !producerWaited;
        return producerWaited;
    }

    // The same, for the rows of `scene`.
    bool hostReady(const char* what, PxScene* scene)
    {
        noteScene(scene);
        return hostReady(what);
    }

    // Acquire an output-column buffer of `bytes` for `mgr`'s context, from the per-context pool when
    // one fits and by allocating otherwise. The returned buffer is owned by the
    // session and returned to the pool at release. Returns 0 on allocation failure.
    uintptr_t acquireColumn(PxCudaContextManager* mgr, PxCudaContext* cu, size_t bytes)
    {
        size_t capacity = bytes;
        uintptr_t buf = poolAcquireColumn(mgr, bytes, capacity);
        if (!buf)
        {
            CUdeviceptr fresh = 0;
            if (!cu || cu->memAlloc(&fresh, bytes) != 0 || !fresh)
                return 0;
            buf = static_cast<uintptr_t>(fresh);
            capacity = bytes;
        }
        // Recorded at the buffer's true capacity, not the request, so release re-pools it there.
        deviceAllocsFor(mgr).buffers.push_back({ buf, capacity });
        return buf;
    }

    // Acquire a pinned host staging buffer of at least `bytes` for `mgr`'s context, from the pinned
    // side of the per-context pool when one fits and by allocating (memHostAlloc) otherwise. Pinned so
    // the HtoD copy that reads it is genuinely async, and session-owned so it
    // survives to release, where it is returned to the pool past the completion wait. Returns null on
    // failure. `outBytes` is the buffer's true capacity, which the caller may use to bound its writes.
    void* acquirePinned(PxCudaContextManager* mgr, PxCudaContext* cu, size_t bytes, size_t& outBytes)
    {
        size_t capacity = bytes;
        uintptr_t buf = poolAcquirePinned(mgr, bytes, capacity);
        if (!buf)
        {
            void* fresh = nullptr;
            if (!cu || cu->memHostAlloc(&fresh, bytes, 0) != 0 || !fresh)
                return nullptr;
            buf = reinterpret_cast<uintptr_t>(fresh);
            capacity = bytes;
        }
        deviceAllocsFor(mgr).pinned.push_back({ buf, capacity });
        outBytes = capacity;
        return reinterpret_cast<void*>(buf);
    }

    // The one place a context manager enters a session, so the one place the reference is taken.
    DeviceContextAllocs& deviceAllocsFor(PxCudaContextManager* mgr)
    {
        for (DeviceContextAllocs& a : deviceAllocs)
            if (a.ctxMgr == mgr)
                return a;
        deviceAllocs.emplace_back();
        deviceAllocs.back().ctxMgr = mgr;
        if (mgr)
            mgr->acquireReference(); // matched in ovxReleaseRead, after this context's frees
        return deviceAllocs.back();
    }
};

// Why a captured read without a plan held on its query is refused (ADR-0055).
constexpr const char* kCaptureNeedsHeldPlan =
    "the stream is being captured into a CUDA graph, and a captured read cannot allocate or upload: read once outside "
    "the capture over the same query, with the same attributes and rows, and release that read before the capture; "
    "a graph captures one read per query";

// The superset view of the backend's scene view a read gathers through, if any.
enum class CapturedSuperset
{
    eNone,
    eRigid,
    eArticulation
};

// Whether a read being captured finds the backend's scene view current and the superset view it reads built, as the
// read outside the capture before it left them (ADR-0055). Building or rebuilding either allocates, and releasing the
// old one waits, none of which a capture can hold; an object created or removed since rebuilds them. Builds and
// releases nothing.
bool capturedSceneViewCurrent(PxScene* scene, CapturedSuperset superset)
{
    omni::physx::tensors::SimulationBackend* const backend = omni::physx::tensors::GetSimulationBackend();
    omni::physx::tensors::GpuSimulationView* const sv = backend ? backend->currentSceneView(scene) : nullptr;
    if (!sv)
        return false;
    if (superset == CapturedSuperset::eRigid)
        return sv->hasSupersetRigidView();
    if (superset == CapturedSuperset::eArticulation)
        return sv->hasSupersetArticulationView();
    return true;
}

// A nonzero content version for a held read buffer's plan: equal heads planned over the same view generation, with
// the same column and staging sizes in `shape`, share it, so a held query's next read finds the parked scratch
// current and uploads nothing (ADR-0055). `contentVersion` stands for a head too large to hash every read whose
// cache already versions its content.
uint64_t heldReadVersion(uint64_t contentVersion, uint64_t generation, uint64_t shape)
{
    uint64_t hash = (1469598103934665603ull ^ generation) * 1099511628211ull;
    hash = (hash ^ shape) * 1099511628211ull;
    hash = (hash ^ contentVersion) * 1099511628211ull;
    return hash ? hash : 1;
}

uint64_t heldReadVersion(const std::vector<uint8_t>& head, uint64_t generation, uint64_t shape)
{
    uint64_t hash = (1469598103934665603ull ^ generation) * 1099511628211ull;
    hash = (hash ^ shape) * 1099511628211ull;
    for (size_t at = 0; at + sizeof(uint32_t) <= head.size(); at += sizeof(uint32_t))
    {
        uint32_t word = 0;
        std::memcpy(&word, head.data() + at, sizeof(word));
        hash = (hash ^ word) * 1099511628211ull;
    }
    return hash ? hash : 1;
}

// Holds the query's buffer `key` for one stream-ordered gather set in `ctxMgr`'s context (ADR-0055): `bytes` of
// output columns and `scratchBytes` of scratch headed by the `headBytes` at `head` -- `ownedHead`'s, when given --
// whose content version is `version`. Takes the parked buffer when it is large enough, else one from the read buffer
// pool (ADR-0027), else a new one. A read on a capturing stream may neither allocate nor upload, so only a parked
// buffer already holding this version serves it, and the read is refused otherwise. The gathers run on the caller's
// stream, or, when it belongs to another context, on this context's legacy default stream after a host wait for the
// caller's producer. Returns the buffer's index in `s.held`, or SIZE_MAX with the read failed or refused. Call under
// `ctxMgr`'s lock.
size_t holdReadBuffer(ReadSession& s,
                      PxCudaContextManager* ctxMgr,
                      const QueryDeviceBuffers::Key& key,
                      size_t bytes,
                      size_t scratchBytes,
                      std::vector<uint8_t>&& ownedHead,
                      const void* head,
                      size_t headBytes,
                      uint64_t version)
{
    omni::physx::IOptionalCuda* const cuda = omni::physx::cudaShimWrappers::getCudaShim();
    PxCudaContext* const cu = ctxMgr ? ctxMgr->getCudaContext() : nullptr;
    if (!cuda || !cu || !s.queryBuffers || bytes == 0 || scratchBytes == 0)
    {
        s.backendFailed = true;
        return SIZE_MAX;
    }
    // Versions name a head only within one key's buffers, and a scratch can reach another key's read through the pool.
    version = heldReadVersion(version, QueryDeviceBuffers::KeyHash()(key), 0);
    PxScene* const scene = static_cast<PxScene*>(const_cast<void*>(key.scene));
    s.noteScene(scene);
    const bool capturing = s.caller.capturing;
    const bool shares = s.caller.sharesContext(reinterpret_cast<uintptr_t>(ctxMgr->getContext()));
    if (!shares && !s.hostReady("a scene in another CUDA context than the stream's"))
        return SIZE_MAX;
    const uintptr_t stream = shares ? s.caller.stream : 0;
    if (stream == 0 && currentLegacyStreamHeldByCapture())
    {
        s.refuse("the legacy default stream cannot be used while a blocking stream of its CUDA context is being "
                 "captured into a CUDA graph, and using it would invalidate that capture");
        return SIZE_MAX;
    }
    if (capturing && !s.queryBuffers->holds(key, ctxMgr, bytes, version))
    {
        s.refuse(kCaptureNeedsHeldPlan);
        return SIZE_MAX;
    }

    HeldReadBuffer h;
    h.key = key;
    h.ctxMgr = ctxMgr;
    ctxMgr->acquireReference(); // released at the read's release; a parked buffer hands over none
    h.bytes = bytes;
    h.stream = stream;
    h.waitEvent = shares ? s.caller.waitEvent : 0;
    h.ownedHead = std::move(ownedHead);
    h.head = h.ownedHead.empty() ? head : h.ownedHead.data();
    h.headBytes = h.ownedHead.empty() ? headBytes : h.ownedHead.size();
    h.version = version;
    // An allocation of at least `size` for a buffer the query does not hold: from the read buffer pool when it has
    // one -- preferring a scratch whose head still holds `wanted` -- else new. 0 on failure. `held` is the version
    // of the list the allocation still holds, 0 for none.
    const auto acquire = [&](size_t size, size_t& capacity, uint64_t wanted, uint64_t& held) -> CUdeviceptr
    {
        CUdeviceptr ptr = takeFromReadPool(ctxMgr, size, capacity, wanted, &held);
        if (!ptr && cu->memAlloc(&ptr, size) == CUDA_SUCCESS)
        {
            capacity = size;
            held = 0;
        }
        return ptr;
    };
    bool freeFailed = false;
    const bool taken = s.queryBuffers->take(key, ctxMgr, bytes, h.buffer, freeFailed, /*orLarger*/ true);
    if (freeFailed)
        OVX_RUNTIME_ERROR("ovxReadAttributes: could not reclaim a parked CUDA buffer of the query.");
    bool ok = taken || !capturing;
    if (ok && !taken)
    {
        size_t capacity = 0;
        uint64_t held = 0;
        h.buffer.data = acquire(bytes, capacity, 0, held);
        ok = h.buffer.data != 0;
        h.buffer.dataBytes = ok ? capacity : 0;
    }
    if (ok && h.buffer.scratchBytes < scratchBytes)
    {
        // A larger layout: the last read may still be reading the old scratch, so it goes back to the pool once that
        // read is done.
        ok = !capturing &&
             (!h.buffer.scratch || ((!h.buffer.ready || cuda->eventSynchronize(h.buffer.ready, nullptr)) &&
                                    returnToReadPool(ctxMgr, h.buffer.scratch, h.buffer.scratchBytes,
                                                     h.buffer.scratchVersion)));
        if (ok)
        {
            h.buffer.scratch = 0;
            h.buffer.scratchBytes = 0;
            h.buffer.scratchVersion = 0;
            h.buffer.recsVersion = 0;
            size_t capacity = 0;
            uint64_t held = 0;
            h.buffer.scratch = acquire(scratchBytes, capacity, version, held);
            ok = h.buffer.scratch != 0;
            if (ok)
            {
                h.buffer.scratchBytes = capacity;
                h.buffer.scratchVersion = held;
            }
        }
    }
    for (uintptr_t* event : { &h.buffer.ready, &h.buffer.fork, &h.buffer.join })
        ok = ok && (*event || cuda->eventCreate(event, CU_EVENT_DISABLE_TIMING, nullptr));
    if (omni::physx::tensors::SimulationBackend* const backend = omni::physx::tensors::GetSimulationBackend())
        h.sceneView = backend->currentSceneView(scene, &h.sceneViewGeneration);
    s.held.push_back(std::move(h));
    if (!ok)
    {
        if (capturing)
            s.refuse("the stream is being captured into a CUDA graph, and the query's device buffers for this read "
                     "changed since they were parked");
        else
            s.backendFailed = true;
        return SIZE_MAX;
    }
    return s.held.size() - 1;
}

// The same, for a head a view keeps with its plans (OvStageReadPlans): shared, not copied, for as long as the read
// holds the buffer.
size_t holdReadBuffer(ReadSession& s,
                      PxCudaContextManager* ctxMgr,
                      const QueryDeviceBuffers::Key& key,
                      size_t bytes,
                      size_t scratchBytes,
                      const std::shared_ptr<const std::vector<uint8_t>>& head,
                      uint64_t version)
{
    const size_t held = holdReadBuffer(s, ctxMgr, key, bytes, scratchBytes, {}, head ? head->data() : nullptr,
                                       head ? head->size() : 0, version);
    if (held != SIZE_MAX)
        s.held[held].sharedHead = head;
    return held;
}

// One stream-ordered articulation record read (ADR-0055): holds the query buffer `key` in `ctxMgr`'s context for
// `columns` over the `numRecords` records at `records`, gives each column its span of `columnFloats` floats, and
// registers the gather. `recordsVersion` names the content of the records, which the buffer borrows until the read
// is dispatched; 0 copies and hashes them. With `fetchRows`, the read fetches only those view rows' articulations,
// which the records name by position in the list (planOvStageRecordRead), and the head it uploads is the records then
// those articulations' GPU indices: built into `keptHead` when that is given empty, shared from it when not, and
// built for this read alone without one. Returns the held buffer's index, or SIZE_MAX with the read failed or
// refused. Call under `ctxMgr`'s lock.
size_t holdRecordRead(ReadSession& s,
                      PxCudaContextManager* ctxMgr,
                      const QueryDeviceBuffers::Key& key,
                      omni::physx::tensors::GpuArticulationView* view,
                      uint64_t generation,
                      const void* records,
                      PxU32 numRecords,
                      size_t recordBytes,
                      uint64_t recordsVersion,
                      std::vector<omni::physx::tensors::GpuArticulationView::OvStageRecordReadColumn>& columns,
                      const std::vector<size_t>& columnFloats,
                      const PxU32* fetchRows = nullptr,
                      PxU32 fetchCount = 0,
                      std::shared_ptr<const std::vector<uint8_t>>* keptHead = nullptr)
{
    omni::physx::tensors::GpuArticulationView::OvStageRecordReadPlan plan;
    std::vector<uint8_t> fetchHead;
    size_t scratchBytes = 0;
    if (!view->planOvStageRecordRead(numRecords, recordBytes, columns.data(), static_cast<PxU32>(columns.size()),
                                     fetchRows, fetchCount, plan, fetchHead, scratchBytes))
    {
        s.backendFailed = true;
        return SIZE_MAX;
    }
    size_t totalFloats = 0;
    for (const size_t floats : columnFloats)
        totalFloats += alignColumnFloats(floats);
    const size_t columnBytes = totalFloats * sizeof(float);
    const size_t headBytes = size_t(numRecords) * recordBytes;
    const uint64_t shape = columnBytes ^ (uint64_t(scratchBytes) << 32);
    // The records, then, for a partial fetch, the GPU indices of its articulations, where the scratch puts them.
    const auto buildHead = [&]()
    {
        const uint8_t* const bytes = static_cast<const uint8_t*>(records);
        std::vector<uint8_t> head(bytes, bytes + headBytes);
        if (!fetchHead.empty())
        {
            head.resize(omni::physx::tensors::OvStageScratch::alignUp(headBytes), 0);
            head.insert(head.end(), fetchHead.begin(), fetchHead.end());
        }
        return head;
    };
    size_t held = SIZE_MAX;
    if (!fetchHead.empty() && keptHead && recordsVersion)
    {
        if (!*keptHead)
            *keptHead = std::make_shared<const std::vector<uint8_t>>(buildHead());
        held = holdReadBuffer(s, ctxMgr, key, columnBytes, scratchBytes, *keptHead,
                              heldReadVersion(recordsVersion, generation, shape));
    }
    else
    {
        std::vector<uint8_t> ownedHead;
        if (!recordsVersion || !fetchHead.empty())
            ownedHead = buildHead();
        const uint64_t version = recordsVersion ? heldReadVersion(recordsVersion, generation, shape) :
                                                  heldReadVersion(ownedHead, generation, shape);
        held = holdReadBuffer(s, ctxMgr, key, columnBytes, scratchBytes, std::move(ownedHead), records, headBytes,
                              version);
    }
    if (held == SIZE_MAX)
        return SIZE_MAX;
    CUdeviceptr at = s.held[held].buffer.data;
    for (size_t c = 0; c < columns.size(); ++c)
    {
        columns[c].dst = reinterpret_cast<float*>(at);
        at += alignColumnFloats(columnFloats[c]) * sizeof(float);
    }
    s.held[held].gathers.push_back(
        [view, plan, columns](const omni::physx::tensors::OvStageDeviceReadArgs& args)
        { return view->readOvStageRecordColumns(args, plan, columns.data(), static_cast<PxU32>(columns.size())); });
    return held;
}

// Queues every held buffer's gathers on its stream (ADR-0055): after the caller's wait event and the buffer's last
// use, behind the upload of its head when its content changed, and followed by its completion event, which a
// captured read records at each replay. False when a view was rebuilt since the gathers were planned, or when an
// ordering, an upload or a gather failed, or a completion could not be recorded.
bool dispatchHeldReads(ReadSession& s)
{
    omni::physx::IOptionalCuda* const cuda = omni::physx::cudaShimWrappers::getCudaShim();
    if (!cuda)
        return s.held.empty();
    const bool capturing = s.caller.capturing;
    // Before anything is queued, so a failure partway keeps the buffers from the query (keepCapturedFromQuery).
    s.captured = capturing && !s.held.empty();
    omni::physx::tensors::SimulationBackend* const backend = omni::physx::tensors::GetSimulationBackend();
    bool ok = true;
    for (HeldReadBuffer& h : s.held)
    {
        if (h.gathers.empty())
            continue;
        uint64_t generation = h.sceneViewGeneration;
        const void* const view =
            backend ? backend->currentSceneView(static_cast<PxScene*>(const_cast<void*>(h.key.scene)), &generation) :
                      h.sceneView;
        if (h.sceneView && (view != h.sceneView || generation != h.sceneViewGeneration))
        {
            OVX_RUNTIME_ERROR("ovxReadAttributes: a view the read planned over was rebuilt before its gathers were "
                              "queued.");
            h.gathers.clear();
            ok = false;
            continue;
        }
        PxScopedCudaLock lock(*h.ctxMgr);
        PxCudaContext* const cu = h.ctxMgr->getCudaContext();
        int status = 0;
        // The buffer's last use may have run on another stream. Waited for as an external node within a capture, so
        // each replay waits on the device for the latest use before it.
        const unsigned int readyWait = capturing ? CU_EVENT_WAIT_EXTERNAL : CU_EVENT_WAIT_DEFAULT;
        if ((h.waitEvent && !cuda->streamWaitEvent(h.stream, h.waitEvent, 0, &status)) ||
            (h.buffer.ready && !cuda->streamWaitEvent(h.stream, h.buffer.ready, readyWait, &status)))
        {
            OVX_RUNTIME_ERROR("ovxReadAttributes: ordering a read after stream 0x%llx failed (CUresult %d).",
                              static_cast<unsigned long long>(h.stream), status);
            ok = false;
            continue;
        }
        if (h.buffer.scratchVersion != h.version)
        {
            // A copy from pageable memory returns once it is staged, and lands before anything queued after it.
            h.buffer.scratchVersion = 0;
            h.buffer.recsVersion = 0;
            if (capturing || cu->memcpyHtoDAsync(h.buffer.scratch, h.head, h.headBytes,
                                                 reinterpret_cast<CUstream>(h.stream)) != CUDA_SUCCESS)
            {
                OVX_RUNTIME_ERROR("ovxReadAttributes: uploading a read's row list failed.");
                ok = false;
                continue;
            }
            h.buffer.scratchVersion = h.version;
        }
        h.buffer.recsVersion = h.version;

        bool unjoined = false;
        omni::physx::tensors::OvStageDeviceReadArgs args;
        args.stream = reinterpret_cast<CUstream>(h.stream);
        args.fork = reinterpret_cast<CUevent>(h.buffer.fork);
        args.join = reinterpret_cast<CUevent>(h.buffer.join);
        args.scratch = reinterpret_cast<void*>(h.buffer.scratch);
        args.scratchBytes = h.buffer.scratchBytes;
        args.capturing = capturing;
        args.unjoined = &unjoined;
        h.settled = false; // until its completion is recorded
        for (const std::function<bool(const omni::physx::tensors::OvStageDeviceReadArgs&)>& gather : h.gathers)
            ok = gather(args) && ok;
        h.gathers.clear();
        // Recorded even after a failed gather, which may have queued part of its work: the buffer's next user waits
        // on it. A stream that could not be made to wait for PhysX proves nothing. Within a capture each replay
        // records it, as an external node.
        h.settled = !unjoined && (capturing ? cuda->eventRecordWithFlags(h.buffer.ready, h.stream,
                                                                         CU_EVENT_RECORD_EXTERNAL, &status) :
                                              cuda->eventRecord(h.buffer.ready, h.stream, &status));
        if (!h.settled)
        {
            OVX_RUNTIME_ERROR("ovxReadAttributes: a read's completion could not be recorded (CUresult %d); its device "
                              "buffers are quarantined at release.",
                              status);
            ok = false;
        }
    }
    return ok;
}

// One SDF_SHAPE row: the shape's key, its PhysX shape and the scene that owns it.
struct SdfShapeRow
{
    ObjectKey key;
    PxShape* shape = nullptr;
    PxScene* scene = nullptr;
};

// What an SDF_SHAPE query's evaluations reuse, as the SDF view kept them for its lifetime (ADR-0048): its rows,
// resolved again only once the attachment has created or retired a record, and the device buffers of one scene --
// the shapes' GPU indices, their point counts, the packed points and two events -- rebuilt only when what they
// hold changes. It holds a reference on the context manager while it owns device memory, so freeing it is safe
// in any order; a retiring scene frees it first (ovxRetireSceneCaches), so no query pins a manager past its scene.
struct SdfEvaluationCache
{
    uint64_t recordVersion = 0; // the attachment's record version the rows were resolved at; 0 = never
    std::vector<SdfShapeRow> rows;

    PxScene* scene = nullptr;
    PxCudaContextManager* manager = nullptr; // referenced while set
    std::vector<PxShapeGPUIndex> indices; // what indicesDevice holds
    PxU32 countsQ = 0; // the point count countsDevice holds for each of indices.size() shapes; 0 = none
    size_t pointsCapacity = 0; // PxVec4 elements pointsDevice holds
    CUdeviceptr indicesDevice = 0;
    CUdeviceptr countsDevice = 0;
    CUdeviceptr pointsDevice = 0;
    CUevent startEvent = nullptr;
    CUevent finishEvent = nullptr;

    SdfEvaluationCache() = default;
    SdfEvaluationCache(const SdfEvaluationCache&) = delete;
    SdfEvaluationCache& operator=(const SdfEvaluationCache&) = delete;
    ~SdfEvaluationCache()
    {
        releaseDevice();
    }

    // Free the device buffers and events and drop the manager reference; the rows stay.
    void releaseDevice()
    {
        if (manager)
        {
            if (PxCudaContext* const cuda = manager->getCudaContext())
            {
                PxScopedCudaLock lock(*manager);
                for (const CUdeviceptr ptr : { indicesDevice, countsDevice, pointsDevice })
                    if (ptr)
                        cuda->memFree(ptr);
                for (const CUevent event : { startEvent, finishEvent })
                    if (event)
                        cuda->eventDestroy(event);
            }
            manager->release();
        }
        scene = nullptr;
        manager = nullptr;
        indices.clear();
        countsQ = 0;
        pointsCapacity = 0;
        indicesDevice = countsDevice = pointsDevice = 0;
        startEvent = finishEvent = nullptr;
    }
};

struct QueryState
{
    uint32_t type = 0;
    uint32_t scope = 0;
    // The attach this query was created against (ADR-0013's monotonic, never-reused handle).
    //
    // `dict` below is BORROWED. Handles here are process-global and outlive any attach, so without
    // this the sequence attach A -> create query -> detach A -> attach B leaves a query that
    // enumerates B's scene while interning through A's dictionary -- two attaches' identity spaces
    // in one answer, reported as success. Every entry point checks this before dereferencing `dict`;
    // see attachStillOwns().
    //
    // Whether that pointer is merely wrong or actually dangling depends on the stage: OvstageSource
    // holds `mDict` NON-owning, so it dies with the scene owner rather than with the attach. Same
    // guard either way -- the cross-attach answer is wrong before anything is freed.
    uint64_t attach = 0;
    ovx_path_dictionary_t* dict = nullptr; // shared source dictionary (for ovxQueryDictionary)
    // Creation metadata remains immutable while live discovery uses separate storage.
    std::vector<ovx_token_t> creationAttrs;
    std::vector<ovx_token_t> resultAttrs;

    // Optional prim-set selection (ADR-0025 / REQ-READ-SELECT-001). Resolved ONCE at query-open by
    // ovxQuerySelected: native handles map straight to keys, and a glob goes through the same two-pass
    // resolver the tensor-binding views use, so glob membership matches the legacy binding (including
    // replicator clones). An articulation query also holds the articulation of each selected link or
    // joint (AC-7). A selected query always runs at kOvxAll -- it has no scope (AC-6).
    // `hasSelection == false` means the whole (type, scope) set; `hasSelection == true` with an empty set
    // is a valid empty query. The set is a superset filter (it may name objects of other types);
    // intersecting with the type enumeration drops the rest. It is applied only as a filter on the returned enumeration -- NEVER folded into the
    // shared per-scene caches, which stay full-population (REQ-READ-SELECT-001 AC-5).
    bool hasSelection = false;
    std::unordered_set<ObjectKey, ObjectKey::Hash> selectionKeys;
    // The same selection in the caller's order -- explicit handles as given, a glob in the binding matcher's
    // order -- kept only for an SDF_SHAPE query, whose rows follow it (ADR-0048): its evaluation returns no
    // read group to carry a prim list, so the order is how a caller knows which row is which shape.
    std::vector<ObjectKey> selectionOrder;
    // Whether an SDF_SHAPE query has reported the selected prims it skips: once per query, as the SDF view
    // reported them once, when it was created.
    mutable bool sdfSkipsReported = false;
    // An SDF_SHAPE query's rows and device buffers, created by its first discovery or evaluation.
    mutable std::unique_ptr<SdfEvaluationCache> sdfCache;
    // Set for kOvxDebugRender. Settings are keyed by this instance, not by the attach.
    uint64_t debugOwner = 0;

    // The rows of a contact query (ovxQueryContacts); null for every other query. Shared so a read
    // borrows it without copying the key vectors.
    std::shared_ptr<const ContactQuerySpec> contactSpec;

    // Device buffers this query's operations reuse across steps (QueryDeviceBuffers.h). Shared with its
    // open write sessions, which may outlive the query.
    std::shared_ptr<omni::physx::ovx::QueryDeviceBuffers> deviceBuffers;

    // The scenes the query's last complete read held rows in, and the stage's record version then (ADR-0055): the
    // next read decides from them, while no object was created or removed since, whether it waits on the host
    // (scenesReadBy).
    mutable std::vector<PxScene*> readScenes;
    mutable uint64_t readScenesRecordVersion = 0;
    mutable bool readScenesKnown = false;

    // The last released host read of this query, refilled instead of rebuilt when the next read names
    // the same tokens. One is enough: a second open read rebuilds, and its release replaces this.
    // Kept as its g_reads node, so parking and replaying neither allocate nor move the session.
    mutable std::unordered_map<uint64_t, ReadSession>::node_type parkedHost;

    // A selected query's joints per scene, packed by its reads (SelectedJointRows).
    mutable std::unordered_map<const PxScene*, SelectedJointRows> selectedJoints;
};

// The source's shared path dictionary. buildPathList sets *outDict from the
// OvstageSource even for a zero-length list, so this gets the dict without
// building one. Returns null for a non-ovstage backend.
ovx_path_dictionary_t* sourceDictionary(IPhysicsSource& source)
{
    ovx_path_dictionary_t* dict = nullptr;
    omni::physics::ovstage::buildPathList(source, nullptr, 0, &dict);
    return dict;
}

// The same liveness purge for the caches keyed directly on PxScene*. Same reasoning as above:
// a scene that has gone away is never looked up again, so nothing else would free its entry.
// Templated rather than copied per cache -- several use this ownership shape, and the loop is the
// whole content.
template <typename Map>
void purgeDeadSceneEntries(Map& cache, const std::vector<PxScene*>& scenes)
{
    for (typename Map::iterator it = cache.begin(); it != cache.end();)
        it = (OmniPhysX::getInstance().getPhysXSetup().findPhysXScene(it->first) != nullptr) ?
                 std::next(it) :
                 cache.erase(it);
}


uint64_t g_nextQuery = 1;
uint64_t g_nextRead = 1;
std::unordered_map<uint64_t, QueryState> g_queries;
std::unordered_map<uint64_t, ReadSession> g_reads;
// Contact queries released but possibly still listed as a cached device reducer's user. ovxReleaseQuery only
// records the id (it dereferences nothing); the next contact read of the query's attachment removes it.
std::unordered_set<uint64_t> g_releasedContactQueries;

// ----------------------------------------------------------------------------
// Common helpers
// ----------------------------------------------------------------------------

// Whether a read or query handle minted against `attach` may still be used.
//
// Resolve the captured identity exactly. Selecting a different live attachment
// would make the session's path dictionary and native rows disagree.
//
// ADR-0013 mints these monotonic and never reused, which is what makes the lookup decisive: a
// handle that resolves to nothing is detached, not merely inactive, and kNoAttachHandle cannot be
// confused with "some attach". getAttachedStageByHandle is the one place that reads a handle back,
// so this asks it rather than keeping a second notion of what is attached.
bool attachStillOwns(uint64_t attach, const char* who)
{
    UsdLoad* const usdLoad = UsdLoad::getUsdLoad();
    if (usdLoad && attach != UsdLoad::kNoAttachHandle && usdLoad->getAttachedStageByHandle(attach))
        return true;
    CARB_LOG_ERROR("%s: this handle belongs to attach %llu, which is no longer attached. The handle is "
                   "stale -- release it; reading or releasing through it would use that attach's path "
                   "dictionary, which its stage owner may already have destroyed.",
                   who, (unsigned long long)attach);
    return false;
}

// The authored USD role of a column, which a consumer reads to know what the numbers MEAN -- and which the
// write path carries back unchanged, so two columns of the same USD type must not disagree here.
//
// Roled names are matched explicitly and NONE is the DEFAULT, not an enumeration: an attribute with a genuine
// role that nobody adds a branch for is emitted roleless and silently. A default rather than a table field
// because this serves BOTH the table-driven types and the hardcoded ones (vehicle wheels, deformable and
// particle points/velocities). The forcing function is TestOvstageOutputReadback's "every advertised attribute
// states a role", which walks discovery and fails on any attribute it has no expectation for.
struct AttributeSemanticRow
{
    std::string_view name;
    ovstage_attribute_semantic_t semantic;
};

// Generated in name order: constexpr storage and lower_bound give allocation-free lookup.
constexpr AttributeSemanticRow kAttributeSemantics[] = {
#include "generated/AttributeSemantics.inc"
};
static_assert([] {
    for (size_t i = 1; i < std::size(kAttributeSemantics); ++i)
        if (!(kAttributeSemantics[i - 1].name < kAttributeSemantics[i].name))
            return false;
    return true;
}(), "Attribute semantics must be sorted by name without duplicates");

ovstage_attribute_semantic_t semanticForName(std::string_view name)
{
    const AttributeSemanticRow* const found = std::lower_bound(
        std::begin(kAttributeSemantics), std::end(kAttributeSemantics), name,
        [](const AttributeSemanticRow& row, std::string_view key) { return row.name < key; });
    return found != std::end(kAttributeSemantics) && found->name == name ?
        found->semantic : OVSTAGE_SEMANTIC_NONE;
}

ovx_token_t internToken(ovx_path_dictionary_t* dict, const std::string& name)
{
    ovx_token_t tok = OVX_INVALID_TOKEN;
    if (dict)
        ovx_path_dictionary_intern_token(dict, ovx_string_t{ name.c_str(), name.size() }, &tok);
    return tok;
}

// Finish a group: build its prim list, intern its attribute token, and stamp the
// DLTensor. `keys` are the prims the group covers (fixed: one per row; array: the
// single owning prim). Returns false (and adds nothing) if the list cannot be built
// (non-ovstage backend) — keeping the read ovstage-only.
bool finalizeGroup(ReadSession& s,
                   IPhysicsSource& source,
                   GroupStore&& g,
                   const std::string& attrName,
                   const std::vector<ObjectKey>& keys,
                   int64_t rows,
                   int64_t comp,
                   const std::vector<ovx_primpath_t>* canonicalHandles = nullptr,
                   ovx_primpath_list_t* sharedList = nullptr,
                   const std::string* requestedName = nullptr)
{
    // DLDataType::lanes is uint16_t, and `comp` is the column's full width. A width past it would wrap
    // while the allocation and the gather use the real one, so a consumer would size the column from
    // metadata describing another. Refuse to publish it rather than truncate. A group whose rows carry
    // their own dimensions (`elementShape`) puts none of its width in lanes, so the limit does not apply.
    // Every call site propagates a false return.
    const bool rowAxes = !g.elementShape.empty();
    if (comp <= 0 || (!rowAxes && comp > static_cast<int64_t>(UINT16_MAX)))
    {
        CARB_LOG_ERROR("ovxReadAttributes: '%s' has a column width of %lld, which does not fit DLPack's "
                       "16-bit dtype.lanes; the group is omitted rather than published with a wrapped "
                       "width. This articulation topology is too wide for the current group shape.",
                       attrName.c_str(), static_cast<long long>(comp));
        return false;
    }

    ovx_path_dictionary_t* dict = nullptr;
    // Canonicalising a key costs a lock plus a cache lookup and building the list walks every prim, so a read
    // emitting several groups over ONE prim set does both once and shares the result. Releasing a group then
    // drops that group's claim rather than destroying the list -- see ovxReleaseGroup.
    if (sharedList && *sharedList != OVX_INVALID_PRIMPATH_LIST)
    {
        g.list = *sharedList;
        dict = s.dict;
    }
    else if (canonicalHandles && canonicalHandles->size() == keys.size())
        g.list = omni::physics::ovstage::buildPathListFromHandles(
            source, canonicalHandles->data(), canonicalHandles->size(), &dict);
    else
        g.list = omni::physics::ovstage::buildPathList(source, keys.data(), keys.size(), &dict);
    if (sharedList)
        *sharedList = g.list;
    if (g.list == OVX_INVALID_PRIMPATH_LIST || !dict)
    {
        CARB_LOG_ERROR("ovxReadAttributes: failed to build ovx_primpath_list_t for '%s' (%zu prims) — "
                       "the active backend is not ovstage (this read is ovstage-only).",
                       attrName.c_str(), keys.size());
        return false;
    }
    s.dict = dict;
    g.primCount = static_cast<uint32_t>(keys.size());
    g.attribute = internToken(dict, attrName);
    g.semantic = semanticForName(attrName);
    g.shapes.assign(1, rows);
    g.shapes.insert(g.shapes.end(), g.elementShape.begin(), g.elementShape.end());
    g.tensors.assign(1, DLTensor{});
    DLTensor& t0 = g.tensors[0];

    if (g.deviceOrdinal >= 0)
    {
        // Device-resident column (ADR-0008): the data lives on the simulation GPU. The read
        // session records one completion event per CUDA context and publishes that event through
        // data.cuda_sync when the group is fetched.
        t0.data = g.deviceData;
        t0.device = DLDevice{ kDLCUDA, g.deviceOrdinal };
    }
    else
    {
        // Whichever scratch this column's element type filled.
        if (!g.bytes.empty())
            t0.data = static_cast<void*>(g.bytes.data());
        else if (!g.u64s.empty())
            t0.data = static_cast<void*>(g.u64s.data());
        else if (!g.u32s.empty())
            t0.data = static_cast<void*>(g.u32s.data());
        else if (!g.ints.empty())
            t0.data = static_cast<void*>(g.ints.data());
        else
            t0.data = static_cast<void*>(g.floats.data());
        t0.device = DLDevice{ kDLCPU, 0 };
    }
    t0.ndim = static_cast<int32_t>(g.shapes.size());
    t0.dtype = g.dtype;
    t0.dtype.lanes = rowAxes ? uint16_t(1) : static_cast<uint16_t>(comp);
    t0.shape = nullptr;   // patched to point at the stored shape in fetch (stable address)
    t0.strides = nullptr; // contiguous row-major SoA
    t0.byte_offset = 0;

    if (g.list != OVX_INVALID_PRIMPATH_LIST)
        ++s.listRefs[g.list];
    s.recordGroup(g, requestedName ? *requestedName : attrName);
    s.groups.push_back(std::move(g));
    return true;
}

// The inverse of finalizeGroup, for a builder that has to withdraw groups it already published -- a
// cross-scene failure, where earlier scenes finalized before a later one failed.
//
// Shrinking s.groups alone is not enough: finalizeGroup bumped listRefs for each of those groups, and
// ovxReleaseGroup relies on listRefs counting groups actually present in s.groups.
void rollbackGroups(ReadSession& s, size_t firstGroup)
{
    for (size_t i = firstGroup; i < s.groups.size(); ++i)
    {
        if (s.groups[i].attributeIndex != SIZE_MAX)
            --s.attributeResults[s.groups[i].attributeIndex].groupCount;
        const ovx_primpath_list_t list = s.groups[i].list;
        if (list == OVX_INVALID_PRIMPATH_LIST)
            continue;
        const std::unordered_map<ovx_primpath_list_t, uint32_t>::iterator ref = s.listRefs.find(list);
        if (ref == s.listRefs.end())
            continue;
        if (--ref->second == 0)
        {
            s.listRefs.erase(ref);
            if (s.dict)
                ovx_path_dictionary_destroy_path_list(s.dict, list);
        }
    }
    s.groups.resize(firstGroup);
}

// Ends every prim-list claim the session still holds. Destroys each list once through `s.dict` when
// `dictLive`; otherwise only forgets them, because the dictionary may already be gone.
void endSessionLists(ReadSession& s, bool dictLive)
{
    if (dictLive && s.dict)
    {
        for (const std::pair<const ovx_primpath_list_t, uint32_t>& entry : s.listRefs)
            if (entry.first != OVX_INVALID_PRIMPATH_LIST && entry.second > 0)
                ovx_path_dictionary_destroy_path_list(s.dict, entry.first);
    }
    s.listRefs.clear();
    for (GroupStore& group : s.groups)
        group.list = OVX_INVALID_PRIMPATH_LIST;
}

// An array group over MANY prims: one tensor per prim in ONE group, which is ovstage's array shape
// and what a per-prim attribute should emit. `g` arrives with its tensors and shapes already built
// (the caller knows where each prim's values live); this attaches the prim list, the attribute
// token and the semantic exactly as finalizeGroup does, and hands the whole set over as a single
// group.
bool finalizeArrayGroup(ReadSession& s,
                        IPhysicsSource& source,
                        GroupStore&& g,
                        const std::string& attrName,
                        const std::vector<ObjectKey>& keys,
                        const std::vector<ovx_primpath_t>* canonicalHandles = nullptr,
                        ovx_primpath_list_t* sharedList = nullptr)
{
    ovx_path_dictionary_t* dict = nullptr;
    // Same bargain as finalizeGroup's: several array groups over ONE prim set build the list once and share
    // it, and releasing a group drops its claim rather than destroying the list. A deformable read emits one
    // array group per attribute over the same bodies, so the walk over every prim is not repeated per column.
    if (sharedList && *sharedList != OVX_INVALID_PRIMPATH_LIST)
    {
        g.list = *sharedList;
        dict = s.dict;
    }
    else if (canonicalHandles && canonicalHandles->size() == keys.size())
        g.list = omni::physics::ovstage::buildPathListFromHandles(
            source, canonicalHandles->data(), canonicalHandles->size(), &dict);
    else
        g.list = omni::physics::ovstage::buildPathList(source, keys.data(), keys.size(), &dict);
    if (sharedList)
        *sharedList = g.list;
    if (g.list == OVX_INVALID_PRIMPATH_LIST || !dict)
    {
        CARB_LOG_ERROR("ovxReadAttributes: failed to build ovx_primpath_list_t for '%s' (%zu prims) — "
                       "the active backend is not ovstage (this read is ovstage-only).",
                       attrName.c_str(), keys.size());
        return false;
    }
    s.dict = dict;
    g.primCount = static_cast<uint32_t>(keys.size());
    g.attribute = internToken(dict, attrName);
    g.semantic = semanticForName(attrName);
    g.isArray = true;

    ++s.listRefs[g.list];
    s.recordGroup(g, attrName);
    s.groups.push_back(std::move(g));
    return true;
}

// ----------------------------------------------------------------------------
// Rigid bodies (standalone + point-instancer instances)
// ----------------------------------------------------------------------------

struct InstancerAccum
{
    ObjectKey instancerKey;
    uint32_t maxIndex = 0;
    bool hasActive = false; // ACTIVE scope: instancer is emitted iff >=1 instance moved last step

    // Backend path only (buildInstancerBackendGroups), on either device. `rows` stays empty there:
    // the reframe that fills it is exactly the work the view does, so the enumeration never computes
    // it. What is collected instead is the instance list the view is built from, and the frame its
    // local poses are expressed in.
    std::vector<omni::physx::tensors::PointInstance> instances;
    ::physx::PxMat44d worldInverse{ ::physx::PxIdentity };

    // The scene this instancer's bodies live in. A view belongs to ONE scene -- a body's DirectGPU
    // index is only meaningful in the scene that owns it -- so the backend builder buckets on this
    // and builds a view per scene. Set from the first instanced body seen for this instancer.
    PxScene* scene = nullptr;
    // Set when a later body of the SAME instancer turns up in a different scene. That would need one
    // instancer's slots filled from two views, which no column gather can express, so the read
    // reports it rather than serving the subset it can reach.
    bool multiScene = false;
};

// ----------------------------------------------------------------------------
// Point-instancer enumeration
// ----------------------------------------------------------------------------

// How much of each instance the caller actually needs. The walk that decides WHICH instancers and
// instances there are is identical for both, so no caller can disagree with another about the shape
// of a read.
//
// There is no host-values mode. Instancer columns are gathered by BasePointInstancerView on either
// device, so nothing needs a pose pulled back and reframed on the host -- that was the legacy path,
// and it is gone.
enum class InstancerCollect
{
    // Descriptions: the instance list a tensor view is built from. No pose query and no reframe --
    // that is the work the view does instead.
    eDescriptions,
    // Nothing per instance at all: just which instancers exist. The QUERY path only wants the keys.
    eKeysOnly,
};

// The empty set, for callers that enumerate under a scope where "active" does not apply.
const ActiveActorSet kNoActiveActors;

void enumerateInstancers(AttachedStage& as,
                         uint32_t scope,
                         const ActiveActorSet& activeSet,
                         std::vector<InstancerAccum>& instancers,
                         const std::vector<PxRigidDynamic*>* preScanned = nullptr,
                         InstancerCollect collect = InstancerCollect::eDescriptions)
{
    InternalPhysXDatabase& db = as.getInternalPhysXDatabase();
    std::unordered_map<uint64_t, size_t> instancerSlot;   // instancerKey.handle -> index in instancers
    std::map<uint64_t, ::physx::PxMat44d> instancerWorldInv; // cached per instancer

    const std::vector<InternalDatabase::Record>& records = db.getRecords();

    // The instanced dynamics this walk describes. Standalone bodies are enumerated elsewhere and
    // deliberately excluded here. Taken from the caller's shared scan when it has one, so the read
    // does not walk every record a second time just to find these.
    std::vector<PxRigidDynamic*> instancedOwned;
    if (!preScanned)
    {
        for (const InternalDatabase::Record& rec : records)
        {
            if (rec.mType != omni::physx::ePTActor || !rec.mPtr || !rec.mInternalPtr)
                continue;
            PxRigidDynamic* d = reinterpret_cast<PxRigidActor*>(rec.mPtr)->is<PxRigidDynamic>();
            InternalActor* ia = reinterpret_cast<InternalActor*>(rec.mInternalPtr);
            if (d && ia && ia->mInstanceIndex != kInvalidUint32_t)
                instancedOwned.push_back(d);
        }
    }
    const std::vector<PxRigidDynamic*>& instancedDynamics = preScanned ? *preScanned : instancedOwned;

    // No point-instancer instances anywhere means no instancer groups, so the walk over every
    // database record below can only come back empty.
    if (instancedDynamics.empty())
        return;

    for (size_t ri = 0; ri < records.size(); ++ri)
    {
        const InternalDatabase::Record& rec = records[ri];
        if (rec.mType != omni::physx::ePTActor || !rec.mPtr || !rec.mInternalPtr)
            continue;
        PxRigidActor* actor = reinterpret_cast<PxRigidActor*>(rec.mPtr);
        PxRigidDynamic* dyn = actor->is<PxRigidDynamic>();
        if (!dyn)
            continue; // rigid bodies = PxRigidDynamic (dynamic or kinematic)

        // Per-body "moved last step" decision, shared by standalone bodies and
        // point-instancer instances. Prefer the engine's active-actor set when the caller supplied
        // one; else approximate with isSleeping() -- a kinematic body reports active only while it
        // is being moved.
        bool bodyActive = true;
        if (scope == omni::physx::kOvxActive)
        {
            bodyActive = activeSet.sceneReports(dyn->getScene())
                             ? activeSet.isActive(ri)
                             : !((dyn->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC) || dyn->isSleeping());
        }

        InternalActor* ia = reinterpret_cast<InternalActor*>(rec.mInternalPtr);

        // Standalone bodies are sourced from the backend view (buildStandaloneRigid); skip here.
        if (!ia || ia->mInstanceIndex == kInvalidUint32_t)
            continue;

        const uint64_t ih = ia->mInstanceKey.handle;

        // The instancer's own world transform, inverted -- the frame every local pose is in. Cached per
        // instancer WITHIN this read only: it is a stage query, so a moving instancer changes it with nothing
        // in the object database to notice, and a value kept across reads would go quietly stale.
        //
        // Left identity under eKeysOnly, which is only safe because that mode's caller reads nothing but the
        // key. Anything that starts reading InstancerAccum::worldInverse has to resolve it here too.
        ::physx::PxMat44d worldInverse(::physx::PxIdentity);
        if (collect != InstancerCollect::eKeysOnly)
        {
            std::map<uint64_t, ::physx::PxMat44d>::iterator invIt = instancerWorldInv.find(ih);
            if (invIt == instancerWorldInv.end())
                invIt = instancerWorldInv
                            .emplace(ih, omni::physx::affineInverse(getWorldTransform(
                                             as, ia->mInstanceKey, omni::physics::parse::ReadTime::defaultTime())))
                            .first;
            worldInverse = invIt->second;
        }

        auto devSlotIt = instancerSlot.find(ih);
        if (devSlotIt == instancerSlot.end())
        {
            devSlotIt = instancerSlot.emplace(ih, instancers.size()).first;
            InstancerAccum acc;
            acc.instancerKey = ia->mInstanceKey;
            acc.worldInverse = worldInverse;
            acc.scene = dyn->getScene();
            instancers.push_back(std::move(acc));
        }
        else
        {
            InstancerAccum& seen = instancers[devSlotIt->second];
            if (seen.scene && dyn->getScene() && seen.scene != dyn->getScene())
                seen.multiScene = true;
        }
        InstancerAccum& devAcc = instancers[devSlotIt->second];
        if (collect == InstancerCollect::eDescriptions)
        {
            omni::physx::tensors::PointInstance pi;
            pi.body = dyn;
            pi.index = ia->mInstanceIndex;
            pi.protoInverse = ia->mProtoTransformInverse;
            devAcc.instances.push_back(pi);
        }
        devAcc.maxIndex = std::max(devAcc.maxIndex, ia->mInstanceIndex);
        devAcc.hasActive = devAcc.hasActive || bodyActive;
    }

    // ACTIVE scope: keep an instancer only if at least one of its instances moved
    // last step. The retained ones still carry their full instance set (above), so
    // each is emitted as a dense, contract-compliant full array — no intra-tensor
    // scatter (see buildRigidBodyGroups).
    if (scope == omni::physx::kOvxActive)
        instancers.erase(std::remove_if(instancers.begin(), instancers.end(),
                                        [](const InstancerAccum& a) { return !a.hasActive; }),
                         instancers.end());
}


// The rigid-body output attributes, one row each. A row names the column width, the array-valued variant, and
// the view method that reads it -- so adding an attribute is a row here and a thin method on each view, with
// no dispatch to extend anywhere. `components` is the single source of truth for the width: the allocation
// below and the view's write are both sized from it.
struct RigidAttributeRow
{
    const char* token;
    const char* arrayToken;
    int components;
    // Element type of the column. float32 for everything with a DirectGPU read behind it; uint8 for
    // boolean state and actor flags.
    omni::physics::tensors::TensorDataType dtype;
    // True when the attribute has NO device source, so its column is host-resident even on a DirectGPU scene:
    // these are simulation *inputs* PhysX never writes back (mass, inertia, centre of mass, the actor flags),
    // so there is no device copy to read and nothing for readback suppression to make stale.
    // isSleeping also stays on the host: DirectGPU disables sleeping, so its scene flag supplies the
    // authoritative false value without reading suppressed simulation state.
    bool hostOnly;
    // One value per SHAPE of the body rather than per body, so `components` above is 0 and the real width --
    // the widest body in this read -- is resolved at emit from the view, as one padded fixed group.
    bool perShape;
    // The host reader of a hostOnly column on a DirectGPU scene; a device column names its gather in `gpuColumn`.
    bool (omni::physx::tensors::GpuRigidBodyView::*gpuRead)(
        const omni::physics::tensors::TensorDesc*, const PxU32*, PxU32, uint64_t) const;
    bool (omni::physx::tensors::CpuRigidBodyView::*cpuRead)(
        const omni::physics::tensors::TensorDesc*, const PxU32*, PxU32, uint64_t) const;

    // Which OvStageShapeProperty a per-shape row IS, so the emit hands the whole per-shape set to one backend
    // call instead of resolving the shape's material once per shape PER column.
    //
    // Read only when `perShape` is true; eNone is the "not applicable" answer for every other row. Both
    // switches in OvStageShapeProperty.h handle eNone explicitly -- -Wno-switch is set tree-wide, so nothing
    // would report a sixth property.
    omni::physx::tensors::OvStageShapeProperty shapeProperty =
        omni::physx::tensors::OvStageShapeProperty::eNone;
    // The device column a DirectGPU scene gathers on the read's stream (ADR-0055); eNone for a hostOnly row.
    omni::physx::tensors::GpuRigidBodyView::OvStageRigidRead gpuColumn =
        omni::physx::tensors::GpuRigidBodyView::OvStageRigidRead::eNone;
};

// A backend with no reader for an attribute names one of these instead of a stub, so a row still has to say
// something for each backend: a FORGOTTEN implementation stays a compile error while a DELIBERATE omission is
// legible. On a DirectGPU scene a device column has no host reader either: it names kRigidNotOnGpu and is gathered
// through `gpuColumn`.
constexpr decltype(RigidAttributeRow::gpuRead) kRigidNotOnGpu = nullptr;
constexpr decltype(RigidAttributeRow::cpuRead) kRigidNotOnCpu = nullptr;

constexpr omni::physics::tensors::TensorDataType kF32 = omni::physics::tensors::TensorDataType::eFloat32;

using RigidGpuColumn = omni::physx::tensors::GpuRigidBodyView::OvStageRigidRead;
constexpr omni::physx::tensors::OvStageShapeProperty kNoShapeProperty =
    omni::physx::tensors::OvStageShapeProperty::eNone;

// Array names follow UsdGeomPointInstancer: velocities and accelerations denote the
// linear quantities. USD has no angular acceleration, so angularAccelerations keeps
// the prefix of angularVelocities. Request names remain singular semantic names.
// Body properties use the shared BaseRigidBodyView getter on both backends; hostOnly
// reflects their lack of a device source. They have no array token because a point
// instancer authors no per-instance mass or inertia. COM pose columns are body-local;
// position/orientation are world-space. Per-shape columns use shapeCount, per body,
// to distinguish real entries from zero padding.
constexpr RigidAttributeRow kRigidAttributes[] = {
#include "generated/kRigidAttributes.inc"
};

// Whole-articulation output attributes. State and COM have backend-specific sources; shape
// properties are authored inputs and therefore use the same host reader on both backends. Keeping
// them in a table separate from kRigidAttributes is load-bearing: these rows index articulations,
// not bodies or links, even where the public attribute spelling is deliberately shared.
using ArticulationCpuRead = bool (omni::physx::tensors::CpuArticulationView::*)(
    const omni::physics::tensors::TensorDesc*, const PxU32*, PxU32, uint64_t) const;
using ArticulationHostRead = bool (omni::physx::tensors::BaseArticulationView::*)(
    const omni::physics::tensors::TensorDesc*, const PxU32*, PxU32) const;

struct ArticulationRootAttributeRow
{
    const char* token;
    // Lane count, or 0 for a perShape row whose real width is resolved at emit -- as on
    // RigidAttributeRow. No arrayToken: an articulation is never point-instanced, so there is no
    // array form to name.
    int components;
    // Element type of the column: float32 for the state and shape columns, int32 for shapeCount.
    omni::physics::tensors::TensorDataType dtype;
    // True when the attribute has no device source, so the column is host-resident even on a
    // DirectGPU scene and `hostRead` below serves it through the base view.
    bool hostOnly;
    // One value per SHAPE of the articulation rather than per articulation, flattened link-major.
    // `components` is 0 for these; the width is the widest selected articulation in this read.
    bool perShape;
    // True when the column is emitted one group per cohort of structurally identical articulations
    // rather than one group over the whole scene partition (REQ-READ-INVDYN-001 AC-2), and
    // `inverseDynamicsColumn` rather than `components` gives its dimensions. Read only when perCohort is
    // true. Forced, not chosen: these dimensions are a function of each articulation's topology, so one
    // group cannot express two cohorts.
    bool perCohort;
    omni::physx::tensors::BaseArticulationView::InverseDynamicsColumn inverseDynamicsColumn;
    ArticulationCpuRead cpuRead;
    // The host-only reads live on the BASE view and take no rowsToken -- there is no device copy to keep in
    // step -- so their signature differs and they need a slot of their own rather than the CPU one.
    ArticulationHostRead hostRead;

    // Which root-state quantity this row IS, or eNone. On the row rather than in a token list beside the
    // table, whose failure mode is silent: rename a token there and the column is still SERVED, it just stops
    // sharing its fetch. Defaulted, so only the four root-state rows say so.
    omni::physx::tensors::BaseArticulationView::RootStateQuantity rootState =
        omni::physx::tensors::BaseArticulationView::RootStateQuantity::eNone;
    // The device column a DirectGPU scene gathers on the read's stream (ADR-0055); eNone for a row it does not
    // serve there. A hostOnly row is served through `hostRead` on both backends.
    omni::physx::tensors::GpuArticulationView::OvStageArtiRead gpuColumn =
        omni::physx::tensors::GpuArticulationView::OvStageArtiRead::eNone;
};

// The articulation equivalents of kRigidNotOnCpu above, and for the same reason: a row must say
// something for every slot, so a forgotten read stays a compile error while a deliberate omission
// reads as one.
constexpr decltype(ArticulationRootAttributeRow::cpuRead) kArtiRootNotOnCpu = nullptr;
constexpr decltype(ArticulationRootAttributeRow::hostRead) kArtiRootNotOnHost = nullptr;

using InvDynCol = omni::physx::tensors::BaseArticulationView::InverseDynamicsColumn;
using RSQ = omni::physx::tensors::BaseArticulationView::RootStateQuantity;
using ArtiGpuColumn = omni::physx::tensors::GpuArticulationView::OvStageArtiRead;

constexpr ArticulationRootAttributeRow kArticulationRootAttributes[] = {
#include "generated/kArticulationRootAttributes.inc"
};

const ArticulationRootAttributeRow* findArticulationRootAttribute(std::string_view token)
{
    for (const ArticulationRootAttributeRow& row : kArticulationRootAttributes)
        if (token == row.token)
            return &row;
    return nullptr;
}


// The joint-DOF output attributes, one row each -- same contract as the rigid table above: a row
// names the view method that reads it, so adding an attribute is a row plus a thin method on each
// articulation view. Both backends take the same arguments, so one row serves both.
struct JointAttributeRow
{
    const char* token;
    // The device column a DirectGPU scene gathers on the read's stream (ADR-0055).
    omni::physx::tensors::GpuArticulationView::OvStageRecordRead gpuColumn;
    bool (omni::physx::tensors::CpuArticulationView::*cpuRead)(
        const omni::physx::tensors::ArticulationDofOvStageRecord*, PxU32,
        const omni::physics::tensors::TensorDesc*) const;

    // Which DOF state quantity this column IS, so the emit hands the whole cache-backed set to one refresh
    // instead of running one per column.
    //
    // Host-side only: it selects the CPU cache flags. eNone is the "not a state column" answer and
    // jointProjectedForce is the row that takes it -- derived from the link incoming joint forces rather than
    // read out of the articulation cache. Defaulted, so only the five state rows say so.
    omni::physx::tensors::BaseArticulationView::DofStateQuantity stateQuantity =
        omni::physx::tensors::BaseArticulationView::DofStateQuantity::eNone;
};

constexpr decltype(JointAttributeRow::cpuRead) kJointNotOnCpu = nullptr;
using RecordGpuColumn = omni::physx::tensors::GpuArticulationView::OvStageRecordRead;

constexpr JointAttributeRow kJointAttributes[] = {
#include "generated/kJointAttributes.inc"
};

const JointAttributeRow* findJointAttribute(std::string_view token)
{
    for (const JointAttributeRow& row : kJointAttributes)
        if (token == row.token)
            return &row;
    return nullptr;
}

// The joint-DOF PROPERTY attributes: authored drive/limit/friction values PhysX never writes back. A property
// enum rather than a method-pointer pair, because there is no device source to differ over -- the tensor paths
// behind these refuse a device tensor (REQ-TENSOR-CPU-ONLY-001), so one `getDofPropertiesOvStage` on
// BaseArticulationView serves both backends and takes the whole requested SET in one call, fetching each PhysX
// struct once per DOF rather than once per column. These columns are HOST-resident even on a DirectGPU scene,
// so one read can hand back a kDLCUDA jointPosition beside a kDLCPU jointStiffness.
// Width comes from dofPropertyComponents/dofPropertyIsByte.
struct JointPropertyAttributeRow
{
    const char* token;
    omni::physx::tensors::DofProperty prop;
};

constexpr JointPropertyAttributeRow kJointPropertyAttributes[] = {
#include "generated/kJointPropertyAttributes.inc"
};

const JointPropertyAttributeRow* findJointPropertyAttribute(std::string_view token)
{
    for (const JointPropertyAttributeRow& row : kJointPropertyAttributes)
        if (token == row.token)
            return &row;
    return nullptr;
}

// nextRowsVersion lives in OvxPhysicsShared.h: the read and the write resolve the same rows and
// share one cache entry, so they must share its version counter too -- two counters would hand out
// the same value for different lists.
DLDataType dlTypeOf(omni::physics::tensors::TensorDataType dtype)
{
    switch (dtype)
    {
    case omni::physics::tensors::TensorDataType::eFloat32: return DLDataType{ kDLFloat, 32, 1 };
    case omni::physics::tensors::TensorDataType::eUint8:   return DLDataType{ kDLUInt, 8, 1 };
    case omni::physics::tensors::TensorDataType::eInt8:    return DLDataType{ kDLInt, 8, 1 };
    case omni::physics::tensors::TensorDataType::eInt32:   return DLDataType{ kDLInt, 32, 1 };
    default:
        CARB_LOG_ERROR_ONCE("ovxReadAttributes: no DLPack mapping for tensor dtype %d; "
                            "reporting float32, which will misdescribe the column.",
                            static_cast<int>(dtype));
        CARB_ASSERT(false);
        return DLDataType{ kDLFloat, 32, 1 };
    }
}

// Size the group's host scratch for `count` elements of `dtype` and return where to write them.
// The declared element type selects its matching C++ object storage. Width alone is insufficient:
// writing int32 values through a float vector violates C++ object lifetime and aliasing rules even
// though both elements occupy four bytes.
void* allocHostColumn(GroupStore& g, omni::physics::tensors::TensorDataType dtype, size_t count)
{
    switch (dtype)
    {
    case omni::physics::tensors::TensorDataType::eUint8:
    case omni::physics::tensors::TensorDataType::eInt8:
        g.bytes.assign(count, 0);
        return g.bytes.data();
    case omni::physics::tensors::TensorDataType::eInt32:
        g.ints.assign(count, 0);
        return g.ints.data();
    case omni::physics::tensors::TensorDataType::eFloat32:
        g.floats.assign(count, 0.0f);
        return g.floats.data();
    default:
        break;
    }
    CARB_LOG_ERROR_ONCE("ovxReadAttributes: no host column storage for tensor dtype %d.", static_cast<int>(dtype));
    CARB_ASSERT(false);
    return nullptr;
}

// Whether a DirectGPU scene serves the row: a device column through its gather, a hostOnly one through its reader.
bool rigidRowOnGpu(const RigidAttributeRow& row)
{
    return row.hostOnly ? row.gpuRead != kRigidNotOnGpu :
                          row.gpuColumn != omni::physx::tensors::GpuRigidBodyView::OvStageRigidRead::eNone;
}

// Null for a name this type does not produce -- a normal answer, not a failure.
const RigidAttributeRow* findRigidAttribute(std::string_view token)
{
    for (const RigidAttributeRow& row : kRigidAttributes)
        if (token == row.token)
            return &row;
    return nullptr;
}

// False for a name this type does not produce, and false for one with no point-instancer form: the
// only caller is the instancer array fill, and a row without an arrayToken has nothing to publish
// under there. Returning true with a null name would crash on the std::string assignment.
bool rigidAttrInfo(const std::string& name, int& comp, std::string& arrayName)
{
    const RigidAttributeRow* row = findRigidAttribute(name);
    if (!row || !row->arrayToken)
        return false;
    comp = row->components;
    arrayName = row->arrayToken;
    return true;
}

// ADR-0008 core: given a body set (all of one RigidBodyType) + their keys, source
// pose/velocity from the tensor backend's bulk PxDirectGPUAPI read on the GPU and emit
// device-resident (kDLCUDA) columns for `names`. Shared by standalone rigid bodies and
// articulation links (a PxArticulationLink is a PxRigidBody the rigid-body view handles).
// Returns false if the device path is unavailable (caller does not emit stale host data).



// Defined below, next to sceneRunsDirectGpu. Declared here because the category emitters above it need
// the same per-scene readiness gate the articulation root and joint paths already apply.
bool directGpuSceneStepped(PxScene* scene);

// True when this scene cannot serve a DirectGPU read yet, which ADR-0008 Decision 10 makes a clean
// OMISSION rather than an error: the step-first precondition is not a failure.
//
// Per SCENE, deliberately. The backend's own readiness check is a process-wide step count
// (SimulationBackend::getStepCount), so with IPhysxSimulation::simulateScene stepping one scene at a
// time, stepping scene A satisfies it for unstepped scene B -- B then reaches a DirectGPU call PhysX
// refuses, and that refusal became backendFailed, failing the WHOLE read including A's good data.
// Gating here, before any allocation or backend work, keeps the unready partition out instead.
bool directGpuPartitionUnready(PxScene* scene)
{
    return scene && !directGpuSceneStepped(scene);
}

// Reclaim the output-column pool for any context no longer backed by a live scene -- a detach or a
// scene teardown since the last read. Runs once per read, before it allocates:
// O(scenes), and frees nothing in steady state where every context is still live. The empty-pool
// early-out keeps the common CPU / first-read path off the database walk.
void flushStaleColumnPools()
{
    {
        std::lock_guard<std::mutex> lock(g_poolMutex);
        g_poolTeardown = false; // a read means the runtime is live again -- re-enable pooling
        if (g_pool.empty())
            return;
    }
    std::unordered_set<PxCudaContextManager*> live;
    for (const PhysXScenesMap::value_type& item : OmniPhysX::getInstance().getPhysXSetup().getPhysXScenes())
        if (PxCudaContextManager* mgr = item.second->getScene()->getCudaContextManager())
            live.insert(mgr);
    poolFlushStaleContexts(live);
}

// Source pose/velocity for `bodies` (all one RigidBodyType) from the tensor backend's rigid-body view and emit
// one column per requested attribute (ADR-0008). ONE path for CPU and GPU -- the output residence falls out of
// the view: on a DirectGPU scene the columns are device-resident (kDLCUDA, correct under suppressReadback via
// the bulk PxDirectGPUAPI read); on a CPU scene they are host columns (the CPU view reads getGlobalPose()).
// Shared by standalone rigid bodies and articulation links, which the rigid-body view handles alike.
bool emitRigidBodyColumns(ReadSession& s,
                          IPhysicsSource& source,
                          PxScene* scene,
                          const std::vector<PxRigidBody*>& bodies,
                          const std::vector<ObjectKey>& keys,
                          omni::physx::tensors::RigidBodyType type,
                          const std::vector<std::string>& names,
                          uint32_t scope,
                          // The cache entry `bodies` and `keys` point into, when the caller served
                          // them from one. Passed rather than re-looked-up: reaching the same entry
                          // through operator[] can rehash the map and dangle the caller's vectors,
                          // a use-after-free rather than a wrong value. With the entry in hand this
                          // path performs no map operation at all.
                          RigidReadCacheEntry* preresolved = nullptr)
{

    if (bodies.empty())
        return true; // nothing to emit -- not a failure
    if (bodies.size() != keys.size())
    {
        CARB_LOG_ERROR("ovphysx read: rigid-body and key lists disagree (%zu bodies, %zu keys).",
                       bodies.size(), keys.size());
        s.backendFailed = true;
        return false;
    }

    const bool gpu = scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API);
    const int matchedCount = static_cast<int>(bodies.size());
    const char* kindName =
        (type == omni::physx::tensors::RigidBodyType::eArticulationLink) ? "articulation link" : "rigid body";
    // Fail-closed: on any backend build/read failure the whole set is skipped rather than emitting
    // stale host data. Warn once so a non-empty set silently yielding no column is diagnosable
    // instead of looking like "no matching objects".
    auto warnNoColumn = [&](const char* reason)
    {
        CARB_LOG_WARN_ONCE("ovphysx read: %d %s object(s) not sourced from the tensor backend (%s); "
                           "their output columns are omitted.",
                           matchedCount, kindName, reason);
        // Every backend failure funnels through here, so the session is flagged here rather than at each
        // `return false` -- callers discard those booleans.
        s.backendFailed = true;
    };

    // Read only what was asked for: skip the whole view build when no requested attribute maps to
    // this type.
    bool anyRigidAttr = false;
    for (const std::string& name : names)
        anyRigidAttr = anyRigidAttr || findRigidAttribute(name) != nullptr;
    if (!anyRigidAttr)
        return true; // no rigid-body attribute requested -- nothing to emit, not a failure

    // Before the backend is touched: an unstepped DirectGPU scene omits its partition rather than
    // failing the read. Not warnNoColumn -- that sets backendFailed, and a step-first precondition
    // is not a backend failure.
    if (directGpuPartitionUnready(scene))
    {
        for (const std::string& name : names)
            if (findRigidAttribute(name))
                s.omit(name, kOvxReadOmissionNotReady);
        return true;
    }

    omni::physx::tensors::SimulationBackend* backend = omni::physx::tensors::GetSimulationBackend();
    if (!backend)
    {
        warnNoColumn("no tensor backend");
        return false;
    }


    if (gpu)
    {
        // DirectGPU has no state row for eDISABLE_SIMULATION rigid dynamics, so they are omitted from
        // every output column while staying in query discovery and in the backend's stable superset
        // map. CPU deliberately does not take this filter, which is why it is applied inside this
        // branch: getGlobalPose() and host properties remain available for disabled actors there.
        //
        // Gated on the scene's disable hint rather than run unconditionally: the filter's own
        // detection is a per-matched-body actor-flag read, one cache miss each, and on a scene with
        // nothing disabled it can only ever conclude "nothing to drop". The hint is conservative,
        // so a true still runs the scan; only a whole-scene "none disabled" skips it.
        const EnabledRigidBodies enabled(bodies, keys,
                                         /*apply=*/backend->sceneMayHaveDisabledRigidDynamics(scene));
        const bool anyDisabled = enabled.anyDisabled();
        if (anyDisabled)
            for (const std::string& name : names)
                if (findRigidAttribute(name) && name != OvxAttr::kDisableSimulation)
                    s.omit(name, kOvxReadOmissionUnsupportedConfiguration);
        const std::vector<PxRigidBody*>& outputBodies = enabled.bodies();
        const std::vector<ObjectKey>& outputKeys = enabled.keys();
        const int n = static_cast<int>(outputBodies.size());

        // disableSimulation must stay READABLE for a disabled body, mirroring the write's exemption
        // (OvxPhysicsWrite.cpp): it is the control a caller reads to see the disable and writes 0 to
        // undo it. The filter above drops disabled rows from every column, so when any body is disabled
        // and this read asks for disableSimulation, that ONE column emits over the UNFILTERED body set
        // below -- its host getter reads getActorFlags off the superset's retained sentinel row, so the
        // disabled body reports 1. Every other attribute stays filtered: a disabled body has no
        // DirectGPU state and is correctly absent from those.
        bool wantsDisableSim = false;
        for (const std::string& nm : names)
            if (std::string_view(nm) == omni::physx::OvxAttr::kDisableSimulation)
            {
                wantsDisableSim = true;
                break;
            }
        const bool disableSimUnfiltered = anyDisabled && wantsDisableSim;
        std::vector<PxU32> disableSimRowsAll; // superset rows for the unfiltered body set

        // Device-resident path: bulk read into device scratch, strided device->device extract.
        // The scene's own manager, not the process default: under multi-GPU the backend view runs in
        // this scene's context, so columns must be allocated there to be addressable by its kernels.
        PxCudaContextManager* ctxMgr = scene->getCudaContextManager();
        if (!ctxMgr || !ctxMgr->getCudaContext())
        {
            warnNoColumn("no CUDA context");
            return false;
        }
        PxCudaContext* cu = ctxMgr->getCudaContext();
        PxScopedCudaLock _lock(*ctxMgr);
        // A captured read follows one outside the capture, which built the views it reads: building one allocates.
        const QueryDeviceBuffers::Key heldKey{ scene, nullptr,
                                               QueryDeviceBuffers::kReadRigidColumns | static_cast<uint64_t>(type) };
        if (s.caller.capturing && (!(s.queryBuffers && s.queryBuffers->parked(heldKey)) ||
                                   !capturedSceneViewCurrent(scene, CapturedSuperset::eRigid)))
        {
            s.refuse(kCaptureNeedsHeldPlan);
            return false;
        }

        // Cached superset view over every rigid dynamic and link in the scene, reused across reads; the
        // requested subset is selected at gather time by a record list, so nothing is built per read.
        //
        // One retry, covering both the view and the row mapping: a body missing from the row map means the
        // cached view does not describe this actor set -- it predates the body, or the scene's address was
        // reused by a different scene -- so the cache is dropped and rebuilt. Giving up on a miss instead
        // would emit no columns at all for that read.
        int devOrd = 0;
        omni::physx::tensors::GpuRigidBodyView* grbv = nullptr;
        std::vector<PxU32> rowsOwned;
        bool rowsResolved = false;
        bool rowsFromCache = false;
        uint64_t generation = 0;
        // kOvxAll is stable across steps; so is kOvxActive on a DirectGPU scene, where the active set is
        // the non-kinematic bodies (sleeping is disabled) and buildStandaloneRigid keys its cached list on
        // recordLifetimeEpoch + kinematicToggleEpoch. A CPU active set is the engine active-actor list,
        // recomputed each step, so it stays uncached.
        // The structural cache retains the full matched census so a later re-enable is visible even
        // though recordLifetimeEpoch does not move. Do not overwrite it with a temporarily filtered
        // enabled set; rebuild the cheap row/handle selection while any body is disabled.
        // A prim-set selection never reads or writes g_rigidReadCache (REQ-READ-SELECT-001 AC-5): the
        // selection is a per-read filter over the full bucket, so folding a subset into the shared cache
        // would corrupt an unselected query. Matches the articulation path's `!s.selection.active()`.
        const bool cacheable =
            ((scope == kOvxAll) || (gpu && scope == kOvxActive)) && !anyDisabled && !s.selection.active();
        const RigidReadCacheKey cacheKey{ scene, static_cast<int>(type), scope };
        for (int attempt = 0; attempt < 2; ++attempt)
        {
            const std::unordered_map<const PxRigidBody*, PxU32>* rowMap = nullptr;
            omni::physx::tensors::GpuSimulationView* sv = s.caller.capturing ?
                                                              backend->currentSceneView(scene, &generation) :
                                                              backend->acquireSceneView(scene, &generation);
            grbv = sv ? sv->supersetRigidView(&rowMap) : nullptr;
            if (!grbv || !rowMap)
            {
                grbv = nullptr;
                // A captured read cannot rebuild it.
                if (s.caller.capturing)
                    break;
                // The superset could not be built over this scene's data, which the view cannot tell
                // apart from a scene holding no rigid bodies. Drop the entry so the next attempt
                // rebuilds; a genuinely empty scene simply fails again.
                backend->invalidateSceneCache(scene);
                continue;
            }
            devOrd = sv->getDeviceOrdinal();

            // Rows taken under this generation still address this view: the backend takes a fresh
            // generation whenever the superset view is rebuilt, including when an actor it holds is
            // destroyed -- the removal the topology check alone cannot see.
            if (cacheable)
            {
                const RigidReadCacheEntry* hit = preresolved;
                if (!hit)
                {
                    const std::unordered_map<RigidReadCacheKey, RigidReadCacheEntry,
                                             RigidReadCacheKeyHash>::const_iterator found =
                        g_rigidReadCache.find(cacheKey);
                    hit = (found != g_rigidReadCache.end()) ? &found->second : nullptr;
                }
                if (hit && hit->generation == generation &&
                    hit->rows.size() == outputBodies.size() && hit->keys == outputKeys)
                {
                    rowsResolved = true;
                    rowsFromCache = true;
                    break;
                }
            }

            rowsOwned.clear();
            rowsOwned.reserve(outputBodies.size());
            bool allResolved = true;
            for (PxRigidBody* b : outputBodies)
            {
                const std::unordered_map<const PxRigidBody*, PxU32>::const_iterator it = rowMap->find(b);
                if (it == rowMap->end())
                {
                    allResolved = false;
                    break;
                }
                rowsOwned.push_back(it->second);
            }
            // The disableSimulation exemption needs the row for EVERY matched body, disabled included;
            // the superset keeps a sentinel row for each, so this resolves against the same row map.
            if (allResolved && disableSimUnfiltered)
            {
                disableSimRowsAll.clear();
                disableSimRowsAll.reserve(bodies.size());
                for (PxRigidBody* b : bodies)
                {
                    const std::unordered_map<const PxRigidBody*, PxU32>::const_iterator it = rowMap->find(b);
                    if (it == rowMap->end())
                    {
                        allResolved = false;
                        break;
                    }
                    disableSimRowsAll.push_back(it->second);
                }
            }
            if (allResolved)
            {
                rowsResolved = true;
                break;
            }

            grbv = nullptr;
            if (s.caller.capturing)
                break;
            backend->invalidateSceneCache(scene);
        }
        if (!grbv || !rowsResolved)
        {
            if (s.caller.capturing)
                s.refuse(kCaptureNeedsHeldPlan);
            else
                warnNoColumn("superset rigid-body view unavailable");
            return false;
        }
        // A captured read cannot upload the refreshed GPU index map the read it follows did not see.
        if (s.caller.capturing && grbv->rdIndicesRefreshPending())
        {
            s.refuse("a rigid body was enabled or disabled since the query's last read outside the capture, and a "
                     "captured read cannot upload the refreshed GPU index map");
            return false;
        }
        if (!s.caller.capturing && !grbv->refreshDisabledRowsOvStage())
        {
            warnNoColumn("DirectGPU row refresh failed");
            return false;
        }
        // When every matched body is disabled the filtered set is empty, but disableSimulation must
        // still emit over the unfiltered set below so a caller can read and clear the disable. Only
        // short-circuit when that column is not in play; other attributes have no enabled rows and are
        // skipped per-column in the emit.
        if (outputBodies.empty() && !disableSimUnfiltered)
            return true;

        // One canonicalisation for the whole emit -- every attribute below covers the SAME prim
        // set, and canonicalising costs a lock plus a cache lookup per prim.
        std::vector<ovx_primpath_t> canonicalOwned; // only filled on the uncacheable path
        const std::vector<ovx_primpath_t>* canonicalHandles = nullptr;
        const std::vector<PxU32>* rowsPtr = &rowsOwned;
        uint64_t rowsToken = 0; // the cached rows' version; 0 for rows built for this read alone
        if (cacheable)
        {
            // operator[] only when the caller had no entry: with one, inserting here is exactly
            // the rehash that would dangle its vectors.
            RigidReadCacheEntry& ce = preresolved ? *preresolved : g_rigidReadCache[cacheKey];
            // Refreshed together, because they are all valid for exactly one generation: the rows
            // address the superset view it names, and it pins the dictionary the handles were
            // interned into. Generation is not on its own enough to serve them, which is why the
            // hit above also compares the key list: an unchanged generation does NOT prove an
            // unchanged body set, only that the superset view was not rebuilt.
            if (!rowsFromCache)
            {
                ce.generation = generation;
                ce.dbEpoch = omni::physx::internal::recordLifetimeEpoch(scene);
                ce.keys = outputKeys;
                ce.handles.clear();
                omni::physics::ovstage::canonicalisePathHandles(source, outputKeys.data(), outputKeys.size(),
                                                                ce.handles, nullptr);
                ce.rows = std::move(rowsOwned);
                ce.rowsVersion = nextRowsVersion(); // a new list, so a write's device copy is stale
            }
            rowsPtr = &ce.rows;
            rowsToken = ce.rowsVersion;
            // Point AT the entry rather than copying its handles out. Safe because nothing erases from the
            // map between here and the read that uses it: the purge runs once at the top of the read, and
            // this scene is live by construction.
            canonicalHandles = &ce.handles;
        }
        else
        {
            omni::physics::ovstage::canonicalisePathHandles(source, outputKeys.data(), outputKeys.size(),
                                                            canonicalOwned, nullptr);
            canonicalHandles = &canonicalOwned;
        }
        const std::vector<PxU32>& rows = *rowsPtr;

        // The unfiltered disableSimulation column (see above) covers a DIFFERENT prim set than the
        // shared filtered one, so it canonicalises its own handles and builds its own prim list.
        std::vector<ovx_primpath_t> disableSimHandlesAll;
        ovx_primpath_list_t disableSimPrimList = OVX_INVALID_PRIMPATH_LIST;
        if (disableSimUnfiltered)
            omni::physics::ovstage::canonicalisePathHandles(source, keys.data(), keys.size(),
                                                            disableSimHandlesAll, nullptr);

        bool ok = true;

        // Every device column of this emit is one span of a single buffer the query holds (ADR-0055), with the
        // rows and PhysX staging they are gathered through: a held query's next read with the same rows reuses it,
        // uploads nothing and hands out the same pointers. The columns stay individually addressable -- each group
        // points at its own span.
        using RigidReadColumn = omni::physx::tensors::GpuRigidBodyView::OvStageRigidReadColumn;
        std::vector<RigidReadColumn> devColumns;
        omni::physx::tensors::GpuRigidBodyView::OvStageRigidReadPlan devPlan;
        size_t held = SIZE_MAX;
        CUdeviceptr columnBase = 0;
        bool anyHostOnly = false;
        if (ok)
        {
            size_t totalFloats = 0;
            for (const std::string& name : names)
            {
                const RigidAttributeRow* row = findRigidAttribute(name);
                if (!row || !rigidRowOnGpu(*row))
                    continue;
                // hostOnly columns are not in this buffer: they have no device source, so they are filled into the
                // group's own host scratch further down.
                if (row->hostOnly)
                {
                    anyHostOnly = true;
                    continue;
                }
                if (n == 0)
                    continue;
                totalFloats += alignColumnFloats(size_t(n) * row->components);
                devColumns.push_back(RigidReadColumn{ row->gpuColumn, nullptr });
            }
            if (anyHostOnly && !s.hostReady("host-resident property columns", scene))
                return false;
            if (!devColumns.empty())
            {
                std::shared_ptr<const std::vector<uint8_t>> head;
                size_t scratchBytes = 0;
                if (!grbv->planOvStageRead(rows.data(), static_cast<PxU32>(n), rowsToken, devColumns.data(),
                                           static_cast<PxU32>(devColumns.size()), devPlan, head, scratchBytes))
                {
                    warnNoColumn("device read could not be planned");
                    return false;
                }
                const size_t columnBytes = totalFloats * sizeof(float);
                // Cached rows are versioned by their token; rows built for this read alone, by their content.
                const uint64_t shape = columnBytes ^ (uint64_t(scratchBytes) << 32);
                const uint64_t version = rowsToken ? heldReadVersion(rowsToken, generation, shape) :
                                                     heldReadVersion(*head, generation, shape);
                held = holdReadBuffer(s, ctxMgr, heldKey, columnBytes, scratchBytes, head, version);
                if (held == SIZE_MAX)
                {
                    if (!s.refused)
                        warnNoColumn("device read buffers unavailable");
                    return false;
                }
                columnBase = s.held[held].buffer.data;
            }
        }

        // Every column below covers the SAME prims, so they share one list.
        ovx_primpath_list_t sharedPrimList = OVX_INVALID_PRIMPATH_LIST;
        size_t columnCursor = 0;
        size_t devColumnCursor = 0;
        // Once for the emit, not once per attribute: it is an O(rows) walk and every per-shape column
        // in this read shares the answer. -1 until a per-shape attribute asks, so a read without one
        // never walks at all.
        int perShapeWidth = -1;
        // The per-shape columns are host work even here: all five are hostOnly and their gpuRead and cpuRead
        // are the SAME BaseRigidBodyView method, so this branch takes the same set-form divert as the host
        // one and resolves each shape's material once for the whole set instead of once per column.
        constexpr size_t kNoShapeSlotDev = static_cast<size_t>(-1);
        std::vector<size_t> devShapeSlotForName(names.size(), kNoShapeSlotDev);
        std::vector<GroupStore> devShapeGroups;
        if (ok)
        {
            std::vector<const RigidAttributeRow*> shapeRows;
            std::vector<size_t> shapeNameIdx; // position in the canonical request
            for (size_t idx = 0; idx < names.size(); ++idx)
            {
                const RigidAttributeRow* row = findRigidAttribute(names[idx]);
                if (row && row->gpuRead && row->hostOnly && row->perShape)
                {
                    shapeRows.push_back(row);
                    shapeNameIdx.push_back(idx);
                }
            }
            if (shapeRows.size() > 1)
            {
                perShapeWidth = static_cast<int>(grbv->maxShapesForRows(rows.data(), static_cast<uint32_t>(n)));
                if (perShapeWidth > 0)
                {
                    const size_t numShapeCols = shapeRows.size();
                    devShapeGroups.resize(numShapeCols);
                    std::vector<omni::physics::tensors::TensorDesc> descs(numShapeCols);
                    std::vector<omni::physx::tensors::BaseRigidBodyView::ShapePropertyColumn> columns(numShapeCols);
                    for (size_t k = 0; k < numShapeCols; ++k)
                    {
                        devShapeGroups[k].isArray = false;
                        devShapeGroups[k].dtype = dlTypeOf(shapeRows[k]->dtype);
                        descs[k].device = -1; // host, as the per-column path below also emits
                        descs[k].dtype = shapeRows[k]->dtype;
                        descs[k].numDims = 2;
                        descs[k].dims[0] = n;
                        descs[k].dims[1] = perShapeWidth;
                        descs[k].data = allocHostColumn(devShapeGroups[k], shapeRows[k]->dtype,
                                                        size_t(n) * perShapeWidth);
                        columns[k].property = shapeRows[k]->shapeProperty;
                        columns[k].dst = &descs[k];
                    }
                    if (grbv->getShapePropertyColumnsOvStage(columns.data(), static_cast<PxU32>(numShapeCols),
                                                             rows.data(), static_cast<uint32_t>(n)))
                    {
                        for (size_t k = 0; k < numShapeCols; ++k)
                            devShapeSlotForName[shapeNameIdx[k]] = k;
                    }
                    else
                    {
                        ok = false;
                    }
                }
            }
        }

        // Not gated on columnBase: a read asking only for host-only properties allocates no device
        // memory at all, and gating on it would emit nothing for such a read. A device-backed row can
        // only exist here when the sizing pass found one, which is exactly when columnBase is set.
        if (ok)
        {
            size_t devNameSlot = 0;
            for (const std::string& name : names)
            {
                const size_t nameIdx = devNameSlot++; // before any `continue`, so it tracks `names`
                const RigidAttributeRow* row = findRigidAttribute(name);
                // No column when this type does not produce the attribute, or when this backend
                // structurally cannot serve it. Both are "not applicable here", not failures, so
                // neither emits a group -- the sizing pass above skips them identically.
                if (!row || !rigidRowOnGpu(*row))
                {
                    if (row)
                        s.omit(name, kOvxReadOmissionUnsupportedConfiguration);
                    continue;
                }
                const int comp = row->components;

                // Filled by the set call above; emitted here so group order still follows `names`.
                if (devShapeSlotForName[nameIdx] != kNoShapeSlotDev)
                {
                    // A false return means NO group was appended (the prim list could not be
                    // built). Ignoring it ends the read successfully with the column missing.
                    if (!finalizeGroup(s, source, std::move(devShapeGroups[devShapeSlotForName[nameIdx]]), name,
                                       outputKeys, static_cast<int64_t>(n), perShapeWidth, canonicalHandles,
                                       &sharedPrimList))
                    {
                        ok = false;
                        break;
                    }
                    continue;
                }

                // A property column on a DirectGPU scene: read on the host into the group's own
                // scratch and emit kDLCPU. Mixed residency within one read is deliberate and is what
                // the attribute actually is -- there is no device copy of an authored input to read,
                // so uploading one would invent a device residency rather than preserve it. The
                // group's dtype comes off the row, which is how the uint8 flags stay bytes.
                if (row->hostOnly)
                {
                    // A per-shape column's width is this read's widest body, taken from the same view
                    // and row list the values come from -- not the view's mMaxShapes, which spans the
                    // whole scene and would let an unrelated many-shaped body widen every read.
                    if (row->perShape && perShapeWidth < 0)
                        perShapeWidth = static_cast<int>(
                            grbv->maxShapesForRows(rows.data(), static_cast<uint32_t>(n)));
                    const int width = row->perShape ? perShapeWidth : comp;
                    if (width == 0)
                    {
                        // No body in this read has a shape, so the column has no width to publish.
                        CARB_LOG_WARN_ONCE("ovxReadAttributes: '%s' skipped -- no body in the read has a "
                                           "collision shape.", name.c_str());
                        continue;
                    }
                    // disableSimulation on a scene with a disabled body emits over the unfiltered set so
                    // its disabled row (value 1) is present; every other host-only column stays filtered.
                    // It is never per-shape, so the width above is unaffected.
                    const bool useAll = disableSimUnfiltered &&
                                        std::string_view(name) == omni::physx::OvxAttr::kDisableSimulation;
                    // No enabled rows and not the unfiltered disableSimulation column: this host-only
                    // property (mass, inertia, centerOfMass, disableGravity, ...) has no rows to gather,
                    // and its host getter rejects a null column, so emit nothing for it -- mirroring the
                    // device-column skip below. Per-shape columns already fell out at width == 0 above.
                    if (!useAll && n == 0)
                        continue;
                    const int colN = useAll ? static_cast<int>(bodies.size()) : n;
                    const PxU32* const colRows = useAll ? disableSimRowsAll.data() : rows.data();
                    const std::vector<ObjectKey>& colKeys = useAll ? keys : outputKeys;
                    const std::vector<ovx_primpath_t>* const colHandles =
                        useAll ? &disableSimHandlesAll : canonicalHandles;
                    ovx_primpath_list_t* const colPrimList = useAll ? &disableSimPrimList : &sharedPrimList;

                    GroupStore hg;
                    hg.isArray = false;
                    hg.dtype = dlTypeOf(row->dtype);
                    omni::physics::tensors::TensorDesc htd;
                    htd.device = -1;
                    htd.dtype = row->dtype;
                    htd.numDims = 2; htd.dims[0] = colN; htd.dims[1] = width;
                    htd.data = allocHostColumn(hg, row->dtype, size_t(colN) * width);
                    // No row-list token: a host reader keeps no device copy of the rows.
                    if (!(grbv->*row->gpuRead)(&htd, colRows, static_cast<uint32_t>(colN), 0))
                    {
                        ok = false;
                        break;
                    }
                    if (!finalizeGroup(s, source, std::move(hg), name, colKeys, static_cast<int64_t>(colN), width,
                                       colHandles, colPrimList))
                    {
                        ok = false;
                        break;
                    }
                    continue;
                }

                // No enabled rows (every matched body is disabled): this device attribute has no
                // column to gather, so emit nothing for it. disableSimulation above already covered the
                // disabled set over the unfiltered rows.
                if (n == 0)
                    continue;

                // A failure past this point stops the read rather than skipping the column: the
                // `continue` above means "this attribute does not apply to this type", so silently
                // reusing it here would make a gather failure indistinguishable from a caller
                // asking for an attribute the type never produces.
                const CUdeviceptr colBuf = columnBase + columnCursor * sizeof(float);
                columnCursor += alignColumnFloats(size_t(n) * comp);
                // Planned in this order above; gathered once every builder has planned.
                devColumns[devColumnCursor++].dst = reinterpret_cast<float*>(colBuf);

                GroupStore g;
                g.isArray = false;
                g.deviceData = reinterpret_cast<void*>(colBuf);
                g.deviceOrdinal = devOrd;
                g.ctxMgr = ctxMgr;
                g.held = held;
                if (!finalizeGroup(s, source, std::move(g), name, outputKeys, static_cast<int64_t>(n), comp,
                                   canonicalHandles, &sharedPrimList))
                {
                    ok = false;
                    break;
                }
            }
        }
        // The gathers queue on the read's stream once every builder has planned, so a capture is refused before
        // anything is recorded; the buffer's event completes them, handed to the consumer through data.cuda_sync.
        if (ok && held != SIZE_MAX)
        {
            if (devColumnCursor != devColumns.size())
            {
                ok = false;
            }
            else
            {
                omni::physx::tensors::GpuRigidBodyView* const view = grbv;
                s.held[held].gathers.push_back(
                    [view, devPlan, devColumns](const omni::physx::tensors::OvStageDeviceReadArgs& args)
                    {
                        return view->readOvStageColumns(args, devPlan, devColumns.data(),
                                                        static_cast<PxU32>(devColumns.size()));
                    });
            }
        }
        if (!ok)
            warnNoColumn("device read failed");
        // The superset view is backend-owned and outlives this read; nothing to release here.
        return ok;
    }
    else
    {
        if (!s.hostReady("columns of a CPU scene", scene))
            return false;
        const int n = static_cast<int>(bodies.size());
        // Host path: each column is written straight from the actors into the group's storage, with no
        // intermediate and no second strided pass, and only the component actually requested is queried off
        // the body. Served by the backend's cached superset view exactly as the device branch is, so no view
        // is constructed per read.
        omni::physx::tensors::CpuRigidBodyView* crbv = nullptr;
        std::vector<PxU32> rowsOwned;
        bool rowsResolved = false;
        bool rowsFromCache = false;
        uint64_t generation = 0;
        // A prim-set selection stays off g_rigidReadCache (REQ-READ-SELECT-001 AC-5), like the GPU
        // branch above and the articulation path.
        const bool cacheable = (scope == kOvxAll) && !s.selection.active();
        const RigidReadCacheKey cacheKey{ scene, static_cast<int>(type), scope };
        for (int attempt = 0; attempt < 2; ++attempt)
        {
            const std::unordered_map<const PxRigidBody*, PxU32>* rowMap = nullptr;
            omni::physx::tensors::CpuSimulationView* sv = backend->acquireCpuSceneView(scene, &generation);
            crbv = sv ? sv->supersetRigidView(&rowMap) : nullptr;
            if (!crbv || !rowMap)
            {
                crbv = nullptr;
                backend->invalidateSceneCache(scene);
                continue;
            }

            if (cacheable)
            {
                const RigidReadCacheEntry* hit = preresolved;
                if (!hit)
                {
                    const std::unordered_map<RigidReadCacheKey, RigidReadCacheEntry,
                                             RigidReadCacheKeyHash>::const_iterator found =
                        g_rigidReadCache.find(cacheKey);
                    hit = (found != g_rigidReadCache.end()) ? &found->second : nullptr;
                }
                if (hit && hit->generation == generation &&
                    hit->rows.size() == bodies.size() && hit->keys == keys)
                {
                    rowsResolved = true;
                    rowsFromCache = true;
                    break;
                }
            }

            rowsOwned.clear();
            rowsOwned.reserve(bodies.size());
            bool allResolved = true;
            for (PxRigidBody* b : bodies)
            {
                const std::unordered_map<const PxRigidBody*, PxU32>::const_iterator it = rowMap->find(b);
                if (it == rowMap->end())
                {
                    allResolved = false;
                    break;
                }
                rowsOwned.push_back(it->second);
            }
            if (allResolved)
            {
                rowsResolved = true;
                break;
            }

            crbv = nullptr;
            backend->invalidateSceneCache(scene);
        }
        if (!crbv || !rowsResolved)
        {
            warnNoColumn("superset rigid-body view unavailable");
            return false;
        }

        // Same once-per-emit canonicalisation as the device branch, cached against the same generation.
        std::vector<ovx_primpath_t> canonicalOwned; // only filled on the uncacheable path
        const std::vector<ovx_primpath_t>* canonicalHandles = nullptr;
        const std::vector<PxU32>* rowsPtr = &rowsOwned;
        if (cacheable)
        {
            // operator[] only when the caller had no entry: with one, inserting here is exactly
            // the rehash that would dangle its vectors.
            RigidReadCacheEntry& ce = preresolved ? *preresolved : g_rigidReadCache[cacheKey];
            if (!rowsFromCache)
            {
                ce.generation = generation;
                ce.dbEpoch = omni::physx::internal::recordLifetimeEpoch(scene);
                ce.keys = keys;
                ce.handles.clear();
                omni::physics::ovstage::canonicalisePathHandles(source, keys.data(), keys.size(),
                                                                ce.handles, nullptr);
                ce.rows = std::move(rowsOwned);
                // Stamped on the host path too, though nothing here reads it: RigidReadCacheKey has
                // no device component, so this entry is the one a later device write looks up. A new
                // list built here has to invalidate the device copy that write would otherwise reuse.
                ce.rowsVersion = nextRowsVersion();
            }
            rowsPtr = &ce.rows;
            canonicalHandles = &ce.handles;
        }
        else
        {
            omni::physics::ovstage::canonicalisePathHandles(source, keys.data(), keys.size(),
                                                            canonicalOwned, nullptr);
            canonicalHandles = &canonicalOwned;
        }
        const std::vector<PxU32>& rows = *rowsPtr;

        bool ok = true;
        // Every column below covers the SAME prims, so they share one list -- as the device branch does --
        // rather than each attribute interning its own copy of an identical path list.
        ovx_primpath_list_t sharedPrimList = OVX_INVALID_PRIMPATH_LIST;
        int perShapeWidth = -1; // as on the device branch: one O(rows) walk shared by every per-shape column

        // Per-shape columns are FILLED here, in one backend call, and emitted by the loop below in its own
        // order -- so this changes what the read pays, not what it publishes or in which sequence. They share
        // one walk of every body's shapes, and three of the five (staticFriction, dynamicFriction,
        // restitution) also share the shape->material resolve. Only worth it above one column, since a single
        // per-shape column already makes exactly one walk.
        //
        // Indexed by request position so each column buffer moves into exactly one group.
        constexpr size_t kNoShapeSlot = static_cast<size_t>(-1);
        std::vector<size_t> shapeSlotForName(names.size(), kNoShapeSlot);
        std::vector<GroupStore> shapeGroups;
        {
            std::vector<const RigidAttributeRow*> shapeRows;
            std::vector<size_t> shapeNameIdx; // parallel: which position in `names` each column came from
            for (size_t idx = 0; idx < names.size(); ++idx)
            {
                const RigidAttributeRow* row = findRigidAttribute(names[idx]);
                if (row && row->cpuRead && row->perShape)
                {
                    shapeRows.push_back(row);
                    shapeNameIdx.push_back(idx);
                }
            }
            if (shapeRows.size() > 1)
            {
                perShapeWidth = static_cast<int>(crbv->maxShapesForRows(rows.data(), static_cast<uint32_t>(n)));
                if (perShapeWidth > 0)
                {
                    const size_t numShapeCols = shapeRows.size();
                    shapeGroups.resize(numShapeCols);
                    std::vector<omni::physics::tensors::TensorDesc> descs(numShapeCols);
                    std::vector<omni::physx::tensors::BaseRigidBodyView::ShapePropertyColumn> columns(numShapeCols);
                    for (size_t k = 0; k < numShapeCols; ++k)
                    {
                        shapeGroups[k].isArray = false;
                        shapeGroups[k].dtype = dlTypeOf(shapeRows[k]->dtype);
                        descs[k].device = -1;
                        descs[k].dtype = shapeRows[k]->dtype;
                        descs[k].numDims = 2;
                        descs[k].dims[0] = n;
                        descs[k].dims[1] = perShapeWidth;
                        descs[k].data = allocHostColumn(shapeGroups[k], shapeRows[k]->dtype,
                                                        size_t(n) * perShapeWidth);
                        columns[k].property = shapeRows[k]->shapeProperty;
                        columns[k].dst = &descs[k];
                    }
                    if (crbv->getShapePropertyColumnsOvStage(columns.data(), static_cast<PxU32>(numShapeCols),
                                                             rows.data(), static_cast<uint32_t>(n)))
                    {
                        for (size_t k = 0; k < numShapeCols; ++k)
                            shapeSlotForName[shapeNameIdx[k]] = k;
                    }
                    else
                    {
                        ok = false;
                    }
                }
            }
        }

        size_t nameSlot = 0;
        for (const std::string& name : names)
        {
            const size_t nameIdx = nameSlot++; // advanced before any `continue`, so it tracks `names`
            if (!ok)
                break;
            const RigidAttributeRow* row = findRigidAttribute(name);
            if (!row || !row->cpuRead)
            {
                if (row)
                    s.omit(name, kOvxReadOmissionUnsupportedConfiguration);
                continue;
            }
            const int comp = row->components;

            // Filled by the set call above; emitted here so the group order still follows `names`.
            if (shapeSlotForName[nameIdx] != kNoShapeSlot)
            {
                if (!finalizeGroup(s, source, std::move(shapeGroups[shapeSlotForName[nameIdx]]), name, keys,
                                   static_cast<int64_t>(n), perShapeWidth, canonicalHandles, &sharedPrimList))
                {
                    ok = false;
                    break;
                }
                continue;
            }

            // Same per-shape width resolution as the device branch, from this branch's view, and
            // likewise computed once for the emit rather than once per column.
            if (row->perShape && perShapeWidth < 0)
                perShapeWidth =
                    static_cast<int>(crbv->maxShapesForRows(rows.data(), static_cast<uint32_t>(n)));
            const int width = row->perShape ? perShapeWidth : comp;
            if (width == 0)
            {
                CARB_LOG_WARN_ONCE("ovxReadAttributes: '%s' skipped -- no body in the read has a "
                                   "collision shape.", name.c_str());
                continue;
            }

            GroupStore g;
            g.isArray = false;
            g.dtype = dlTypeOf(row->dtype);

            omni::physics::tensors::TensorDesc td;
            td.device = -1; td.dtype = row->dtype;
            td.numDims = 2; td.dims[0] = n; td.dims[1] = width;
            td.data = allocHostColumn(g, row->dtype, size_t(n) * width);

            // Indexed through the superset: the view covers the whole scene, the rows select this
            // read's subset. rowsToken is unused on the host -- there is no device copy to keep
            // current -- and exists so both backends share one signature.
            if (!(crbv->*row->cpuRead)(&td, rows.data(), static_cast<uint32_t>(n), 0))
            {
                ok = false;
                break;
            }
            if (!finalizeGroup(s, source, std::move(g), name, keys, static_cast<int64_t>(n), width,
                               canonicalHandles, &sharedPrimList))
            {
                ok = false;
                break;
            }
        }
        if (!ok)
            warnNoColumn("host read failed");
        // The superset view is backend-owned and outlives this read; nothing to release here.
        return ok;
    }
}

// `activeSet` is supplied rather than resolved here because the only caller runs this ONCE PER
// SCENE, and resolving inside made the whole set a per-scene rebuild -- O(scenes x records) for a
// value that does not depend on the scene. It is still consulted only under kOvxActive, so a caller
// passing an empty set gets exactly what an ALL scope got before.
void enumerateStandaloneRigid(uint32_t scope,
                              PxScene* scene,
                              const ActiveActorSet& activeSet,
                              std::vector<PxRigidBody*>& bodies,
                              std::vector<ObjectKey>& keys)
{
    InternalScene* owner = internalSceneOf(scene);
    if (!owner)
        return;
    InternalPhysXDatabase& db = owner->getAttachedStage().getInternalPhysXDatabase();
    const std::vector<InternalDatabase::Record>& records = db.getRecords();
    for (size_t ri = 0; ri < records.size(); ++ri)
    {
        const InternalDatabase::Record& rec = records[ri];
        if (rec.mType != ePTActor || !rec.mPtr || !rec.mInternalPtr)
            continue;
        PxRigidDynamic* dyn = reinterpret_cast<PxRigidActor*>(rec.mPtr)->is<PxRigidDynamic>();
        if (!dyn)
            continue;
        if (dyn->getScene() != scene)
            continue; // read each body through its owning scene's view (per-scene GPU indices)
        InternalActor* ia = reinterpret_cast<InternalActor*>(rec.mInternalPtr);
        if (ia && ia->mInstanceIndex != kInvalidUint32_t)
            continue; // point-instancer instance
        if (scope == kOvxActive)
        {
            const bool active = activeSet.sceneReports(dyn->getScene())
                ? activeSet.isActive(ri)
                : !((dyn->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC) || dyn->isSleeping());
            if (!active)
                continue;
        }
        bodies.push_back(dyn);
        keys.push_back(rec.mKey);
    }

    // Controller proxies are kinematic dynamics stored as ePTCct, not ePTActor. Their pose is the
    // existing rigid-body position/orientation of the controller prim. getGlobalPose() stays at the
    // last integrated pose until the next step consumes the kinematic target PxController::move set.
    for (size_t ri = 0; ri < records.size(); ++ri)
    {
        const InternalDatabase::Record& rec = records[ri];
        if (rec.mType != ePTCct || !rec.mInternalPtr)
            continue;
        InternalCct* cct = static_cast<InternalCct*>(rec.mInternalPtr);
        PxRigidDynamic* dyn = cct->mActor ? cct->mActor->is<PxRigidDynamic>() : nullptr;
        if (!dyn || dyn->getScene() != scene)
            continue;
        if (scope == kOvxActive)
        {
            const bool active = activeSet.sceneReports(dyn->getScene())
                ? activeSet.isActive(ri)
                : !((dyn->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC) || dyn->isSleeping());
            if (!active)
                continue;
        }
        bodies.push_back(dyn);
        keys.push_back(rec.mKey);
    }
}

// The record walk, run at most once per read and only when some scene needs it.
// Standalone bodies for one scene, from the cache when the backend reports the generation they were
// resolved under, and from the walk otherwise.
bool buildStandaloneRigid(ReadSession& s, IPhysicsSource& source, PxScene* scene,
                          uint32_t scope, const std::vector<std::string>& names,
                          LazyRigidScan& lazy)
{
    // A prim-set selection reads only the selected standalone bodies. It deliberately neither reads nor
    // writes g_rigidReadCache: the selection is a per-read filter over the full bucket, and the shared
    // cache must stay full-population so a selected query cannot corrupt an unselected one
    // (REQ-READ-SELECT-001 AC-5). Rows/handles are resolved fresh for the filtered set (no warm-row
    // cache path), which a selected read accepts.
    if (s.selection.active())
    {
        const RigidSceneBucket* selBucket = bucketForScene(lazy.get(), scene);
        if (!selBucket)
            return true; // this scene owns no standalone bodies; not an error
        const std::vector<size_t> keep = selectedIndices(s.selection, selBucket->keys);
        const std::vector<::physx::PxRigidBody*> selBodies = gatherByIndices(selBucket->bodies, keep);
        const std::vector<ObjectKey> selKeys = gatherByIndices(selBucket->keys, keep);
        return emitRigidBodyColumns(s, source, scene, selBodies, selKeys,
                                    omni::physx::tensors::RigidBodyType::eRigidDynamic, names, scope);
    }

    omni::physx::tensors::SimulationBackend* backend = omni::physx::tensors::GetSimulationBackend();
    const RigidReadCacheKey cacheKey{ scene, static_cast<int>(omni::physx::tensors::RigidBodyType::eRigidDynamic),
                                      scope };

    // ACTIVE is normally recomputed every read because the engine active-actor set changes each step. On a
    // DirectGPU scene it does NOT: sleeping is disabled there, so the active set is exactly the
    // non-kinematic bodies -- a subset that only changes when an object is created/retired
    // (recordLifetimeEpoch) or a body's kinematic flag flips (kinematicToggleEpoch). So it caches like
    // ALL, and steady-state active reads reuse the list rather than re-walking the record database.
    const bool gpu = scene->getFlags().isSet(::physx::PxSceneFlag::eENABLE_DIRECT_GPU_API);
    const bool activeCacheable = gpu && scope == omni::physx::kOvxActive;

    // The body set is derived from the object database and from nothing else, so it is unchanged exactly
    // while no object has been created or retired -- which the epoch answers on its own, with no view to
    // acquire. The rows and handles still need the generation, checked by the emit below, which has to
    // acquire a view anyway in order to read.
    if (backend && (scope == omni::physx::kOvxAll || activeCacheable))
    {
        const std::unordered_map<RigidReadCacheKey, RigidReadCacheEntry, RigidReadCacheKeyHash>::iterator
            epochHit = g_rigidReadCache.find(cacheKey);
        if (epochHit != g_rigidReadCache.end() &&
            epochHit->second.dbEpoch == omni::physx::internal::recordLifetimeEpoch(scene) &&
            (!activeCacheable || epochHit->second.kinematicEpoch == omni::physx::internal::kinematicToggleEpoch(scene)) &&
            !epochHit->second.bodies.empty() &&
            epochHit->second.bodies.size() == epochHit->second.keys.size())
        {
            // The entry goes WITH the vectors that point into it: handed over, the emit performs no
            // map operation, so nothing can rehash underneath them while they are in use.
            RigidReadCacheEntry& ce = epochHit->second;
            return emitRigidBodyColumns(s, source, scene, ce.bodies, ce.keys,
                                        omni::physx::tensors::RigidBodyType::eRigidDynamic, names, scope,
                                        &ce);
        }
    }

    const RigidSceneBucket* bucket = bucketForScene(lazy.get(), scene);
    if (!bucket)
        return true; // this scene owns no standalone bodies; not an error

    // Stored before the emit, which sets the generation these belong to once it has refreshed the
    // rows and handles alongside them. The DirectGPU active entry stores keys and both epochs up front
    // so the hit path above is complete; the ALL entry only needs its bodies, since a scene with no
    // disabled body is the only one the ALL hit path admits and the emit fills the rest.
    if (scope == omni::physx::kOvxAll)
    {
        g_rigidReadCache[cacheKey].bodies = bucket->bodies;
    }
    else if (activeCacheable)
    {
        RigidReadCacheEntry& ce = g_rigidReadCache[cacheKey];
        ce.bodies = bucket->bodies;
        ce.keys = bucket->keys;
        ce.dbEpoch = omni::physx::internal::recordLifetimeEpoch(scene);
        ce.kinematicEpoch = omni::physx::internal::kinematicToggleEpoch(scene);
        // Force the emit to re-resolve rows/handles for this set. A kinematic flip changes active
        // membership WITHOUT rebuilding the superset view, so the generation the emit's row cache keys
        // on is unchanged and it would otherwise serve the previous active set's rows under these keys.
        ce.generation = 0;
    }

    return emitRigidBodyColumns(s, source, scene, bucket->bodies, bucket->keys,
                                omni::physx::tensors::RigidBodyType::eRigidDynamic, names, scope);
}

// True when a scene runs DirectGPU, which is the only shape the device instancer path serves. Whether the
// instanced bodies SHARE that scene is answered off the record walk instead, which already has every actor in
// cache when it can answer for free.
// The readiness test without the memo. directGpuSceneReady caches the same answer on an
// articulation entry; the instancer path has no such entry and needs to ask directly.
bool directGpuSceneStepped(PxScene* scene)
{
    return !scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API) || scene->getTimestamp() > 1;
}

bool sceneRunsDirectGpu(PxScene* const scene)
{
    // The context manager is the extra this path needs beyond the flag, since it allocates and gathers on the
    // scene's own context.
    return scene && (scene->getFlags() & PxSceneFlag::eENABLE_DIRECT_GPU_API) &&
           scene->getCudaContextManager() != nullptr;
}


// The link counterpart of LazyRigidScan: the record walk, run at most once per read and only when
// some scene needs it -- and, for kOvxAll, at most once per structural change.
//
// Once every link is inserted, the walk produces link POINTERS and keys that stay unchanged while
// no object has been created or retired. Buffered insertion can change scene membership without
// changing the database's lifetime epoch, so an incomplete scan is refreshed on the next read.
// A complete scan is cached on that epoch, so a stepping loop walks once and then never again.
// Deliberately not the view generation: that answers "was the superset view rebuilt", which is the
// wrong question for a set of pointers the view had no part in producing.
//
// kOvxActive is not cached here: for this link scan the active set is recomputed every step, so a
// walk skipped on an unchanged epoch would serve the previous step's membership. (Unlike the
// standalone RIGID read, which now DOES cache its DirectGPU active set on the record +
// kinematic-toggle epochs -- buildStandaloneRigid, REQ-READ-CORE-001 AC-5; that epoch approach is
// not applied to this link scan.)
struct CachedLinkScan
{
    uint64_t dbEpoch = 0; // 0 = nothing cached
    RigidRecordScan data;

    // What buildLinkIncomingJointForce derives from `data`, kept here so one epoch governs the scan and
    // everything read off it. Two validators, because the two halves go stale for different reasons -- the
    // same split g_articulationReadCache documents:
    //
    //   dbEpoch     covers the enumeration below. It is a filter over the object database, so it is
    //               unchanged exactly while no object has been created or removed.
    //   generation  covers `recs`. A record names a SUPERSET ROW, valid only for the view build that
    //               numbered the rows, and the backend takes a fresh generation when it rebuilds.
    //
    // Caching the records on the epoch alone would survive a view rebuild and silently return another
    // selection's values. `enumValid` is separate from `dbEpoch != 0` because a scene with no articulation
    // links caches an empty, valid enumeration.
    bool enumValid = false;
    std::vector<PxArticulationReducedCoordinate*> artis;
    std::vector<uint32_t> localArtiIdx;
    std::vector<uint32_t> linkIdx;
    std::vector<ObjectKey> linkKeys;
    std::vector<ovx_primpath_t> linkHandles;

    uint64_t generation = 0; // 0 = no records cached
    // Content version of `recs`, minted on each rebuild; the device record upload keys on this (see
    // buildLinkIncomingJointForce), so it re-uploads on any content change, not only a generation move.
    uint64_t recsVersion = 0;
    std::vector<omni::physx::tensors::ArticulationLinkOvStageRecord> recs;
};
std::unordered_map<const PxScene*, CachedLinkScan> g_linkScanCache;

struct LazyLinkScan
{
    AttachedStage& owner;
    uint32_t scope;
    bool ran = false;
    bool complete = false;
    RigidRecordScan data;

    const RigidRecordScan& get()
    {
        if (!ran)
        {
            // A local, not a member: `ran` already makes this body run at most once per holder, and
            // nothing outside consumes the set. LazyRigidScan holds its equivalent because the
            // instancer fallback reads it too, which is a reason this holder does not have.
            const ActiveActorSet activeSet =
                (scope == omni::physx::kOvxActive) ? collectActiveActors(owner) : ActiveActorSet{};
            complete = scanLinkRecords(owner, scope, activeSet, data);
            ran = true;
        }
        return data;
    }
};

// What a link advertises on top of a rigid body's set. A named list, not a token comparison at its one
// consumer: attrNamesForType appends this and the `wanted` check below accepts it, so per AC-2 of
// REQ-READ-ATTRS-001 discovery cannot drift from what is served.
constexpr const char* kArticulationLinkOnlyAttributes[] = { omni::physx::OvxAttr::kLinkIncomingJointForce };

// The one link attribute a rigid-body view cannot serve: the value lives in the ARTICULATION view (the
// articulation cache on CPU, the link incoming-joint-force buffer on GPU). Defined below where that
// view binding already lives, declared here because the link path calls it.
bool buildLinkIncomingJointForce(ReadSession& s,
                                 IPhysicsSource& source,
                                 PxScene* scene,
                                 const std::vector<PxRigidBody*>& bodies,
                                 const std::vector<ObjectKey>& keys,
                                 const std::vector<std::string>& names,
                                 CachedLinkScan* cache);

// Articulation links (a PxArticulationLink is a PxRigidBody the rigid-body view handles),
// honoring ACTIVE scope. Sourced from the tensor backend view (device-resident on GPU, host on CPU).
bool buildArticulationLinks(ReadSession& s, IPhysicsSource& source, PxScene* scene,
                            uint32_t scope, const std::vector<std::string>& names, LazyLinkScan& lazy)
{
    // Buffered links may not belong to their scene until its first step. Gate before caching the
    // scan: insertion need not change the record epoch, so caching now could keep an empty link set.
    if (directGpuPartitionUnready(scene))
    {
        if (!s.attributeResults.empty())
        {
            const ActiveActorSet active = scope == omni::physx::kOvxActive ? collectActiveActors(lazy.owner) :
                                                                           ActiveActorSet{};
            const std::vector<InternalDatabase::Record>& records = lazy.owner.getInternalPhysXDatabase().getRecords();
            for (size_t ri = 0; ri < records.size(); ++ri)
            {
                const InternalDatabase::Record& rec = records[ri];
                if (rec.mType != omni::physx::ePTLink || !rec.mPtr || !s.selection.admits(rec.mKey))
                    continue;
                const PxArticulationLink* const link = reinterpret_cast<PxRigidActor*>(rec.mPtr)->is<PxArticulationLink>();
                if (!link || !linkInScope(*link, ri, scope, active))
                    continue;
                // The runtime owner is already known while PhysX still buffers scene insertion.
                const InternalActor* const actor = static_cast<const InternalActor*>(rec.mInternalPtr);
                const PxScene* const owner = link->getScene() ? link->getScene() :
                    (actor && actor->mPhysXScene ? actor->mPhysXScene->getScene() : nullptr);
                if (owner == scene)
                {
                    s.omit(names, kOvxReadOmissionNotReady);
                    break;
                }
            }
        }
        return true;
    }

    // A prim-set selection reads only the selected links, filtering the scan bucket without touching the
    // shared g_linkScanCache (kept full-population; REQ-READ-SELECT-001 AC-5). Rows/handles resolve fresh
    // for the filtered set (null link cache), which a selected read accepts.
    if (s.selection.active())
    {
        const RigidSceneBucket* selBucket = bucketForScene(lazy.get(), scene);
        if (!selBucket)
            return true; // this scene owns no links; not an error
        const std::vector<size_t> keep = selectedIndices(s.selection, selBucket->keys);
        const std::vector<::physx::PxRigidBody*> selBodies = gatherByIndices(selBucket->bodies, keep);
        const std::vector<ObjectKey> selKeys = gatherByIndices(selBucket->keys, keep);
        const bool rigidOk = emitRigidBodyColumns(s, source, scene, selBodies, selKeys,
                                                  omni::physx::tensors::RigidBodyType::eArticulationLink, names, scope);
        const bool artiOk = buildLinkIncomingJointForce(s, source, scene, selBodies, selKeys, names, /*linkCache=*/nullptr);
        return rigidOk && artiOk;
    }

    const RigidSceneBucket* bucket = nullptr;
    CachedLinkScan* linkCache = nullptr;
    if (scope == omni::physx::kOvxAll)
    {
        CachedLinkScan& lc = g_linkScanCache[scene];
        const uint64_t dbEpochNow = omni::physx::internal::recordLifetimeEpoch(scene);
        if (lc.dbEpoch != dbEpochNow)
        {
            lc.data = lazy.get(); // this read's single walk, kept for the reads that follow
            lc.dbEpoch = lazy.complete ? dbEpochNow : 0;
            // Everything derived from the scan dies with it: a new epoch means links may have been
            // created or removed, so the enumeration, the handles interned from it and the records
            // built off it are all gone. Clearing the handles is not optional -- they are rebuilt on
            // a SIZE mismatch, so an epoch that changed which links exist without changing how many
            // would otherwise reuse the previous set's paths.
            lc.enumValid = false;
            lc.generation = 0;
            lc.linkHandles.clear();
        }
        bucket = bucketForScene(lc.data, scene);
        linkCache = &lc;
    }
    else
    {
        bucket = bucketForScene(lazy.get(), scene);
    }
    if (!bucket)
        return true; // this scene owns no links; not an error

    const bool rigidOk = emitRigidBodyColumns(s, source, scene, bucket->bodies, bucket->keys,
                                              omni::physx::tensors::RigidBodyType::eArticulationLink, names, scope);
    // Over the SAME prim list and the same scope, so a read asking for pose and linkIncomingJointForce
    // together gets both over one link set. Not folded into the rigid emit above because the source
    // is a different view; a read asking for neither pays one string comparison per requested name.
    const bool artiOk =
        buildLinkIncomingJointForce(s, source, scene, bucket->bodies, bucket->keys, names, linkCache);
    return rigidOk && artiOk;
}

// ----------------------------------------------------------------------------
// Point-instancer groups, sourced from the device
// ----------------------------------------------------------------------------

// The instancer view for one scene, cached across reads exactly as the rigid read caches its
// superset view: keyed by the object-lifetime epoch (the instance SET changed) and by the backend
// generation (the parent simulation view was rebuilt, which released this as its child). The
// pointer is never dereferenced when either has moved, so a released view is dropped rather than
// followed.
struct InstancerViewCacheEntry
{
    uint64_t dbEpoch = 0;
    uint64_t generation = 0;
    // Whether this entry has been built for (dbEpoch, generation). Separate from `view` because a
    // scene can legitimately build to NO instancers: `view` stays null there, so keying the lookup
    // on the pointer alone reads a cached empty answer as a miss and re-enumerates on every read.
    bool built = false;
    // Base pointer, not the GPU type: one cache serves both backends. A CPU scene reads
    // instancers through CpuPointInstancerView; check(), release() and setWorldInverses() are on the
    // base, whose destructor is virtual so release() deletes the right one, and each backend's column
    // read is reached through its own type.
    omni::physx::tensors::BasePointInstancerView* view = nullptr;
    // What the emit needs about each instancer, in the order the view was built in. Held here so a cache HIT
    // does not have to enumerate at all -- rebuilding these means walking the object database and
    // materialising one description per instance.
    //
    // Safe to hold across reads because all of it is fixed while the object-lifetime epoch is: the instancer
    // set, each instancer's key, and the highest instance index it publishes all change only by creating or
    // retiring a record. The instancer's world TRANSFORM is not in here, and must not be -- see AC-6.
    std::vector<ObjectKey> keys;
    std::vector<uint32_t> maxIndex;
    // Instancer key handle -> its slot in the two vectors above. One entry per INSTANCER, not per
    // instance, so it is small. It exists so an ACTIVE read can turn the actors PhysX reports as
    // moved into "which instancers may publish" without re-enumerating -- see
    // computeActiveInstancerMask.
    std::unordered_map<uint64_t, size_t> slotForInstancer;
};
std::unordered_map<const PxScene*, InstancerViewCacheEntry> g_instancerViewCache;

// The HOST instancer view, cached per scene for the write. Separate from g_instancerViewCache above,
// which holds a GpuPointInstancerView and serves the device read.
//
// This is the first caller of CpuSimulationView::createPointInstancerViewFromEntries -- the host
// READ reframes instances directly and never built one. That is why the write gets its own cache
// rather than sharing the read's: there is no existing host view to share.
struct HostInstancerViewCacheEntry
{
    uint64_t dbEpoch = 0;
    uint64_t generation = 0;
    omni::physx::tensors::CpuPointInstancerView* view = nullptr;
    std::vector<ObjectKey> keys;
    std::vector<uint32_t> arrayLengths;
};
std::unordered_map<const PxScene*, HostInstancerViewCacheEntry> g_hostInstancerViewCache;

} // namespace (reopened below)

namespace omni::physx::ovx
{
// Deterministic teardown: free EVERY pooled output-column buffer and drop every manager reference,
// ahead of the runtime's CUDA/foundation shutdown. Called from OmniPhysX::onShutdown before
// releasePhysics(), while the context managers are still alive -- the pool's own references keep them
// so. The pool's only other drain is the stale sweep at the next read (flushStaleColumnPools), so a
// final detach + shutdown with no subsequent read would otherwise leave device/pinned buffers and
// manager references alive across CUDA teardown. Draining on plain detach is deliberately NOT done:
// the CUDA context is reused across a Play/Stop/Play cycle, so that would throw away the warm pool the
// next read reuses; the next read's stale sweep already retires a genuinely dead context.
void ovxDrainColumnPools()
{
    {
        std::lock_guard<std::mutex> lock(g_poolMutex);
        g_poolTeardown = true; // a late session return during teardown frees rather than re-pools
    }
    poolFlushStaleContexts({}); // empty live set: reclaim every pooled context
}

// Declared in OvxPhysicsShared.h. Lives here because everything it touches does: enumerateInstancers,
// the Gf world-transform query, and the entry type the view is built from.
bool instancerWriteTargets(::physx::PxScene* scene, const uint32_t scope, InstancerWriteTargets& out)
{
    out.listed = false;
    out.view = nullptr;
    out.generation = 0;
    out.keys.clear();
    out.arrayLengths.clear();

    SourceContext ctx;
    if (!getSceneSourceContext(scene, "instancerWriteTargets", ctx))
        return false;
    omni::physx::tensors::SimulationBackend* backend = omni::physx::tensors::GetSimulationBackend();
    if (!backend)
        return false;

    // The generation comes from the view that matches the SCENE's pipeline. Acquiring the CPU one
    // unconditionally -- which an earlier version did -- returns null on a DirectGPU scene and failed
    // the whole write session with nothing logged, since the device branch below never ran.
    const bool gpu = scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API);
    uint64_t generation = 0;
    omni::physx::tensors::CpuSimulationView* sv = nullptr;
    if (gpu)
    {
        if (!backend->acquireSceneView(scene, &generation))
            return false;
    }
    else
    {
        sv = backend->acquireCpuSceneView(scene, &generation);
        if (!sv)
            return false;
    }
    out.generation = generation;

    // A DirectGPU scene is served by the view the READ already caches -- built by the same
    // enumeration, so the write inherits its records, its ranges and its instancer ordering rather
    // than building a parallel set that could disagree.
    if (gpu)
    {
        InstancerViewCacheEntry& dev = g_instancerViewCache[scene];
        const uint64_t dbEpochNowDev = omni::physx::internal::recordLifetimeEpoch(scene);
        if (!dev.built || dev.dbEpoch != dbEpochNowDev || dev.generation != generation)
            return true; // no device view built yet -- read an instancer column first; not a failure
        out.listed = true; // the read's enumeration for this state, which built a view only if it found instancers
        if (!dev.view)
            return true; // the scene holds no instancers
        std::vector<::physx::PxMat44d> worldInverses;
        worldInverses.reserve(dev.keys.size());
        for (const ObjectKey& key : dev.keys)
            worldInverses.push_back(
                omni::physx::affineInverse(getWorldTransform(
                    *ctx.stage, key, omni::physics::parse::ReadTime::defaultTime())));
        if (!dev.view->setWorldInverses(worldInverses.data(), PxU32(dev.keys.size())))
        {
            CARB_LOG_ERROR("instancerWriteTargets: the device instancer view refused its world "
                           "inverses; no instancer group emitted.");
            return false;
        }
        out.view = dev.view;
        out.keys = dev.keys;
        out.arrayLengths.reserve(dev.maxIndex.size());
        for (uint32_t m : dev.maxIndex)
            out.arrayLengths.push_back(m + 1);
        return true;
    }

    HostInstancerViewCacheEntry& ce = g_hostInstancerViewCache[scene];
    const uint64_t dbEpochNow = omni::physx::internal::recordLifetimeEpoch(scene);
    if (ce.dbEpoch != dbEpochNow || ce.generation != generation || !ce.view)
    {
        std::vector<InstancerAccum> instancers;
        // eDescriptions, not eValues: the view needs the instance LIST, and the pose readback and
        // reframe eValues pays for is exactly the work the write is about to redo in reverse.
        // kNoActiveActors: this enumerates under the caller's scope for the LIST of instancers, and
        // the active filter is a per-step fact applied at emit, not at enumeration -- the same
        // reason the read's own instancer view is built with kOvxAll.
        enumerateInstancers(*ctx.stage, scope, kNoActiveActors, instancers, nullptr,
                            InstancerCollect::eDescriptions);
        ce.keys.clear();
        ce.arrayLengths.clear();
        ce.view = nullptr;
        if (!instancers.empty())
        {
            std::vector<omni::physx::tensors::PointInstancerEntry> entries;
            entries.reserve(instancers.size());
            for (const InstancerAccum& acc : instancers)
            {
                omni::physx::tensors::PointInstancerEntry e;
                e.worldInverse = acc.worldInverse;
                e.arrayLength = acc.maxIndex + 1;
                e.instances = acc.instances;
                entries.push_back(std::move(e));
                ce.keys.push_back(acc.instancerKey);
                ce.arrayLengths.push_back(acc.maxIndex + 1);
            }
            ce.view = sv->createPointInstancerViewFromEntries(entries);
            if (!ce.view)
            {
                ce.keys.clear();
                ce.arrayLengths.clear();
                return false;
            }
        }
        ce.dbEpoch = dbEpochNow;
        ce.generation = generation;
    }

    // Resolved every call and never cached, for the reason the read's AC-6 gives: the instancer's
    // world transform is a STAGE query, and a moving instancer changes it while creating and
    // retiring nothing, so the epoch guarding everything above cannot see it.
    if (ce.view)
    {
        std::vector<::physx::PxMat44d> worldInverses;
        worldInverses.reserve(ce.keys.size());
        for (const ObjectKey& key : ce.keys)
            worldInverses.push_back(
                omni::physx::affineInverse(getWorldTransform(
                    *ctx.stage, key, omni::physics::parse::ReadTime::defaultTime())));
        if (!ce.view->setWorldInverses(worldInverses.data(), PxU32(ce.keys.size())))
            return false;
    }

    out.listed = true;
    out.view = ce.view;
    out.keys = ce.keys;
    out.arrayLengths = ce.arrayLengths;
    return true;
}
} // namespace omni::physx::ovx

namespace
{

// Which of the view's four columns an attribute name reads, if any.
bool instancerColumnForName(const std::string& name, omni::physx::tensors::BasePointInstancerView::InstancerColumn& out)
{
    using Column = omni::physx::tensors::BasePointInstancerView::InstancerColumn;
    if (name == omni::physx::OvxAttr::kPosition)
        out = Column::eLocalPosition;
    else if (name == omni::physx::OvxAttr::kOrientation)
        out = Column::eLocalOrientation;
    else if (name == omni::physx::OvxAttr::kLinearVelocity)
        out = Column::eLinearVelocity;
    else if (name == omni::physx::OvxAttr::kAngularVelocity)
        out = Column::eAngularVelocity;
    else if (name == omni::physx::OvxAttr::kLinearAcceleration)
        out = Column::eLinearAcceleration;
    else if (name == omni::physx::OvxAttr::kAngularAcceleration)
        out = Column::eAngularAcceleration;
    else
        return false;
    return true;
}

// Which instancers an ACTIVE read may publish, decided without re-enumerating: "at least one of my instances
// moved last step" is a per-STEP fact, so it cannot be cached beside the view, but both ways of learning it
// are reachable from what the cache already holds.
//
// With eENABLE_ACTIVE_ACTORS the cost is O(actors that moved): each resolves to its instancer through the
// same InternalActor::mInstanceKey the enumeration keyed on. Without the flag there is no such list, so every
// instance has to be asked and the early exit per instancer keeps that off a full scan.
//
// Which branch runs is a property of the SCENE and the split is total: PhysXScene clears
// eENABLE_ACTIVE_ACTORS on every scene that suppresses readback, and suppressing readback is what turns
// DirectGPU on. A DirectGPU scene therefore ALWAYS takes the fallback, and the active-actor branch is
// reachable only from a CPU-backend read -- so a test written against a DirectGPU scene covers half of this.
//
// Both branches agree on a kinematic instance: PhysX does not report one that has not been moved, and the
// sleep-state branch tests eKINEMATIC explicitly, which is the rule the enumeration applies too.
//
// Returns false only when it cannot decide, which fails the read rather than publishing a mask that might
// be wrong.
bool computeActiveInstancerMask(PxScene* scene, const InstancerViewCacheEntry& ce, std::vector<bool>& emit)
{
    InternalScene* owner = internalSceneOf(scene);
    if (!owner)
        return false;
    emit.assign(ce.keys.size(), false);
    if (!scene || !ce.view)
        return false;

    if (scene->getFlags() & PxSceneFlag::eENABLE_ACTIVE_ACTORS)
    {
        const std::vector<InternalDatabase::Record>& records =
            owner->getAttachedStage().getInternalPhysXDatabase().getRecords();
        // Through the shared safe walk, not an open-coded loop: this one used to null-check and
        // then read userData, which is the released-actor dereference the walk exists to prevent.
        // The bounds check below cannot stand in for it -- it rejects a garbage INDEX, but the read
        // that produced the index has already happened.
        forEachLiveActiveActor(internalSceneOf(scene),
                               [&records, &ce, &emit](const PxActor* actor)
                               {
                                   // userData is the record index, the same decoding
                                   // collectActiveActorsForScene does.
                                   const size_t recordIndex = reinterpret_cast<size_t>(actor->userData);
                                   if (recordIndex >= records.size())
                                       return;
                                   const InternalDatabase::Record& rec = records[recordIndex];
                                   if (rec.mType != omni::physx::ePTActor || !rec.mInternalPtr)
                                       return;
                                   const InternalActor* ia =
                                       reinterpret_cast<const InternalActor*>(rec.mInternalPtr);
                                   if (ia->mInstanceIndex == kInvalidUint32_t)
                                       return; // a standalone body or an articulation link
                                   std::unordered_map<uint64_t, size_t>::const_iterator it =
                                       ce.slotForInstancer.find(ia->mInstanceKey.handle);
                                   if (it != ce.slotForInstancer.end())
                                       emit[it->second] = true;
                               });
        return true;
    }

    // No active list on this scene, so ask each body its own sleep state -- over the instances the
    // view already holds, which is why this needs no walk either.
    const std::vector<omni::physx::tensors::PointInstancerEntry>& entries = ce.view->getEntries();
    if (entries.size() != ce.keys.size())
        return false; // the two went out of step; declining is the safe answer
    for (size_t i = 0; i < entries.size(); ++i)
    {
        for (const omni::physx::tensors::PointInstance& pi : entries[i].instances)
        {
            PxRigidDynamic* const d = pi.body;
            if (d && !((d->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC) || d->isSleeping()))
            {
                emit[i] = true;
                break;
            }
        }
    }
    return true;
}

// Emit every instancer group for one scene.
//
// The shape is the same one buildStandaloneRigid uses: ONE allocation for the whole read, sub-allocated per
// column and then per instancer inside it, with the session owning the single base pointer. What differs is
// that a column here is not contiguous over its prims -- each instancer publishes its FULL instance array
// placed by index, so the column carries holes, and `offsets` tells the kernel where each instancer's
// sub-array starts.
//
// Returns false if the view cannot serve this read; the caller fails the read (there is no host path).
// Returns true when it served the read. A false return has TWO meanings, and the caller must tell
// them apart: `applicable` stays true when the view was selected and could not deliver (a real failure,
// which fails the read), and is set false only when there was nothing here for it to serve -- no requested
// attribute has an instancer array form, which is the same answer for every scene.
bool buildInstancerBackendGroups(ReadSession& s,
                                 IPhysicsSource& source,
                                 AttachedStage& as,
                                 PxScene* const scene,
                                 uint32_t scope,
                                 const std::vector<std::string>& names,
                                 LazyRigidScan& lazy,
                                 uint64_t dbEpochNow,
                                 bool& applicable)
{
    applicable = true;
    if (!scene)
        return false;

    // One builder, both backends. Exactly three things differ: which simulation view the instancer view is
    // created from, where the column is allocated, and whether the group carries a device pointer or host
    // floats. Enumeration, caching, the world-inverse resolve, the column layout and the gather-then-emit
    // ordering are identical.
    const bool gpu = sceneRunsDirectGpu(scene);

    omni::physx::tensors::SimulationBackend* const backend = omni::physx::tensors::GetSimulationBackend();
    if (!backend)
        return false;

    if (!gpu && !s.hostReady("columns of a CPU scene", scene))
        return false;

    // Device path only. A CPU scene may have no CUDA context manager at all, so taking the lock
    // there is not merely wasteful -- there is nothing to lock.
    PxCudaContextManager* ctxMgr = nullptr;
    std::unique_ptr<PxScopedCudaLock> cudaLock;
    const QueryDeviceBuffers::Key heldKey{ scene, nullptr, QueryDeviceBuffers::kReadInstancerColumns };
    if (gpu)
    {
        ctxMgr = scene->getCudaContextManager();
        if (!ctxMgr || !ctxMgr->getCudaContext())
            return false;
        cudaLock = std::make_unique<PxScopedCudaLock>(*ctxMgr);
        // A captured read follows one outside the capture, which built the views it reads: building one allocates.
        if (s.caller.capturing && !capturedSceneViewCurrent(scene, CapturedSuperset::eNone))
        {
            s.refuse(kCaptureNeedsHeldPlan);
            return false;
        }
    }

    uint64_t generation = 0;
    omni::physx::tensors::GpuSimulationView* gpuSv = nullptr;
    omni::physx::tensors::CpuSimulationView* cpuSv = nullptr;
    int devOrd = -1;
    if (gpu)
    {
        gpuSv = s.caller.capturing ? backend->currentSceneView(scene, &generation) :
                                     backend->acquireSceneView(scene, &generation);
        if (!gpuSv)
            return false;
        devOrd = gpuSv->getDeviceOrdinal();
        if (devOrd < 0)
            return false;
    }
    else
    {
        cpuSv = backend->acquireCpuSceneView(scene, &generation);
        if (!cpuSv)
            return false;
    }

    // Retiring the cached entry means two different things, and collapsing them leaks.
    //
    // A changed GENERATION says the parent GpuSimulationView was rebuilt, which released its children on the
    // way down. The pointer is already dead, so it is dropped and must not be touched.
    //
    // A changed EPOCH says only that the object set moved. The parent is still alive and still holds this view
    // in mPointInstancerViews, so dropping the pointer abandons it with its device records rather than freeing
    // it. recordLifetimeEpoch is process-global, bumped by any create or retire anywhere on the stage, so a
    // workload that authors materials or joints while reading instancers would strand one per bump.
    //
    // Gated on `built`, not on `view`: an entry that built to no instancers holds a null view and must still
    // retire on the same two triggers, or it would answer empty for a scene that has since gained instancers.
    InstancerViewCacheEntry& ce = g_instancerViewCache[scene];
    // Nor can it release the cached instancer view or build one.
    if (s.caller.capturing && !(ce.built && ce.generation == generation && ce.dbEpoch == dbEpochNow))
    {
        s.refuse(kCaptureNeedsHeldPlan);
        return false;
    }
    if (ce.built && ce.generation != generation)
    {
        ce.view = nullptr;
        ce.built = false;
    }
    else if (ce.built && ce.dbEpoch != dbEpochNow)
    {
        if (ce.view)
            ce.view->release(); // deregisters through ~BasePointInstancerView -> _onChildRelease
        ce.view = nullptr;
        ce.built = false;
    }

    if (!ce.built)
    {
        // Cache miss: enumerate, the expensive part, and keep everything the emit will want again so the
        // next read does not repeat it. This is the only place on this path that materialises the walk.
        //
        // Enumerated at kOvxAll REGARDLESS of the scope being read, which is what makes the entry cacheable
        // across scopes: enumerateInstancers ends with a whole-instancer erase that runs in every collect
        // mode, so an ACTIVE enumeration would build a view holding only the instancers that moved on the
        // step it happened to run. The scope filter is applied at emit instead, per read, because it is a
        // per-step fact.
        std::vector<InstancerAccum> instancers;
        enumerateInstancers(as, kOvxAll, kNoActiveActors, instancers, &lazy.get().instanced,
                            InstancerCollect::eDescriptions);

        std::vector<omni::physx::tensors::PointInstancerEntry> entries;
        entries.reserve(instancers.size());
        ce.keys.clear();
        ce.maxIndex.clear();
        ce.slotForInstancer.clear();
        for (const InstancerAccum& acc : instancers)
        {
            // The enumeration walks the whole object database, so filter to THIS scene: the view is
            // created from this scene's simulation view, and an instancer from another scene has no
            // valid index in it. A stage with instancers in several scenes gets one view per scene,
            // built by one call to this function each.
            if (acc.scene != scene)
                continue;
            if (acc.multiScene)
            {
                // One instancer whose own instances straddle scenes. No single view can gather it,
                // and emitting the reachable subset would report a short instance array as complete.
                CARB_LOG_ERROR("ovxReadAttributes: a point instancer has instances in more than one physics "
                               "scene, which cannot be gathered through a per-scene view; its columns are "
                               "omitted rather than served in part.");
                ce.keys.clear();
                ce.maxIndex.clear();
                ce.slotForInstancer.clear();
                return false;
            }
            ce.slotForInstancer.emplace(acc.instancerKey.handle, ce.keys.size());
            omni::physx::tensors::PointInstancerEntry e;
            e.worldInverse = acc.worldInverse;
            e.arrayLength = acc.maxIndex + 1;
            e.instances = acc.instances;
            entries.push_back(std::move(e));
            ce.keys.push_back(acc.instancerKey);
            ce.maxIndex.push_back(acc.maxIndex);
        }
        // Filtered to nothing: this scene holds no instancers. A complete answer for it, and the
        // caller moves on to the next scene.
        //
        // Marked built, not just stamped: `view` stays null here, so an entry identified by the pointer
        // would read back as a miss and pay the full enumeration again on every read to re-learn that
        // this scene has nothing -- silently, because the answer is correct either way.
        if (entries.empty())
        {
            ce.dbEpoch = dbEpochNow;
            ce.generation = generation;
            ce.built = true;
            return true;
        }

        ce.view = gpu ? static_cast<omni::physx::tensors::BasePointInstancerView*>(
                            gpuSv->createPointInstancerViewFromEntries(entries)) :
                        static_cast<omni::physx::tensors::BasePointInstancerView*>(
                            cpuSv->createPointInstancerViewFromEntries(entries));
        if (!ce.view)
        {
            ce.keys.clear();
            ce.maxIndex.clear();
            ce.slotForInstancer.clear();
            return false;
        }
        ce.dbEpoch = dbEpochNow;
        ce.generation = generation;
        ce.built = true;
    }

    // No instancers in THIS scene is a complete answer, not a decline: with several scenes on the
    // stage the caller asks each one in turn, and most hold none.
    const size_t numInstancers = ce.keys.size();
    if (numInstancers == 0)
        return true;

    // The scope filter, applied here rather than in the enumeration that built the view. Computed BEFORE the
    // world-inverse queries and the column allocation, because the common ACTIVE case on a settled scene is
    // that nothing moved -- and then this path is one empty loop rather than a gather whose groups are all
    // discarded.
    std::vector<bool> emit;
    if (scope == kOvxActive)
    {
        if (!computeActiveInstancerMask(scene, ce, emit))
            return false;
        if (std::find(emit.begin(), emit.end(), true) == emit.end())
        {
            // Served, and the answer is no instancer groups. Returning here skips the per-attribute
            // "no point-instancer array form" warning the plan loop below emits, so a read of, say,
            // mass warns at ALL scope and not at ACTIVE on a settled scene. That is a log
            // difference only -- both publish nothing for instanced bodies either way.
            return true;
        }
    }
    else
    {
        emit.assign(numInstancers, true);
    }

    bool anySelectedInstancer = false;
    for (size_t i = 0; i < ce.keys.size(); ++i)
        anySelectedInstancer = anySelectedInstancer || (emit[i] && s.selection.admits(ce.keys[i]));
    if (!anySelectedInstancer)
        return true;

    // Size every column first: one allocation for the read, as in buildStandaloneRigid. Each
    // instancer's sub-array is aligned so its group can be handed out as a DLTensor of its own.
    struct ColumnPlan
    {
        std::string arrayName;
        std::string requestedName;
        omni::physx::tensors::BasePointInstancerView::InstancerColumn column;
        int comp = 0;
        size_t base = 0; // float offset of this column's region within the allocation
        std::vector<PxU32> offsets; // per instancer, floats from `base`
    };
    std::vector<ColumnPlan> plans;
    size_t totalFloats = 0;
    for (const std::string& name : names)
    {
        int comp = 0;
        std::string arrayName;
        if (!rigidAttrInfo(name, comp, arrayName))
        {
            // Two reasons, told apart because they mean different things to a caller: an unknown name
            // is a caller mistake, a known one with no instancer form is a property of the attribute.
            if (findRigidAttribute(name))
            {
                s.omit(name, kOvxReadOmissionUnsupportedConfiguration);
                // worldScale's omission loses nothing the stage does not hold -- an instance's scale is
                // authored on its instancer -- and the OVStage output helpers request it on every scene,
                // so it is reported in the result but not logged (REQ-READ-ATTRS-001 AC-30).
                if (name != OvxAttr::kWorldScale)
                    CARB_LOG_WARN_ONCE("ovxReadAttributes: '%s' has no point-instancer array form; "
                                       "instanced bodies are omitted from it (standalone bodies are not).",
                                       name.c_str());
            }
            else
                CARB_LOG_WARN("ovxReadAttributes: '%s' is not a rigid-body output attribute — skipped.",
                              name.c_str());
            continue;
        }
        // Not conditional any more: rigidAttrInfo above admits exactly the six attributes with an
        // instancer array form -- position, orientation, linear/angular velocity, linear/angular
        // acceleration -- and InstancerColumn covers all six. The branch that used to decline here
        // for "acceleration today" became unreachable when acceleration was added to the view.
        ColumnPlan plan;
        plan.requestedName = name;
        const bool mapped = instancerColumnForName(name, plan.column);
        CARB_ASSERT(mapped);
        CARB_UNUSED(mapped);

        // The kernel scatters at a stride FIXED per column -- 4 for the orientation quaternion, 3 for a vec3
        // -- while `comp` comes off kRigidAttributes, and nothing makes the two agree: widening a row in that
        // table would leave the kernel writing at the old stride into sub-arrays sized for the new one,
        // overwriting neighbouring instances silently. Declining fails the read rather than emitting
        // a column the kernel would scatter at the wrong stride.
        const int kernelStride =
            (plan.column == omni::physx::tensors::BasePointInstancerView::InstancerColumn::eLocalOrientation) ? 4 : 3;
        if (comp != kernelStride)
        {
            CARB_LOG_ERROR("ovxReadAttributes: '%s' is %d wide but the instancer kernel scatters at %d; "
                           "the instancer columns are omitted rather than scattered at the wrong stride.",
                           name.c_str(), comp, kernelStride);
            return false;
        }

        plan.arrayName = arrayName;
        plan.comp = comp;
        plan.base = totalFloats;
        // Padded on the DEVICE only. alignColumnFloats exists because a sub-array start is handed out as a
        // DLTensor data pointer and dlpack wants those 256-byte aligned, which is true of the device branch,
        // where the group aliases into `columnBase`. The host branch copies its slice into the group's own
        // vector, so nothing points into `hostColumn` and its layout carries no alignment requirement --
        // worth the branch, since here the padding is per instancer per column rather than once per column.
        plan.offsets.reserve(numInstancers);
        size_t cursor = 0;
        for (size_t i = 0; i < numInstancers; ++i)
        {
            // The +1 in size_t, NOT in PxU32. `size_t(ce.maxIndex[i] + 1)` incremented before the
            // widening, so a maxIndex of UINT32_MAX wrapped to a zero-size slot and every later
            // instancer was handed this one's region to scatter into.
            const size_t rows = size_t(ce.maxIndex[i]) + 1;
            if (rows > SIZE_MAX / size_t(comp))
            {
                CARB_LOG_ERROR("ovxReadAttributes: instancer '%s' needs %zu rows x %d components, which "
                               "overflows the column size; the instancer columns are omitted rather than "
                               "sized from a wrapped product.",
                               arrayName.c_str(), rows, comp);
                return false;
            }
            const size_t slot = rows * size_t(comp);
            const size_t step = gpu ? alignColumnFloats(slot) : slot;
            if (step < slot || step > SIZE_MAX - cursor)
            {
                CARB_LOG_ERROR("ovxReadAttributes: the instancer column cursor overflows while placing '%s'.",
                               arrayName.c_str());
                return false;
            }
            // The offset is handed to the kernel as a PxU32 while the ALLOCATION uses the full size_t
            // total, so a cursor past UINT32_MAX would wrap and scatter this instancer into an earlier
            // instancer's region -- silently, since the allocation is big enough for both.
            if (cursor > UINT32_MAX)
            {
                CARB_LOG_ERROR("ovxReadAttributes: instancer column offset %zu exceeds the 32-bit offset the "
                               "scatter kernel takes; the instancer columns are omitted rather than wrapped.",
                               cursor);
                return false;
            }
            plan.offsets.push_back(PxU32(cursor));
            cursor += step;
        }
        if (cursor > SIZE_MAX - totalFloats)
        {
            CARB_LOG_ERROR("ovxReadAttributes: the total instancer column size overflows; the instancer "
                           "columns are omitted.");
            return false;
        }
        totalFloats += cursor;
        plans.push_back(std::move(plan));
    }
    if (plans.empty())
    {
        // The ONE not-applicable exit: no requested attribute has an instancer array form. The host
        // path takes over and warns per attribute, which is correct on either device.
        applicable = false;
        return false;
    }

    // Only a read that gathers an instancer holds its buffer, so only such a read leaves one parked.
    // Checked once the plan gathers a column: a read of attributes with no instancer form, worldScale
    // alone say, returned above without one, and must not need one to capture beside an instancer.
    if (gpu && s.caller.capturing && !(s.queryBuffers && s.queryBuffers->parked(heldKey)))
    {
        s.refuse(kCaptureNeedsHeldPlan);
        return false;
    }

    // Resolved every read and never cached (AC-6): this is a stage query, and a moving instancer
    // changes it while creating and retiring nothing, so the epoch guarding everything else above
    // cannot see it. One query per INSTANCER, not per instance -- which is why it is affordable to
    // redo unconditionally.
    std::vector<::physx::PxMat44d> worldInverses;
    worldInverses.reserve(numInstancers);
    for (const ObjectKey& key : ce.keys)
        worldInverses.push_back(
            omni::physx::affineInverse(getWorldTransform(as, key, omni::physics::parse::ReadTime::defaultTime())));
    if (!ce.view->setWorldInverses(worldInverses.data(), PxU32(numInstancers)))
        return false;

    // Before the first step PhysX has nothing to copy. Declined before anything is planned or held, so the
    // caller reports the scene as not ready rather than the read as failed.
    if (gpu && !directGpuSceneStepped(scene))
        return false;

    // Zeroed on both backends because the columns have HOLES: an instance-array slot with no live body is
    // never written. The view contract states it -- "slots with no instance are left as the caller zero-filled
    // them" -- so the zero is the caller's job on either path.
    CUdeviceptr columnBase = 0;
    size_t held = SIZE_MAX;
    std::vector<float> hostColumn;
    if (gpu)
    {
        // Checked before the product is formed: totalFloats is a float COUNT and the buffer takes bytes, so a
        // count that fits can still overflow the byte product and size a buffer far smaller than the offsets
        // computed above address into.
        if (totalFloats > SIZE_MAX / sizeof(float))
        {
            CARB_LOG_ERROR("ovxReadAttributes: the instancer column byte size overflows; the instancer "
                           "columns are omitted rather than allocated from a wrapped product.");
            return false;
        }
        // Every column is one span of a buffer the query holds (ADR-0055), headed by the columns' per-instancer
        // offsets and followed by the PhysX copies they are gathered from.
        omni::physx::tensors::GpuPointInstancerView* const gpuView =
            static_cast<omni::physx::tensors::GpuPointInstancerView*>(ce.view);
        std::vector<omni::physx::tensors::BasePointInstancerView::InstancerColumn> columns;
        std::vector<const PxU32*> offsets;
        for (const ColumnPlan& plan : plans)
        {
            columns.push_back(plan.column);
            offsets.push_back(plan.offsets.data());
        }
        std::vector<uint8_t> head;
        size_t scratchBytes = 0;
        if (!gpuView->planOvStageRead(columns.data(), offsets.data(), PxU32(columns.size()), s.caller.capturing,
                                      head, scratchBytes))
        {
            if (s.caller.capturing)
                s.refuse("the point-instancer columns cannot be read in a capture without an upload");
            else
                CARB_LOG_WARN_ONCE("ovxReadAttributes: the point-instancer device read could not be planned; "
                                   "this scene's instancer columns are omitted.");
            return false;
        }
        const size_t columnBytes = totalFloats * sizeof(float);
        const uint64_t version = heldReadVersion(head, generation ^ (ce.dbEpoch << 1),
                                                 columnBytes ^ (uint64_t(scratchBytes) << 32));
        held = holdReadBuffer(s, ctxMgr, heldKey, columnBytes, scratchBytes, std::move(head), nullptr, 0, version);
        if (held == SIZE_MAX)
            return false;
        columnBase = s.held[held].buffer.data;
        std::vector<float*> dsts;
        for (const ColumnPlan& plan : plans)
            dsts.push_back(reinterpret_cast<float*>(columnBase + plan.base * sizeof(float)));
        // The zero is not cosmetic: the kernel scatters per instance, so the padding between one instancer's
        // sub-array and the next is never written by any gather. Those holes ARE the zero, and a failed fill
        // fails the read rather than publishing whatever the buffer last held in them.
        PxCudaContextManager* const manager = ctxMgr;
        s.held[held].gathers.push_back(
            [gpuView, manager, columnBase, totalFloats, columns, dsts](
                const omni::physx::tensors::OvStageDeviceReadArgs& args)
            {
                if (manager->getCudaContext()->memsetD32Async(columnBase, 0u, totalFloats, args.stream) != 0)
                {
                    CARB_LOG_ERROR("ovxReadAttributes: could not zero the instancer column; the read is failed "
                                   "rather than published with holes holding stale device memory.");
                    return false;
                }
                return gpuView->readOvStageColumns(args, columns.data(), dsts.data(), PxU32(columns.size()));
            });
    }
    else
    {
        // One buffer for every column and instancer, because the view fills the whole thing in one
        // call keyed by `offsets`. Packed, not padded like the device layout -- see the offsets
        // loop. The per-instancer groups copy their slice out of it below: a host GroupStore owns
        // its floats and cannot alias a shared buffer the way a device group aliases `columnBase`.
        hostColumn.assign(totalFloats, 0.0f);

        // Every gather first, THEN every group. Not a style choice: emitting as we go would leave the
        // groups from earlier columns published when a later one fails, and the caller's fallback would
        // then emit the host path's groups for the SAME prims and attributes on top of them. Failing
        // before anything is published is what makes that fallback safe.
        for (const ColumnPlan& plan : plans)
        {
            if (!static_cast<omni::physx::tensors::CpuPointInstancerView*>(ce.view)->getInstancerColumnsOvStage(
                    plan.column, hostColumn.data() + plan.base, plan.offsets.data(), PxU32(numInstancers)))
                return false;
        }
    }

    // One interned prim list per INSTANCER, reused across every column of it. Each instancer is its own
    // single-prim set, so the sharing runs down the plan loop rather than across it -- holding the lists in a
    // vector keyed by instancer gets that without reordering the groups a caller sees.
    std::vector<ovx_primpath_list_t> instancerLists(numInstancers, OVX_INVALID_PRIMPATH_LIST);

    for (const ColumnPlan& plan : plans)
    {
        for (size_t i = 0; i < numInstancers; ++i)
        {
            if (!emit[i])
                continue; // ACTIVE scope: no instance of this instancer moved last step
            if (s.selection.active() && !s.selection.admits(ce.keys[i]))
                continue; // prim-set selection: only admitted instancer prims emit their array
            const size_t rows = size_t(ce.maxIndex[i]) + 1;
            GroupStore g;
            g.isArray = true;
            if (gpu)
            {
                g.deviceData = reinterpret_cast<void*>(columnBase +
                                                       (plan.base + plan.offsets[i]) * sizeof(float));
                g.deviceOrdinal = devOrd;
                g.ctxMgr = ctxMgr;
                g.held = held;
            }
            else
            {
                // Copy rather than alias: a host group OWNS its floats. The slice is exactly this
                // instancer's run -- the host layout is packed, so consecutive offsets abut and
                // `rows * comp` is the whole of it.
                const float* const src = hostColumn.data() + plan.base + plan.offsets[i];
                g.floats.assign(src, src + rows * size_t(plan.comp));
            }
            std::vector<ObjectKey> keys{ ce.keys[i] };
            // A false return appended no group; reporting success here would end the read with this
            // instancer's column simply absent.
            if (!finalizeGroup(s, source, std::move(g), plan.arrayName, keys, static_cast<int64_t>(rows),
                               plan.comp, /*canonicalHandles*/ nullptr, &instancerLists[i], &plan.requestedName))
                return false;
        }
    }
    return true;
}

    struct InstancedSetAtEpoch
    {
        uint64_t dbEpoch = 0; // 0 = never observed
        bool any = false; // the database holds at least one instanced dynamic
        // Every DISTINCT scene holding instanced dynamics, not one-scene-or-give-up. A view belongs
        // to a scene, so a stage with instancers in several gets one view each and this read asks
        // them in turn -- which is what retired the host fallback that used to cover the case.
        std::vector<PxScene*> scenes;
    };
    // Holding a PxScene* under the lifetime epoch alone is safe because a scene is itself an ePTScene record,
    // so creating or destroying one moves that epoch and address reuse cannot slip past it. The liveness probe
    // below covers a scene that somehow left `scenes` without a record changing.
static std::unordered_map<uint64_t, InstancedSetAtEpoch> sInstancedSets;

void buildRigidBodyGroups(ReadSession& s,
                          IPhysicsSource& source,
                          AttachedStage& as,
                          uint32_t scope,
                          const std::vector<std::string>& names)
{
    std::vector<PxScene*> scenes;
    scenes = allPhysicsScenes(as);

    // Once per read, with the live set in hand: entries for scenes that have gone away are never
    // looked up again, so this is what frees them.
    purgeDeadRigidReadCacheEntries(scenes);

    // Keyed by PxScene*, like the cache purged above, and for the same reason: a scene that has gone away is
    // never looked up again, so nothing else would drop its entry -- and a reused address would otherwise find
    // a view built for a different scene.
    purgeDeadSceneEntries(g_instancerViewCache, scenes);

    // Standalone bodies: sourced from the tensor backend view (device-resident on GPU, host on CPU), once per
    // scene so each body is read through its owning scene's view. These calls are what drive the database
    // walk, so a read whose scenes all still report the generation they were resolved under never touches the
    // database at all.
    LazyRigidScan lazy{ as, scope };
    for (PxScene* scene : scenes)
        buildStandaloneRigid(s, source, scene, scope, names, lazy);

    // What the object database holds by way of instanced dynamics, as of an epoch. Never pointers to
    // the bodies themselves -- enumerateInstancers dereferences whatever list it is handed and a
    // stale one holds retired actors -- only the two facts a read needs before it can decide
    // anything: whether there are any, and which scene owns them.
    //
    // The epoch is what makes both reusable: no object has been created or retired, so an instancer cannot
    // have appeared, disappeared or moved between scenes. Caching the SCENE, not just the emptiness, is what
    // lets a warm read skip the O(records) walk entirely, as buildStandaloneRigid does above.
    //
    // Partition these facts by attachment: a peer's record indices and native
    // scenes are unrelated even when the local source keys match.
    InstancedSetAtEpoch& sInstancedSet = sInstancedSets[as.getAttachHandle()];

    const uint64_t dbEpochNow = as.recordVersion.load(std::memory_order_relaxed);

    if (sInstancedSet.dbEpoch != dbEpochNow)
    {
        const RigidRecordScan& scan = lazy.get();
        sInstancedSet.dbEpoch = dbEpochNow;
        sInstancedSet.any = !scan.instanced.empty();
        sInstancedSet.scenes.clear();
        for (PxRigidDynamic* d : scan.instanced)
        {
            PxScene* const sc = d ? d->getScene() : nullptr;
            if (sc && std::find(sInstancedSet.scenes.begin(), sInstancedSet.scenes.end(), sc) ==
                          sInstancedSet.scenes.end())
                sInstancedSet.scenes.push_back(sc);
        }
    }

    // Nothing instanced: the loop below would do nothing anyway, and the "no array form" warning
    // would fire about instanced bodies that do not exist. A property read on a scene of standalone
    // bodies must say nothing at all.
    if (!sInstancedSet.any)
        return;

    // One backend call per scene holding instancers, each serving that scene's own view. There is no
    // host fallback behind this any more: BasePointInstancerView covers all six attributes with an
    // instancer array form on either device, so a failure here is a failure, not a reason to reframe
    // from CPU accessors a DirectGPU scene does not keep current.
    //
    // Scene order is the order instanced bodies were first seen in the record walk, so a single-scene
    // stage -- every stage that reached the backend before -- emits exactly the group order it did.
    for (PxScene* const instancedScene : sInstancedSet.scenes)
    {
        // A scene that went away without any record changing would leave a live epoch naming a dead
        // pointer. Cheap to rule out -- one linear probe over a list with one entry per PhysicsScene.
        if (std::find(scenes.begin(), scenes.end(), instancedScene) == scenes.end())
            continue;

        bool applicable = true;
        if (buildInstancerBackendGroups(s, source, as, instancedScene, scope, names, lazy, dbEpochNow,
                                        applicable))
            continue;

        if (!applicable)
        {
            // Nothing here for it to serve: no requested attribute has an instancer array form. The
            // per-attribute warning was already emitted by the builder, and no other scene can have a
            // different answer, since the question is about the attribute names alone.
            return;
        }

        // Pre-step is NOT a failure, it is the documented step-first precondition (ADR-0008
        // Decision 10) -- PxDirectGPUAPI has no readable state until the first step completes, and
        // the articulation path already treats exactly this condition as unavailability rather than
        // as a backend failure. Reporting it as an error here made the same scene answer two
        // different ways depending on which type was asked for. Emit nothing and say nothing; the
        // caller steps once and reads again.
        //
        // `continue`, not `return`: readiness is a property of THIS scene. Scene order follows record
        // order, so returning let one unstepped partition silently drop every ready partition behind
        // it -- and the caller cannot tell that from a stage that genuinely has no instancers there.
        // The two returns around this one stay returns because their conclusions really are global:
        // `applicable` is decided by the attribute names alone, and a backend failure means the read
        // is incomplete however the other scenes fare.
        if (!directGpuSceneStepped(instancedScene))
        {
            if (!s.attributeResults.empty())
            {
                std::vector<InstancerAccum> instancers;
                const ActiveActorSet active = scope == kOvxActive ? collectActiveActors(as) : ActiveActorSet{};
                enumerateInstancers(as, scope, active, instancers, &lazy.get().instanced,
                                    InstancerCollect::eKeysOnly);
                for (const InstancerAccum& instancer : instancers)
                {
                    if (instancer.scene != instancedScene || !s.selection.admits(instancer.instancerKey))
                        continue;
                    for (const std::string& name : names)
                    {
                        int components = 0;
                        std::string arrayName;
                        s.omit(name, rigidAttrInfo(name, components, arrayName) ? kOvxReadOmissionNotReady :
                                                                               kOvxReadOmissionUnsupportedConfiguration);
                    }
                    break;
                }
            }
            continue;
        }

        // Anything else: selected and could not deliver. Reporting beats falling back -- the read is
        // one answer, and a partial one is indistinguishable at the API from a complete one.
        CARB_LOG_ERROR_ONCE("ovxReadAttributes: the point-instancer read could not be served from the "
                            "backend view for a scene; the instancer columns are omitted rather than "
                            "published in part.");
        s.backendFailed = true;
        return;
    }
}

// ----------------------------------------------------------------------------
// Articulation links (link body transforms — a fixed group, never instanced)
// ----------------------------------------------------------------------------

void buildArticulationLinkGroups(ReadSession& s,
                                 IPhysicsSource& source, AttachedStage& as,
                                 uint32_t scope,
                                 const std::vector<std::string>& names)
{
    // Link pose/velocity is sourced from the tensor backend view (device-resident on GPU, host on
    // CPU) via buildArticulationLinks, once per scene; there is no separate host reader.
    const std::vector<PxScene*> scenes = allPhysicsScenes(as);

    // A link read caches rows and handles per scene exactly as a rigid-body read does -- the emit is the same
    // function, keyed only by type -- but a workload that never asks for rigid bodies never reaches the rigid
    // path that frees them.
    purgeDeadRigidReadCacheEntries(scenes);

    // Same reason, for the scan this path keeps across reads: keyed by PxScene*, and a scene that has gone
    // away is never looked up again, so nothing else would free it.
    purgeDeadSceneEntries(g_linkScanCache, scenes);

    // The database walk is driven by these calls, so it runs once for the whole read rather than
    // once per scene.
    LazyLinkScan lazy{ as, scope };
    for (PxScene* scene : scenes)
        buildArticulationLinks(s, source, scene, scope, names, lazy);
}

// ----------------------------------------------------------------------------
// Articulation joint state (per-axis scalar — a fixed group, one row per DOF)
// ----------------------------------------------------------------------------

// The backend's cached superset articulation view for one scene, plus this read's articulations mapped onto
// its superset rows.
//
// Root, joint and tendon reads need exactly this, and the device and host sides differ only in which acquire
// call and which view type. Everything else -- the two-attempt retry, what counts as unusable, and why an
// articulation the view does not describe invalidates rather than fails -- is identical, so it lives here
// once rather than in a branch per device per caller.
struct ArticulationViewBinding
{
    omni::physx::tensors::GpuArticulationView* gpuAv = nullptr; // set iff gpu
    omni::physx::tensors::CpuArticulationView* cpuAv = nullptr; // set iff !gpu
    const std::vector<omni::physx::tensors::ArticulationEntry>* entries = nullptr;
    int devOrd = -1;         // host columns keep -1; only read under `if (gpu)`
    uint64_t generation = 0; // the view build whose rows localToRow names
    // Translates this read's articulation index into the superset row the cached view and the
    // device scratch are indexed by.
    std::vector<uint32_t> localToRow;
    // Usually points to localToRow. A caller with a generation-validated cached mapping can lend it
    // here instead, avoiding both the per-articulation hash lookups and a copy on the hot path.
    const std::vector<uint32_t>* resolvedLocalToRow = nullptr;
    bool usedCachedRows = false;
};

bool articulationShapeTopologyMatches(const omni::physx::tensors::ArticulationEntry& entry,
                                      PxArticulationReducedCoordinate* articulation,
                                      std::vector<PxArticulationLink*>& createdLinks,
                                      std::vector<PxArticulationLink*>& orderedLinks, std::vector<PxShape*>& shapes)
{
    if (!articulation || entry.arti != articulation)
        return false;

    const PxU32 linkCount = articulation->getNbLinks();
    if (entry.numLinks != linkCount || entry.links.size() != linkCount)
        return false;

    createdLinks.resize(linkCount);
    if (linkCount > 0 && articulation->getLinks(createdLinks.data(), linkCount) != linkCount)
        return false;

    // ArticulationEntry stores links in simulation-cache order, while getLinks() returns creation
    // order. Reproduce buildArticulationEntry's ordering before comparing the snapshots so a
    // branched articulation is not falsely treated as stale.
    orderedLinks.assign(linkCount, nullptr);
    for (PxArticulationLink* link : createdLinks)
    {
        if (!link)
            return false;
        const PxU32 linkIndex = link->getLinkIndex();
        if (linkIndex >= linkCount || orderedLinks[linkIndex])
            return false;
        orderedLinks[linkIndex] = link;
    }

    size_t shapeOffset = 0;
    for (PxU32 linkIndex = 0; linkIndex < linkCount; ++linkIndex)
    {
        PxArticulationLink* const link = orderedLinks[linkIndex];
        if (!link || entry.links[linkIndex] != link)
            return false;

        const PxU32 shapeCount = link->getNbShapes();
        if (shapeOffset + shapeCount > entry.shapes.size())
            return false;
        shapes.resize(shapeCount);
        if (shapeCount > 0 && link->getShapes(shapes.data(), shapeCount) != shapeCount)
            return false;
        for (PxU32 shapeIndex = 0; shapeIndex < shapeCount; ++shapeIndex)
            if (entry.shapes[shapeOffset + shapeIndex] != shapes[shapeIndex])
                return false;
        shapeOffset += shapeCount;
    }

    return entry.numShapes == shapeOffset && entry.shapes.size() == shapeOffset;
}

bool articulationShapeTopologiesMatch(const std::vector<omni::physx::tensors::ArticulationEntry>& entries,
                                      const std::vector<PxArticulationReducedCoordinate*>& articulations,
                                      const std::vector<uint32_t>& rows)
{
    if (articulations.size() != rows.size())
        return false;
    // Reuse three scratch vectors across the scene-wide validation. A structural epoch is rare,
    // but an 8k-articulation scene must still not perform several heap allocations per root.
    std::vector<PxArticulationLink*> createdLinks;
    std::vector<PxArticulationLink*> orderedLinks;
    std::vector<PxShape*> shapes;
    for (size_t index = 0; index < articulations.size(); ++index)
    {
        const uint32_t row = rows[index];
        if (row >= entries.size() ||
            !articulationShapeTopologyMatches(entries[row], articulations[index], createdLinks, orderedLinks, shapes))
            return false;
    }
    return true;
}

// `skipRowsForGeneration` is the caller's own cached view generation, or 0 if it has none. When it
// matches the view this resolves to, the caller already holds everything derived from the mapping and
// will not read it, so building it is pure waste -- one hash lookup per articulation, per read. The
// caller states the condition rather than this function guessing it, because the three callers guard
// on different things (the tendon path also requires its enumeration to be current). Ignored when
// `requireShapeTopology` is set, since that check reads the mapping here.
bool acquireArticulationBinding(omni::physx::tensors::SimulationBackend* backend, PxScene* scene, bool gpu,
                                const std::vector<PxArticulationReducedCoordinate*>& artis,
                                ArticulationViewBinding& out, const std::vector<uint32_t>* cachedRows = nullptr,
                                uint64_t cachedGeneration = 0, bool requireShapeTopology = false,
                                uint64_t skipRowsForGeneration = 0, bool capturing = false)
{
    // Every failure below unwinds identically: drop what this attempt resolved, invalidate the
    // scene entry so the next one rebuilds, and retry. A read being captured rebuilds nothing.
    const auto dropAndInvalidate = [&]()
    {
        out.gpuAv = nullptr;
        out.cpuAv = nullptr;
        out.entries = nullptr;
        if (!capturing)
            backend->invalidateSceneCache(scene);
    };

    for (int attempt = 0; attempt < 2; ++attempt)
    {
        const std::unordered_map<const PxArticulationReducedCoordinate*, PxU32>* artiRowMap = nullptr;
        out.gpuAv = nullptr;
        out.cpuAv = nullptr;
        out.entries = nullptr;
        out.resolvedLocalToRow = nullptr;
        out.usedCachedRows = false;
        if (gpu)
        {
            omni::physx::tensors::GpuSimulationView* sv = capturing ?
                                                              backend->currentSceneView(scene, &out.generation) :
                                                              backend->acquireSceneView(scene, &out.generation);
            out.gpuAv = sv ? sv->supersetArticulationView(&artiRowMap, &out.entries) : nullptr;
            if (out.gpuAv)
                out.devOrd = sv->getDeviceOrdinal();
        }
        else
        {
            omni::physx::tensors::CpuSimulationView* csv = backend->acquireCpuSceneView(scene, &out.generation);
            out.cpuAv = csv ? csv->supersetArticulationView(&artiRowMap, &out.entries) : nullptr;
            out.devOrd = -1;
        }

        const bool haveView = gpu ? (out.gpuAv != nullptr) : (out.cpuAv != nullptr);
        if (!haveView || !artiRowMap || !out.entries)
        {
            // The superset could not be built over this scene's articulations, which the view
            // cannot tell apart from a scene holding none. Drop the entry so the next attempt
            // rebuilds; a genuinely empty scene simply fails again.
            dropAndInvalidate();
            continue;
        }

        if (cachedRows && cachedGeneration != 0 && cachedGeneration == out.generation &&
            cachedRows->size() == artis.size())
        {
            out.resolvedLocalToRow = cachedRows;
            out.usedCachedRows = true;
        }
        else if (!requireShapeTopology && skipRowsForGeneration != 0 && skipRowsForGeneration == out.generation)
        {
            // The caller is warm for this view and will not read the mapping, so it is not resolved.
            //
            // `resolvedLocalToRow` is left null and that is the whole protection: every caller that
            // opts in reads the mapping THROUGH it, so asking to skip and then reading anyway
            // dereferences null at the point of misuse. Clearing `localToRow` is not enough on its
            // own -- an empty vector indexes out of range silently, which is the failure this is
            // meant to make loud.
            out.localToRow.clear();
            out.resolvedLocalToRow = nullptr;
            return true;
        }
        else
        {
            out.localToRow.clear();
            out.localToRow.reserve(artis.size());
            bool allResolved = true;
            for (PxArticulationReducedCoordinate* arti : artis)
            {
                const std::unordered_map<const PxArticulationReducedCoordinate*, PxU32>::const_iterator it =
                    artiRowMap->find(arti);
                if (it == artiRowMap->end())
                {
                    allResolved = false;
                    break;
                }
                out.localToRow.push_back(it->second);
            }
            if (!allResolved)
            {
                // An articulation the cached view does not describe: stale for this read, rebuild.
                dropAndInvalidate();
                continue;
            }
            out.resolvedLocalToRow = &out.localToRow;
        }

        // The two branches that arrive here -- reused cache and fresh resolve -- both carry a
        // resolved mapping, so the shape-topology check is written once rather than per branch: it
        // depends only on the mapping, not on where it came from. The skip branch above returns
        // early instead, because it has no mapping to check and cannot be reached with
        // `requireShapeTopology` set.
        if (!requireShapeTopology || articulationShapeTopologiesMatch(*out.entries, artis, *out.resolvedLocalToRow))
            return true;

        dropAndInvalidate();
    }
    return false;
}

// One queried joint and the articulation it belongs to, in this read's articulation ordering.
// JointRec and JointSlice live in OvxPhysicsShared.h: the write indexes joint state through the
// same records, so one definition is what keeps the two directions naming the same joints.
// ArticulationRootRec and ArticulationReadCacheEntry live in OvxPhysicsShared.h: the write indexes
// the same articulations, joints and DOF records through them, so one definition is what keeps the
// two directions enumerating the same objects in the same order. The STORAGE and the structural walk
// stay here, because the walk is this file's machinery -- only the type and the two accessors below
// are shared.

bool directGpuSceneReady(PxScene* scene, ArticulationReadCacheEntry& cache)
{
    if (!scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API))
        return true;
    if (!cache.directGpuReady && scene->getTimestamp() > 1)
        cache.directGpuReady = true;
    return cache.directGpuReady;
}

bool articulationSceneInsertionPending(
    const std::vector<PxArticulationReducedCoordinate*>& articulations)
{
    // Ovstage publishes authoritative database records before buffered attach work inserts the
    // corresponding SDK articulations into their PxScene. A scene-wide tensor view cannot contain
    // those rows yet. This is a normal lifecycle state: discovery remains valid, while the read
    // emits no groups until flushChanges() or the first simulation update completes the insertion.
    return std::any_of(articulations.begin(), articulations.end(),
                       [](PxArticulationReducedCoordinate* articulation)
                       { return articulation && articulation->getScene() == nullptr; });
}

struct ArticulationStructuralRef
{
    PxScene* scene = nullptr;
    uint32_t index = 0;
};

// One cache, guarded by the public API's g_mutex, owns every product of the articulation structural
// walk. Keeping the DB-order references beside the per-scene buckets lets discovery preserve the
// authoritative order without walking the database a second time.
struct ArticulationReadCache
{
    uint64_t dbEpoch = 0;
    std::unordered_map<const PxScene*, ArticulationReadCacheEntry> byScene;
    std::vector<ArticulationStructuralRef> rootsInDatabaseOrder;
    std::vector<ArticulationStructuralRef> jointsInDatabaseOrder;
};
std::unordered_map<uint64_t, ArticulationReadCache> g_articulationReadCaches;

// Forward-declared so the shared accessors below can sit beside the cache they serve rather than
// after the ~190-line walk that fills it.
bool refreshArticulationStructuralCache(AttachedStage& owner, const std::vector<PxScene*>& scenes);

} // namespace (reopened below)

namespace omni::physx::ovx
{
// Declared in OvxPhysicsShared.h so the WRITE can fill and read this cache without a prior read
// having run. The walk itself is unchanged and still lives in this file.
//
// Callers retain outputCacheMutex across refresh and every borrowed cache entry.
// Both public read/write entry points and internal change-feed drains obey this rule.
bool refreshArticulationCache(AttachedStage& owner, const std::vector<::physx::PxScene*>& scenes)
{
    return refreshArticulationStructuralCache(owner, scenes);
}

ArticulationReadCacheEntry* articulationCacheEntry(const ::physx::PxScene* scene)
{
    InternalScene* internalScene = internalSceneOf(scene);
    if (!internalScene)
        return nullptr;
    const auto owner = g_articulationReadCaches.find(internalScene->getAttachedStage().getAttachHandle());
    if (owner == g_articulationReadCaches.end())
        return nullptr;
    const auto entry = owner->second.byScene.find(scene);
    return entry == owner->second.byScene.end() ? nullptr : &entry->second;
}
} // namespace omni::physx::ovx

namespace
{

// Refresh roots, link membership and joints together under one lifetime epoch. The scan builds into
// a temporary cache and publishes it only after the epoch is sampled again, so no consumer can see
// a half-filled cache stamped as current.
bool refreshArticulationStructuralCache(AttachedStage& owner, const std::vector<PxScene*>& scenes)
{
    ArticulationReadCache& cache = g_articulationReadCaches[owner.getAttachHandle()];
    const uint64_t currentEpoch = owner.recordVersion.load(std::memory_order_relaxed);
    bool allScenesPresent = cache.byScene.size() == scenes.size();
    for (PxScene* scene : scenes)
        allScenesPresent = allScenesPresent && cache.byScene.count(scene) != 0;
    if (cache.dbEpoch == currentEpoch && allScenesPresent)
        return true;

    const std::unordered_set<const PxScene*> liveScenes(scenes.begin(), scenes.end());

    struct RootLocation
    {
        PxScene* scene;
        uint32_t rootIndex;
    };
    struct ViewLocation
    {
        PxScene* scene;
        uint32_t artiIndex;
    };
    struct PendingLink
    {
        PxScene* scene;
        PxArticulationReducedCoordinate* arti;
        size_t recordIndex;
    };
    struct PendingJoint
    {
        PxScene* scene;
        PxArticulationReducedCoordinate* arti;
        PxArticulationJointReducedCoordinate* joint;
        InternalJoint* internalJoint;
        ObjectKey key;
    };

    for (int attempt = 0; attempt < 2; ++attempt)
    {
        const uint64_t epochBefore = owner.recordVersion.load(std::memory_order_relaxed);
        ArticulationReadCache next;
        next.byScene.reserve(scenes.size());
        for (PxScene* scene : scenes)
            next.byScene.emplace(scene, ArticulationReadCacheEntry{});

        InternalPhysXDatabase& db = owner.getInternalPhysXDatabase();
        const std::vector<InternalDatabase::Record>& records = db.getRecords();
        const size_t sceneDivisor = std::max<size_t>(size_t(1), scenes.size());
        // Roots and joints are only a fraction of the database (links, shapes and materials make up
        // most records). Reserve a bounded fraction per scene: enough to avoid geometric growth in
        // articulation-heavy workloads without pinning four full-database-sized vectors.
        const size_t perSceneReserve = records.size() / (sceneDivisor * 4) + 1;
        for (std::pair<const PxScene* const, ArticulationReadCacheEntry>& item : next.byScene)
        {
            item.second.artis.reserve(perSceneReserve);
            item.second.rootArtis.reserve(perSceneReserve);
            item.second.rootKeys.reserve(perSceneReserve);
            item.second.roots.reserve(perSceneReserve);
            item.second.joints.reserve(perSceneReserve);
        }

        std::unordered_map<PxArticulationReducedCoordinate*, RootLocation> rootLocations;
        std::unordered_map<PxArticulationReducedCoordinate*, ViewLocation> viewLocations;
        rootLocations.reserve(records.size() / 8 + 1);
        viewLocations.reserve(records.size() / 8 + 1);
        std::vector<PendingLink> pendingLinks;
        std::vector<PendingJoint> pendingJoints;
        pendingLinks.reserve(records.size() / 4 + 1);
        pendingJoints.reserve(records.size() / 8 + 1);
        next.rootsInDatabaseOrder.reserve(records.size() / 8 + 1);
        next.jointsInDatabaseOrder.reserve(records.size() / 8 + 1);

        for (size_t recordIndex = 0; recordIndex < records.size(); ++recordIndex)
        {
            const InternalDatabase::Record& rec = records[recordIndex];
            if (rec.mType == omni::physx::ePTArticulation && rec.mPtr)
            {
                PxArticulationReducedCoordinate* arti = reinterpret_cast<PxArticulationReducedCoordinate*>(rec.mPtr);
                // The SDK articulation is not inserted into its PxScene until the first update,
                // but its database record already has the authoritative owner. Discovery must see
                // that pre-step object even though a DirectGPU read deliberately emits no groups.
                InternalArticulation* internalArticulation = reinterpret_cast<InternalArticulation*>(rec.mInternalPtr);
                PxScene* scene = internalArticulation && internalArticulation->mPhysxScene ?
                                     internalArticulation->mPhysxScene->getScene() :
                                     arti->getScene();
                if (!scene || liveScenes.count(scene) == 0)
                    continue;
                ArticulationReadCacheEntry& entry = next.byScene[scene];
                const uint32_t rootIndex = static_cast<uint32_t>(entry.roots.size());
                const std::pair<std::unordered_map<PxArticulationReducedCoordinate*, RootLocation>::iterator, bool> inserted =
                    rootLocations.emplace(arti, RootLocation{ scene, rootIndex });
                if (!inserted.second)
                {
                    entry.duplicateRootPointers = true;
                    continue;
                }
                entry.rootArtis.push_back(arti);
                entry.rootKeys.push_back(rec.mKey);
                entry.roots.emplace_back();
                next.rootsInDatabaseOrder.push_back({ scene, rootIndex });
            }
            else if (rec.mType == omni::physx::ePTLink && rec.mPtr)
            {
                PxArticulationLink* link = reinterpret_cast<PxRigidActor*>(rec.mPtr)->is<PxArticulationLink>();
                if (!link)
                    continue;
                PxArticulationReducedCoordinate* arti =
                    &static_cast<PxArticulationReducedCoordinate&>(link->getArticulation());
                pendingLinks.push_back({ link->getScene(), arti, recordIndex });
            }
            else if (rec.mType == omni::physx::ePTLinkJoint && rec.mPtr && rec.mInternalPtr)
            {
                PxArticulationJointReducedCoordinate* joint =
                    reinterpret_cast<PxArticulationJointReducedCoordinate*>(rec.mPtr);
                PxArticulationLink& child = joint->getChildArticulationLink();
                PxScene* scene = child.getScene();
                PxArticulationReducedCoordinate* arti =
                    &static_cast<PxArticulationReducedCoordinate&>(child.getArticulation());
                pendingJoints.push_back(
                    { scene, arti, joint, reinterpret_cast<InternalJoint*>(rec.mInternalPtr), rec.mKey });
            }
        }

        for (const PendingLink& link : pendingLinks)
        {
            const std::unordered_map<PxArticulationReducedCoordinate*, RootLocation>::const_iterator found =
                rootLocations.find(link.arti);
            if (found == rootLocations.end() || (link.scene && found->second.scene != link.scene))
                continue;
            ArticulationReadCacheEntry& entry = next.byScene[found->second.scene];
            entry.roots[found->second.rootIndex].linkRecordIndices.push_back(link.recordIndex);
        }

        for (const PendingJoint& joint : pendingJoints)
        {
            const std::unordered_map<PxArticulationReducedCoordinate*, RootLocation>::const_iterator rootFound =
                rootLocations.find(joint.arti);
            PxScene* scene = joint.scene;
            if (rootFound != rootLocations.end())
            {
                if (scene && scene != rootFound->second.scene)
                    continue;
                scene = rootFound->second.scene;
            }
            if (!scene || liveScenes.count(scene) == 0)
                continue;

            std::unordered_map<PxArticulationReducedCoordinate*, ViewLocation>::iterator found =
                viewLocations.find(joint.arti);
            if (found == viewLocations.end())
            {
                ArticulationReadCacheEntry& entry = next.byScene[scene];
                const uint32_t artiIndex = static_cast<uint32_t>(entry.artis.size());
                entry.artis.push_back(joint.arti);
                found = viewLocations.emplace(joint.arti, ViewLocation{ scene, artiIndex }).first;
                if (rootFound == rootLocations.end())
                {
                    // A legacy/inconsistent database: the joint is served off its own articulation, but
                    // there is no root record to publish a whole-articulation row from.
                    CARB_LOG_WARN_ONCE(
                        "ovphysx read: an articulation joint has no attached "
                        "ePTArticulation root record; joint output is preserved, but no "
                        "whole-articulation row is fabricated.");
                }
            }
            if (found->second.scene != scene)
                continue;
            ArticulationReadCacheEntry& entry = next.byScene[scene];
            const uint32_t jointIndex = static_cast<uint32_t>(entry.joints.size());
            entry.joints.push_back({ joint.joint, joint.internalJoint, joint.key, found->second.artiIndex });
            next.jointsInDatabaseOrder.push_back({ scene, jointIndex });
        }

        if (owner.recordVersion.load(std::memory_order_relaxed) != epochBefore)
            continue;

        for (std::pair<const PxScene* const, ArticulationReadCacheEntry>& item : next.byScene)
            item.second.dbEpoch = epochBefore;
        next.dbEpoch = epochBefore;
        cache = std::move(next);
        return true;
    }

    cache = ArticulationReadCache{};
    CARB_LOG_WARN_ONCE("ovphysx read: articulation structure changed during both cache-build attempts.");
    return false;
}

bool articulationRootInScope(const ArticulationReadCacheEntry& entry, size_t rootIndex, uint32_t scope,
                             const ActiveActorSet& activeActors, const PxScene* owningScene)
{
    if (scope != omni::physx::kOvxActive)
        return true;
    if (rootIndex >= entry.roots.size() || rootIndex >= entry.rootArtis.size())
        return false;
    if (activeActors.sceneReports(owningScene))
    {
        for (size_t linkRecordIndex : entry.roots[rootIndex].linkRecordIndices)
            if (activeActors.isActive(linkRecordIndex))
                return true;
        return false;
    }
    PxArticulationReducedCoordinate* const articulation = entry.rootArtis[rootIndex];
    if (!articulation)
        return false;
    if (articulation->getScene())
        return !articulation->isSleeping();

    // A freshly attached DirectGPU scene exposes its database records before PhysX inserts the
    // articulations on the first step. Calling isSleeping() in that state is invalid. DirectGPU
    // disables sleeping, so its documented ACTIVE == ALL rule is already unambiguous; an
    // uninserted sleep-enabled articulation has no solver-active state yet and is omitted.
    return owningScene && owningScene->getFlags().isSet(PxSceneFlag::eDISABLE_SLEEPING);
}

// One cohort of structurally identical articulations: the rows an inverse dynamics group covers, and the
// identity it publishes. Ordered by the database order of the cohort's first row, which is the order
// REQ-READ-ARTICULATION-001 AC-2 already gives the rows themselves (REQ-READ-INVDYN-001 AC-3).
struct ArticulationCohort
{
    const omni::physx::tensors::ArticulationMetatype* metatype = nullptr;
    std::vector<PxU32> rows;
    std::vector<ObjectKey> keys;
    std::vector<ovx_primpath_t> handles;
    // Cohorts cover different prim sets, so each interns its own list rather than sharing the
    // whole-scene one the non-cohort columns share.
    ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
};

struct PendingArticulationRootGroup
{
    GroupStore group;
    const char* token = nullptr;
    int width = 0;
    // Negative for a column covering the whole scene partition; otherwise the index of the cohort
    // it covers, whose keys and count replace the scene's at finalize. An index rather than a
    // pointer so the slot it names stays writable without casting the constness back off.
    int cohortIndex = -1;
    // Position in the request list of the attribute this group serves. Publication sorts on it, then
    // cohortIndex, so groups come back in caller order across scene-wide and cohort columns
    // (REQ-READ-ATTRS-001 AC-19) even though they are GATHERED by row set for device-cache efficiency.
    size_t requestIndex = 0;
};

// A requested whole-articulation column: either a table row, or a descriptor served beside the table
// (DOF identity, linkPath, tendon identity). Descriptors need interned handles or tendon-root records a
// table getter cannot reach. Both families ride ONE request list in caller order, so
// buildArticulationRoot's requestIndex ordering (REQ-READ-ATTRS-001 AC-19) covers both. A descriptor
// entry has `row == nullptr`, which every table loop already skips.
enum class DescriptorColumn : uint8_t
{
    eNone,
    eDofJointPath,
    eDofAxisIndex,
    eDofAxisKind,
    eDofJointType,
    eLinkPath,
    eLinkInboundJoint,
    eFixedTendonRoot,
    eFixedTendonInstance,
    eSpatialTendonRoot,
    eSpatialTendonInstance
};

struct ArticulationDescriptor
{
    DescriptorColumn kind;
    const char* token;
};

const ArticulationDescriptor kArticulationDescriptors[] = {
    { DescriptorColumn::eDofJointPath, omni::physx::OvxAttr::kDofJointPath },
    { DescriptorColumn::eDofAxisIndex, omni::physx::OvxAttr::kDofAxisIndex },
    { DescriptorColumn::eDofAxisKind, omni::physx::OvxAttr::kDofAxisKind },
    { DescriptorColumn::eDofJointType, omni::physx::OvxAttr::kDofJointType },
    { DescriptorColumn::eLinkPath, omni::physx::OvxAttr::kLinkPath },
    { DescriptorColumn::eLinkInboundJoint, omni::physx::OvxAttr::kLinkInboundJoint },
    { DescriptorColumn::eFixedTendonRoot, omni::physx::OvxAttr::kFixedTendonRoot },
    { DescriptorColumn::eFixedTendonInstance, omni::physx::OvxAttr::kFixedTendonInstance },
    { DescriptorColumn::eSpatialTendonRoot, omni::physx::OvxAttr::kSpatialTendonRoot },
    { DescriptorColumn::eSpatialTendonInstance, omni::physx::OvxAttr::kSpatialTendonInstance },
};

const char* descriptorToken(DescriptorColumn kind)
{
    for (const ArticulationDescriptor& descriptor : kArticulationDescriptors)
        if (descriptor.kind == kind)
            return descriptor.token;
    return nullptr;
}

struct RequestedArticulationColumn
{
    const ArticulationRootAttributeRow* row = nullptr;
    DescriptorColumn descriptor = DescriptorColumn::eNone;
};

void failArticulationRootBackend(ReadSession& session, int rootCount, const char* reason)
{
    CARB_LOG_WARN_ONCE(
        "ovphysx read: %d articulation root(s) not sourced from the tensor "
        "backend (%s); their columns are omitted.",
        rootCount, reason);
    session.backendFailed = true;
}

// getLinkIndex() order. A link whose userData is not an ePTLink record fails the read: publishing
// a zero handle would look like padding inside linkCount.
bool appendLinkKeys(const omni::physx::tensors::ArticulationEntry& entry,
                    uint32_t linkCount,
                    const std::vector<InternalDatabase::Record>& records,
                    std::vector<ObjectKey>& keys)
{
    if (entry.links.size() < linkCount)
        return false;
    for (uint32_t linkIndex = 0; linkIndex < linkCount; ++linkIndex)
    {
        ::physx::PxArticulationLink* link = entry.links[linkIndex];
        const size_t recordIndex = link ? reinterpret_cast<size_t>(link->userData) : records.size();
        if (!link || link->getLinkIndex() != linkIndex || recordIndex >= records.size() ||
            records[recordIndex].mType != omni::physx::ePTLink)
            return false;
        keys.push_back(records[recordIndex].mKey);
    }
    return true;
}

// Full-population link handles, keyed on rootGeneration. The next linkPath read of this view
// gathers selected rows from the cache instead of canonicalising every link again.
bool cacheFullPopulationLinkHandles(ArticulationReadCacheEntry& cache,
                                    IPhysicsSource& source,
                                    PxScene* scene,
                                    const std::vector<omni::physx::tensors::ArticulationEntry>& entries,
                                    const std::vector<uint32_t>& rows)
{
    if (cache.rootGeneration == 0 || rows.size() != cache.rootArtis.size())
        return false;
    InternalScene* owner = internalSceneOf(scene);
    if (!owner)
        return false;
    const std::vector<InternalDatabase::Record>& records =
        owner->getAttachedStage().getInternalPhysXDatabase().getRecords();

    std::vector<ObjectKey> linkKeys;
    std::vector<size_t> offsets(cache.rootArtis.size() + 1, 0);
    for (size_t root = 0; root < cache.rootArtis.size(); ++root)
    {
        const uint32_t row = rows[root];
        if (row >= entries.size())
            return false;
        const uint32_t linkCount = entries[row].numLinks;
        if (!appendLinkKeys(entries[row], linkCount, records, linkKeys))
            return false;
        offsets[root + 1] = linkKeys.size();
    }
    std::vector<ovx_primpath_t> handles;
    if (!omni::physics::ovstage::canonicalisePathHandles(
            source, linkKeys.data(), linkKeys.size(), handles, nullptr) ||
        handles.size() != linkKeys.size())
        return false;
    for (ovx_primpath_t handle : handles)
    {
        if (handle == OVX_INVALID_PRIMPATH)
            return false;
    }
    cache.linkHandleOffsets = std::move(offsets);
    cache.linkPathHandles = std::move(handles);
    cache.linkHandleGeneration = cache.rootGeneration;
    return true;
}

bool buildArticulationRoot(ReadSession& s, IPhysicsSource& source, PxScene* scene, ArticulationReadCacheEntry& cache,
                           uint32_t scope, const std::vector<RequestedArticulationColumn>& requested)
{
    const size_t rootCount = cache.rootArtis.size();
    const int rootCountForLog = static_cast<int>(rootCount);

    if (cache.duplicateRootPointers || cache.rootKeys.size() != rootCount || cache.roots.size() != rootCount)
    {
        failArticulationRootBackend(s, rootCountForLog, "duplicate or inconsistent ePTArticulation records");
        return false;
    }
    if (rootCount == 0)
        return true;

    std::vector<PxArticulationReducedCoordinate*> selectedArtis;
    std::vector<ObjectKey> selectedKeys;
    const std::vector<PxArticulationReducedCoordinate*>* artis = &cache.rootArtis;
    const std::vector<ObjectKey>* keys = &cache.rootKeys;
    if (scope == omni::physx::kOvxActive)
    {
        const ActiveActorSet activeActors = collectActiveActorsForScene(scene);
        selectedArtis.reserve(rootCount);
        selectedKeys.reserve(rootCount);
        for (size_t rootIndex = 0; rootIndex < rootCount; ++rootIndex)
        {
            if (!articulationRootInScope(cache, rootIndex, scope, activeActors, scene))
                continue;
            selectedArtis.push_back(cache.rootArtis[rootIndex]);
            selectedKeys.push_back(cache.rootKeys[rootIndex]);
        }
        artis = &selectedArtis;
        keys = &selectedKeys;
    }
    // A prim-set selection further narrows the (scope-selected) articulations to those it admits, reusing
    // the same subset machinery kOvxActive uses; it also forces the non-cacheable path below (see
    // `cacheable`), so cache.rootRows / rootHandles stay full-population (REQ-READ-SELECT-001 AC-5).
    if (s.selection.active())
    {
        const std::vector<size_t> keep = selectedIndices(s.selection, *keys);
        selectedArtis = gatherByIndices(*artis, keep);
        selectedKeys = gatherByIndices(*keys, keep);
        artis = &selectedArtis;
        keys = &selectedKeys;
    }
    if (artis->empty())
        return true;

    // DOF descriptors (dofJointPath / dofAxisIndex / dofAxisKind / dofJointType) come from the joint
    // records. That binding is acquired over every joint articulation in cache.artis, including ones
    // this read did not select, and it cannot resolve a mid-insertion articulation. dofCount can still
    // emit for the selected roots in that window, so emitting it without the descriptor would break
    // their row-for-row alignment (AC-23). Gating only on *artis would drive that binding over a
    // still-pending cache.artis and fail the read. linkPath, linkInboundJoint, and the tendon identity
    // columns read the selected root binding, so they follow the *artis check only (AC-24, AC-26, AC-27).
    const bool wantDofDescriptor =
        std::any_of(requested.begin(), requested.end(), [](const RequestedArticulationColumn& r) {
            return r.descriptor == DescriptorColumn::eDofJointPath ||
                   r.descriptor == DescriptorColumn::eDofAxisIndex ||
                   r.descriptor == DescriptorColumn::eDofAxisKind || r.descriptor == DescriptorColumn::eDofJointType;
        });
    if (articulationSceneInsertionPending(*artis) ||
        (wantDofDescriptor && articulationSceneInsertionPending(cache.artis)))
    {
        s.omitAll(kOvxReadOmissionNotReady);
        return true;
    }

    const bool gpu = scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API);
    // DirectGPU has no readable state before the first simulation step. This is the documented
    // step-first unavailable state, not a backend failure: omit the whole articulation set so a
    // host-only property requested alongside live state cannot look like a complete mixed read.
    if (gpu && !directGpuSceneReady(scene, cache))
    {
        s.omitAll(kOvxReadOmissionNotReady);
        return true;
    }

    omni::physx::tensors::SimulationBackend* backend = omni::physx::tensors::GetSimulationBackend();
    if (!backend)
    {
        failArticulationRootBackend(s, rootCountForLog, "no tensor backend");
        return false;
    }

    // Columns read on the host -- every column of a CPU scene, host-resident ones on a DirectGPU scene -- wait for
    // the caller's producer there first. Every descriptor is host-resident, including the ones that do not take
    // the wide DOF insertion gate above.
    const bool requestsHostColumns =
        !gpu || std::any_of(requested.begin(), requested.end(), [](const RequestedArticulationColumn& r) {
            return r.descriptor != DescriptorColumn::eNone || (r.row && r.row->hostOnly);
        });
    if (requestsHostColumns &&
        !s.hostReady(gpu ? "host-resident articulation columns" : "columns of a CPU scene", scene))
        return false;

    PxCudaContextManager* ctxMgr = nullptr;
    std::optional<PxScopedCudaLock> cudaLock;
    if (gpu)
    {
        ctxMgr = scene->getCudaContextManager();
        if (!ctxMgr || !ctxMgr->getCudaContext())
        {
            failArticulationRootBackend(s, rootCountForLog, "no CUDA context");
            return false;
        }
        cudaLock.emplace(*ctxMgr);
        // A captured read follows one outside the capture, which built the view it reads: building one allocates.
        const bool wantDevice =
            std::any_of(requested.begin(), requested.end(), [](const RequestedArticulationColumn& r)
                        { return r.row && !r.row->hostOnly && r.row->gpuColumn != ArtiGpuColumn::eNone; });
        const auto parked = [&](uint64_t rowSet)
        {
            return s.queryBuffers &&
                   s.queryBuffers->parked({ scene, nullptr, QueryDeviceBuffers::kReadArticulationColumns | rowSet });
        };
        if (s.caller.capturing && wantDevice &&
            ((!parked(0) && !parked(1)) || !capturedSceneViewCurrent(scene, CapturedSuperset::eArticulation)))
        {
            s.refuse(kCaptureNeedsHeldPlan);
            return false;
        }
    }

    // A selected read is never cacheable: it emits a subset, so it must not overwrite the cache's
    // full-population rows/handles (REQ-READ-SELECT-001 AC-5). Same fresh path kOvxActive takes.
    const bool cacheable = scope == omni::physx::kOvxAll && !s.selection.active();
    const bool requestsShapeTopology = std::any_of(
        requested.begin(), requested.end(), [](const RequestedArticulationColumn& r) { return r.row && r.row->hostOnly; });
    // Shape topology belongs to the scene's structural epoch, not to one ALL/ACTIVE membership.
    // Validate every root once after an object-database mutation so a backend view whose aggregate
    // maxima happened not to change is still rebuilt, then keep both scopes off this O(links +
    // shapes) path until the next structural epoch.
    const bool requireShapeTopology = requestsShapeTopology && cache.rootShapeTopologyEpoch != cache.dbEpoch;
    const std::vector<uint32_t>* cachedRows = (cacheable && cache.rootGeneration != 0) ? &cache.rootRows : nullptr;
    ArticulationViewBinding binding;
    bool haveBinding = false;
    if (requireShapeTopology)
    {
        const std::vector<uint32_t>* validationRows = cache.rootGeneration != 0 ? &cache.rootRows : nullptr;
        ArticulationViewBinding validationBinding;
        if (!acquireArticulationBinding(backend, scene, gpu, cache.rootArtis, validationBinding, validationRows,
                                        cache.rootGeneration, true, 0, s.caller.capturing) ||
            !validationBinding.resolvedLocalToRow)
        {
            failArticulationRootBackend(s, rootCountForLog, "superset articulation shape topology unavailable");
            return false;
        }
        cache.rootShapeTopologyEpoch = cache.dbEpoch;
        if (cacheable)
        {
            binding = std::move(validationBinding);
            if (!binding.usedCachedRows)
                binding.resolvedLocalToRow = &binding.localToRow;
            haveBinding = true;
        }
    }
    if ((!haveBinding &&
         !acquireArticulationBinding(backend, scene, gpu, *artis, binding, cachedRows, cache.rootGeneration, false, 0,
                                     s.caller.capturing)) ||
        !binding.resolvedLocalToRow)
    {
        failArticulationRootBackend(s, rootCountForLog, "superset articulation view unavailable");
        return false;
    }

    if (binding.entries->size() != cache.rootArtis.size())
    {
        CARB_LOG_WARN_ONCE(
            "ovphysx read: the scene-wide articulation view contains %zu row(s), while "
            "the database exposes %zu root record(s); backend-only rows are ignored.",
            binding.entries->size(), cache.rootArtis.size());
    }

    const std::vector<uint32_t>* rows = binding.resolvedLocalToRow;
    if (!binding.usedCachedRows)
    {
        std::unordered_set<uint32_t> uniqueRows;
        uniqueRows.reserve(rows->size());
        bool validRows = rows->size() == artis->size();
        for (uint32_t row : *rows)
        {
            validRows = validRows && row < binding.entries->size() && uniqueRows.insert(row).second;
            if (!validRows)
                break;
        }
        if (!validRows)
        {
            failArticulationRootBackend(s, rootCountForLog, "missing, duplicate, or out-of-range articulation view row");
            return false;
        }
    }

    std::vector<ovx_primpath_t> selectedHandles;
    const std::vector<ovx_primpath_t>* canonicalHandles = nullptr;
    if (cacheable)
    {
        if (!binding.usedCachedRows)
        {
            cache.rootRows = *rows;
            cache.rootGeneration = binding.generation;
            cache.rootRowsVersion = nextRowsVersion();
            cache.linkHandleGeneration = 0;
            cache.linkHandleOffsets.clear();
            cache.linkPathHandles.clear();
            cache.rootHandles.clear();
            omni::physics::ovstage::canonicalisePathHandles(
                source, cache.rootKeys.data(), cache.rootKeys.size(), cache.rootHandles, nullptr);
        }
        else if (cache.rootHandles.size() != cache.rootKeys.size())
        {
            cache.rootHandles.clear();
            omni::physics::ovstage::canonicalisePathHandles(
                source, cache.rootKeys.data(), cache.rootKeys.size(), cache.rootHandles, nullptr);
        }
        rows = &cache.rootRows;
        if (cache.rootHandles.size() == cache.rootKeys.size())
            canonicalHandles = &cache.rootHandles;
    }
    else
    {
        // ACTIVE membership is current-step state. Canonicalise its current keys once for all
        // attributes, but do not retain the selection.
        omni::physics::ovstage::canonicalisePathHandles(source, keys->data(), keys->size(), selectedHandles, nullptr);
        if (selectedHandles.size() == keys->size())
            canonicalHandles = &selectedHandles;
    }
    const PxU32 outputCount = static_cast<PxU32>(artis->size());
    omni::physx::tensors::GpuArticulationView* gpuView = binding.gpuAv;
    omni::physx::tensors::CpuArticulationView* cpuView = binding.cpuAv;
    omni::physx::tensors::BaseArticulationView* baseView =
        gpu ? static_cast<omni::physx::tensors::BaseArticulationView*>(gpuView) :
              static_cast<omni::physx::tensors::BaseArticulationView*>(cpuView);

    // Cohorts, built once and only when something asks for a per-cohort column. Membership is the interned
    // metatype pointer, which is already the identity isHomogeneous() compares. First appearance wins the
    // ordering, and `rows` is in database order, so cohort order is too (REQ-READ-INVDYN-001 AC-3).
    //
    // Derived per read and never cached, which satisfies REQ-READ-INVDYN-001 AC-9 with no invalidation of
    // its own: a structural change alters `rows` or the interned metatypes, and the next read partitions
    // from those.
    std::vector<ArticulationCohort> cohorts;
    const bool wantCohorts = std::any_of(requested.begin(), requested.end(),
                                         [](const RequestedArticulationColumn& r) { return r.row && r.row->perCohort; });
    if (wantCohorts)
    {
        for (PxU32 i = 0; i < outputCount; ++i)
        {
            const PxU32 viewRow = (*rows)[i];
            const omni::physx::tensors::ArticulationMetatype* const metatype = baseView->getMetatype(viewRow);
            std::vector<ArticulationCohort>::iterator found = cohorts.begin();
            for (; found != cohorts.end(); ++found)
                if (found->metatype == metatype)
                    break;
            if (found == cohorts.end())
            {
                cohorts.push_back(ArticulationCohort{});
                found = cohorts.end() - 1;
                found->metatype = metatype;
            }
            found->rows.push_back(viewRow);
            found->keys.push_back((*keys)[i]);
            if (canonicalHandles)
                found->handles.push_back((*canonicalHandles)[i]);
        }
    }

    // Every device column of one row set -- the scene partition, or one cohort -- is a span of a buffer the query
    // holds for that row set (ADR-0055), with the GPU index list and PhysX scratch it is read through: a held
    // query's next read with the same rows reuses it, uploads nothing and hands out the same pointers. The gathers
    // queue on the read's stream once every builder has planned.
    using ArtiReadColumn = omni::physx::tensors::GpuArticulationView::OvStageArtiReadColumn;
    struct DeviceRowSet
    {
        const PxU32* rows = nullptr;
        PxU32 count = 0;
        std::vector<ArtiReadColumn> planned; // kinds and widths, to plan with
        std::vector<ArtiReadColumn> columns; // the same with their destinations, in the order they are carved
        omni::physx::tensors::GpuArticulationView::OvStageArtiReadPlan plan;
        size_t totalFloats = 0;
        size_t cursor = 0;
        size_t held = SIZE_MAX;
        CUdeviceptr base = 0;
    };
    // [0] the scene partition, [1 + c] cohort c.
    std::vector<DeviceRowSet> rowSets;
    if (gpu)
    {
        rowSets.resize(1 + cohorts.size());
        rowSets[0].rows = rows->data();
        rowSets[0].count = outputCount;
        for (size_t c = 0; c < cohorts.size(); ++c)
        {
            rowSets[1 + c].rows = cohorts[c].rows.data();
            rowSets[1 + c].count = static_cast<PxU32>(cohorts[c].rows.size());
        }
        for (const RequestedArticulationColumn& req : requested)
        {
            const ArticulationRootAttributeRow* row = req.row;
            if (!row || row->hostOnly || row->gpuColumn == ArtiGpuColumn::eNone)
                continue;
            if (!row->perCohort)
            {
                rowSets[0].planned.push_back({ row->gpuColumn, nullptr, static_cast<PxU32>(row->components) });
                rowSets[0].totalFloats += alignColumnFloats(size_t(outputCount) * size_t(row->components));
                continue;
            }
            // A per-cohort column is one span per cohort, each at that cohort's own width. A cohort that cannot
            // serve the column is omitted in the emit pass; skipped here too, before a gather is planned for it.
            for (size_t c = 0; c < cohorts.size(); ++c)
            {
                const PxU32 cohortWidth =
                    baseView->inverseDynamicsColumnWidthForRow(cohorts[c].rows.front(), row->inverseDynamicsColumn);
                if (cohortWidth == 0)
                    continue;
                rowSets[1 + c].planned.push_back({ row->gpuColumn, nullptr, cohortWidth });
                rowSets[1 + c].totalFloats += alignColumnFloats(cohorts[c].rows.size() * size_t(cohortWidth));
            }
        }
        // The cached root rows' version names every row set derived from them; ACTIVE rows are versioned by
        // content.
        const uint64_t rowsToken = cacheable ? cache.rootRowsVersion : 0;
        for (size_t r = 0; r < rowSets.size(); ++r)
        {
            DeviceRowSet& set = rowSets[r];
            if (set.planned.empty())
                continue;
            std::shared_ptr<const std::vector<uint8_t>> head;
            size_t scratchBytes = 0;
            if (!gpuView->planOvStageRead(set.rows, set.count, rowsToken, r, set.planned.data(),
                                          static_cast<PxU32>(set.planned.size()), set.plan, head, scratchBytes))
            {
                failArticulationRootBackend(s, rootCountForLog, "device read could not be planned");
                return false;
            }
            const size_t columnBytes = set.totalFloats * sizeof(float);
            const uint64_t shape = columnBytes ^ (uint64_t(scratchBytes) << 32);
            const uint64_t version = rowsToken ? heldReadVersion(rowsToken, binding.generation, shape) :
                                                 heldReadVersion(*head, binding.generation, shape);
            const QueryDeviceBuffers::Key key{ scene, nullptr, QueryDeviceBuffers::kReadArticulationColumns | r };
            set.held = holdReadBuffer(s, ctxMgr, key, columnBytes, scratchBytes, head, version);
            if (set.held == SIZE_MAX)
            {
                if (!s.refused)
                    failArticulationRootBackend(s, rootCountForLog, "device read buffers unavailable");
                return false;
            }
            set.base = s.held[set.held].buffer.data;
        }
    }
    std::vector<PendingArticulationRootGroup> pending;
    pending.reserve(requested.size());
    int perShapeWidth = -1;

    // Where one group's values will go: the pending record and a destination tensor, allocated but
    // not yet filled. Separate from the read below because the root-state columns are allocated
    // several at a time and then filled by ONE call, so allocation cannot be welded to a
    // one-row-one-call dispatch.
    const auto beginGroup = [&](const ArticulationRootAttributeRow* row, PxU32 groupCount, int width,
                                int cohortIndex, size_t requestIndex, PendingArticulationRootGroup& item,
                                omni::physics::tensors::TensorDesc& tensor) -> bool
    {
        item.token = row->token;
        item.width = width;
        item.cohortIndex = cohortIndex;
        item.requestIndex = requestIndex;
        item.group.dtype = dlTypeOf(row->dtype);
        // An inverse dynamics column publishes its cohort's dimensions as tensor axes (ADR-0060); `width` is
        // their product, which sizes the column.
        if (row->perCohort && cohortIndex >= 0)
            item.group.elementShape = baseView->inverseDynamicsColumnShapeForRow(
                cohorts[size_t(cohortIndex)].rows.front(), row->inverseDynamicsColumn);
        tensor.dtype = row->dtype;
        tensor.numDims = 2;
        tensor.dims[0] = groupCount;
        tensor.dims[1] = width;

        // A host-only column and a CPU-backend column allocate the same way and differ only in which
        // view reads them; only a device-backed column carves out of the shared device buffer.
        if (row->hostOnly || !gpu)
        {
            tensor.device = -1;
            tensor.data = allocHostColumn(item.group, row->dtype, size_t(groupCount) * size_t(width));
            return tensor.data != nullptr;
        }
        DeviceRowSet& set = rowSets[cohortIndex < 0 ? 0 : 1 + size_t(cohortIndex)];
        if (set.held == SIZE_MAX)
            return false;
        const CUdeviceptr column = set.base + set.cursor * sizeof(float);
        set.cursor += alignColumnFloats(size_t(groupCount) * size_t(width));
        set.columns.push_back({ row->gpuColumn, reinterpret_cast<float*>(column), static_cast<PxU32>(width) });
        tensor.device = binding.devOrd;
        tensor.data = reinterpret_cast<void*>(column);
        item.group.deviceData = reinterpret_cast<void*>(column);
        item.group.deviceOrdinal = binding.devOrd;
        item.group.ctxMgr = ctxMgr;
        item.group.held = set.held;
        return true;
    };

    // One group: `groupRows`/`groupKeys` are the whole scene partition for an ordinary column, or one
    // cohort's subset for a per-cohort one. Everything below is identical either way, which is why it
    // is written once.
    const auto emitGroup = [&](const ArticulationRootAttributeRow* row, const PxU32* groupRows, PxU32 groupCount,
                               int width, int cohortIndex, size_t requestIndex) -> bool
    {
        PendingArticulationRootGroup item;
        omni::physics::tensors::TensorDesc tensor;
        if (!beginGroup(row, groupCount, width, cohortIndex, requestIndex, item, tensor))
        {
            failArticulationRootBackend(s, rootCountForLog, "column allocation failed");
            return false;
        }

        // A device column is gathered once every builder has planned (ADR-0055).
        const bool got = row->hostOnly ? (baseView->*row->hostRead)(&tensor, groupRows, groupCount) :
                         gpu           ? true :
                                         (cpuView->*row->cpuRead)(&tensor, groupRows, groupCount, 0);
        if (!got)
        {
            failArticulationRootBackend(s, rootCountForLog, gpu ? "device read failed" : "host read failed");
            return false;
        }
        pending.push_back(std::move(item));
        return true;
    };

    // Unserved by the backend this read is taking is "not applicable", not a failure -- the same rule the
    // joint and rigid paths apply. Kept apart from `got` so a null slot and a genuinely failed read cannot
    // report as the same thing. On the device side a non-f32 row is unserved for the same reason: there is
    // no device gather for it, not a broken one.
    const auto served = [&](const ArticulationRootAttributeRow* row) -> bool
    {
        return row->hostOnly ? row->hostRead != kArtiRootNotOnHost :
               gpu           ? row->gpuColumn != ArtiGpuColumn::eNone :
                               row->cpuRead != kArtiRootNotOnCpu;
    };

    for (const RequestedArticulationColumn& req : requested)
        if (req.row && !served(req.row))
            s.omit(req.row->token, kOvxReadOmissionUnsupportedConfiguration);

    // The ROOT-STATE columns, taken as a SET before the per-column loop below: two host fetches serve all
    // four (eROOT_TRANSFORM fills both pose columns, eROOT_VELOCITIES both velocity ones), and on the device
    // three do, since only the pose pair shares a read type. Only worth diverting above one column, since a
    // single-column read is already one fetch either way.

    // Rows, not their tokens: std::find over `const char*` is POINTER equality, which works only because both
    // sides come out of kArticulationRootAttributes, and would stop de-duplicating in silence the day a token
    // arrives from elsewhere.
    std::vector<const ArticulationRootAttributeRow*> rootStateServed;
    {
        std::vector<const ArticulationRootAttributeRow*> rootStateRows;
        std::vector<size_t> rootStateRequestIndex; // parallel to rootStateRows: each row's slot in `requested`
        for (size_t reqIndex = 0; reqIndex < requested.size(); ++reqIndex)
        {
            const ArticulationRootAttributeRow* row = requested[reqIndex].row;
            // The rows the reader hands to ONE gather instead of calling per column. Every other row has
            // rootState == eNone and keeps the one-row-one-call path.
            if (!row || row->perCohort || !served(row) || row->rootState == RSQ::eNone)
                continue;
            rootStateRows.push_back(row);
            rootStateRequestIndex.push_back(reqIndex);
        }

        if (rootStateRows.size() > 1)
        {
            const size_t numRootState = rootStateRows.size();
            std::vector<PendingArticulationRootGroup> items(numRootState);
            std::vector<omni::physics::tensors::TensorDesc> descs(numRootState);
            std::vector<omni::physx::tensors::BaseArticulationView::RootStateColumn> columns(numRootState);
            bool allocated = true;
            for (size_t i = 0; i < numRootState && allocated; ++i)
            {
                // Never perShape or perCohort, so the width is the row's own lane count.
                allocated = beginGroup(rootStateRows[i], outputCount, rootStateRows[i]->components, -1,
                                       rootStateRequestIndex[i], items[i], descs[i]);
                columns[i].quantity = rootStateRows[i]->rootState;
                columns[i].dst = &descs[i];
            }
            if (!allocated)
            {
                failArticulationRootBackend(s, rootCountForLog, "column allocation failed");
                return false;
            }

            // On the device, the scene partition's gather reads them once every builder has planned.
            const bool got =
                gpu || cpuView->getRootStateColumnsOvStage(columns.data(), static_cast<PxU32>(numRootState),
                                                           rows->data(), outputCount);
            if (!got)
            {
                failArticulationRootBackend(s, rootCountForLog, gpu ? "device read failed" : "host read failed");
                return false;
            }
            for (size_t i = 0; i < numRootState; ++i)
            {
                rootStateServed.push_back(rootStateRows[i]);
                pending.push_back(std::move(items[i]));
            }
        }
    }

    // GATHERED by row set -- every scene-wide column, then one block per cohort -- because the device
    // selection cache holds exactly one uploaded row list, so each switch between row sets costs an upload.
    // This is the gather order only; each group records its request index and PUBLICATION is re-sorted to
    // caller order below (REQ-READ-ATTRS-001 AC-19), so a scene-wide column requested after a cohort one is
    // published after it, and one attribute's cohorts stay together (cohort order per REQ-READ-INVDYN-001
    // AC-3). The two decisions -- what to gather, in what order to publish -- are deliberately separate.
    for (size_t reqIndex = 0; reqIndex < requested.size(); ++reqIndex)
    {
        const ArticulationRootAttributeRow* row = requested[reqIndex].row;
        if (!row || row->perCohort || !served(row))
            continue;
        if (std::find(rootStateServed.begin(), rootStateServed.end(), row) != rootStateServed.end())
            continue; // already filled, as part of the set above

        if (row->perShape && perShapeWidth < 0)
            perShapeWidth = static_cast<int>(baseView->maxShapesForRows(rows->data(), outputCount));
        const int width = row->perShape ? perShapeWidth : row->components;
        if (width == 0)
        {
            CARB_LOG_WARN_ONCE(
                "ovxReadAttributes: '%s' skipped -- no articulation in the read has a "
                "collision shape.",
                row->token);
            continue;
        }
        if (!emitGroup(row, rows->data(), outputCount, width, -1, reqIndex))
            return false;
    }

    // Only the five COMPUTE columns share the gather; eNone is not an inverse dynamics column and stays on the
    // per-column path. row->inverseDynamicsColumn names the specific column (coriolis and gravity distinct), so
    // the request carries it directly.
    using InvDynReq = omni::physx::tensors::BaseArticulationView::InverseDynamicsColumnRequest;
    const auto isInverseDynamicsCompute = [](const ArticulationRootAttributeRow* row) -> bool
    {
        switch (row->inverseDynamicsColumn)
        {
        case InvDynCol::eJacobian:
        case InvDynCol::eMassMatrix:
        case InvDynCol::eCoriolisForce:
        case InvDynCol::eGravityForce:
        case InvDynCol::eCentroidalMomentum:
            return true;
        default:
            return false; // eNone
        }
    };

    for (size_t cohortIndex = 0; cohortIndex < cohorts.size(); ++cohortIndex)
    {
        const ArticulationCohort& cohort = cohorts[cohortIndex];

        // Share the inverse dynamics COMPUTES across this cohort's columns on the CPU path: each column would
        // otherwise re-run commonInit (and the mass matrix / Coriolis term the centroidal column is
        // defined against) per column. One combined gather runs them once. The GPU path keeps one gather
        // per column -- its inverse dynamics come off the batched DirectGPU API, not the host commonInit this
        // shares -- so `shared` stays empty there and every row falls through to the per-column loop.
        // The combined gather's results are held here keyed by their position in `requested`, and
        // appended to `pending` from the requested loop below rather than here, so each column buffer is
        // moved exactly once and keeps its request index for the publication sort.
        std::unordered_map<size_t, PendingArticulationRootGroup> sharedByRequestIndex;
        if (!gpu)
        {
            std::vector<const ArticulationRootAttributeRow*> dynRows;
            std::vector<PxU32> dynWidths;
            std::vector<InvDynReq> reqs;
            std::vector<size_t> dynRequestIndex; // parallel to dynRows: each column's slot in `requested`
            for (size_t reqIndex = 0; reqIndex < requested.size(); ++reqIndex)
            {
                const ArticulationRootAttributeRow* row = requested[reqIndex].row;
                if (!row || !row->perCohort || !served(row) || !isInverseDynamicsCompute(row))
                    continue;
                // Do not gather a column this cohort cannot publish. The emit pass records
                // the unsupported-configuration reason for a zero width.
                const PxU32 cohortWidth =
                    baseView->inverseDynamicsColumnWidthForRow(cohort.rows.front(), row->inverseDynamicsColumn);
                if (cohortWidth == 0)
                    continue;
                dynRows.push_back(row);
                dynWidths.push_back(cohortWidth);
                reqs.push_back({ row->inverseDynamicsColumn, nullptr });
                dynRequestIndex.push_back(reqIndex);
            }
            // Only worth diverting above one column, since one column is one commonInit either way.
            if (dynRows.size() > 1)
            {
                std::vector<PendingArticulationRootGroup> items(dynRows.size());
                std::vector<omni::physics::tensors::TensorDesc> descs(dynRows.size());
                bool allocated = true;
                for (size_t i = 0; i < dynRows.size() && allocated; ++i)
                {
                    allocated = beginGroup(dynRows[i], static_cast<PxU32>(cohort.rows.size()),
                                           static_cast<int>(dynWidths[i]), static_cast<int>(cohortIndex),
                                           dynRequestIndex[i], items[i], descs[i]);
                    reqs[i].dst = &descs[i];
                }
                if (!allocated)
                {
                    failArticulationRootBackend(s, rootCountForLog, "column allocation failed");
                    return false;
                }
                if (!cpuView->getInverseDynamicsColumnsOvStage(reqs.data(), static_cast<PxU32>(reqs.size()),
                                                        cohort.rows.data(), static_cast<PxU32>(cohort.rows.size()), 0))
                {
                    failArticulationRootBackend(s, rootCountForLog, "host read failed");
                    return false;
                }
                for (size_t i = 0; i < dynRows.size(); ++i)
                    sharedByRequestIndex.emplace(dynRequestIndex[i], std::move(items[i]));
            }
        }

        for (size_t reqIndex = 0; reqIndex < requested.size(); ++reqIndex)
        {
            const ArticulationRootAttributeRow* row = requested[reqIndex].row;
            if (!row || !row->perCohort || !served(row))
                continue;
            // Append the combined gather's group at its requested position.
            const auto sharedAt = sharedByRequestIndex.find(reqIndex);
            if (sharedAt != sharedByRequestIndex.end())
            {
                pending.push_back(std::move(sharedAt->second));
                continue;
            }

            // A zero width -- a fixed-base cohort's centroidal momentum -- is a column this topology does not
            // have, not a failed gather. Other columns and cohorts remain usable.
            const PxU32 cohortWidth =
                baseView->inverseDynamicsColumnWidthForRow(cohort.rows.front(), row->inverseDynamicsColumn);
            if (cohortWidth == 0)
            {
                s.omit(row->token, kOvxReadOmissionUnsupportedConfiguration);
                continue;
            }
            if (!emitGroup(row, cohort.rows.data(), static_cast<PxU32>(cohort.rows.size()),
                           static_cast<int>(cohortWidth), static_cast<int>(cohortIndex), reqIndex))
                return false;
        }
    }
    // The sizing pass and the emit pass compute the same widths by the same rules, separately, over a device
    // buffer per row set. A rule that disagreed between the two would overrun the buffer and corrupt a later
    // column instead of failing.
    for (DeviceRowSet& set : rowSets)
    {
        CARB_ASSERT(set.cursor <= set.totalFloats);
        if (set.held == SIZE_MAX || set.columns.empty())
            continue;
        omni::physx::tensors::GpuArticulationView* const view = gpuView;
        s.held[set.held].gathers.push_back(
            [view, plan = set.plan, columns = set.columns](const omni::physx::tensors::OvStageDeviceReadArgs& args)
            { return view->readOvStageColumns(args, plan, columns.data(), static_cast<PxU32>(columns.size())); });
    }

    auto wantsDescriptor = [&](DescriptorColumn kind)
    {
        return std::any_of(requested.begin(), requested.end(),
                           [kind](const RequestedArticulationColumn& r) { return r.descriptor == kind; });
    };
    // Appends the pending group for descriptor `kind` at its requested slot; the caller fills the payload.
    auto pushDescriptor = [&](DescriptorColumn kind, int width, DLDataType dtype) -> PendingArticulationRootGroup*
    {
        for (size_t reqIndex = 0; reqIndex < requested.size(); ++reqIndex)
        {
            if (requested[reqIndex].descriptor != kind)
                continue;
            PendingArticulationRootGroup item;
            item.token = descriptorToken(kind);
            item.width = width;
            item.cohortIndex = -1;
            item.requestIndex = reqIndex;
            item.group.dtype = dtype;
            pending.push_back(std::move(item));
            return &pending.back();
        }
        return nullptr;
    };
    auto pushU64Descriptor = [&](DescriptorColumn kind, int width, std::vector<uint64_t>&& values)
    {
        if (PendingArticulationRootGroup* item = pushDescriptor(kind, width, DLDataType{ kDLUInt, 64, 1 }))
            item->group.u64s = std::move(values);
    };
    auto pushI32Descriptor = [&](DescriptorColumn kind, int width, std::vector<int32_t>&& values)
    {
        if (PendingArticulationRootGroup* item = pushDescriptor(kind, width, DLDataType{ kDLInt, 32, 1 }))
            item->group.ints = std::move(values);
    };

    // DOF-column descriptor (dofJointPath / dofAxisIndex / dofAxisKind): host-resident columns sourced
    // from the shared joint records rather than the attribute table, so they cannot ride the table emit
    // above. Pushed into `pending` here, they share this read's scope selection, duplicate guard, scene
    // prim list and requestIndex ordering (AC-19) with the table columns. One row per SELECTED root
    // (`*artis`), each a per-DOF array padded to the widest selected articulation's dofCount, in PhysX
    // flattened cache-DOF order, so jacobian / massMatrix column (fixed ? 0 : 6) + k maps to DOF k here.
    // wantDofDescriptor and the joint-articulation insertion gate were resolved above.
    if (wantDofDescriptor && !cache.joints.empty())
    {
        // Per-selected-root dofCount from the root binding's superset entries; row r is (*artis)[r].
        uint32_t widest = 0;
        std::vector<uint32_t> rootDof(outputCount, 0);
        for (PxU32 r = 0; r < outputCount; ++r)
        {
            rootDof[r] = static_cast<uint32_t>((*binding.entries)[(*rows)[r]].numDofs);
            widest = std::max(widest, rootDof[r]);
        }
        // widest == 0 -> every selected articulation is DOF-less; omit the group as AC-5 omits a zero-width
        // per-shape group (a 0-lane group is not expressible), while dofCount still carries their rows.
        if (widest > 0)
        {
            // Records map to their owning root through the JOINT-path binding's entries, whose row order
            // differs from the root binding's -- so acquire it (the cached superset view is the same; only
            // the row resolution differs) and derive the shared records once.
            ArticulationViewBinding jointBinding;
            if (!acquireArticulationBinding(backend, scene, gpu, cache.artis, jointBinding, nullptr, 0, false,
                                            cache.generation, s.caller.capturing))
            {
                failArticulationRootBackend(s, rootCountForLog, "superset articulation view unavailable");
                return false;
            }
            const std::vector<uint32_t>* const jLocalToRow = jointBinding.resolvedLocalToRow;
            const std::vector<omni::physx::tensors::ArticulationEntry>& jEntries = *jointBinding.entries;
            // A null row map is the warm-cache fast path: the records are already current for this
            // generation, so rebuild only when the map was resolved (forming *null would be undefined).
            if (jLocalToRow)
                ensureJointRecords(cache, source, cache.joints, jEntries, *jLocalToRow, jointBinding.generation,
                                   /*enumCached=*/true);
            const std::vector<omni::physx::tensors::ArticulationDofOvStageRecord>& recs = cache.recs;
            const std::vector<JointSlice>& slices = cache.slices;
            const bool haveHandles = cache.sliceHandles.size() == slices.size();

            const bool wantPath = wantsDescriptor(DescriptorColumn::eDofJointPath);
            const bool wantAxis = wantsDescriptor(DescriptorColumn::eDofAxisIndex);
            const bool wantKind = wantsDescriptor(DescriptorColumn::eDofAxisKind);
            const bool wantType = wantsDescriptor(DescriptorColumn::eDofJointType);
            // dofJointPath must carry a real joint handle for every DOF; a missing intern would publish an
            // all-null column under a valid name, so fail closed.
            if (wantPath && !haveHandles)
            {
                failArticulationRootBackend(s, rootCountForLog, "joint prim handles unavailable");
                return false;
            }

            std::unordered_map<const PxArticulationReducedCoordinate*, PxU32> rootRowOf;
            rootRowOf.reserve(outputCount);
            for (PxU32 r = 0; r < outputCount; ++r)
                rootRowOf.emplace((*artis)[r], r);

            // Allocate and fill only the requested column(s): a one-column read must not pay for the other's
            // O(rows * widest) buffer.
            const size_t stride = widest;
            std::vector<uint64_t> pathScratch;
            std::vector<int32_t> axisScratch;
            std::vector<int32_t> kindScratch;
            std::vector<int32_t> typeScratch;
            if (wantPath)
                pathScratch.assign(size_t(outputCount) * stride, 0); // 0 == OVX_INVALID_PRIMPATH pad
            if (wantAxis)
                axisScratch.assign(size_t(outputCount) * stride, 0);
            if (wantKind)
                kindScratch.assign(size_t(outputCount) * stride, 0);
            if (wantType)
                typeScratch.assign(size_t(outputCount) * stride, 0);
            for (size_t si = 0; si < slices.size(); ++si)
            {
                const JointSlice& sl = slices[si];
                const uint64_t jointHandle = haveHandles ? cache.sliceHandles[si].raw_id : 0;
                for (uint32_t a = 0; a < sl.count; ++a)
                {
                    const omni::physx::tensors::ArticulationDofOvStageRecord& rec = recs[sl.offset + a];
                    const std::unordered_map<const PxArticulationReducedCoordinate*, PxU32>::const_iterator it =
                        rootRowOf.find(jEntries[rec.viewArtiIdx].arti);
                    if (it == rootRowOf.end())
                        continue; // an inactive / unselected articulation's DOF
                    const uint32_t row = it->second;
                    const uint32_t d = rec.physxDofIdx; // per-articulation cache DOF index == column index
                    // Bound each write to THIS row's dofCount, not the group's widest -- so a real handle can
                    // never land in a trailing pad slot (breaking the pad == OVX_INVALID_PRIMPATH contract)
                    // even if physxDofIdx ever skewed against the entry's numDofs across a cache-generation
                    // change. Today physxDofIdx < dofCount <= widest, so this only hardens.
                    if (d >= rootDof[row])
                        continue;
                    const size_t idx = size_t(row) * stride + d;
                    if (wantPath)
                        pathScratch[idx] = jointHandle;
                    if (wantAxis)
                        axisScratch[idx] = static_cast<int32_t>(a); // slice position == axis ordinal within the joint
                    if (wantKind || wantType)
                    {
                        const std::vector<omni::physx::tensors::DofImpl>& impls = jEntries[rec.viewArtiIdx].dofImpls;
                        // A real DOF with no axis would publish 0, which is also twist. Fail closed.
                        if (d >= impls.size())
                        {
                            failArticulationRootBackend(s, rootCountForLog, "DOF axis kind unavailable");
                            return false;
                        }
                        if (wantKind)
                            kindScratch[idx] = static_cast<int32_t>(impls[d].axis);
                        if (wantType)
                        {
                            // eFIX is 0, the same value as padding past dofCount. A DOF row is never a
                            // fixed joint, so a 0 here would be published as a real type.
                            ::physx::PxArticulationJointReducedCoordinate* joint = impls[d].joint;
                            const ::physx::PxArticulationJointType::Enum jointType =
                                joint ? joint->getJointType() : ::physx::PxArticulationJointType::eUNDEFINED;
                            if (!joint || jointType == ::physx::PxArticulationJointType::eFIX ||
                                jointType == ::physx::PxArticulationJointType::eUNDEFINED)
                            {
                                failArticulationRootBackend(s, rootCountForLog, "DOF joint type unavailable");
                                return false;
                            }
                            typeScratch[idx] = static_cast<int32_t>(jointType);
                        }
                    }
                }
            }

            // Each canonical descriptor appears once. Move its scratch into the requested slot.
            if (wantPath)
                pushU64Descriptor(DescriptorColumn::eDofJointPath, static_cast<int>(widest), std::move(pathScratch));
            if (wantAxis)
                pushI32Descriptor(DescriptorColumn::eDofAxisIndex, static_cast<int>(widest), std::move(axisScratch));
            if (wantKind)
                pushI32Descriptor(DescriptorColumn::eDofAxisKind, static_cast<int>(widest), std::move(kindScratch));
            if (wantType)
                pushI32Descriptor(DescriptorColumn::eDofJointType, static_cast<int>(widest), std::move(typeScratch));
        }
    }

    const bool wantLinkPath = wantsDescriptor(DescriptorColumn::eLinkPath);
    const bool wantLinkInboundJoint = wantsDescriptor(DescriptorColumn::eLinkInboundJoint);
    uint32_t widestLinkCount = 0;
    std::vector<uint32_t> rootLinks;
    if (wantLinkPath || wantLinkInboundJoint)
    {
        rootLinks.resize(outputCount);
        for (PxU32 r = 0; r < outputCount; ++r)
        {
            rootLinks[r] = (*binding.entries)[(*rows)[r]].numLinks;
            widestLinkCount = std::max(widestLinkCount, rootLinks[r]);
        }
    }

    // linkPath: one interned link prim per getLinkIndex() slot. The articulation row owns the column.
    // Slot 0 is the root link, which may differ from the row prim. A jointless articulation still has links,
    // so this does not ride the DOF block above.
    if (wantLinkPath)
    {
        const uint32_t widest = widestLinkCount;
        if (widest > 0)
        {
            const bool populationCached = cache.linkHandleGeneration == cache.rootGeneration &&
                                          cache.rootGeneration != 0 &&
                                          cache.linkHandleOffsets.size() == cache.rootArtis.size() + 1;
            bool useCache = populationCached;
            // A selected read must not rebuild the full-population cache from its subset.
            if (!useCache && cacheable && rows->size() == cache.rootArtis.size() &&
                cacheFullPopulationLinkHandles(cache, source, scene, *binding.entries, *rows))
                useCache = true;
            if (!useCache && cacheable)
            {
                failArticulationRootBackend(s, rootCountForLog, "link prim handles unavailable");
                return false;
            }

            std::vector<uint64_t> pathScratch(size_t(outputCount) * widest, 0);
            bool linksOk = true;
            if (useCache)
            {
                std::unordered_map<const ::physx::PxArticulationReducedCoordinate*, uint32_t> rootIndexOf;
                if (!cacheable)
                {
                    rootIndexOf.reserve(cache.rootArtis.size());
                    for (uint32_t root = 0; root < cache.rootArtis.size(); ++root)
                        rootIndexOf.emplace(cache.rootArtis[root], root);
                }
                for (PxU32 r = 0; linksOk && r < outputCount; ++r)
                {
                    uint32_t rootIndex = r;
                    if (!cacheable)
                    {
                        const std::unordered_map<const ::physx::PxArticulationReducedCoordinate*, uint32_t>::const_iterator
                            found = rootIndexOf.find((*artis)[r]);
                        if (found == rootIndexOf.end())
                        {
                            linksOk = false;
                            break;
                        }
                        rootIndex = found->second;
                    }
                    const size_t begin = cache.linkHandleOffsets[rootIndex];
                    const size_t end = cache.linkHandleOffsets[rootIndex + 1];
                    if (end < begin || end > cache.linkPathHandles.size() || end - begin != rootLinks[r])
                    {
                        linksOk = false;
                        break;
                    }
                    for (uint32_t linkIndex = 0; linkIndex < rootLinks[r]; ++linkIndex)
                    {
                        const ovx_primpath_t handle = cache.linkPathHandles[begin + linkIndex];
                        if (handle == OVX_INVALID_PRIMPATH)
                        {
                            linksOk = false;
                            break;
                        }
                        pathScratch[size_t(r) * widest + linkIndex] = handle.raw_id;
                    }
                }
            }
            else
            {
                InternalScene* owner = internalSceneOf(scene);
                const std::vector<InternalDatabase::Record>* records =
                    owner ? &owner->getAttachedStage().getInternalPhysXDatabase().getRecords() : nullptr;
                std::vector<ObjectKey> linkKeys;
                std::vector<size_t> linkSlots;
                linksOk = records != nullptr;
                for (PxU32 r = 0; linksOk && r < outputCount; ++r)
                {
                    const omni::physx::tensors::ArticulationEntry& entry = (*binding.entries)[(*rows)[r]];
                    if (!appendLinkKeys(entry, rootLinks[r], *records, linkKeys))
                    {
                        linksOk = false;
                        break;
                    }
                    for (uint32_t linkIndex = 0; linkIndex < rootLinks[r]; ++linkIndex)
                        linkSlots.push_back(size_t(r) * widest + linkIndex);
                }
                std::vector<ovx_primpath_t> linkHandles;
                if (!linksOk ||
                    !omni::physics::ovstage::canonicalisePathHandles(
                        source, linkKeys.data(), linkKeys.size(), linkHandles, nullptr) ||
                    linkHandles.size() != linkKeys.size())
                {
                    failArticulationRootBackend(s, rootCountForLog, "link prim handles unavailable");
                    return false;
                }
                for (size_t i = 0; i < linkHandles.size(); ++i)
                {
                    if (linkHandles[i] == OVX_INVALID_PRIMPATH)
                    {
                        linksOk = false;
                        break;
                    }
                    pathScratch[linkSlots[i]] = linkHandles[i].raw_id;
                }
            }
            if (!linksOk)
            {
                failArticulationRootBackend(s, rootCountForLog, "link prim handles unavailable");
                return false;
            }
            pushU64Descriptor(DescriptorColumn::eLinkPath, static_cast<int>(widest), std::move(pathScratch));
        }
    }

    // linkInboundJoint: slot L is the prim of link L's inbound joint. Slot 0 is 0 because the root
    // link has none. A fixed joint between two links is present; dofJointPath skips it. A 0 inside
    // linkCount means that link has no inbound joint. A 0 past linkCount is padding.
    if (wantLinkInboundJoint)
    {
        const uint32_t widest = widestLinkCount;
        if (widest > 0)
        {
            InternalScene* owner = internalSceneOf(scene);
            const std::vector<InternalDatabase::Record>* records =
                owner ? &owner->getAttachedStage().getInternalPhysXDatabase().getRecords() : nullptr;
            std::vector<ObjectKey> jointKeys;
            std::vector<size_t> jointSlots;
            bool jointsOk = records != nullptr;
            for (PxU32 r = 0; jointsOk && r < outputCount; ++r)
            {
                const omni::physx::tensors::ArticulationEntry& entry = (*binding.entries)[(*rows)[r]];
                if (entry.links.size() < rootLinks[r])
                {
                    jointsOk = false;
                    break;
                }
                for (uint32_t linkIndex = 0; linkIndex < rootLinks[r]; ++linkIndex)
                {
                    ::physx::PxArticulationLink* link = entry.links[linkIndex];
                    if (!link || link->getLinkIndex() != linkIndex)
                    {
                        jointsOk = false;
                        break;
                    }
                    ::physx::PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
                    if (!joint)
                        continue;
                    const size_t recordIndex = reinterpret_cast<size_t>(joint->userData);
                    if (recordIndex >= records->size() || (*records)[recordIndex].mType != omni::physx::ePTLinkJoint)
                    {
                        jointsOk = false;
                        break;
                    }
                    jointKeys.push_back((*records)[recordIndex].mKey);
                    jointSlots.push_back(size_t(r) * widest + linkIndex);
                }
            }
            std::vector<ovx_primpath_t> jointHandles;
            if (!jointsOk ||
                !omni::physics::ovstage::canonicalisePathHandles(
                    source, jointKeys.data(), jointKeys.size(), jointHandles, nullptr) ||
                jointHandles.size() != jointKeys.size())
            {
                failArticulationRootBackend(s, rootCountForLog, "inbound joint handles unavailable");
                return false;
            }
            std::vector<uint64_t> pathScratch(size_t(outputCount) * widest, 0);
            for (size_t i = 0; i < jointHandles.size(); ++i)
            {
                if (jointHandles[i] == OVX_INVALID_PRIMPATH)
                {
                    jointsOk = false;
                    break;
                }
                pathScratch[jointSlots[i]] = jointHandles[i].raw_id;
            }
            if (!jointsOk)
            {
                failArticulationRootBackend(s, rootCountForLog, "inbound joint handles unavailable");
                return false;
            }
            pushU64Descriptor(DescriptorColumn::eLinkInboundJoint, static_cast<int>(widest), std::move(pathScratch));
        }
    }

    // Tendon identity: slot T is getFixedTendons / getSpatialTendons order. The root prim and the
    // multi-apply instance name are separate columns because one prim can carry several tendons.
    // Database order is not this index.
    const bool wantFixedRoot = wantsDescriptor(DescriptorColumn::eFixedTendonRoot);
    const bool wantFixedInstance = wantsDescriptor(DescriptorColumn::eFixedTendonInstance);
    const bool wantSpatialRoot = wantsDescriptor(DescriptorColumn::eSpatialTendonRoot);
    const bool wantSpatialInstance = wantsDescriptor(DescriptorColumn::eSpatialTendonInstance);
    if (wantFixedRoot || wantFixedInstance || wantSpatialRoot || wantSpatialInstance)
    {
        auto emitTendonIdentity = [&](bool fixed, bool wantRoot, bool wantInstance) -> bool
        {
            if (!wantRoot && !wantInstance)
                return true;
            uint32_t widest = 0;
            for (PxU32 r = 0; r < outputCount; ++r)
            {
                const omni::physx::tensors::ArticulationEntry& entry = (*binding.entries)[(*rows)[r]];
                widest = std::max(widest, fixed ? entry.numFixedTendons : entry.numSpatialTendons);
            }
            if (widest == 0)
                return true;
            // The tendon property read already walks these roots into tendonCacheEntry. Identity
            // reads that cache. A second full-database walk here was the cost on every identity read.
            const ovx::TendonReadCacheEntry& tc = ovx::tendonCacheEntry(scene, fixed);
            struct SlotKey
            {
                const ::physx::PxArticulationReducedCoordinate* arti = nullptr;
                uint32_t index = 0;
                bool operator==(const SlotKey& other) const { return arti == other.arti && index == other.index; }
            };
            struct SlotHash
            {
                size_t operator()(const SlotKey& key) const
                {
                    const size_t artiHash = std::hash<uintptr_t>{}(reinterpret_cast<uintptr_t>(key.arti));
                    return artiHash ^ (std::hash<uint32_t>{}(key.index) << 1);
                }
            };
            std::unordered_map<SlotKey, const TendonRec*, SlotHash> bySlot;
            bySlot.reserve(tc.tendons.size());
            for (const TendonRec& rec : tc.tendons)
            {
                if (rec.viewArtiIdx >= tc.artis.size())
                {
                    failArticulationRootBackend(s, rootCountForLog, "tendon root identity unavailable");
                    return false;
                }
                // Two roots for one PhysX slot. enumerateTendons keeps both so the property read
                // is unchanged; identity fails closed, as the old walk did.
                if (!bySlot.emplace(SlotKey{ tc.artis[rec.viewArtiIdx], rec.tendonIdx }, &rec).second)
                {
                    failArticulationRootBackend(s, rootCountForLog, "tendon root identity unavailable");
                    return false;
                }
            }
            ovx_path_dictionary_t* dict = wantInstance ? sourceDictionary(source) : nullptr;
            if (wantInstance && !dict)
            {
                failArticulationRootBackend(s, rootCountForLog, "tendon instance tokens unavailable");
                return false;
            }
            const size_t stride = widest;
            std::vector<ObjectKey> rootKeys;
            std::vector<std::string> instances;
            std::vector<size_t> slots;
            for (PxU32 r = 0; r < outputCount; ++r)
            {
                const omni::physx::tensors::ArticulationEntry& entry = (*binding.entries)[(*rows)[r]];
                const uint32_t count = fixed ? entry.numFixedTendons : entry.numSpatialTendons;
                for (uint32_t tendonIndex = 0; tendonIndex < count; ++tendonIndex)
                {
                    const void* tendon = nullptr;
                    if (fixed)
                        tendon = tendonIndex < entry.fixedTendons.size() ? entry.fixedTendons[tendonIndex] : nullptr;
                    else
                        tendon = tendonIndex < entry.spatialTendons.size() ? entry.spatialTendons[tendonIndex] : nullptr;
                    const std::unordered_map<SlotKey, const TendonRec*, SlotHash>::const_iterator found =
                        tendon ? bySlot.find(SlotKey{ (*artis)[r], tendonIndex }) : bySlot.end();
                    if (!tendon || found == bySlot.end() || found->second->instance.empty())
                    {
                        failArticulationRootBackend(s, rootCountForLog, "tendon root identity unavailable");
                        return false;
                    }
                    rootKeys.push_back(found->second->key);
                    instances.push_back(found->second->instance);
                    slots.push_back(size_t(r) * stride + tendonIndex);
                }
            }
            std::vector<ovx_primpath_t> rootHandles;
            if (wantRoot &&
                (!omni::physics::ovstage::canonicalisePathHandles(
                     source, rootKeys.data(), rootKeys.size(), rootHandles, nullptr) ||
                 rootHandles.size() != rootKeys.size()))
            {
                failArticulationRootBackend(s, rootCountForLog, "tendon root handles unavailable");
                return false;
            }
            std::vector<uint64_t> rootScratch;
            std::vector<uint64_t> instanceScratch;
            if (wantRoot)
                rootScratch.assign(size_t(outputCount) * stride, 0);
            if (wantInstance)
                instanceScratch.assign(size_t(outputCount) * stride, 0);
            for (size_t i = 0; i < slots.size(); ++i)
            {
                if (wantRoot)
                {
                    if (rootHandles[i] == OVX_INVALID_PRIMPATH)
                    {
                        failArticulationRootBackend(s, rootCountForLog, "tendon root handles unavailable");
                        return false;
                    }
                    rootScratch[slots[i]] = rootHandles[i].raw_id;
                }
                if (wantInstance)
                {
                    const ovx_token_t token = internToken(dict, instances[i]);
                    if (token == OVX_INVALID_TOKEN)
                    {
                        failArticulationRootBackend(s, rootCountForLog, "tendon instance tokens unavailable");
                        return false;
                    }
                    instanceScratch[slots[i]] = token.raw_id;
                }
            }
            if (wantRoot)
                pushU64Descriptor(fixed ? DescriptorColumn::eFixedTendonRoot : DescriptorColumn::eSpatialTendonRoot,
                                  static_cast<int>(widest), std::move(rootScratch));
            if (wantInstance)
                pushU64Descriptor(fixed ? DescriptorColumn::eFixedTendonInstance :
                                          DescriptorColumn::eSpatialTendonInstance,
                                  static_cast<int>(widest), std::move(instanceScratch));
            return true;
        };
        if (!emitTendonIdentity(true, wantFixedRoot, wantFixedInstance) ||
            !emitTendonIdentity(false, wantSpatialRoot, wantSpatialInstance))
            return false;
    }

    // Publish in CALLER order (REQ-READ-ATTRS-001 AC-19): groups were gathered by row set for device-cache
    // efficiency, so sort them back to the request before finalizing -- primary key the request index, so a
    // scene-wide column requested after a cohort one publishes after it; secondary key the cohort
    // index, so one attribute's cohorts stay adjacent and in
    // cohort order (REQ-READ-INVDYN-001 AC-3). stable_sort so the fallback keeps insertion order. The sort
    // reorders publication only; each group's device slice and prim list were fixed at gather time.
    //
    // This orders one PxScene's groups: `pending` is per-scene and buildArticulationRootGroups calls this
    // once per scene, appending each scene's block in turn. So caller order is SCENE-LOCAL -- the read is
    // scene-major overall, exactly as the rigid and joint builders are (they loop scenes outer and emit each
    // scene's columns in request order). A multi-scene read([massMatrix, rootPosition]) therefore publishes
    // mm(s0), rootPos(s0), mm(s1), rootPos(s1), not one massMatrix block followed by one rootPosition block.
    std::stable_sort(pending.begin(), pending.end(),
                     [](const PendingArticulationRootGroup& a, const PendingArticulationRootGroup& b)
                     {
                         if (a.requestIndex != b.requestIndex)
                             return a.requestIndex < b.requestIndex;
                         return a.cohortIndex < b.cohortIndex;
                     });

    // Publish only after every requested gather succeeded, so a failed DirectGPU call cannot leave
    // a prefix of apparently valid articulation groups in the read.
    //
    // Two sharing scopes, because two prim sets are in play. The whole-scene columns all cover the
    // same prims and share one interned list; a cohort covers a subset, so it shares only with the
    // other columns of its own cohort. Handing a cohort the scene-wide list would publish the wrong
    // prim identity against the right values.
    ovx_primpath_list_t sharedPrimList = OVX_INVALID_PRIMPATH_LIST;
    const size_t groupsBefore = s.groups.size();
    for (PendingArticulationRootGroup& item : pending)
    {
        ArticulationCohort* const cohort = item.cohortIndex >= 0 ? &cohorts[item.cohortIndex] : nullptr;
        const std::vector<ObjectKey>& groupKeys = cohort ? cohort->keys : *keys;
        const int64_t groupCount = cohort ? static_cast<int64_t>(cohort->rows.size()) :
                                            static_cast<int64_t>(outputCount);
        const std::vector<ovx_primpath_t>* groupHandles = canonicalHandles;
        if (cohort)
            groupHandles = cohort->handles.size() == cohort->keys.size() ? &cohort->handles : nullptr;
        ovx_primpath_list_t* const listSlot = cohort ? &cohort->list : &sharedPrimList;

        if (!finalizeGroup(s, source, std::move(item.group), item.token, groupKeys, groupCount, item.width,
                           groupHandles, listSlot))
        {
            failArticulationRootBackend(s, rootCountForLog, "path-list construction failed");
            return false;
        }
    }
    // A CPU read whose every column is root state refills those columns next time. A descriptor, a
    // per-cohort column, or a device column stays on the rebuild path. So does an ACTIVE read: its rows
    // are the awake subset, which a sleep change moves without bumping any version the refill checks.
    bool rootReplay = !gpu && scope == omni::physx::kOvxAll && !s.hostReplay.disqualified && !pending.empty() &&
                      outputCount > 0 && rows &&
                      rows->size() >= outputCount && s.groups.size() == groupsBefore + pending.size();
    if (rootReplay)
    {
        for (const RequestedArticulationColumn& req : requested)
        {
            if (!req.row || req.row->perCohort || req.row->hostOnly ||
                req.row->rootState == omni::physx::tensors::BaseArticulationView::RootStateQuantity::eNone)
            {
                rootReplay = false;
                break;
            }
        }
    }
    if (rootReplay)
    {
        HostReplayScene part;
        part.kind = HostReplayScene::Kind::kRootState;
        part.scene = scene;
        part.viewGeneration = binding.generation;
        part.numRows = outputCount;
        part.rootRows.assign(rows->begin(), rows->begin() + outputCount);
        part.columns.resize(pending.size());
        for (size_t i = 0; i < pending.size(); ++i)
        {
            const ArticulationRootAttributeRow* row = findArticulationRootAttribute(pending[i].token);
            if (!row)
            {
                rootReplay = false;
                break;
            }
            part.columns[i].groupIndex = groupsBefore + i;
            part.columns[i].root = row->rootState;
            part.columns[i].width = static_cast<uint32_t>(pending[i].width);
        }
        if (rootReplay)
            s.hostReplay.scenes.push_back(std::move(part));
    }
    if (!rootReplay && s.groups.size() != groupsBefore)
    {
        s.disqualifyReplay();
    }
    return true;
}

void buildArticulationRootGroups(
    ReadSession& s, IPhysicsSource& source, AttachedStage& as, uint32_t scope, const std::vector<std::string>& names)
{
    ArticulationReadCache& cache = g_articulationReadCaches[as.getAttachHandle()];
    // Both column families ride ONE request list in caller order (REQ-READ-ATTRS-001 AC-19): the table
    // columns and the descriptors served beside them (DOF identity, linkPath, tendon identity).
    // buildArticulationRoot walks it once, so a descriptor honours caller order; a descriptor entry has
    // `row == nullptr`, which the table loops skip.
    std::vector<RequestedArticulationColumn> requested;
    requested.reserve(names.size());
    for (const std::string& name : names)
    {
        if (const ArticulationRootAttributeRow* row = findArticulationRootAttribute(name))
            requested.push_back({ row, DescriptorColumn::eNone });
        else
            for (const ArticulationDescriptor& descriptor : kArticulationDescriptors)
                if (name == descriptor.token)
                {
                    requested.push_back({ nullptr, descriptor.kind });
                    break;
                }
    }
    if (requested.empty())
        return;

    const std::vector<PxScene*> scenes = allPhysicsScenes(as);
    purgeDeadSceneEntries(cache.byScene, scenes);
    if (!refreshArticulationStructuralCache(as, scenes))
    {
        s.backendFailed = true;
        return;
    }
    const size_t firstRootGroup = s.groups.size();
    for (PxScene* scene : scenes)
    {
        const std::unordered_map<const PxScene*, ArticulationReadCacheEntry>::iterator found =
            cache.byScene.find(scene);
        if (found != cache.byScene.end() &&
            !buildArticulationRoot(s, source, scene, found->second, scope, requested))
        {
            // No partial answer across scenes: withdraw the groups earlier scenes already
            // published. Device buffers stay with the read and are released by ovxReleaseRead; the
            // path lists go with their groups. None of it is reachable -- the read ends terminally.
            rollbackGroups(s, firstRootGroup);
            s.disqualifyReplay();
            return;
        }
    }
}

void warnArticulationJointBackend(int jointCount, const char* reason)
{
    CARB_LOG_WARN_ONCE(
        "ovphysx read: %d articulation joint(s) not sourced from the tensor "
        "backend (%s); their joint-state columns are omitted.",
        jointCount, reason);
}

// Packs the joints `selection` keeps from `jc`'s records, which index the view of generation `viewGeneration`
// (SelectedJointRows); with `gpuAv`, that view, also the articulations they fetch.
SelectedJointRows packSelectedJoints(const KeySelection& selection,
                                     const ArticulationReadCacheEntry& jc,
                                     uint64_t viewGeneration,
                                     const omni::physx::tensors::GpuArticulationView* gpuAv)
{
    using DofRecord = omni::physx::tensors::ArticulationDofOvStageRecord;
    SelectedJointRows sel;
    const std::vector<size_t> keep = selectedIndices(selection, jc.sliceKeys);
    const std::vector<JointSlice> slices = gatherByIndices(jc.slices, keep);
    size_t packedCount = 0;
    for (const JointSlice& sl : slices)
        packedCount += sl.count;
    sel.recs.resize(packedCount);
    uint32_t packedAt = 0;
    for (const JointSlice& sl : slices)
    {
        std::copy_n(jc.recs.begin() + sl.offset, sl.count, sel.recs.begin() + packedAt);
        packedAt += sl.count;
    }
    sel.recsVersion = ovx::mintRecordContentVersion();
    sel.dofKeys = jointRowsPerDof(slices, gatherByIndices(jc.sliceKeys, keep));
    if (jc.sliceHandles.size() == jc.slices.size())
        sel.dofHandles = jointRowsPerDof(slices, gatherByIndices(jc.sliceHandles, keep));
    if (gpuAv)
    {
        // Indexed by view row: one entry per articulation of the view, cheaper than hashing every record.
        std::vector<PxU32> slotOf(gpuAv->getCount(), UINT32_MAX);
        for (const DofRecord& r : sel.recs)
        {
            if (slotOf[r.viewArtiIdx] == UINT32_MAX)
            {
                slotOf[r.viewArtiIdx] = static_cast<PxU32>(sel.fetchRows.size());
                sel.fetchRows.push_back(r.viewArtiIdx);
            }
        }
        if (sel.fetchRows.size() == gpuAv->getCount())
        {
            sel.fetchRows.clear();
        }
        else
        {
            sel.fetchRecs = sel.recs;
            for (DofRecord& r : sel.fetchRecs)
                r.viewArtiIdx = slotOf[r.viewArtiIdx];
            sel.fetchVersion = ovx::mintRecordContentVersion();
        }
    }
    sel.sourceVersion = jc.recsVersion;
    sel.sourceGeneration = viewGeneration;
    return sel;
}

// Articulation joint-state read, sourced from the tensor backend's articulation DOF read (ADR-0008). On GPU it
// is device-resident (correct under suppressReadback, where the per-joint getArticulationJointPosition /
// Velocity is stale); on CPU it reads the articulation cache. Both go through the per-attribute reads named in
// kJointAttributes, which gather the (joint-prim, enabled-axis) subset directly into the output, with no
// intermediate dense [numArti x maxDofs] buffer. One fixed group per attribute, one row per DOF (ADR-0059).
// Returns false if the backend path is unavailable.
bool buildJointState(
    ReadSession& s, IPhysicsSource& source, PxScene* scene, uint32_t scope, const std::vector<std::string>& names)
{
    InternalScene* internalScene = internalSceneOf(scene);
    if (!internalScene)
        return false;
    ArticulationReadCache& cache = g_articulationReadCaches[internalScene->getAttachedStage().getAttachHandle()];

    std::vector<std::string> jointNames;
    for (const std::string& name : names)
        if (findJointAttribute(name) || findJointPropertyAttribute(name))
            jointNames.push_back(name);
    if (jointNames.empty())
        return true;

    // The wrapper refreshes every scene from one epoch-gated database walk; roots determine the articulation
    // ordering, and each joint's viewArtiIdx indexes that walk's per-scene database order.
    const std::unordered_map<const PxScene*, ArticulationReadCacheEntry>::iterator cacheIt =
        cache.byScene.find(scene);
    if (cacheIt == cache.byScene.end())
        return true;
    ArticulationReadCacheEntry& jc = cacheIt->second;
    const std::vector<JointRec>& joints = jc.joints;
    const std::vector<PxArticulationReducedCoordinate*>& artis = jc.artis;
    if (joints.empty() || std::none_of(joints.begin(), joints.end(),
                                      [&](const JointRec& joint) { return s.selection.admits(joint.key); }))
        return true;

    if (articulationSceneInsertionPending(artis))
    {
        s.omit(jointNames, kOvxReadOmissionNotReady);
        return true;
    }

    // Fail-closed like the rigid/link path: warn once so a non-empty joint set that yields no
    // column (backend view unavailable) is diagnosable rather than silently empty.
    const int numJoints = static_cast<int>(joints.size());

    const bool gpu = scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API);
    // Columns read on the host -- every column of a CPU scene, the properties on a DirectGPU one -- wait for the
    // caller's producer there first.
    const bool requestsHostColumns =
        !gpu || std::any_of(jointNames.begin(), jointNames.end(),
                            [](const std::string& name) { return findJointAttribute(name) == nullptr; });
    if (requestsHostColumns && !s.hostReady(gpu ? "joint property columns" : "columns of a CPU scene", scene))
        return false;

    // A newly attached scene has timestamp 1 before its first simulated frame. Keep discovery
    // available, but do not acquire a DirectGPU view whose state buffers PhysX has not produced.
    //
    // This withholds the whole joint set, INCLUDING the property columns, which need no device buffer
    // and would read correctly. Deliberate, and the same choice buildArticulationRoot makes: a read
    // returning properties but not state would be a partial result no caller can distinguish from a
    // complete one. Revisiting it is a contract change for every articulation type at once.
    if (gpu && !directGpuSceneReady(scene, jc))
    {
        s.omit(jointNames, kOvxReadOmissionNotReady);
        return true;
    }

    omni::physx::tensors::SimulationBackend* backend = omni::physx::tensors::GetSimulationBackend();
    if (!backend)
    {
        warnArticulationJointBackend(numJoints, "no tensor backend");
        return false;
    }

    // The GPU path holds the CUDA context across view creation + gather; the CPU path needs neither.
    PxCudaContextManager* ctxMgr = nullptr;
    std::optional<PxScopedCudaLock> cudaLock;
    if (gpu)
    {
        // The scene's own manager, not the process default: under multi-GPU the backend view runs in
        // this scene's context, so columns must be allocated there to be addressable by its kernels.
        ctxMgr = scene->getCudaContextManager();
        if (!ctxMgr || !ctxMgr->getCudaContext())
        {
            warnArticulationJointBackend(numJoints, "no CUDA context");
            return false;
        }
        cudaLock.emplace(*ctxMgr);
        // A captured read follows one outside the capture, which built the view it reads: building one allocates.
        if (s.caller.capturing &&
            (!(s.queryBuffers && s.queryBuffers->parked({ scene, nullptr, QueryDeviceBuffers::kReadJointColumns })) ||
             !capturedSceneViewCurrent(scene, CapturedSuperset::eArticulation)))
        {
            s.refuse(kCaptureNeedsHeldPlan);
            return false;
        }
    }

    // 2. Articulation view: the backend's cached superset over every articulation in the scene,
    //    reused across reads, on both devices. The record list below indexes it by superset row, so
    //    nothing is constructed per read and nothing is torn down after one.
    ArticulationViewBinding binding;
    if (!acquireArticulationBinding(backend, scene, gpu, artis, binding, nullptr, 0, false, jc.generation,
                                    s.caller.capturing))
    {
        warnArticulationJointBackend(numJoints, "superset articulation view unavailable");
        return false;
    }
    omni::physx::tensors::GpuArticulationView* gpuAv = binding.gpuAv;
    omni::physx::tensors::CpuArticulationView* cpuAv = binding.cpuAv;
    const int devOrd = binding.devOrd;
    const uint64_t viewGeneration = binding.generation;
    // Pointer, not a reference: acquireArticulationBinding skips resolving the mapping when the view is warm
    // for this generation and leaves this null. That warm skip is reachable here even without a prior joint
    // read -- a dofJointPath / dofAxisIndex read advances jc.generation first -- and forming *null to hand
    // the map to the builder would be undefined even though the cached path never reads it. So rebuild only
    // when the map was resolved; when it was skipped, jc's records are already current for this generation.
    const std::vector<uint32_t>* const localToRowPtr = binding.resolvedLocalToRow;
    const std::vector<omni::physx::tensors::ArticulationEntry>& entries = *binding.entries;
    // Records, slices and canonical handles come from ensureJointRecords -- the SAME shared builder
    // the write calls into this same ArticulationReadCacheEntry. The degrees detection, the
    // body0IsParent sign and the angScale/invAngScale fold therefore have one producer, so a read
    // and a write on the same generation cannot disagree about a joint's units the way two open-coded
    // copies eventually would. enumCached is true: reaching here means buildJointState just resolved
    // the joint set, so the enumeration behind these superset rows is current.
    if (localToRowPtr)
        ensureJointRecords(jc, source, joints, entries, *localToRowPtr, viewGeneration, /*enumCached=*/true);
    using DofRecord = omni::physx::tensors::ArticulationDofOvStageRecord;
    const std::vector<DofRecord>& allRecs = jc.recs;
    if (allRecs.empty())
        return true; // no unlocked DOF on any queried joint -- nothing to emit
    // Each row's joint, which makes the groups' prim list. The handles are usable only if every key canonicalised;
    // otherwise the list is built from the raw keys.
    const std::vector<ObjectKey>* rowKeys = &jc.dofKeys;
    const std::vector<ovx_primpath_t>* rowHandles =
        jc.dofHandles.size() == jc.dofKeys.size() ? &jc.dofHandles : nullptr;

    // A prim-set selection reads only the joints (slices) it admits: their records, packed in the order the group
    // emits them, so the group's column holds only those joints' DOFs and nothing is gathered for the joints left
    // out (REQ-READ-CORE-001 AC-11). The query keeps them until the scene's records or view change
    // (SelectedJointRows), so a held query's reads resolve nothing per joint; the shared jc.recs/slices cache is never
    // mutated (REQ-READ-SELECT-001 AC-5).
    const std::vector<DofRecord>* readRecs = &allRecs;
    uint64_t recsVersion = jc.recsVersion;
    SelectedJointRows* selected = nullptr;
    if (s.selection.active())
    {
        selected = &(*s.selectedJoints)[scene];
        if (selected->sourceVersion == 0 || selected->sourceVersion != jc.recsVersion ||
            selected->sourceGeneration != viewGeneration)
            *selected = packSelectedJoints(s.selection, jc, viewGeneration, gpuAv);
        if (selected->recs.empty())
            return true; // none of this scene's joints are in the selection
        readRecs = &selected->recs;
        rowKeys = &selected->dofKeys;
        rowHandles = selected->dofHandles.size() == selected->dofKeys.size() ? &selected->dofHandles : nullptr;
        recsVersion = selected->recsVersion;
    }
    const std::vector<DofRecord>& recs = *readRecs;
    const uint32_t numOut = static_cast<uint32_t>(recs.size());

    // GPU: every device column is one span of a buffer the query holds (ADR-0055), headed by the record list, which
    // every column's gather reads and which is uploaded only when its content changes. Only a DEVICE-sourced
    // attribute needs it -- a read asking for nothing but properties gathers entirely on the host.
    using RecordColumn = omni::physx::tensors::GpuArticulationView::OvStageRecordReadColumn;
    using RecordRead = omni::physx::tensors::GpuArticulationView::OvStageRecordRead;
    std::vector<RecordColumn> devColumns;
    std::vector<size_t> devColumnOf(jointNames.size(), SIZE_MAX);
    size_t held = SIZE_MAX;
    if (gpu)
    {
        std::vector<size_t> devFloats;
        bool dofStateOnly = true;
        for (size_t nameIdx = 0; nameIdx < jointNames.size(); ++nameIdx)
        {
            const JointAttributeRow* const row = findJointAttribute(jointNames[nameIdx]);
            if (!row)
                continue;
            devColumnOf[nameIdx] = devColumns.size();
            devColumns.push_back(RecordColumn{ row->gpuColumn });
            devFloats.push_back(numOut);
            dofStateOnly = dofStateOnly && row->gpuColumn != RecordRead::eDofProjectedForce;
        }
        // A selection's DOF state columns fetch only the articulations its joints belong to, unless those are all of
        // the view's: their records then name each articulation by its position in that list, which the read
        // uploads with them. A projected force gathers through a pass over the whole view, which fetches it all.
        if (!devColumns.empty())
        {
            const bool partialFetch = selected && dofStateOnly && !selected->fetchRows.empty();
            held = holdRecordRead(s, ctxMgr, { scene, nullptr, QueryDeviceBuffers::kReadJointColumns }, gpuAv,
                                  viewGeneration, partialFetch ? selected->fetchRecs.data() : recs.data(), numOut,
                                  sizeof(DofRecord), partialFetch ? selected->fetchVersion : recsVersion, devColumns,
                                  devFloats, partialFetch ? selected->fetchRows.data() : nullptr,
                                  partialFetch ? static_cast<PxU32>(selected->fetchRows.size()) : 0,
                                  partialFetch ? &selected->fetchHead : nullptr);
            if (held == SIZE_MAX)
            {
                if (!s.refused)
                    warnArticulationJointBackend(numJoints, "device read buffers unavailable");
                return false;
            }
        }
    }

    // The PROPERTY columns, gathered together before the emit loop rather than one at a time inside
    //     it. Each is host-resident and comes out of a per-(joint, axis) PhysX struct, and seven of the
    //     thirteen come out of the SAME struct, so one call means one walk of the record list and at most
    //     four fetches per DOF. The emit loop below then finds the values ready.
    //
    // Slots follow canonical request order, and each buffer moves into exactly one group.
    std::vector<std::vector<float>> propFloats(jointNames.size());
    std::vector<std::vector<uint8_t>> propBytes(jointNames.size());
    {
        std::vector<omni::physx::tensors::BaseArticulationView::DofPropertyColumn> propColumns;
        std::vector<omni::physics::tensors::TensorDesc> propDescs;
        propColumns.reserve(jointNames.size());
        propDescs.reserve(jointNames.size());
        for (size_t nameIdx = 0; nameIdx < jointNames.size(); ++nameIdx)
        {
            const std::string& name = jointNames[nameIdx];
            if (findJointAttribute(name))
                continue;
            const JointPropertyAttributeRow* propRow = findJointPropertyAttribute(name);
            if (!propRow)
                continue;
            const uint32_t comp = omni::physx::tensors::dofPropertyComponents(propRow->prop);
            const size_t elems = size_t(numOut) * comp;
            omni::physics::tensors::TensorDesc td;
            td.device = -1;
            td.numDims = 1;
            td.dims[0] = static_cast<int64_t>(elems);
            if (omni::physx::tensors::dofPropertyIsByte(propRow->prop))
            {
                std::vector<uint8_t>& buf = propBytes[nameIdx];
                buf.resize(elems);
                td.dtype = omni::physics::tensors::TensorDataType::eUint8;
                td.data = buf.data();
            }
            else
            {
                std::vector<float>& buf = propFloats[nameIdx];
                buf.resize(elems);
                td.dtype = omni::physics::tensors::TensorDataType::eFloat32;
                td.data = buf.data();
            }
            propDescs.push_back(td);
            propColumns.push_back({ propRow->prop, nullptr });
        }
        // The descs are pointed at only after the vector has stopped growing: a push_back that
        // reallocates would leave every previously stored pointer dangling.
        for (size_t c = 0; c < propColumns.size(); ++c)
            propColumns[c].dst = &propDescs[c];

        if (!propColumns.empty())
        {
            const omni::physx::tensors::BaseArticulationView* baseAv =
                gpu ? static_cast<const omni::physx::tensors::BaseArticulationView*>(gpuAv) :
                      static_cast<const omni::physx::tensors::BaseArticulationView*>(cpuAv);
            if (!baseAv->getDofPropertiesOvStage(propColumns.data(),
                                                 static_cast<PxU32>(propColumns.size()), recs.data(), numOut))
            {
                s.backendFailed = true;
                return false;
            }
        }
    }

    // 3a.3. The DOF STATE columns, gathered before the loop: every cache-backed one needs
    //     copyInternalStateToCache first, and PxArticulationCacheFlags is a flag SET, so one pass with the
    //     union fills all of them instead of one refresh pass per column.
    //
    //     CPU only, and not an omission: each DirectGPU state column is its own PxArticulationGPUAPIReadType
    //     filling its own destination, so there is no shared fetch to collapse and the device branch below
    //     reads one column at a time.
    std::vector<std::vector<float>> stateFloats(jointNames.size());
    if (!gpu)
    {
        std::vector<omni::physx::tensors::BaseArticulationView::DofStateColumn> stateColumns;
        std::vector<omni::physics::tensors::TensorDesc> stateDescs;
        stateColumns.reserve(jointNames.size());
        stateDescs.reserve(jointNames.size());
        for (size_t nameIdx = 0; nameIdx < jointNames.size(); ++nameIdx)
        {
            const JointAttributeRow* const row = findJointAttribute(jointNames[nameIdx]);
            if (!row || !row->cpuRead ||
                row->stateQuantity == omni::physx::tensors::BaseArticulationView::DofStateQuantity::eNone)
                continue;
            std::vector<float>& buf = stateFloats[nameIdx];
            buf.resize(numOut);
            omni::physics::tensors::TensorDesc td;
            td.device = -1;
            td.dtype = omni::physics::tensors::TensorDataType::eFloat32;
            td.numDims = 1;
            td.dims[0] = numOut;
            td.data = buf.data();
            stateDescs.push_back(td);
            stateColumns.push_back({ row->stateQuantity, nullptr });
        }
        // Pointed at only once the vector has stopped growing, as above: a reallocating push_back
        // would leave every desc pointer already stored dangling.
        for (size_t c = 0; c < stateColumns.size(); ++c)
            stateColumns[c].dst = &stateDescs[c];

        if (!stateColumns.empty() &&
            !cpuAv->getDofStateColumnsOvStage(stateColumns.data(), static_cast<PxU32>(stateColumns.size()),
                                              recs.data(), numOut))
        {
            s.backendFailed = true;
            return false;
        }
    }

    bool ok = true;
    // Every attribute's group covers the same rows, so they share one prim list.
    ovx_primpath_list_t rowList = OVX_INVALID_PRIMPATH_LIST;
    const size_t groupsBefore = s.groups.size();
    // A CPU read of only DOF-state columns can refill those columns next time. Anything else this
    // scene emits (a property, a projected force, a device column) drops the query off that path, and
    // so does an ACTIVE read, as for root state.
    bool sceneReplayable = !gpu && scope == omni::physx::kOvxAll && !s.hostReplay.disqualified;
    std::vector<omni::physx::tensors::BaseArticulationView::DofStateQuantity> replayQuantities;
    for (size_t nameIdx = 0; nameIdx < jointNames.size(); ++nameIdx)
    {
        const std::string& name = jointNames[nameIdx];
        // 3b. One-pass ovstage gather into a flat column: device buffer for a device-sourced
        //     attribute on a DirectGPU scene (shared records), host buffer otherwise (records
        //     passed directly).
        const JointAttributeRow* row = findJointAttribute(name);
        const JointPropertyAttributeRow* propRow = row ? nullptr : findJointPropertyAttribute(name);
        // As on the rigid path: unserved by this backend is "not applicable", not a failure.
        if (row && !gpu && row->cpuRead == nullptr)
        {
            s.omit(name, kOvxReadOmissionUnsupportedConfiguration);
            continue;
        }
        if (!row && !propRow)
            continue;
        // A PROPERTY column is host-resident on both devices (see kJointPropertyAttributes), so the
        // device branch is "device-sourced attribute AND DirectGPU scene", not just the latter.
        const bool deviceColumn = gpu && row != nullptr;
        const uint32_t comp = propRow ? omni::physx::tensors::dofPropertyComponents(propRow->prop) : 1u;
        const bool isByte = propRow && omni::physx::tensors::dofPropertyIsByte(propRow->prop);
        const size_t elems = size_t(numOut) * comp;
        CUdeviceptr outBuf = 0;         // GPU: the device column the query holds (groups point into it)
        std::vector<float> hostOut;     // host float column (the group takes ownership below)
        std::vector<uint8_t> hostBytes; // host uint8 column (jointDriveType)
        bool got = false;
        if (deviceColumn)
        {
            // Its span of the held buffer, gathered once every builder has planned.
            if (devColumnOf[nameIdx] == SIZE_MAX)
            {
                ok = false;
                break;
            }
            outBuf = reinterpret_cast<CUdeviceptr>(devColumns[devColumnOf[nameIdx]].dst);
            got = true;
        }
        else
        {
            if (propRow)
            {
                // Gathered already, in the single batched walk above -- taken, not re-read. Moved
                // rather than copied: the store is dead after this loop and the buffer is O(dofs).
                if (isByte)
                    hostBytes = std::move(propBytes[nameIdx]);
                else
                    hostOut = std::move(propFloats[nameIdx]);
                got = true;
            }
            else if (row->stateQuantity != omni::physx::tensors::BaseArticulationView::DofStateQuantity::eNone)
            {
                // Filled by the one refresh pass above; taken here so group order still follows the
                // caller's list. The ROW says whether this is a state column, the same way the branch
                // above asks propRow -- asking the buffer instead would be a second way to decide a
                // fact the table already carries. `row` is non-null here: propRow is set only when
                // row is null, so the branch above took that case.
                hostOut = std::move(stateFloats[nameIdx]);
                got = true;
                if (sceneReplayable)
                    replayQuantities.push_back(row->stateQuantity);
            }
            else
            {
                // jointProjectedForce: derived rather than read off the cache, so it has no state
                // quantity and no share of the refresh.
                omni::physics::tensors::TensorDesc td;
                td.device = -1;
                td.numDims = 1;
                td.dims[0] = static_cast<int64_t>(elems);
                hostOut.resize(elems);
                td.dtype = omni::physics::tensors::TensorDataType::eFloat32;
                td.data = hostOut.data();
                got = (cpuAv->*row->cpuRead)(recs.data(), numOut, &td);
            }
            if (!got)
            {
                ok = false;
                break;
            }
        }

        // 3c. ONE fixed group for the whole attribute: one tensor over the flat column the gather wrote, one row
        // per DOF, each row's prim the joint the DOF belongs to (ADR-0059). Nothing is copied, and a consumer gets
        // one array however many joints the read covers. A multi-component attribute carries its width in
        // dtype.lanes.
        GroupStore g;
        g.deviceOrdinal = deviceColumn ? devOrd : -1;
        g.ctxMgr = deviceColumn ? ctxMgr : nullptr;
        g.held = deviceColumn ? held : SIZE_MAX;
        g.deviceData = deviceColumn ? reinterpret_cast<void*>(outBuf) : nullptr;
        // The group owns the host values its tensor points at. Moved rather than copied: the
        // column is one float (or byte) per DOF of the read and nothing else refers to it.
        if (!deviceColumn)
        {
            if (isByte)
                g.bytes = std::move(hostBytes);
            else
                g.floats = std::move(hostOut);
        }
        g.dtype = isByte ? DLDataType{ kDLUInt, 8, 1 } : DLDataType{ kDLFloat, 32, 1 };
        if (!finalizeGroup(s, source, std::move(g), name, *rowKeys, numOut, comp, rowHandles, &rowList))
        {
            ok = false;
            break;
        }
        // The state branch recorded a quantity. Every other column this scene published cannot be
        // refilled from the DOF-state gather, so the read rebuilds next time.
        if (sceneReplayable && replayQuantities.size() != s.groups.size() - groupsBefore)
            sceneReplayable = false;
    }
    if (ok && sceneReplayable && !replayQuantities.empty() &&
        s.groups.size() == groupsBefore + replayQuantities.size())
    {
        HostReplayScene part;
        part.kind = HostReplayScene::Kind::kDofState;
        part.scene = scene;
        part.viewGeneration = viewGeneration;
        part.recsVersion = s.selection.active() ? selected->sourceVersion : recsVersion;
        part.selected = s.selection.active();
        part.numRows = numOut;
        part.columns.resize(replayQuantities.size());
        for (size_t i = 0; i < replayQuantities.size(); ++i)
        {
            part.columns[i].groupIndex = groupsBefore + i;
            part.columns[i].dof = replayQuantities[i];
            part.columns[i].width = 1;
        }
        s.hostReplay.scenes.push_back(std::move(part));
    }
    else if (s.groups.size() != groupsBefore)
    {
        s.disqualifyReplay();
    }
    // Both superset views are backend-owned and outlive the read; nothing to release here.
    return ok;
}

// ----------------------------------------------------------------------------
// Articulation link incoming joint force (one row per link prim — a fixed group)
// ----------------------------------------------------------------------------

// `cache` is null under kOvxActive and non-null under kOvxAll -- the caller owns that decision because
// it owns the scan. Never cache ACTIVE: its membership is recomputed every step without the epoch
// moving, so a walk skipped on an unchanged epoch serves the previous step's set.
bool buildLinkIncomingJointForce(ReadSession& s,
                                 IPhysicsSource& source,
                                 PxScene* scene,
                                 const std::vector<PxRigidBody*>& bodies,
                                 const std::vector<ObjectKey>& keys,
                                 const std::vector<std::string>& names,
                                 CachedLinkScan* cache)
{
    const bool wanted = std::any_of(names.begin(), names.end(),
                                    [](const std::string& name)
                                    {
                                        return std::any_of(std::begin(kArticulationLinkOnlyAttributes),
                                                           std::end(kArticulationLinkOnlyAttributes),
                                                           [&name](const char* token) { return name == token; });
                                    });
    if (!wanted || bodies.empty())
        return true;

    // Same per-scene gate as the pose/velocity path, for the same reason: this category reached the
    // backend ungated and turned an unstepped scene into a whole-read failure.
    if (directGpuPartitionUnready(scene))
    {
        s.omit(OvxAttr::kLinkIncomingJointForce, kOvxReadOmissionNotReady);
        return true;
    }

    // Defined before the walk so the precondition below can report through it too: every failure exit funnels
    // through here. `numLinks` is the queried body count until the walk narrows it to the links actually
    // found, and the lambda reads it by reference at call time.
    int numLinks = static_cast<int>(bodies.size());
    auto warnNoColumn = [&](const char* reason)
    {
        CARB_LOG_WARN_ONCE("ovphysx read: %d articulation link(s) not sourced from the tensor backend "
                           "(%s); their linkIncomingJointForce column is omitted.",
                           numLinks, reason);
        // This function's bool is ANDed into a value buildArticulationLinkGroups discards, so without
        // the flag a dropped column reports as a successful read of a scene with no links.
        s.backendFailed = true;
    };

    // A broken precondition, not "nothing to do": the walk below indexes `keys` by the same i as `bodies`, so
    // a short key list would read past its end. Refused and flagged rather than reported as a successful
    // empty read.
    if (bodies.size() != keys.size())
    {
        warnNoColumn("link and key lists disagree");
        return false;
    }

    // 1. The queried links, and the articulations they belong to in this read's ordering. Walked
    //    from the prim list the link path already produced rather than from the object database
    //    again: the caller's `bodies` IS that list, scope filtering included.
    //
    //    Built ONCE per lifetime epoch when the caller supplies a cache, since this walk dominates the read.
    //    The scan it walks is cached on the same epoch one level up and invalidated with it, so the two
    //    cannot disagree about which links exist.
    //
    //    The four vectors bind to the cache when there is one and to scratch when there is not, so
    //    the walk below fills them in place either way and there is one spelling downstream.
    std::vector<PxArticulationReducedCoordinate*> scratchArtis;
    std::vector<uint32_t> scratchLocalArtiIdx;
    std::vector<uint32_t> scratchLinkIdx;
    std::vector<ObjectKey> scratchLinkKeys;
    std::vector<PxArticulationReducedCoordinate*>& artis = cache ? cache->artis : scratchArtis;
    std::vector<uint32_t>& localArtiIdx = cache ? cache->localArtiIdx : scratchLocalArtiIdx;
    std::vector<uint32_t>& linkIdx = cache ? cache->linkIdx : scratchLinkIdx;
    std::vector<ObjectKey>& linkKeys = cache ? cache->linkKeys : scratchLinkKeys;

    if (!cache || !cache->enumValid)
    {
        std::unordered_map<PxArticulationReducedCoordinate*, uint32_t> artiIndex;
        artis.clear();
        localArtiIdx.clear();
        linkIdx.clear();
        linkKeys.clear();
        localArtiIdx.reserve(bodies.size());
        linkIdx.reserve(bodies.size());
        linkKeys.reserve(bodies.size());
        for (size_t i = 0; i < bodies.size(); ++i)
        {
            PxArticulationLink* link = bodies[i] ? bodies[i]->is<PxArticulationLink>() : nullptr;
            if (!link)
                continue;
            PxArticulationReducedCoordinate* arti =
                &static_cast<PxArticulationReducedCoordinate&>(link->getArticulation());
            if (arti->getScene() != scene)
                continue; // read each articulation through its owning scene's view
            const std::unordered_map<PxArticulationReducedCoordinate*, uint32_t>::iterator it = artiIndex.find(arti);
            uint32_t vi;
            if (it == artiIndex.end())
            {
                vi = static_cast<uint32_t>(artis.size());
                artiIndex[arti] = vi;
                artis.push_back(arti);
            }
            else
            {
                vi = it->second;
            }
            localArtiIdx.push_back(vi);
            linkIdx.push_back(link->getLinkIndex());
            linkKeys.push_back(keys[i]);
        }
        if (cache)
            cache->enumValid = true;
    }

    // Genuinely nothing to do: a body that is not an articulation link, or belongs to another scene,
    // is skipped above, so an empty set here is a scene with no links to serve rather than a failure.
    numLinks = static_cast<int>(linkKeys.size());    if (linkKeys.empty())
        return true;

    const bool gpu = scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API);
    omni::physx::tensors::SimulationBackend* backend = omni::physx::tensors::GetSimulationBackend();
    if (!backend)
    {
        warnNoColumn("no tensor backend");
        return false;
    }

    if (!gpu && !s.hostReady("columns of a CPU scene", scene))
        return false;
    PxCudaContextManager* ctxMgr = nullptr;
    std::unique_ptr<PxScopedCudaLock> cudaLock;
    const QueryDeviceBuffers::Key heldKey{ scene, nullptr, QueryDeviceBuffers::kReadLinkForceColumns };
    if (gpu)
    {
        ctxMgr = scene->getCudaContextManager();
        if (!ctxMgr || !ctxMgr->getCudaContext())
        {
            warnNoColumn("no CUDA context");
            return false;
        }
        cudaLock = std::make_unique<PxScopedCudaLock>(*ctxMgr);
        // A captured read follows one outside the capture, which built the view it reads: building one allocates.
        if (s.caller.capturing && (!(s.queryBuffers && s.queryBuffers->parked(heldKey)) ||
                                   !capturedSceneViewCurrent(scene, CapturedSuperset::eArticulation)))
        {
            s.refuse(kCaptureNeedsHeldPlan);
            return false;
        }
    }

    // 2. The same cached superset articulation view the joint read uses, through the same helper.
    ArticulationViewBinding binding;
    if (!acquireArticulationBinding(backend, scene, gpu, artis, binding, nullptr, 0, false,
                                    cache ? cache->generation : 0, s.caller.capturing))
    {
        warnNoColumn("superset articulation view unavailable");
        return false;
    }
    const int devOrd = binding.devOrd;

    // 3. One record per link prim, naming its superset row and its index within the articulation.
    //    Gated on the view GENERATION, not the epoch that gates the walk above: a record names a
    //    superset row, so it survives only the view build that numbered the rows. Caching it on the
    //    epoch would let it outlive a view rebuild and address rows that no longer mean the same
    //    thing -- which fails by returning another selection's values rather than by failing.
    std::vector<omni::physx::tensors::ArticulationLinkOvStageRecord> scratchRecs;
    std::vector<omni::physx::tensors::ArticulationLinkOvStageRecord>& recs = cache ? cache->recs : scratchRecs;
    if (!cache || cache->generation != binding.generation || binding.generation == 0)
    {
        recs.assign(linkKeys.size(), omni::physx::tensors::ArticulationLinkOvStageRecord{});
        for (size_t i = 0; i < linkKeys.size(); ++i)
        {
            recs[i].viewArtiIdx = (*binding.resolvedLocalToRow)[localArtiIdx[i]];
            recs[i].physxLinkIdx = linkIdx[i];
        }
        if (cache)
        {
            cache->generation = binding.generation;
            cache->recsVersion = ovx::mintRecordContentVersion();
        }
    }
    const uint32_t numOut = static_cast<uint32_t>(recs.size());
    const uint32_t comp = 6;

    // Canonicalised once per epoch alongside the enumeration, for the same reason: it is a function of the
    // prim list, which the epoch governs.
    std::vector<ovx_primpath_t> scratchHandles;
    std::vector<ovx_primpath_t>& handles = cache ? cache->linkHandles : scratchHandles;
    if (handles.size() != linkKeys.size())
        omni::physics::ovstage::canonicalisePathHandles(source, linkKeys.data(), linkKeys.size(), handles, nullptr);
    const bool haveHandles = handles.size() == linkKeys.size();

    GroupStore g;
    g.deviceOrdinal = gpu ? devOrd : -1;
    g.ctxMgr = gpu ? ctxMgr : nullptr;
    g.dtype = DLDataType{ kDLFloat, 32, 1 };

    omni::physics::tensors::TensorDesc td;
    td.numDims = 1;
    td.dims[0] = static_cast<int64_t>(size_t(numOut) * comp);
    td.dtype = omni::physics::tensors::TensorDataType::eFloat32;
    bool got = false;
    if (gpu)
    {
        // A span of a buffer the query holds (ADR-0055), headed by the record list, which is uploaded only when its
        // content changes and gathered once every builder has planned.
        std::vector<omni::physx::tensors::GpuArticulationView::OvStageRecordReadColumn> columns(1);
        columns[0].kind = omni::physx::tensors::GpuArticulationView::OvStageRecordRead::eLinkIncomingJointForce;
        g.held = holdRecordRead(s, ctxMgr, heldKey, binding.gpuAv, binding.generation, recs.data(), numOut,
                                sizeof(omni::physx::tensors::ArticulationLinkOvStageRecord),
                                cache ? cache->recsVersion : 0, columns, { size_t(numOut) * comp });
        if (g.held == SIZE_MAX)
        {
            if (!s.refused)
                warnNoColumn("device read buffers unavailable");
            return false;
        }
        g.deviceData = columns[0].dst;
    }
    else
    {
        g.floats.assign(size_t(numOut) * comp, 0.0f);
        td.device = -1;
        td.data = g.floats.data();
        got = binding.cpuAv->getLinkIncomingJointForcesOvStage(recs.data(), numOut, &td);
        if (!got)
        {
            warnNoColumn("host gather failed");
            return false;
        }
    }

    // A FIXED group -- one row per link prim, `comp` lanes wide -- not an array group: a link has
    // exactly one incoming joint. Same shape as the rigid-body columns over the same prim list.
    if (!finalizeGroup(s, source, std::move(g), omni::physx::OvxAttr::kLinkIncomingJointForce, linkKeys, numOut, comp,
                       haveHandles ? &handles : nullptr))
    {
        warnNoColumn("group emission failed");
        return false;
    }
    return true;
}

void buildJointStateGroups(ReadSession& s,
                           IPhysicsSource& source, AttachedStage& as, uint32_t scope,
                           const std::vector<std::string>& names)
{
    ArticulationReadCache& cache = g_articulationReadCaches[as.getAttachHandle()];
    // Joint state is sourced from the tensor backend's DOF read (device-resident on GPU, host on CPU)
    // via buildJointState, once per scene; there is no separate host per-axis reader.
    //
    // BOTH joint tables, matching the gate buildJointState applies. A properties-only read is
    // legitimate, and returning here would hand it an empty result rather than a refusal.
    const bool anyJointAttribute =
        std::any_of(names.begin(), names.end(),
                    [](const std::string& name)
                    { return findJointAttribute(name) != nullptr || findJointPropertyAttribute(name) != nullptr; });
    if (!anyJointAttribute)
        return;

    const std::vector<PxScene*> scenes = allPhysicsScenes(as);
    purgeDeadSceneEntries(cache.byScene, scenes);
    if (!refreshArticulationStructuralCache(as, scenes))
    {
        s.backendFailed = true;
        return;
    }
    const size_t firstJointGroup = s.groups.size();
    for (PxScene* scene : scenes)
    {
        if (!buildJointState(s, source, scene, scope, names))
        {
            rollbackGroups(s, firstJointGroup);
            s.disqualifyReplay();
            s.backendFailed = true;
            return;
        }
    }
}

// ----------------------------------------------------------------------------
// Articulation tendons (fixed / spatial — one row per tendon prim, a fixed group)
// ----------------------------------------------------------------------------

// The tendon output attributes. One table for both kinds, because they share every property a
// spatial tendon has; `fixedOnly` marks the two the schema puts on the fixed tendon alone.
//
// A row names a PROPERTY rather than a view method, unlike kRigidAttributes and kJointAttributes.
// Those tables name a method per backend so that forgetting one is a compile error, which is worth
// it where each attribute has its own source. Here every property comes out of one DirectGPU struct
// at a different float offset (and, on the host, one switch over the same enum), so there is no
// per-attribute source to forget: a row is the offset and nothing else.
struct TendonAttributeRow
{
    const char* token;
    omni::physx::tensors::TendonProperty prop;
    bool fixedOnly;
};

constexpr TendonAttributeRow kTendonAttributes[] = {
#include "generated/kTendonAttributes.inc"
};

const TendonAttributeRow* findTendonAttribute(std::string_view token, bool fixed)
{
    for (const TendonAttributeRow& row : kTendonAttributes)
        if (token == row.token && (fixed || !row.fixedOnly))
            return &row;
    return nullptr;
}

// One queried tendon: the prim that roots it, and the (articulation, tendon) pair to read it from.
// The articulation POINTER is deliberately not here -- viewArtiIdx indexes `artis`, which holds it
// once for the scene rather than once per tendon.
//
// The prim is the ROOT of the tendon -- the joint carrying PhysxTendonAxisRootAPI, or the link
// carrying PhysxTendonAttachmentRootAPI. A tendon's other axes and attachments are database records
// too, but they are parts of the tendon rather than tendons, so only roots become rows.
// TendonRec and TendonReadCacheEntry live in OvxPhysicsShared.h: the write derives the same tendon
// set through them, so one definition is what keeps the two directions naming the same tendons. The
// STORAGE and the walk stay here, as with the articulation cache.
std::unordered_map<const PxScene*, TendonReadCacheEntry> g_fixedTendonReadCache;
std::unordered_map<const PxScene*, TendonReadCacheEntry> g_spatialTendonReadCache;

// Forward declaration: the shared accessor below sits beside the caches it serves, ahead of the walk.
// `complete`, when given, is cleared if the walk skipped an articulation still pending scene insertion.
void enumerateTendons(PxScene* scene, bool fixed, std::vector<TendonRec>& out,
                      std::vector<::physx::PxArticulationReducedCoordinate*>& artis, bool* complete = nullptr);

} // namespace (reopened below)

namespace omni::physx::ovx
{
// Declared in OvxPhysicsShared.h. Same epoch gate the read's own path uses, so a write that runs
// first pays the walk and the read that follows gets the hit, or the reverse -- either way it
// happens once per structural change rather than once per direction.
TendonReadCacheEntry& tendonCacheEntry(::physx::PxScene* scene, bool fixed)
{
    TendonReadCacheEntry& tc = fixed ? g_fixedTendonReadCache[scene] : g_spatialTendonReadCache[scene];
    const uint64_t dbEpochNow = omni::physx::internal::recordLifetimeEpoch(scene);
    // No !tendons.empty() guard: dbEpoch IS the "nothing cached yet" sentinel, since a fresh entry
    // holds 0 and the epoch counter starts at 1. Adding one would make an EMPTY result uncacheable.
    if (tc.dbEpoch != dbEpochNow)
    {
        tc.tendons.clear();
        tc.artis.clear();
        bool complete = true;
        enumerateTendons(scene, fixed, tc.tendons, tc.artis, &complete);
        // Scene insertion does not move the epoch, so a walk that skipped a pending articulation is not
        // cached: the next call walks again and finds it once it is inserted.
        tc.dbEpoch = complete ? dbEpochNow : 0;
        tc.generation = 0; // the records describe the previous tendon set; retire them
    }
    return tc;
}
} // namespace omni::physx::ovx

namespace
{

// Collect the scene's tendons of one kind, in database order, each with the index PhysX gives it
// within its articulation.
//
// Driven from the database rather than by walking articulations, so a tendon's PRIM comes for free:
// the record that created it is keyed by the root prim's path, and UsdInterface stores that
// record's id in the PhysX object's userData. Walking articulations instead would find the tendons
// but not the prims, and would then need the userData hop anyway.
//
// NOT bucketed by scene, unlike scanRigidRecords / scanLinkRecords: this filters on getScene() and is called
// once per scene, so S scenes cost S walks where those cost one. Deliberate -- the epoch cache upstream means
// this runs on a structural change rather than per read, and at one scene the two are identical. Revisit if a
// workload appears that runs many scenes AND mutates them often.
void enumerateTendons(PxScene* scene,
                      bool fixed,
                      std::vector<TendonRec>& out,
                      std::vector<::physx::PxArticulationReducedCoordinate*>& artis,
                      bool* complete)
{
    InternalScene* owner = internalSceneOf(scene);
    if (!owner)
        return;
    InternalPhysXDatabase& db = owner->getAttachedStage().getInternalPhysXDatabase();
    std::unordered_map<::physx::PxArticulationReducedCoordinate*, uint32_t> artiIndex;
    // Resolving a tendon's index means asking its articulation for its tendon list, so the list is
    // fetched once per articulation rather than once per tendon.
    std::unordered_map<const ::physx::PxArticulationReducedCoordinate*,
                       std::unordered_map<const void*, uint32_t>> tendonIndexByArti;

    const omni::physx::PhysXType wantType = fixed ? omni::physx::ePTFixedTendonAxis : omni::physx::ePTTendonAttachment;
    for (const InternalDatabase::Record& rec : db.getRecords())
    {
        if (rec.mType != wantType || !rec.mPtr)
            continue;

        // Roots only: a non-root axis or attachment is part of a tendon, not one of its own.
        const void* tendonPtr = nullptr;
        ::physx::PxArticulationReducedCoordinate* arti = nullptr;
        if (fixed)
        {
            ::physx::PxArticulationTendonJoint* tj =
                reinterpret_cast<::physx::PxArticulationTendonJoint*>(rec.mPtr);
            if (tj->getParent())
                continue;
            ::physx::PxArticulationFixedTendon* tendon = tj->getTendon();
            if (!tendon)
                continue;
            tendonPtr = tendon;
            arti = tendon->getArticulation();
        }
        else
        {
            ::physx::PxArticulationAttachment* at = reinterpret_cast<::physx::PxArticulationAttachment*>(rec.mPtr);
            if (at->getParent())
                continue;
            ::physx::PxArticulationSpatialTendon* tendon = at->getTendon();
            if (!tendon)
                continue;
            tendonPtr = tendon;
            arti = tendon->getArticulation();
        }
        if (arti && !arti->getScene() && complete)
        {
            const std::vector<InternalDatabase::Record>& records = db.getRecords();
            const size_t index = reinterpret_cast<size_t>(arti->userData);
            const InternalArticulation* pending =
                index < records.size() && records[index].mType == omni::physx::ePTArticulation ?
                    reinterpret_cast<const InternalArticulation*>(records[index].mInternalPtr) : nullptr;
            const PxScene* intendedScene = pending && pending->mPhysxScene ?
                                              pending->mPhysxScene->getScene() : nullptr;
            // A pending insertion in another scene must not disable this scene's cache.
            if (!intendedScene || intendedScene == scene)
                *complete = false;
        }
        if (!arti || arti->getScene() != scene)
            continue; // read each articulation through its owning scene's view

        std::unordered_map<const ::physx::PxArticulationReducedCoordinate*,
                           std::unordered_map<const void*, uint32_t>>::iterator idxIt =
            tendonIndexByArti.find(arti);
        if (idxIt == tendonIndexByArti.end())
        {
            std::unordered_map<const void*, uint32_t> byPtr;
            if (fixed)
            {
                const uint32_t n = arti->getNbFixedTendons();
                std::vector<::physx::PxArticulationFixedTendon*> buf(n);
                if (n)
                    arti->getFixedTendons(buf.data(), n);
                for (uint32_t i = 0; i < n; ++i)
                    byPtr[buf[i]] = i;
            }
            else
            {
                const uint32_t n = arti->getNbSpatialTendons();
                std::vector<::physx::PxArticulationSpatialTendon*> buf(n);
                if (n)
                    arti->getSpatialTendons(buf.data(), n);
                for (uint32_t i = 0; i < n; ++i)
                    byPtr[buf[i]] = i;
            }
            idxIt = tendonIndexByArti.emplace(arti, std::move(byPtr)).first;
        }
        const std::unordered_map<const void*, uint32_t>::const_iterator hit = idxIt->second.find(tendonPtr);
        if (hit == idxIt->second.end())
            continue; // a tendon its own articulation does not list: nothing addressable to read

        std::unordered_map<::physx::PxArticulationReducedCoordinate*, uint32_t>::iterator it = artiIndex.find(arti);
        uint32_t vi;
        if (it == artiIndex.end())
        {
            vi = static_cast<uint32_t>(artis.size());
            artiIndex[arti] = vi;
            artis.push_back(arti);
        }
        else
        {
            vi = it->second;
        }
        std::string instance;
        if (rec.mInternalPtr)
        {
            if (fixed)
                instance = static_cast<const InternalTendonAxis*>(rec.mInternalPtr)->instanceName;
            else
                instance = static_cast<const InternalTendonAttachment*>(rec.mInternalPtr)->instanceName;
        }
        out.push_back({ rec.mKey, hit->second, vi, std::move(instance) });
    }
}

// Emit one fixed group per requested attribute: one row per tendon prim, every queried tendon of
// the scene stacked into one tensor.
//
// A fixed group rather than the joint read's array-per-prim shape because a tendon IS a prim here
// -- the root prim -- so one row per prim is the honest mapping and the cheaper one. The schema
// does allow several roots on one prim (multi-apply, distinct instance names), which shows up as
// that prim's key repeating across consecutive rows; the rows are still correct and correctly
// ordered, they just cannot be told apart by key alone.
bool buildTendonState(ReadSession& s,
                      IPhysicsSource& source,
                      PxScene* scene,
                      bool fixed,
                      const std::vector<std::string>& names)
{
    std::vector<std::string> wanted;
    const bool wantInstance = std::any_of(names.begin(), names.end(), [](const std::string& name) {
        return name == omni::physx::OvxAttr::kTendonInstance;
    });
    for (const std::string& name : names)
        if (findTendonAttribute(name, fixed))
            wanted.push_back(name);
    if (wanted.empty() && !wantInstance)
        return true;

    // Before the enumeration cache is even consulted: an unready scene should leave no trace, and a
    // walk recorded against this epoch would be cached under a readiness that has not happened yet.
    if (directGpuPartitionUnready(scene))
    {
        if (!s.attributeResults.empty())
        {
            std::vector<TendonRec> tendons;
            std::vector<PxArticulationReducedCoordinate*> articulations;
            enumerateTendons(scene, fixed, tendons, articulations);
            if (std::any_of(tendons.begin(), tendons.end(),
                            [&](const TendonRec& tendon) { return s.selection.admits(tendon.key); }))
            {
                std::vector<std::string> omitNames = wanted;
                if (wantInstance)
                    omitNames.emplace_back(omni::physx::OvxAttr::kTendonInstance);
                s.omit(omitNames, kOvxReadOmissionNotReady);
            }
        }
        return true;
    }

    // operator[], deliberately: the inserted entry is what caches the answer, INCLUDING an empty
    // one. Looking up first and skipping the insert on a miss would re-walk the database on every
    // read of a tendonless scene; looking up first and inserting anyway just pays two lookups. The
    // insert is bounded and freed -- one entry per live scene per kind, purged by
    // purgeDeadSceneEntries above -- and it happens only for a scene whose read actually asked for
    // a tendon attribute, since the early-out above returns first.
    // The shared accessor holds the epoch gate now, so the write derives this set the same way.
    const uint64_t dbEpochBefore = (fixed ? g_fixedTendonReadCache[scene] : g_spatialTendonReadCache[scene]).dbEpoch;
    TendonReadCacheEntry& tc = ovx::tendonCacheEntry(scene, fixed);
    const bool enumCached = tc.dbEpoch == dbEpochBefore && tc.dbEpoch != 0;
    // Held by reference, and enumerated in place on a miss. A hit is the whole point of the cache,
    // and copying the vectors out would put an O(tendons) copy back on exactly the path the cache
    // exists to make free.
    const std::vector<TendonRec>& tendons = tc.tendons;
    const std::vector<::physx::PxArticulationReducedCoordinate*>& artis = tc.artis;
    if (tendons.empty())
        return true;

    const int numTendons = static_cast<int>(tendons.size());
    const char* kindName = fixed ? "fixed" : "spatial";
    auto warnNoTendonColumn = [&](const char* reason)
    {
        CARB_LOG_WARN_ONCE("ovphysx read: %d %s tendon(s) not sourced from the tensor backend (%s); "
                           "their property columns are omitted.",
                           numTendons, kindName, reason);
    };

    const bool gpu = scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API);
    // tendonInstance is host-resident on either device, so it waits here. A DirectGPU read of only
    // that column has no device plan; one that also asks for a numeric property still holds the plan below.
    if ((wantInstance || !gpu) &&
        !s.hostReady(gpu ? "host-resident tendon columns" : "columns of a CPU scene", scene))
        return false;

    omni::physx::tensors::SimulationBackend* backend = omni::physx::tensors::GetSimulationBackend();
    if (!backend)
    {
        warnNoTendonColumn("no tensor backend");
        return false;
    }

    PxCudaContextManager* ctxMgr = nullptr;
    std::unique_ptr<PxScopedCudaLock> cudaLock;
    const QueryDeviceBuffers::Key heldKey{ scene, nullptr,
                                           QueryDeviceBuffers::kReadTendonColumns | (fixed ? 1u : 0u) };
    if (gpu)
    {
        ctxMgr = scene->getCudaContextManager();
        if (!ctxMgr || !ctxMgr->getCudaContext())
        {
            warnNoTendonColumn("no CUDA context");
            return false;
        }
        cudaLock = std::make_unique<PxScopedCudaLock>(*ctxMgr);
        // A captured read follows one outside the capture, which built the view it reads: building one allocates.
        // A token-only read has no device columns, so it does not need that plan.
        if (!wanted.empty() && s.caller.capturing &&
            (!(s.queryBuffers && s.queryBuffers->parked(heldKey)) ||
             !capturedSceneViewCurrent(scene, CapturedSuperset::eArticulation)))
        {
            s.refuse(kCaptureNeedsHeldPlan);
            return false;
        }
    }

    // The same cached superset view the joint path reads, resolved by the same helper: the records
    // below name superset rows, so they are addressable only for the view build that numbered them.
    ArticulationViewBinding binding;
    if (!acquireArticulationBinding(backend, scene, gpu, artis, binding, nullptr, 0, false,
                                    enumCached ? tc.generation : 0, s.caller.capturing))
    {
        warnNoTendonColumn("superset articulation view unavailable");
        return false;
    }
    omni::physx::tensors::GpuArticulationView* gpuAv = binding.gpuAv;
    omni::physx::tensors::CpuArticulationView* cpuAv = binding.cpuAv;
    const int devOrd = binding.devOrd;
    const uint64_t viewGeneration = binding.generation;
    // Pointer, not a reference -- see buildJointState: the warm-read skip leaves this null, and it is
    // dereferenced only where the records are rebuilt.
    const std::vector<uint32_t>* const localToRowPtr = binding.resolvedLocalToRow;

    // Records and canonical prim handles: attribute-independent, so derived once and cached with
    // the view build they name.
    // Same reasoning as enumCached: generation is the sentinel (a fresh entry holds 0, which
    // viewGeneration != 0 already excludes), and recs cannot be empty here anyway -- the tendon set
    // is non-empty by the early-out above and this builds one record per tendon.
    const bool recsCached = enumCached && tc.generation == viewGeneration && viewGeneration != 0;
    if (!recsCached)
    {
        tc.recs.clear();
        tc.keys.clear();
        tc.handles.clear();
        tc.recs.reserve(tendons.size());
        tc.keys.reserve(tendons.size());
        const std::vector<uint32_t>& localToRow = *localToRowPtr;
        for (const TendonRec& tr : tendons)
        {
            omni::physx::tensors::ArticulationTendonOvStageRecord r;
            r.viewArtiIdx = localToRow[tr.viewArtiIdx];
            r.tendonIdx = tr.tendonIdx;
            tc.recs.push_back(r);
            tc.keys.push_back(tr.key);
        }
        omni::physics::ovstage::canonicalisePathHandles(source, tc.keys.data(), tc.keys.size(), tc.handles,
                                                        nullptr);
        // Last, deliberately: everything above has to have completed for the entry to be claimable,
        // and generation is what claims it. A build that bailed part-way leaves it retired.
        tc.generation = viewGeneration;
        // A fresh content version for the rebuilt records; the device upload keys on this, not on the
        // generation, so it re-uploads whenever the record content changes (see TendonReadCacheEntry).
        tc.recsVersion = ovx::mintRecordContentVersion();
    }
    // A prim-set selection emits only the tendons it admits. A tendon read is a FIXED group (one row per
    // tendon), so the filtered rows must be gathered compacted: build filtered records/keys/handles and a
    // fresh device-upload version, never mutating the shared TendonReadCacheEntry (REQ-READ-SELECT-001
    // AC-5). Unselected reads keep the zero-copy cache path below.
    std::vector<omni::physx::tensors::ArticulationTendonOvStageRecord> selRecs;
    std::vector<ObjectKey> selKeys;
    std::vector<ovx_primpath_t> selHandles;
    std::vector<size_t> kept;
    const std::vector<omni::physx::tensors::ArticulationTendonOvStageRecord>* recsP = &tc.recs;
    const std::vector<ObjectKey>* keysP = &tc.keys;
    const std::vector<ovx_primpath_t>* handlesP = &tc.handles;
    uint64_t recsUploadVersion = tc.recsVersion;
    if (s.selection.active())
    {
        const bool haveHandlesSel = tc.handles.size() == tc.keys.size();
        kept = selectedIndices(s.selection, tc.keys);
        selRecs = gatherByIndices(tc.recs, kept);
        selKeys = gatherByIndices(tc.keys, kept);
        if (haveHandlesSel)
            selHandles = gatherByIndices(tc.handles, kept);
        if (selKeys.empty())
            return true; // none of this scene's tendons are in the selection
        recsP = &selRecs;
        keysP = &selKeys;
        handlesP = &selHandles;
        recsUploadVersion = ovx::mintRecordContentVersion(); // filtered records differ from the cached set
    }

    // By reference, as above: on a hit this is the entire body of work the cache saves.
    const std::vector<omni::physx::tensors::ArticulationTendonOvStageRecord>& recs = *recsP;
    const std::vector<ObjectKey>& keys = *keysP;
    const std::vector<ovx_primpath_t>& handles = *handlesP;
    const uint32_t numOut = static_cast<uint32_t>(recs.size());
    const std::vector<ovx_primpath_t>* canonicalHandles = handles.size() == keys.size() ? &handles : nullptr;

    // GPU: every numeric property is one span of a buffer the query holds (ADR-0055), headed by the record list
    // those properties share, which is uploaded only when its content changes: the cache's content version, or the
    // records themselves for a selection's compacted list. FIXED and SPATIAL hold separate buffers. tendonInstance
    // is built from tc.tendons and is not one of these columns, so a token-only read leaves devColumns empty and
    // does not hold a buffer.
    using RecordColumn = omni::physx::tensors::GpuArticulationView::OvStageRecordReadColumn;
    using RecordRead = omni::physx::tensors::GpuArticulationView::OvStageRecordRead;
    std::vector<RecordColumn> devColumns;
    size_t held = SIZE_MAX;
    if (gpu)
    {
        std::vector<size_t> devFloats;
        for (const std::string& name : wanted)
        {
            const TendonAttributeRow* row = findTendonAttribute(name, fixed);
            if (!row)
                continue;
            RecordColumn column;
            column.kind = fixed ? RecordRead::eFixedTendon : RecordRead::eSpatialTendon;
            column.tendonProperty = row->prop;
            devColumns.push_back(column);
            devFloats.push_back(size_t(numOut) * omni::physx::tensors::tendonPropertyComponents(row->prop));
        }
        if (!devColumns.empty())
        {
            held = holdRecordRead(s, ctxMgr, heldKey, gpuAv, viewGeneration, recs.data(), numOut,
                                  sizeof(omni::physx::tensors::ArticulationTendonOvStageRecord),
                                  s.selection.active() ? 0 : recsUploadVersion, devColumns, devFloats);
            if (held == SIZE_MAX)
            {
                if (!s.refused)
                    warnNoTendonColumn("device read buffers unavailable");
                return false;
            }
        }
    }

    // Every attribute covers the same prim set, so the list is built once and shared -- releasing a
    // group drops its claim rather than destroying the list (see ovxReleaseGroup).
    ovx_primpath_list_t sharedList = OVX_INVALID_PRIMPATH_LIST;
    bool ok = true;
    size_t devColumn = 0;
    for (const std::string& name : names)
    {
        if (name == omni::physx::OvxAttr::kTendonInstance)
        {
            ovx_path_dictionary_t* dict = sourceDictionary(source);
            if (!dict)
            {
                warnNoTendonColumn("tendon instance tokens unavailable");
                return false;
            }
            std::vector<uint64_t> tokens;
            tokens.reserve(numOut);
            auto pushInstance = [&](const TendonRec& tendon) -> bool {
                if (tendon.instance.empty())
                    return false;
                const ovx_token_t token = internToken(dict, tendon.instance);
                if (token == OVX_INVALID_TOKEN)
                    return false;
                tokens.push_back(token.raw_id);
                return true;
            };
            bool instancesOk = true;
            if (s.selection.active())
            {
                if (kept.size() != numOut)
                    instancesOk = false;
                for (size_t index = 0; instancesOk && index < kept.size(); ++index)
                {
                    if (kept[index] >= tc.tendons.size() || !pushInstance(tc.tendons[kept[index]]))
                        instancesOk = false;
                }
            }
            else if (tc.tendons.size() != numOut)
                instancesOk = false;
            else
            {
                for (const TendonRec& tendon : tc.tendons)
                {
                    if (!pushInstance(tendon))
                    {
                        instancesOk = false;
                        break;
                    }
                }
            }
            if (!instancesOk)
            {
                warnNoTendonColumn("tendon instance tokens unavailable");
                return false;
            }
            GroupStore instanceGroup;
            instanceGroup.dtype = DLDataType{ kDLUInt, 64, 1 };
            instanceGroup.u64s = std::move(tokens);
            if (!finalizeGroup(s, source, std::move(instanceGroup), name, keys, static_cast<int64_t>(numOut), 1,
                               canonicalHandles, &sharedList))
                return false;
            continue;
        }
        const TendonAttributeRow* row = findTendonAttribute(name, fixed);
        if (!row)
            continue;
        const uint32_t comp = omni::physx::tensors::tendonPropertyComponents(row->prop);
        const size_t floats = size_t(numOut) * comp;

        GroupStore g;
        g.isArray = false;
        g.deviceOrdinal = gpu ? devOrd : -1;
        g.ctxMgr = gpu ? ctxMgr : nullptr;

        bool got = false;
        if (gpu)
        {
            // Its span of the held buffer, gathered once every builder has planned.
            if (devColumn >= devColumns.size())
            {
                ok = false;
                break;
            }
            g.deviceData = devColumns[devColumn++].dst;
            g.held = held;
            got = true;
        }
        else
        {
            g.floats.resize(floats);
            omni::physics::tensors::TensorDesc td;
            td.device = -1;
            td.dtype = omni::physics::tensors::TensorDataType::eFloat32;
            td.numDims = 1;
            td.dims[0] = static_cast<int64_t>(floats);
            td.data = g.floats.data();
            got = fixed ? cpuAv->getFixedTendonPropertiesOvStage(recs.data(), numOut, row->prop, &td) :
                          cpuAv->getSpatialTendonPropertiesOvStage(recs.data(), numOut, row->prop, &td);
            if (!got)
            {
                ok = false;
                break;
            }
        }

        if (!finalizeGroup(s, source, std::move(g), name, keys, static_cast<int64_t>(numOut),
                           static_cast<int64_t>(comp), canonicalHandles, &sharedList))
        {
            ok = false;
            break;
        }
    }

    return ok;
}

void buildTendonGroups(ReadSession& s,
                       IPhysicsSource& source, AttachedStage& as,
                       bool fixed,
                       const std::vector<std::string>& names)
{
    const std::vector<PxScene*> scenes = allPhysicsScenes(as);
    // Both kinds, not just the one being read: a workload that only ever reads fixed tendons would
    // otherwise never reach the call that frees the spatial cache's dead entries.
    purgeDeadSceneEntries(g_fixedTendonReadCache, scenes);
    purgeDeadSceneEntries(g_spatialTendonReadCache, scenes);

    // Flagged HERE rather than at each failure inside buildTendonState, and for a reason worth
    // stating: of its five `return false` exits only three go through warnNoTendonColumn -- the
    // other two are a device memAlloc and a memcpyHtoD, which fail under memory pressure with no
    // warning at all. Flagging at the group level covers all five, which is also what
    // buildJointStateGroups does with warnArticulationJointBackend.
    //
    // Without this the read reported kOvxReadStatusEndOfIteration on a backend failure -- success,
    // with the tendon columns simply absent -- which is exactly the short-answer-as-success the
    // "a read that cannot produce a column fails" contract exists to prevent.
    const size_t firstTendonGroup = s.groups.size();
    for (PxScene* scene : scenes)
    {
        if (!buildTendonState(s, source, scene, fixed, names))
        {
            // No partial answer across scenes: withdraw what earlier scenes published. Device
            // buffers stay with the read and are released by ovxReleaseRead.
            rollbackGroups(s, firstTendonGroup);
            s.backendFailed = true;
            return;
        }
    }
}

// ----------------------------------------------------------------------------
// Vehicle wheels (per-wheel world transform — a fixed group)
// ----------------------------------------------------------------------------

using VehicleView = omni::physx::tensors::BaseVehicleView;
using VehicleDtype = omni::physics::tensors::TensorDataType;

struct VehicleDriveAttribute
{
    const char* name;
    VehicleView::DriveState component;
};

constexpr VehicleDriveAttribute kVehicleDriveAttrs[] = {
#include "generated/kVehicleDriveAttrs.inc"
};

struct VehicleWheelAttribute
{
    const char* name;
    VehicleView::WheelState component;
};

constexpr VehicleWheelAttribute kVehicleWheelStateAttrs[] = {
#include "generated/kVehicleWheelStateAttrs.inc"
};

const VehicleDriveAttribute* vehicleDriveAttribute(const std::string& name)
{
    for (const VehicleDriveAttribute& row : kVehicleDriveAttrs)
        if (name == row.name)
            return &row;
    return nullptr;
}

const VehicleWheelAttribute* vehicleWheelAttribute(const std::string& name)
{
    for (const VehicleWheelAttribute& row : kVehicleWheelStateAttrs)
        if (name == row.name)
            return &row;
    return nullptr;
}

bool isVehicleWheelPose(const std::string& name)
{
    return name == omni::physx::OvxAttr::kPosition || name == omni::physx::OvxAttr::kOrientation;
}

// Storage and DLTensor dtype agree before the typed backend fills a column.
void prepareVehicleColumn(GroupStore& group, omni::physics::tensors::TensorDesc& tensor,
                          size_t count, VehicleDtype dtype)
{
    tensor.device = -1;
    tensor.dtype = dtype;
    tensor.numDims = 1;
    tensor.dims[0] = static_cast<int>(count);
    if (dtype == VehicleDtype::eInt32)
    {
        group.ints.resize(count);
        group.dtype = { kDLInt, 32, 1 };
        tensor.data = group.ints.data();
    }
    else if (dtype == VehicleDtype::eUint8)
    {
        group.bytes.resize(count);
        group.dtype = { kDLUInt, 8, 1 };
        tensor.data = group.bytes.data();
    }
    else if (dtype == VehicleDtype::eUint64)
    {
        group.u64s.resize(count);
        group.dtype = { kDLUInt, 64, 1 };
        tensor.data = group.u64s.data();
    }
    else
    {
        group.floats.resize(count);
        tensor.data = group.floats.data();
    }
}

// Which of a vehicle's wheels become rows, and the prim each maps to. One definition, shared by the
// read (which numbers rows off the vehicle view's entries) and by discovery (which needs only the
// keys), so the two cannot disagree about what a wheel row is.
template <typename Fn>
void forEachVehicleWheelRow(InternalVehicle& veh, Fn&& fn)
{
    const size_t numEntries = veh.mWheelTransformManagementEntries.size();
    for (size_t j = 0; j < numEntries; ++j)
    {
        // A detached wheel has no pose to report: removeWheelAttachment also deletes the PhysX
        // shapes mapped to it and disables the wheel in the vehicle SDK.
        if (j >= veh.mWheelAttachments.size() || !veh.mWheelAttachments[j])
            continue;
        fn(static_cast<uint32_t>(j), veh.mWheelTransformManagementEntries[j].wheelRootKey);
    }
}

// kOvxActive for a vehicle is a property of its chassis actor: the wheels are not solver bodies, so
// the only thing that can be reported as moving or not is the body they hang off.
bool vehicleActorInScope(PxRigidDynamic& actor, uint32_t scope, const ActiveActorSet& activeSet)
{
    if (scope != omni::physx::kOvxActive)
        return true;
    if (activeSet.sceneReports(actor.getScene()))
        return activeSet.isActive(reinterpret_cast<size_t>(actor.userData)); // its own record index
    return !actor.isSleeping();
}

// What a vehicle-wheel read derives before it can gather, cached per scene so a steady stepping loop
// derives it once instead of once per read.
//
// Two validators, like the joint and tendon caches, but for different reasons than theirs:
//
//   setEpoch    is InternalScene::mVehicleSetEpoch, and covers the records, the keys and the
//               interned handles alike -- the rows index mVehicles, and that epoch is what moves
//               when mVehicles is renumbered or a wheel is retired. It has to be that epoch and not
//               the object-lifetime one the other caches use, because enable/disable and
//               wheel-attachment removal both do so without touching the object database.
//   generation  covers what setEpoch structurally cannot: it is PER SCENE and restarts at 1 for a
//               fresh InternalScene, while this cache is keyed by PxScene* -- an address the backend
//               documents as recyclable. Detach, reattach onto the same address with the same
//               vehicle count, and the epochs match while the records name the previous stage's
//               prims. The backend's generation is process-wide and monotonic precisely so a
//               consumer can rule that out.
// VehicleReadCacheEntry lives in OvxPhysicsShared.h: the write scatters wheel controls through the
// same records, so one definition keeps the two directions naming the same wheels. The storage and
// the walk stay here.
std::unordered_map<const PxScene*, VehicleReadCacheEntry> g_vehicleReadCache;

} // namespace (reopened below)

namespace omni::physx::ovx
{
VehicleReadCacheEntry* refreshVehicleCache(IPhysicsSource& source,
                                         ::physx::PxScene* scene,
                                         omni::physx::tensors::BaseVehicleView** outView)
{
    if (outView)
        *outView = nullptr;
    InternalScene* internalScene = internalSceneOf(scene);
    if (!internalScene)
        return nullptr;
    if (internalScene->mVehicles.empty())
    {
        // No vehicle view is needed for an empty scene, including DirectGPU scenes where a CPU
        // scene view is intentionally unavailable. Clear a previously populated enumeration too.
        VehicleReadCacheEntry& empty = g_vehicleReadCache[scene];
        empty = VehicleReadCacheEntry{};
        empty.setEpoch = internalScene->mVehicleSetEpoch;
        return &empty;
    }
    omni::physx::tensors::SimulationBackend* backend = omni::physx::tensors::GetSimulationBackend();
    uint64_t generation = 0;
    omni::physx::tensors::CpuSimulationView* sv =
        backend ? backend->acquireCpuSceneView(scene, &generation) : nullptr;
    if (!sv)
        return nullptr;
    omni::physx::tensors::BaseVehicleView* vv = sv->vehicleView(*internalScene);
    const uint64_t setEpoch = internalScene->mVehicleSetEpoch;
    VehicleReadCacheEntry& vc = g_vehicleReadCache[scene];
    if (vc.setEpoch != setEpoch || vc.generation != generation)
    {
        // Build separately so an allocation failure cannot leave a partially refreshed entry.
        VehicleReadCacheEntry next;
        if (vv)
        {
            // A row's existence is structural, independent of its per-step transform validity.
            const std::vector<omni::physx::tensors::VehicleEntry>& entries = vv->getEntries();
            std::unordered_map<const InternalVehicle*, ObjectKey> vehicleKeys;
            for (const InternalDatabase::Record& record : internalScene->getAttachedStage().getInternalPhysXDatabase().getRecords())
                if (record.mType == omni::physx::ePTVehicle && record.mInternalPtr)
                    vehicleKeys.emplace(static_cast<const InternalVehicle*>(record.mInternalPtr), record.mKey);
            for (uint32_t i = 0; i < entries.size(); ++i)
            {
                const auto key = vehicleKeys.find(entries[i].vehicle);
                if (key == vehicleKeys.end())
                    return nullptr;
                next.vehicleKeys.push_back(key->second);
                forEachVehicleWheelRow(*entries[i].vehicle,
                                       [&](uint32_t wheelIdx, const ObjectKey& key)
                                       {
                                           omni::physx::tensors::VehicleWheelOvStageRecord r;
                                           r.viewVehicleIdx = i;
                                           r.wheelIdx = wheelIdx;
                                           next.recs.push_back(r);
                                           next.keys.push_back(key);
                                       });
            }
            omni::physics::ovstage::canonicalisePathHandles(source, next.keys.data(), next.keys.size(),
                                                            next.handles, nullptr);
            omni::physics::ovstage::canonicalisePathHandles(source, next.vehicleKeys.data(), next.vehicleKeys.size(),
                                                            next.vehicleHandles, nullptr);
        }
        // vehicleView returns null exactly when its rebuilt view has no entries. Publish that empty
        // enumeration too, including after the last vehicle is removed from a previously warm scene.
        next.setEpoch = setEpoch;
        next.generation = generation;
        vc = std::move(next);
    }
    if (outView)
        *outView = vv;
    return &vc;
}

VehicleReadCacheEntry* vehicleCacheEntry(const ::physx::PxScene* scene)
{
    const std::unordered_map<const PxScene*, VehicleReadCacheEntry>::iterator it =
        g_vehicleReadCache.find(scene);
    return it == g_vehicleReadCache.end() ? nullptr : &it->second;
}
} // namespace omni::physx::ovx

namespace
{

// Emit one fixed group per requested attribute: one row per wheel prim, every wheel of the scene
// stacked into one tensor, sourced from the scene's vehicle view.
void buildVehicleWheelState(ReadSession& s,
                            IPhysicsSource& source,
                            PxScene* scene,
                            InternalScene& internalScene,
                            uint32_t scope,
                            const ActiveActorSet& activeSet,
                            const std::vector<std::string>& wanted)
{
    // Every backend failure below funnels through here, which is why the session is flagged here
    // rather than at each early return: nothing reads this function's outcome, so an unflagged
    // failure would let ovxFetchReadNext report end-of-iteration -- telling the caller it saw
    // everything while the columns are missing. Same reasoning as emitRigidBodyColumns' warnNoColumn.
    auto warnNoVehicleColumn = [&](const char* reason)
    {
        CARB_LOG_WARN_ONCE("ovphysx read: vehicle wheels not sourced from the tensor backend (%s); "
                           "their transform columns are omitted.",
                           reason);
        s.backendFailed = true;
    };

    // The CPU scene view unconditionally, with no device branch anywhere below: a vehicle cannot be
    // attached to a DirectGPU scene at all -- its suspension and sticky-tire constraints are custom
    // PxConstraints with a CPU solver-prep function, which PhysX refuses there -- so the scene this
    // runs on is never one acquireSceneView would serve.
    omni::physx::tensors::BaseVehicleView* vv = nullptr;
    VehicleReadCacheEntry* cached = refreshVehicleCache(source, scene, &vv);
    if (!cached)
    {
        warnNoVehicleColumn("no host scene view");
        return;
    }
    if (!vv)
        return; // no vehicles in this scene -- not a failure
    VehicleReadCacheEntry& vc = *cached;

    // kOvxActive is a per-step property; a prim-set selection is a per-read filter. Either narrows the
    // cached rows here rather than re-deriving them, and neither mutates the shared VehicleReadCacheEntry
    // (REQ-READ-SELECT-001 AC-5): the handles come out by gather, which keeps the expensive half --
    // interning a key -- on the cache-miss path even for an active-only or selected read.
    const bool filterActive = (scope == omni::physx::kOvxActive);
    const bool filtered = filterActive || s.selection.active();
    std::vector<omni::physx::tensors::VehicleWheelOvStageRecord> subRecs;
    std::vector<ObjectKey> subKeys;
    std::vector<ovx_primpath_t> subHandles;
    if (filtered)
    {
        std::vector<bool> inScope;
        if (filterActive)
        {
            const std::vector<omni::physx::tensors::VehicleEntry>& entries = vv->getEntries();
            inScope.assign(entries.size(), false);
            for (size_t i = 0; i < entries.size(); ++i)
                inScope[i] = vehicleActorInScope(*entries[i].actor, scope, activeSet);
        }
        const bool haveHandles = vc.handles.size() == vc.keys.size();
        for (size_t i = 0; i < vc.recs.size(); ++i)
        {
            if (filterActive && !inScope[vc.recs[i].viewVehicleIdx])
                continue;
            if (s.selection.active() && !s.selection.admits(vc.keys[i]))
                continue;
            subRecs.push_back(vc.recs[i]);
            subKeys.push_back(vc.keys[i]);
            if (haveHandles)
                subHandles.push_back(vc.handles[i]);
        }
    }
    const std::vector<omni::physx::tensors::VehicleWheelOvStageRecord>& recs = filtered ? subRecs : vc.recs;
    const std::vector<ObjectKey>& keys = filtered ? subKeys : vc.keys;
    const std::vector<ovx_primpath_t>& handles = filtered ? subHandles : vc.handles;
    const uint32_t numOut = static_cast<uint32_t>(recs.size());
    if (numOut == 0)
        return;
    const std::vector<ovx_primpath_t>* canonicalHandles = handles.size() == keys.size() ? &handles : nullptr;

    // Both attributes cover the same prim set, so the list is built once and shared -- releasing a
    // group drops its claim rather than destroying the list (see ovxReleaseGroup).
    ovx_primpath_list_t sharedList = OVX_INVALID_PRIMPATH_LIST;

    // Both columns fall out of ONE composition per wheel -- getGlobalPose, getCMassLocalPose and either the
    // shape's local pose or the vehicle SDK's, yielding a single PxTransform carrying the position AND the
    // orientation. Filled here in one call; emitted by the loop below in `wanted` order. Only above one
    // column: a single-column read already composes exactly once.
    std::vector<GroupStore> wheelGroups;
    if (wanted.size() > 1)
    {
        wheelGroups.resize(wanted.size());
        std::vector<omni::physics::tensors::TensorDesc> descs(wanted.size());
        std::vector<omni::physx::tensors::BaseVehicleView::WheelTransformColumn> columns(wanted.size());
        for (size_t k = 0; k < wanted.size(); ++k)
        {
            const omni::physx::tensors::VehicleWheelComponent component =
                (wanted[k] == omni::physx::OvxAttr::kOrientation) ?
                    omni::physx::tensors::VehicleWheelComponent::eOrientation :
                    omni::physx::tensors::VehicleWheelComponent::ePosition;
            const size_t floats = size_t(numOut) * omni::physx::tensors::vehicleWheelComponents(component);
            wheelGroups[k].isArray = false;
            wheelGroups[k].floats.resize(floats);
            descs[k].device = -1;
            descs[k].dtype = omni::physics::tensors::TensorDataType::eFloat32;
            descs[k].numDims = 1;
            descs[k].dims[0] = static_cast<int64_t>(floats);
            descs[k].data = wheelGroups[k].floats.data();
            columns[k].component = component;
            columns[k].dst = &descs[k];
        }
        if (!vv->getWheelTransformColumnsOvStage(internalScene, recs.data(), numOut, columns.data(),
                                                 static_cast<uint32_t>(wanted.size())))
        {
            warnNoVehicleColumn("wheel transform gather failed");
            return;
        }
    }

    size_t wheelSlot = 0;
    for (const std::string& name : wanted)
    {
        const size_t slot = wheelSlot++;
        const omni::physx::tensors::VehicleWheelComponent component =
            (name == omni::physx::OvxAttr::kOrientation) ? omni::physx::tensors::VehicleWheelComponent::eOrientation :
                                                           omni::physx::tensors::VehicleWheelComponent::ePosition;
        const uint32_t comp = omni::physx::tensors::vehicleWheelComponents(component);
        const size_t floats = size_t(numOut) * comp;

        // Filled by the set call above; emitted here so group order still follows `wanted`.
        if (!wheelGroups.empty())
        {
            if (!finalizeGroup(s, source, std::move(wheelGroups[slot]), name, keys,
                               static_cast<int64_t>(numOut), static_cast<int64_t>(comp), canonicalHandles,
                               &sharedList))
            {
                warnNoVehicleColumn("group emit failed");
                return;
            }
            continue;
        }

        GroupStore g;
        g.isArray = false;
        g.floats.resize(floats);
        omni::physics::tensors::TensorDesc td;
        td.device = -1;
        td.dtype = omni::physics::tensors::TensorDataType::eFloat32;
        td.numDims = 1;
        td.dims[0] = static_cast<int64_t>(floats);
        td.data = g.floats.data();
        if (!vv->getWheelTransformsOvStage(internalScene, recs.data(), numOut, component, &td))
        {
            warnNoVehicleColumn("wheel transform gather failed");
            return;
        }

        if (!finalizeGroup(s, source, std::move(g), name, keys, static_cast<int64_t>(numOut),
                           static_cast<int64_t>(comp), canonicalHandles, &sharedList))
        {
            warnNoVehicleColumn("group emit failed");
            return;
        }
    }
}

void buildVehicleDriveState(ReadSession& s, IPhysicsSource& source, PxScene* scene,
                            InternalScene& internalScene, uint32_t scope,
                            const ActiveActorSet& activeSet,
                            const std::vector<std::string>& names)
{
    VehicleView* view = nullptr;
    VehicleReadCacheEntry* cache = refreshVehicleCache(source, scene, &view);
    if (!cache)
    {
        s.backendFailed = true;
        return;
    }
    if (!view)
        return;
    const std::vector<omni::physx::tensors::VehicleEntry>& entries = view->getEntries();

    // Shared control state and engine-only telemetry have different applicability.
    for (bool engineOnly : { false, true })
    {
        std::vector<const VehicleDriveAttribute*> wanted;
        for (const std::string& name : names)
        {
            const VehicleDriveAttribute* row = vehicleDriveAttribute(name);
            if (row && VehicleView::driveStateColumnInfo(row->component).engineOnly == engineOnly)
                wanted.push_back(row);
        }
        if (wanted.empty())
            continue;
        std::vector<uint32_t> records;
        std::vector<ObjectKey> keys;
        std::vector<ovx_primpath_t> handles;
        for (size_t i = 0; i < cache->vehicleKeys.size(); ++i)
        {
            const uint32_t row = static_cast<uint32_t>(i);
            const omni::physx::tensors::VehicleEntry& entry = entries[row];
            if (!vehicleActorInScope(*entry.actor, scope, activeSet) ||
                (s.selection.active() && !s.selection.admits(cache->vehicleKeys[i])))
                continue;
            if (engineOnly ? !entry.vehicle->hasEngineDrive() : !entry.vehicle->hasDrive())
            {
                for (const VehicleDriveAttribute* attribute : wanted)
                    s.omit(attribute->name, omni::physx::kOvxReadOmissionUnsupportedConfiguration);
                continue;
            }
            records.push_back(row);
            keys.push_back(cache->vehicleKeys[i]);
            if (cache->vehicleHandles.size() == cache->vehicleKeys.size())
                handles.push_back(cache->vehicleHandles[i]);
        }
        if (records.empty())
            continue;
        std::vector<GroupStore> groups(wanted.size());
        std::vector<omni::physics::tensors::TensorDesc> tensors(wanted.size());
        std::vector<VehicleView::DriveStateColumn> columns(wanted.size());
        for (size_t i = 0; i < wanted.size(); ++i)
        {
            const VehicleView::StateColumnInfo info = VehicleView::driveStateColumnInfo(wanted[i]->component);
            prepareVehicleColumn(groups[i], tensors[i], records.size() * info.width, info.dtype);
            columns[i] = { wanted[i]->component, &tensors[i] };
        }
        if (!view->getDriveStateColumnsOvStage(internalScene, records.data(),
                                              static_cast<uint32_t>(records.size()), columns.data(),
                                              static_cast<uint32_t>(columns.size())))
        {
            s.backendFailed = true;
            return;
        }
        ovx_primpath_list_t sharedList = OVX_INVALID_PRIMPATH_LIST;
        for (size_t i = 0; i < wanted.size(); ++i)
            if (!finalizeGroup(s, source, std::move(groups[i]), wanted[i]->name, keys,
                               static_cast<int64_t>(records.size()),
                               VehicleView::driveStateColumnInfo(wanted[i]->component).width, &handles, &sharedList))
            {
                s.backendFailed = true;
                return;
            }
    }
}

// Only the exact attachment's live registry can translate private IDs to public paths.
bool vehicleGroundPaths(IPhysicsSource& source, AttachedStage& owner, std::vector<uint64_t>& ids)
{
    std::vector<ObjectKey> keys;
    std::vector<size_t> rows;
    for (size_t i = 0; i < ids.size(); ++i)
    {
        const ObjectKey key = omni::physx::attachmentLookup::keyForObject(&owner, ids[i]);
        if (key.valid() && owner.isKeyLive(key))
        {
            keys.push_back(key);
            rows.push_back(i);
        }
        ids[i] = OVX_INVALID_PRIMPATH.raw_id;
    }
    if (keys.empty())
        return true;
    std::vector<ovx_primpath_t> handles;
    if (!omni::physics::ovstage::canonicalisePathHandles(source, keys.data(), keys.size(), handles, nullptr) ||
        handles.size() != rows.size())
        return false;
    for (size_t i = 0; i < rows.size(); ++i)
        ids[rows[i]] = handles[i].raw_id;
    return true;
}

void buildVehicleWheelTelemetry(ReadSession& s, IPhysicsSource& source, PxScene* scene,
                                InternalScene& internalScene, uint32_t scope,
                                const ActiveActorSet& activeSet,
                                const std::vector<const VehicleWheelAttribute*>& wanted)
{
    if (wanted.empty())
        return;
    VehicleView* view = nullptr;
    VehicleReadCacheEntry* cache = refreshVehicleCache(source, scene, &view);
    if (!cache)
    {
        s.backendFailed = true;
        return;
    }
    if (!view)
        return;
    const std::vector<omni::physx::tensors::VehicleEntry>& entries = view->getEntries();
    std::vector<omni::physx::tensors::VehicleWheelOvStageRecord> records;
    std::vector<ObjectKey> keys;
    std::vector<ovx_primpath_t> handles;
    for (size_t i = 0; i < cache->recs.size(); ++i)
    {
        if (!vehicleActorInScope(*entries[cache->recs[i].viewVehicleIdx].actor, scope, activeSet) ||
            (s.selection.active() && !s.selection.admits(cache->keys[i])))
            continue;
        records.push_back(cache->recs[i]);
        keys.push_back(cache->keys[i]);
        if (cache->handles.size() == cache->keys.size())
            handles.push_back(cache->handles[i]);
    }
    if (records.empty())
        return;
    std::vector<GroupStore> groups(wanted.size());
    std::vector<omni::physics::tensors::TensorDesc> tensors(wanted.size());
    std::vector<VehicleView::WheelStateColumn> columns(wanted.size());
    for (size_t i = 0; i < wanted.size(); ++i)
    {
        const VehicleView::StateColumnInfo info = VehicleView::wheelStateColumnInfo(wanted[i]->component);
        prepareVehicleColumn(groups[i], tensors[i], records.size() * info.width, info.dtype);
        columns[i] = { wanted[i]->component, &tensors[i] };
    }
    if (!view->getWheelStateColumnsOvStage(internalScene, records.data(), static_cast<uint32_t>(records.size()),
                                          columns.data(), static_cast<uint32_t>(columns.size())))
    {
        s.backendFailed = true;
        return;
    }
    ovx_primpath_list_t sharedList = OVX_INVALID_PRIMPATH_LIST;
    for (size_t i = 0; i < wanted.size(); ++i)
    {
        const VehicleView::StateColumnInfo info = VehicleView::wheelStateColumnInfo(wanted[i]->component);
        if (info.dtype == VehicleDtype::eUint64 &&
            !vehicleGroundPaths(source, internalScene.getAttachedStage(), groups[i].u64s))
        {
            s.backendFailed = true;
            return;
        }
        if (!finalizeGroup(s, source, std::move(groups[i]), wanted[i]->name, keys,
                           static_cast<int64_t>(records.size()), info.width, &handles, &sharedList))
        {
            s.backendFailed = true;
            return;
        }
    }
}

void buildVehicleGroups(ReadSession& s, IPhysicsSource& source, AttachedStage& as,
                         uint32_t scope, const std::vector<std::string>& names, bool wheels)
{
    std::vector<std::string> poses;
    std::vector<const VehicleWheelAttribute*> telemetry;
    if (wheels)
        for (const std::string& name : names)
        {
            if (isVehicleWheelPose(name))
                poses.push_back(name);
            else if (const VehicleWheelAttribute* row = vehicleWheelAttribute(name))
                telemetry.push_back(row);
        }
    std::unordered_map<ovx_token_t, size_t> requestOrder;
    ovx_path_dictionary_t* dictionary = sourceDictionary(source);
    for (size_t i = 0; i < names.size(); ++i)
        requestOrder.emplace(internToken(dictionary, names[i]), i);
    const std::vector<ScenePair> scenes = allPhysicsScenesWithInternal(as);
    purgeDeadSceneEntries(g_vehicleReadCache, scenesOf(scenes));
    const ActiveActorSet activeSet =
        (scope == omni::physx::kOvxActive) ? collectActiveActors(as) : ActiveActorSet{};
    for (const ScenePair& sp : scenes)
    {
        const size_t firstGroup = s.groups.size();
        if (wheels)
        {
            if (!poses.empty())
                buildVehicleWheelState(s, source, sp.first, *sp.second, scope, activeSet, poses);
            buildVehicleWheelTelemetry(s, source, sp.first, *sp.second, scope, activeSet, telemetry);
        }
        else
            buildVehicleDriveState(s, source, sp.first, *sp.second, scope, activeSet, names);
        if (s.backendFailed)
            return;
        // Gathering batches by applicability; publication follows the request within each scene.
        std::stable_sort(s.groups.begin() + firstGroup, s.groups.end(),
                         [&](const GroupStore& a, const GroupStore& b)
                         { return requestOrder.at(a.attribute) < requestOrder.at(b.attribute); });
    }
}

// ----------------------------------------------------------------------------
// Deformable bodies (sim-mesh points / velocities — ONE array group per attribute)
// ----------------------------------------------------------------------------

// One kernel launch per attribute over every body, writing a device column the groups point into -- the shape
// the joint read uses (see finalizeArrayGroup's other call site) and the one REQ-READ-DEVICE-001 AC-2
// describes.
//
// The view it gathers through is the read's OWN (GpuPointSetReadView), not the tensor binding's
// GpuVolumeDeformableBodyView: the binding's view sets PxDeformableVolumeFlag::ePARTIALLY_KINEMATIC on every
// body it covers, and a read may not change how the solver behaves.

// The authored topology one deformable publishes: rest positions and element indices. Collected
// once per view build and held for the view's lifetime, because none of it can change without an
// object being created or retired -- which is what retires the cache entry.
//
// It is HOST data and stays host. Unlike points and velocities there is no device copy in the
// runtime to gather from: these are source-authored arrays, so the read emits kDLCPU columns and a
// consumer branches on device_type. That is REQ-READ-ATTRS-001 AC-8's rule, applied to the same
// situation it was written for -- an attribute whose source has no device copy is not a device
// column the read declined to produce.
// Int32 per SIMULATION element: a tetrahedral sim mesh names four nodes, a triangular one three. A function
// rather than a field on the struct below, since it is decided entirely by which deformable kind is read.
uint32_t simElementLanes(bool isVolume)
{
    return isVolume ? 4u : 3u;
}

struct DeformableTopology
{
    std::vector<float> restPoints; // 3 floats per node
    std::vector<int32_t> simIndices; // simElementLanes() int32 per element
    std::vector<int32_t> collIndices; // 4 int32 per tet; empty for surface bodies
};

// Which topology column is being talked about. File scope rather than local to the emit, because
// the collector below is keyed on it too.
enum class DeformableTopo
{
    eRestPoints,
    eSimIndices,
    eCollIndices
};

// Copy one array-valued attribute out of the source. Source-agnostic on purpose: this goes through
// IPhysicsSource rather than USD, so the read keeps working on any backend that can answer, and the
// buffer is released immediately rather than accumulating over reads (the interface's own note).
template <typename T>
bool copyArrayAttribute(IPhysicsSource& source,
                        ObjectKey key,
                        const char* attrName,
                        omni::physics::parse::BufferElemType expected,
                        uint32_t lanes,
                        std::vector<T>& out)
{
    using namespace omni::physics::parse;
    out.clear();
    if (!key.valid())
        return false;
    const TokenId token = source.internToken(attrName);
    const BufferHandle handle = source.getArrayAttribute(key, token, ReadTime{});
    if (!handle.valid() || handle.type != expected || handle.elemCount == 0)
    {
        source.releaseBuffer(handle);
        return false;
    }
    size_t byteCount = 0;
    const void* data = source.resolveBuffer(handle, byteCount);
    const size_t wanted = size_t(handle.elemCount) * lanes * sizeof(T);
    if (!data || byteCount < wanted)
    {
        source.releaseBuffer(handle);
        return false;
    }
    out.resize(size_t(handle.elemCount) * lanes);
    std::memcpy(out.data(), data, wanted);
    source.releaseBuffer(handle);
    return true;
}

// Gather one body's topology. A body whose source cannot answer keeps empty vectors and is simply
// omitted from those columns -- the same warn-and-omit shape REQ-READ-ATTRS-001 AC-9 uses for an
// attribute a particular object genuinely has no value for, rather than publishing zeros that look
// measured.
// ONE part, so a read pays only for what it asked for: collecting all three with the view would pull every
// authored rest-point and index array in the scene for a pure `points` read, and hold three vectors per body
// resident until the lifetime epoch moved.
void collectDeformableTopologyPart(IPhysicsSource& source,
                                   InternalDeformableBody* b,
                                   bool isVolume,
                                   DeformableTopo which,
                                   DeformableTopology& out)
{
    using namespace omni::physics::parse;
    switch (which)
    {
    case DeformableTopo::eRestPoints:
        copyArrayAttribute<float>(source, b->mSimMeshKey, "omniphysics:restShapePoints", BufferElemType::eVec3, 3,
                                  out.restPoints);
        return;

    case DeformableTopo::eSimIndices:
        if (isVolume)
        {
            copyArrayAttribute<int32_t>(source, b->mSimMeshKey, "tetVertexIndices", BufferElemType::eInt4, 4,
                                        out.simIndices);
        }
        else
        {
            // A surface body's simulation elements are the mesh's faceVertexIndices -- a FLAT int
            // array, three per triangle, not an int3 array. The parse path already refuses a surface
            // deformable whose faceVertexIndices disagree with restTriVtxIndices, so the two are
            // interchangeable here and this reads the one that is always present.
            copyArrayAttribute<int32_t>(source, b->mSimMeshKey, "faceVertexIndices", BufferElemType::eInt32, 1,
                                        out.simIndices);
        }
        return;

    case DeformableTopo::eCollIndices:
        // Only a volume body has a collision mesh distinct from its simulation mesh, which is why
        // this is the one attribute the surface type does not advertise.
        if (isVolume)
        {
            InternalVolumeDeformableBody* vol = static_cast<InternalVolumeDeformableBody*>(b);
            copyArrayAttribute<int32_t>(source, vol->mCollMeshKey, "tetVertexIndices", BufferElemType::eInt4, 4,
                                        out.collIndices);
        }
        return;
    }
}

// Per scene and per deformable kind: the read's device view plus what the emit needs about each
// body. Keyed by the object-lifetime epoch alone -- unlike the instancer cache there is no
// generation to track, because this view is not a child of any simulation view, so nothing but a
// created or retired object can invalidate it.
struct DeformableReadCacheEntry
{
    uint64_t dbEpoch = 0;
    std::unique_ptr<omni::physx::tensors::GpuPointSetReadView> view;
    std::vector<ObjectKey> keys; // one per view row, in the view's order
    std::vector<InternalDeformableBody*> bodies; // ditto: the reframe matrix comes from here
    std::vector<PxDeformableBody*> pxBodies; // ditto, for isSleeping()
    std::vector<DeformableTopology> topology; // ditto: authored rest points and element indices

    // Which topology columns `topology` actually holds. Filled on first genuine request rather than
    // with the view, so a `points`-only read never touches the source arrays -- and cleared with
    // everything else when the object-lifetime epoch moves, which is the one thing that can retire
    // the arrays behind them.
    bool haveRestPoints = false;
    bool haveSimIndices = false;
    bool haveCollIndices = false;

    // Drops the view and every row vector built with it.
    void drop()
    {
        view.reset();
        keys.clear();
        bodies.clear();
        pxBodies.clear();
        topology.clear();
        haveRestPoints = haveSimIndices = haveCollIndices = false;
    }
};
std::unordered_map<const PxScene*, DeformableReadCacheEntry> g_volumeDeformableCache;
std::unordered_map<const PxScene*, DeformableReadCacheEntry> g_surfaceDeformableCache;

// PxMat44d::front() and PointSetTransform::m share the same column-major layout (both are
// PxMat44T's own), so this is an element-wise narrow rather than a relayout. Kept as a named
// function anyway: it is the one place the two are asserted to agree, and a transpose slipped in
// here would be invisible everywhere else.
void toPointSetTransform(const ::physx::PxMat44d& m, omni::physx::tensors::PointSetTransform& out)
{
    const double* src = m.front();
    for (int i = 0; i < 16; ++i)
        out.m[i] = float(src[i]);
}

// Build the view's rows for one scene. A body with no device buffer or no vertices is skipped
// HERE rather than at emit, so the view's rows, `keys` and `bodies` stay index-aligned.
void collectDeformableEntries(InternalScene* sc,
                              bool isVolume,
                              std::vector<omni::physx::tensors::PointSetReadEntry>& entries,
                              DeformableReadCacheEntry& ce)
{
    // Built from empty rather than appended to, so this function's result depends on the scene
    // alone and not on what the caller happened to leave behind.
    entries.clear();
    ce.keys.clear();
    ce.bodies.clear();
    ce.pxBodies.clear();
    ce.topology.clear();

    auto add = [&](InternalDeformableBody* b, PxDeformableBody* px, const PxVec4* pos, const PxVec4* vel)
    {
        if (!b || !px || b->mNumSimMeshVertices == 0 || !pos || !vel)
            return;
        omni::physx::tensors::PointSetReadEntry e;
        e.positions = pos;
        e.velocities = vel;
        e.numPoints = b->mNumSimMeshVertices;
        entries.push_back(e);
        ce.keys.push_back(b->mSimMeshKey);
        ce.bodies.push_back(b);
        ce.pxBodies.push_back(px);
        ce.topology.emplace_back(); // left empty; filled per column, on demand
    };

    if (isVolume)
    {
        for (InternalVolumeDeformableBody* b : sc->mVolumeDeformableBodies)
        {
            PxDeformableVolume* dv = b ? b->mDeformableVolume : nullptr;
            if (!dv)
                continue;
            add(b, dv, reinterpret_cast<const PxVec4*>(dv->getSimPositionInvMassBufferD()),
                reinterpret_cast<const PxVec4*>(dv->getSimVelocityBufferD()));
        }
    }
    else
    {
        for (InternalSurfaceDeformableBody* b : sc->mSurfaceDeformableBodies)
        {
            PxDeformableSurface* ds = b ? b->mDeformableSurface : nullptr;
            if (!ds)
                continue;
            add(b, ds, reinterpret_cast<const PxVec4*>(ds->getPositionInvMassBufferD()),
                reinterpret_cast<const PxVec4*>(ds->getVelocityBufferD()));
        }
    }
}

} // namespace (reopened below)

namespace omni::physx::ovx
{
// The deformable counterpart of particleWriteTargets (ADR-0012). Declared in
// OvxPhysicsShared.h; it lives here because collectDeformableEntries does, and the write must inherit
// that function's admission rules whole rather than restate them -- a body with no sim-mesh
// vertices, or no PhysX object, is skipped identically, and the ORDER matches, which is what lets a
// caller read a column and write it straight back.
bool deformableWriteTargets(::physx::PxScene* scene, const bool isVolume, DeformableWriteTargets& out)
{
    out.keys.clear();
    out.bodies.clear();
    out.internals.clear();
    out.counts.clear();

    SourceContext ctx;
    if (!getSceneSourceContext(scene, "deformableWriteTargets", ctx))
        return false;

    InternalScene* sc = nullptr;
    for (const ScenePair& pair : allPhysicsScenesWithInternal(*ctx.stage))
    {
        if (pair.first == scene)
        {
            sc = pair.second;
            break;
        }
    }
    if (!sc)
        return true; // not a live physics scene: nothing to offer, not a failure

    std::vector<omni::physx::tensors::PointSetReadEntry> entries;
    DeformableReadCacheEntry scratch;
    collectDeformableEntries(sc, isVolume, entries, scratch);

    out.keys = std::move(scratch.keys);
    out.bodies = std::move(scratch.pxBodies);
    out.internals = std::move(scratch.bodies);
    out.counts.reserve(entries.size());
    for (const omni::physx::tensors::PointSetReadEntry& e : entries)
        out.counts.push_back(uint32_t(e.numPoints));
    return true;
}
} // namespace omni::physx::ovx

namespace
{

// Why a deformable gather failed, as a closed set rather than a free string, so the log suppression
// below can be per CAUSE.
enum class PointSetFailure
{
    eViewUnbuildable,
    eTransformUpload,
    eColumnAlloc,
    eColumnZero,
    eGatherLaunch,
    ePendingPatch,
    eSourceOrdering,
    eCount
};

const char* pointSetFailureText(PointSetFailure which)
{
    switch (which)
    {
    // Worded for the SHAPE, not for either object type: both failDeformableBackend and failParticleBackend
    // emit these verbatim, and the caller's own message already names the type ("volume deformable
    // column(s)", "particle column(s)"). A particle set has no sim mesh, so nothing here may mention one.
    case PointSetFailure::eViewUnbuildable: return "the device view could not be built over the scene's point sets";
    case PointSetFailure::eTransformUpload: return "the reframe matrices could not be uploaded";
    case PointSetFailure::eColumnAlloc:     return "the destination device column could not be allocated";
    case PointSetFailure::eColumnZero:      return "the destination device column could not be zeroed, so regions no gather writes would publish uninitialized memory";
    case PointSetFailure::eGatherLaunch:    return "the device gather kernel could not be launched";
    case PointSetFailure::ePendingPatch:    return "the authored pre-upload values could not be copied into the column";
    case PointSetFailure::eSourceOrdering:  return "the gather could not be ordered after the work that produces its source";
    case PointSetFailure::eCount:           break;
    }
    return "unknown";
}

// A deformable column that could not be gathered has to SAY so: ReadSession::backendFailed is what turns the
// drain's closing kOvxReadStatusEndOfIteration into kOvxReadStatusError.
//
// Suppression is per CAUSE, not per call site. `CARB_LOG_ERROR_ONCE` latches on a static at its own expansion
// point, and this helper has exactly one, so whichever cause fired first would be the only one ever printed.
// Suppression is still needed: a read runs per frame, so an unguarded line repeats for as long as the sim
// does. ERROR rather than WARN, matching the kOvxReadStatusError the caller then sees.
//
// Only backend failure comes through at all. The two structural answers on this path -- a sim with no CUDA
// context, and a scene holding no deformable of this kind -- deliberately do not, for the reason spelled out
// at ReadSession::backendFailed.
void failDeformableBackend(ReadSession& session, bool isVolume, PointSetFailure which)
{
    static bool logged[2][size_t(PointSetFailure::eCount)] = {};
    bool& seen = logged[isVolume ? 1 : 0][size_t(which)];
    if (!seen)
    {
        seen = true;
        CARB_LOG_ERROR("ovphysx read: %s deformable column(s) could not be gathered (%s); they are omitted.",
                       isVolume ? "volume" : "surface", pointSetFailureText(which));
    }
    session.backendFailed = true;
}

void buildDeformableGroups(ReadSession& s,
                           IPhysicsSource& source, AttachedStage& as,
                           uint32_t type,
                           uint32_t scope,
                           const std::vector<std::string>& names)
{
    bool wantPoints = false, wantVel = false;
    bool wantRestPoints = false, wantSimIndices = false, wantCollIndices = false;
    bool wantKinematicTarget = false;
    for (const std::string& nm : names)
    {
        if (nm == omni::physx::OvxAttr::kPoints) wantPoints = true;
        else if (nm == omni::physx::OvxAttr::kVelocities) wantVel = true;
        else if (nm == omni::physx::OvxAttr::kRestPoints) wantRestPoints = true;
        else if (nm == omni::physx::OvxAttr::kSimElementIndices) wantSimIndices = true;
        else if (nm == omni::physx::OvxAttr::kCollisionElementIndices) wantCollIndices = true;
        else if (nm == omni::physx::OvxAttr::kKinematicTarget) wantKinematicTarget = true;
        else CARB_LOG_WARN("ovxReadAttributes: '%s' is not a deformable output attribute "
                           "for this type — skipped.", nm.c_str());
    }
    if (!wantPoints && !wantVel && !wantRestPoints && !wantSimIndices && !wantCollIndices && !wantKinematicTarget)
        return;

    const bool isVolume = (type == omni::physx::kOvxDeformableVolume);
    if (wantCollIndices && !isVolume)
    {
        // A surface deformable has no collision mesh distinct from its simulation mesh, so this is
        // an attribute the type does not have rather than one the read failed to produce. Refused
        // by name (AC-4) instead of falling through to a neighbouring column.
        CARB_LOG_WARN("ovxReadAttributes: '%s' is a volume-deformable attribute; surface deformables "
                      "have no separate collision mesh — skipped.", omni::physx::OvxAttr::kCollisionElementIndices);
        wantCollIndices = false;
    }
    if (wantKinematicTarget && !isVolume)
    {
        // Kinematic targeting is driven through PxDeformableVolume::setKinematicTargetBufferD, which a
        // surface deformable does not have -- an attribute the type lacks, refused by name (AC-4).
        CARB_LOG_WARN("ovxReadAttributes: '%s' is a volume-deformable attribute; surface deformables "
                      "are not kinematically targeted — skipped.", omni::physx::OvxAttr::kKinematicTarget);
        wantKinematicTarget = false;
    }
    std::unordered_map<const PxScene*, DeformableReadCacheEntry>& cache =
        isVolume ? g_volumeDeformableCache : g_surfaceDeformableCache;

    InternalPhysXDatabase& db = as.getInternalPhysXDatabase();
    const uint64_t dbEpochNow = as.recordVersion.load(std::memory_order_relaxed);
    std::vector<PxScene*> live;

    for (const InternalDatabase::Record& rec : db.getRecords())
    {
        if (rec.mType != omni::physx::ePTScene || !rec.mInternalPtr)
            continue;
        InternalScene* sc = reinterpret_cast<InternalScene*>(rec.mInternalPtr);
        PxScene* scene = sc->getScene();
        if (!scene)
            continue;
        live.push_back(scene);
        // A scene holding no deformable of this kind has nothing to read, and the read outside a capture parks no
        // buffer for it, so a captured read skips it too. A view it kept from bodies since removed is dropped
        // outside a capture.
        if (isVolume ? sc->mVolumeDeformableBodies.empty() : sc->mSurfaceDeformableBodies.empty())
        {
            const std::unordered_map<const PxScene*, DeformableReadCacheEntry>::iterator kept = cache.find(scene);
            PxCudaContextManager* const keptCtx = scene->getCudaContextManager();
            if (!s.caller.capturing && kept != cache.end() && kept->second.view && keptCtx)
            {
                PxScopedCudaLock lock(*keptCtx);
                kept->second.drop();
            }
            continue;
        }

        if (!s.attributeResults.empty())
        {
            const auto inspectBody = [&](InternalDeformableBody* body, PxDeformableBody* actor,
                                         const PxVec4* positions, const PxVec4* velocities)
            {
                if (!body || !s.selection.admits(body->mSimMeshKey) || body->mNumSimMeshVertices == 0 ||
                    (scope == kOvxActive && (!actor || actor->isSleeping())))
                    return;
                if (!scene->getCudaContextManager() || !scene->getCudaContextManager()->getCudaContext())
                    s.omit(names, kOvxReadOmissionUnsupportedConfiguration);
                else if (!actor || !positions || !velocities)
                    s.omit(names, kOvxReadOmissionNotReady);
            };
            if (isVolume)
                for (InternalVolumeDeformableBody* body : sc->mVolumeDeformableBodies)
                {
                    PxDeformableVolume* actor = body ? body->mDeformableVolume : nullptr;
                    inspectBody(body, actor, actor ? actor->getSimPositionInvMassBufferD() : nullptr,
                                actor ? actor->getSimVelocityBufferD() : nullptr);
                }
            else
                for (InternalSurfaceDeformableBody* body : sc->mSurfaceDeformableBodies)
                {
                    PxDeformableSurface* actor = body ? body->mDeformableSurface : nullptr;
                    inspectBody(body, actor, actor ? actor->getPositionInvMassBufferD() : nullptr,
                                actor ? actor->getVelocityBufferD() : nullptr);
                }
        }

        // Per scene rather than once for the read: the deformable buffers below belong to this
        // scene's context, which under multi-GPU is not the process-default manager.
        PxCudaContextManager* ctxMgr = scene->getCudaContextManager();
        if (!ctxMgr || !ctxMgr->getCudaContext())
        {
            // Not a failure: deformables are device-only by design (ADR-0008 Decision 9), so a sim with no
            // CUDA context cannot produce this column at all -- structural, not transient, and nothing a
            // caller could retry.
            CARB_LOG_WARN("ovxReadAttributes: deformable read needs a CUDA context — none available.");
            continue;
        }
        PxScopedCudaLock _lock(*ctxMgr);
        // Every simulated column is gathered on the read's stream from a buffer the query holds (ADR-0055); the
        // topology columns are read on the host.
        const bool wantDevice = wantPoints || wantVel || (wantKinematicTarget && isVolume);
        if ((wantRestPoints || wantSimIndices || wantCollIndices) &&
            !s.hostReady("deformable topology columns", scene))
            return;
        const QueryDeviceBuffers::Key heldKey{ scene, nullptr,
                                               QueryDeviceBuffers::kReadDeformableColumns | (isVolume ? 1u : 0u) };
        // A captured read follows one outside the capture, which built the view it reads: building one allocates.
        if (wantDevice && s.caller.capturing && !(s.queryBuffers && s.queryBuffers->parked(heldKey)))
        {
            s.refuse(kCaptureNeedsHeldPlan);
            return;
        }

        // NOT needed by the gather below. The gather reads PhysX's own device sim buffers, which the
        // SOLVER writes; the copy stream carries the stepper's D2H copies into host staging buffers
        // this path never touches. So nothing here races it, and this is not what orders the read.
        //
        // Kept, but only for a read that asks for a SIMULATED column outside a capture: it is a host-blocking
        // streamSynchronize, and a topology-only read (restPoints / simElementIndices /
        // collisionElementIndices) issues no device work at all.
        //
        // Keeping it here at all is belt-and-braces rather than load-bearing: the read is not the
        // only thing that clears mDeformableCopyStreamDirty. InternalScene::updateDeformableTransforms
        // and PhysXScene's own sync points clear it too, so gating this cannot strand the flag.
        if ((wantPoints || wantVel) && !s.caller.capturing)
            sc->syncDeformableCopyStream(ctxMgr);

        DeformableReadCacheEntry& ce = cache[scene];
        // Refused before the view is touched: tearing it down waits for the device and frees, and building one
        // allocates and uploads, none of which a capture can hold.
        if (wantDevice && s.caller.capturing && (!ce.view || ce.dbEpoch != dbEpochNow))
        {
            s.refuse("an object was created or removed since the query's last read outside the capture, and a "
                     "captured read cannot rebuild the deformable view it reads");
            return;
        }
        // Keyed on the epoch alone: the row vectors below are only safe to leave behind while the view is
        // null because every path that resets the view also clears them.
        if (ce.dbEpoch != dbEpochNow)
            ce.drop();
        if (!ce.view)
        {
            std::vector<omni::physx::tensors::PointSetReadEntry> entries;
            collectDeformableEntries(sc, isVolume, entries, ce);
            if (!entries.empty())
                ce.view.reset(new omni::physx::tensors::GpuPointSetReadView(
                    ctxMgr, entries, omni::physx::tensors::PointSetSourceLayout::eVec4));
            if (!ce.view || !ce.view->isUsable())
            {
                // Dropped rather than kept: a view that cannot serve answers every column with
                // "nothing to do", which would publish zero-filled groups under a successful read.
                //
                // Two different things land here and only one of them is a failure. A scene holding
                // no deformable of this kind produces no entries at all -- that is an ANSWER, and
                // flagging it would make every rigid-only scene report a failed read. A NON-EMPTY
                // entry set that yields an unusable view is a genuine backend failure.
                if (!entries.empty())
                    failDeformableBackend(s, isVolume, PointSetFailure::eViewUnbuildable);
                ce.drop();
                continue;
            }
            ce.dbEpoch = dbEpochNow;
        }

        const PxU32 numBodies = ce.view->getCount();
        const PxU32 columnFloats = ce.view->columnFloats();
        if (numBodies == 0 || columnFloats == 0)
            continue;

        // Volume kinematic-target column: gathered from the runtime-owned per-body buffer PhysX adopted
        // through setKinematicTargetBufferD, NOT from the point-set view. Separate from the points/velocity
        // columns in two ways that make it carry its own offsets and prim list rather than reuse the view's:
        // four lanes not three (xyz target + w active-flag), and a prim SUBSET -- a body no kinematic-target write
        // has set up contributes nothing, because it has no target to report and a zero-filled slice would read as
        // a measured (0,0,0) target (REQ-READ-ATTRS-001 AC-9). A body set up but never pinned reports every node
        // free (w = 1) at the position it had when set up. The frame matches the points read (sim-mesh-local), so a
        // column read here can be written straight back.
        std::vector<PxU32> ktRows;          // participating view rows, in view order
        std::vector<ObjectKey> ktKeys;      // prim key per participating row
        std::vector<size_t> ktOffsetFloats; // start of each body's slice in the KT column
        std::vector<PxU32> ktNodeCounts;    // sim-mesh vertex count per participating body
        size_t ktFloats = 0;
        if (wantKinematicTarget && isVolume)
        {
            for (PxU32 i = 0; i < numBodies; ++i)
            {
                if (scope == omni::physx::kOvxActive && ce.pxBodies[i]->isSleeping())
                    continue;
                if (s.selection.active() && !s.selection.admits(ce.keys[i]))
                    continue; // prim-set selection: only admitted bodies contribute a KT slice
                InternalVolumeDeformableBody* vb = static_cast<InternalVolumeDeformableBody*>(ce.bodies[i]);
                if (!vb->mKinematicTargetActive || !vb->mSimMeshKinematicTargetsD)
                    continue; // never set up: omitted, never a zero row (AC-9)
                ktRows.push_back(i);
                ktKeys.push_back(ce.keys[i]);
                ktOffsetFloats.push_back(ktFloats);
                ktNodeCounts.push_back(vb->mNumSimMeshVertices);
                ktFloats += size_t(vb->mNumSimMeshVertices) * 4u;
            }
        }

        // The device columns -- points, velocities, then the kinematic targets -- are spans of one buffer the
        // query holds, headed by the bodies' reframe matrices. The matrices are resolved every read and never
        // cached: moving the sim-mesh prim changes them while creating and retiring nothing, so the epoch
        // guarding the view cannot see it; uploaded only when they changed. Zeroed defensively, not because a
        // contract says so: the columns are compact and every float is written by a gather, so on the success
        // path this clears nothing that survives; what it covers is a body whose `src` buffer PhysX has not
        // published yet, which the kernel skips per record.
        CUdeviceptr columnBase = 0;
        CUdeviceptr ktColumnBase = 0;
        size_t held = SIZE_MAX;
        uint32_t pointsColumn = 0, velocityColumn = 0;
        const int devOrd = static_cast<int>(ctxMgr->getDevice());
        const uint32_t numColumns = (wantPoints ? 1u : 0u) + (wantVel ? 1u : 0u);
        const size_t pointFloats = alignColumnFloats(size_t(columnFloats) * numColumns);
        if (numColumns > 0 || !ktRows.empty())
        {
            std::vector<omni::physx::tensors::PointSetTransform> xf(numBodies);
            for (PxU32 i = 0; i < numBodies; ++i)
                toPointSetTransform(ce.bodies[i]->mWorldToSimMesh, xf[i]);
            const uint8_t* const xfBytes = reinterpret_cast<const uint8_t*>(xf.data());
            std::vector<uint8_t> head(xfBytes, xfBytes + xf.size() * sizeof(omni::physx::tensors::PointSetTransform));
            // The kinematic-target layout is not uploaded -- the gathers take it as launch parameters -- but a
            // capture records those, so it is part of what the parked buffer must still describe.
            std::vector<uint8_t> versioned = head;
            for (size_t r = 0; r < ktRows.size(); ++r)
                for (const uint32_t word : { ktRows[r], ktNodeCounts[r] })
                    versioned.insert(versioned.end(), reinterpret_cast<const uint8_t*>(&word),
                                     reinterpret_cast<const uint8_t*>(&word) + sizeof(word));
            const size_t totalFloats = pointFloats + ktFloats;
            const size_t columnBytes = totalFloats * sizeof(float);
            const size_t scratchBytes = head.size();
            const uint64_t version = heldReadVersion(versioned, dbEpochNow,
                                                     columnBytes ^ (uint64_t(scratchBytes) << 32));
            held = holdReadBuffer(s, ctxMgr, heldKey, columnBytes, scratchBytes, std::move(head), nullptr, 0,
                                  version);
            if (held == SIZE_MAX)
            {
                if (!s.refused)
                    failDeformableBackend(s, isVolume, PointSetFailure::eColumnAlloc);
                return;
            }
            columnBase = s.held[held].buffer.data;
            ktColumnBase = columnBase + pointFloats * sizeof(float);
            uint32_t columnIdx = 0;
            pointsColumn = wantPoints ? columnIdx++ : 0u;
            velocityColumn = wantVel ? columnIdx++ : 0u;

            // Every column's gather is registered before any group is published -- the same ordering the
            // instancer path uses: a group published before a later column fails would be a partial read
            // reporting success.
            struct KinematicTargetGather
            {
                float* dst;
                const PxVec4* src;
                omni::physx::tensors::PointSetTransform worldToLocal;
                PxU32 nodes;
            };
            std::vector<KinematicTargetGather> ktGathers;
            for (size_t r = 0; r < ktRows.size(); ++r)
            {
                InternalVolumeDeformableBody* vb = static_cast<InternalVolumeDeformableBody*>(ce.bodies[ktRows[r]]);
                // world -> sim-mesh, the same reframe the points read applies (the write inverts it)
                omni::physx::tensors::PointSetTransform worldToLocal;
                toPointSetTransform(vb->mWorldToSimMesh, worldToLocal);
                ktGathers.push_back({ reinterpret_cast<float*>(ktColumnBase + ktOffsetFloats[r] * sizeof(float)),
                                      vb->mSimMeshKinematicTargetsD, worldToLocal, ktNodeCounts[r] });
            }
            const omni::physx::tensors::GpuPointSetReadView* const view = ce.view.get();
            PxCudaContextManager* const manager = ctxMgr;
            s.held[held].gathers.push_back(
                [view, manager, columnBase, totalFloats, columnFloats, wantPoints, wantVel, pointsColumn,
                 velocityColumn, isVolume, ktGathers](const omni::physx::tensors::OvStageDeviceReadArgs& args)
                {
                    using Column = omni::physx::tensors::GpuPointSetReadView::Column;
                    const auto columnPtr = [&](uint32_t idx)
                    { return reinterpret_cast<void*>(columnBase + size_t(idx) * columnFloats * sizeof(float)); };
                    if (manager->getCudaContext()->memsetD32Async(columnBase, 0u, totalFloats, args.stream) != 0)
                    {
                        CARB_LOG_ERROR("ovphysx read: %s", pointSetFailureText(PointSetFailure::eColumnZero));
                        return false;
                    }
                    const omni::physx::tensors::PointSetTransform* const transforms =
                        static_cast<const omni::physx::tensors::PointSetTransform*>(args.scratch);
                    bool ok = (!wantPoints || view->readColumnOvStage(Column::ePoints, columnPtr(pointsColumn),
                                                                      transforms, args)) &&
                              (!wantVel || view->readColumnOvStage(Column::eVelocities, columnPtr(velocityColumn),
                                                                   transforms, args));
                    for (const KinematicTargetGather& kt : ktGathers)
                        ok = ok && omni::physx::tensors::fetchKinematicTargetColumnOvStage(
                                       kt.dst, kt.src, kt.worldToLocal, kt.nodes, /*reframe*/ true, args.stream);
                    if (!ok)
                        CARB_LOG_ERROR("ovphysx read: %s %s", isVolume ? "volume deformable" : "surface deformable",
                                       pointSetFailureText(PointSetFailure::eGatherLaunch));
                    return ok;
                });
        }

        // ONE array group per attribute, carrying one tensor per prim -- not one group per prim.
        //
        // The participating prims are resolved ONCE, here, and both columns reuse them: the same key vector
        // and, through `sharedList`, the same ovx prim list. Rebuilding either per column would repeat a walk
        // over every body for data that cannot differ between columns.
        //
        // This is also where ACTIVE scope is applied. The gather above covered every body, because
        // the view is built over the whole scene and cached and a cached view must not depend on the
        // active set; a sleeping body simply gets no tensor and no key.
        std::vector<ObjectKey> keys;
        std::vector<PxU32> rows;
        keys.reserve(numBodies);
        rows.reserve(numBodies);
        for (PxU32 i = 0; i < numBodies; ++i)
        {
            if (scope == omni::physx::kOvxActive && ce.pxBodies[i]->isSleeping())
                continue;
            if (s.selection.active() && !s.selection.admits(ce.keys[i]))
                continue; // prim-set selection: emit only admitted bodies (the column gather stays full)
            keys.push_back(ce.keys[i]);
            rows.push_back(i);
        }
        if (keys.empty())
            continue;

        ovx_primpath_list_t sharedList = OVX_INVALID_PRIMPATH_LIST;
        auto emit = [&](const char* name, uint32_t column)
        {
            GroupStore g;
            g.isArray = true;
            g.deviceOrdinal = devOrd;
            g.ctxMgr = ctxMgr;
            g.held = held;
            g.shapes.reserve(rows.size());
            g.tensors.reserve(rows.size());
            const CUdeviceptr base = columnBase + size_t(column) * columnFloats * sizeof(float);
            for (size_t r = 0; r < rows.size(); ++r)
            {
                const PxU32 i = rows[r];
                g.shapes.push_back(static_cast<int64_t>(ce.view->pointCountFor(i)));
                DLTensor t{};
                t.data = reinterpret_cast<void*>(base + size_t(ce.view->setOffsetFloats(i)) * sizeof(float));
                t.device = DLDevice{ kDLCUDA, devOrd };
                t.ndim = 1;
                t.dtype = DLDataType{ kDLFloat, 32, 3 };
                t.shape = nullptr; // patched to &g.shapes[r] at fetch, where the address is stable
                t.strides = nullptr;
                t.byte_offset = 0;
                g.tensors.push_back(t);
            }
            if (!finalizeArrayGroup(s, source, std::move(g), name, keys, nullptr, &sharedList))
            {
                // Publishing is where the prim list is built, so a failure here drops the whole
                // column. The drain would still reach END_OF_ITERATION, handing the caller a short
                // result that reads as a complete one -- so fail the read instead of omitting it.
                CARB_LOG_ERROR("ovphysx read: could not publish the %s column", name);
                s.backendFailed = true;
            }
        };

        // The kinematic-target column: four lanes and its own prim list, so it neither reuses `emit`'s point-set
        // offsets nor shares `sharedList` (that list must describe exactly the prims its group carries, and this
        // set is a subset -- only bodies a kinematic-target write set up). Gathered above into `ktColumnBase`; here
        // each body's slice becomes one tensor.
        auto emitKinematicTarget = [&]()
        {
            GroupStore g;
            g.isArray = true;
            g.deviceOrdinal = devOrd;
            g.ctxMgr = ctxMgr;
            g.held = held;
            g.shapes.reserve(ktRows.size());
            g.tensors.reserve(ktRows.size());
            for (size_t r = 0; r < ktRows.size(); ++r)
            {
                g.shapes.push_back(static_cast<int64_t>(ktNodeCounts[r]));
                DLTensor t{};
                t.data = reinterpret_cast<void*>(ktColumnBase + ktOffsetFloats[r] * sizeof(float));
                t.device = DLDevice{ kDLCUDA, devOrd };
                t.ndim = 1;
                t.dtype = DLDataType{ kDLFloat, 32, 4 };
                t.shape = nullptr; // patched to &g.shapes[r] at fetch, where the address is stable
                t.strides = nullptr;
                t.byte_offset = 0;
                g.tensors.push_back(t);
            }
            if (!finalizeArrayGroup(s, source, std::move(g), omni::physx::OvxAttr::kKinematicTarget, ktKeys))
            {
                CARB_LOG_ERROR("ovphysx read: could not publish the %s column",
                               omni::physx::OvxAttr::kKinematicTarget);
                s.backendFailed = true;
            }
        };

        // Topology columns: rest points and element indices. Host, not device, and one array group
        // per attribute exactly like the simulated pair -- the only differences are where the values
        // come from (source-authored arrays, cached with the view) and that a body which has none
        // simply contributes no tensor. Both kinds are published by the one request-ordered loop
        // below, which is what lets a host column sit BETWEEN two device columns when that is what
        // the caller asked for.
        //
        // The per-read cost is a memcpy out of that cache into group storage, not a re-read of the
        // source. The copy is what keeps REQ-READ-DEVICE-001 AC-6's ownership rule: a group must stay
        // valid until IT is released, and the cache behind it is dropped the moment the object
        // lifetime epoch moves.
        // Filled here, once, and then cached for as long as the view is. The flag is per column, so
        // a read that asks only for `simElementIndices` never pulls rest points.
        //
        // `have` is set even when a body answered with NOTHING, so a source that could not serve the
        // array is cached as an empty column until the lifetime epoch moves. That is deliberate:
        // these are authored inputs, so "no rest points on this prim" is a property of the asset and
        // not a transient condition to retry every frame -- and the body is omitted from the group
        // either way (AC-9), so retrying would change nothing but the cost.
        auto ensureTopology = [&](bool& have, DeformableTopo which)
        {
            if (have)
                return;
            for (size_t i = 0; i < ce.topology.size(); ++i)
                collectDeformableTopologyPart(source, ce.bodies[i], isVolume, which, ce.topology[i]);
            have = true;
        };

        using Topo = DeformableTopo;
        auto emitTopology = [&](const char* name, uint32_t lanes, Topo which, bool& have)
        {
            ensureTopology(have, which);
            const bool isInt = (which != Topo::eRestPoints);
            auto countOf = [&](const DeformableTopology& t) -> size_t
            {
                switch (which)
                {
                case Topo::eRestPoints:  return t.restPoints.size();
                case Topo::eSimIndices:  return t.simIndices.size();
                default:                 return t.collIndices.size();
                }
            };
            auto intData = [&](const DeformableTopology& t) -> const int32_t*
            { return which == Topo::eSimIndices ? t.simIndices.data() : t.collIndices.data(); };

            GroupStore g;
            g.isArray = true;
            g.dtype = isInt ? DLDataType{ kDLInt, 32, 1 } : DLDataType{ kDLFloat, 32, 1 };

            // How many values this body contributes, or 0 for "no tensor". Consulted by both loops
            // below so the sizing pass and the fill pass cannot disagree about who is in the group.
            auto contributes = [&](const DeformableTopology& t) -> size_t
            {
                const size_t count = countOf(t);
                if (count == 0)
                    return 0; // AC-9: no source for this body, so no tensor -- never a row of zeros
                if (count % lanes != 0)
                {
                    // No shape describes such an array: `count / lanes` publishes fewer values than
                    // it holds and says nothing about the remainder. Omitted by name instead, the
                    // way an attribute the type does not have is.
                    //
                    // Defensive on three of the four columns, where the source is typed and the
                    // length is a multiple of the lane count by construction -- rest points come
                    // back eVec3, both tet index arrays eInt4. The one that can genuinely reach it
                    // is a SURFACE body's simElementIndices: they are read from `faceVertexIndices`
                    // as a FLAT int array and grouped in threes, so anything but a triangle mesh
                    // lands here. The parse path is expected to have refused that already, which
                    // makes this the assertion that it did.
                    CARB_LOG_WARN_ONCE("ovxReadAttributes: '%s' holds %zu values, which is not a whole number of "
                                       "%u-value elements — that body is omitted from the group.",
                                       name, count, lanes);
                    s.omit(name, kOvxReadOmissionUnsupportedConfiguration);
                    return 0;
                }
                return count;
            };

            std::vector<ObjectKey> present;
            present.reserve(rows.size());
            size_t total = 0;
            for (const PxU32 i : rows)
            {
                const size_t count = contributes(ce.topology[i]);
                if (count == 0)
                    continue;
                present.push_back(ce.keys[i]);
                total += count;
            }
            if (present.empty())
                return;

            if (isInt)
                g.ints.resize(total);
            else
                g.floats.resize(total);

            size_t cursor = 0;
            g.shapes.reserve(present.size());
            g.tensors.reserve(present.size());
            for (const PxU32 i : rows)
            {
                const DeformableTopology& t = ce.topology[i];
                const size_t count = contributes(t);
                if (count == 0)
                    continue;
                void* dst = nullptr;
                if (isInt)
                {
                    std::memcpy(g.ints.data() + cursor, intData(t), count * sizeof(int32_t));
                    dst = g.ints.data() + cursor;
                }
                else
                {
                    std::memcpy(g.floats.data() + cursor, t.restPoints.data(), count * sizeof(float));
                    dst = g.floats.data() + cursor;
                }
                g.shapes.push_back(static_cast<int64_t>(count / lanes));
                DLTensor dl{};
                dl.data = dst;
                dl.device = DLDevice{ kDLCPU, 0 };
                dl.ndim = 1;
                dl.dtype = g.dtype;
                dl.dtype.lanes = static_cast<uint16_t>(lanes);
                dl.shape = nullptr; // patched at fetch, where the address is stable
                dl.strides = nullptr;
                dl.byte_offset = 0;
                g.tensors.push_back(dl);
                cursor += count;
            }
            // NOT sharing `sharedList`: the prim set here can be a SUBSET of the simulated columns'
            // (a body with no authored rest points contributes to `points` but not to `restPoints`),
            // and a shared list must describe exactly the prims its group carries.
            if (!finalizeArrayGroup(s, source, std::move(g), name, present))
            {
                CARB_LOG_ERROR("ovphysx read: could not publish the %s column", name);
                s.backendFailed = true;
            }
        };

        // Emission walks the canonical request to preserve caller order (AC-19).
        //
        // AC-9: a column the gather could not produce is OMITTED, never published zero-filled. The
        // session is rejected at open if a backend failure made the gather incomplete.
        for (const std::string& nm : names)
        {
            // No trailing else: an unrecognised name was warned about once before the scene loop, and
            // warning again here would repeat it per scene.
            if (nm == omni::physx::OvxAttr::kPoints)
            {
                if (held != SIZE_MAX)
                    emit(nm.c_str(), pointsColumn);
            }
            else if (nm == omni::physx::OvxAttr::kVelocities)
            {
                if (held != SIZE_MAX)
                    emit(nm.c_str(), velocityColumn);
            }
            else if (nm == omni::physx::OvxAttr::kRestPoints)
            {
                emitTopology(nm.c_str(), 3, Topo::eRestPoints, ce.haveRestPoints);
            }
            else if (nm == omni::physx::OvxAttr::kSimElementIndices)
            {
                emitTopology(nm.c_str(), simElementLanes(isVolume), Topo::eSimIndices, ce.haveSimIndices);
            }
            else if (nm == omni::physx::OvxAttr::kCollisionElementIndices && wantCollIndices)
            {
                // Gated on the flag, not re-tested here: `wantCollIndices` carries the surface-
                // deformable suppression decided (and warned about) once above.
                emitTopology(nm.c_str(), 4, Topo::eCollIndices, ce.haveCollIndices);
            }
            else if (nm == omni::physx::OvxAttr::kKinematicTarget && wantKinematicTarget)
            {
                // `wantKinematicTarget` carries the surface suppression from above. A scene with no body set
                // up publishes nothing here (ktRows empty) -- the attribute is omitted for that scene rather
                // than emitted zero-filled (AC-9); another scene may still contribute.
                if (held != SIZE_MAX && !ktRows.empty())
                    emitKinematicTarget();
            }
        }
    }

    purgeDeadSceneEntries(cache, live);
}

// ----------------------------------------------------------------------------
// Deformable skin meshes (skinned render-mesh points, ONE array group, one tensor per skin mesh prim)
// ----------------------------------------------------------------------------
//
// The source is a device buffer the runtime owns and derives, not a PhysX one. After every solve the
// post-solve callback in deformables/PhysXDeformablePost skins the body's simulation mesh into
// InternalDeformableBody::mAllSkinnedVerticesD, and mSkinMeshRanges[i] marks the slice of skin mesh i.
// This read gathers those slices and runs no skinning, so it publishes the positions
// InternalScene::updateDeformableTransforms writes back to USD, equal to within the float precision of
// the reframe. An ovstage attach installs no write sink, so there this read is the only outlet.
//
// One row per skin mesh prim, not per body. Volume and surface owners share the type, since nothing
// about the column depends on the owner's kind. Points are skin-mesh-local through
// mWorldToSkinMeshTransforms[i], the matrix the host write-back applies. The source element is PxVec3,
// PointSetSourceLayout::eVec3, and there is no velocity column because skinning produces positions only.
//
// Skinning runs on the scene's non-blocking copy stream, so nothing orders it against the read's
// stream implicitly, and the read orders both directions explicitly (REQ-READ-SKIN-001 AC-4). It waits
// on the callback's skinning-done event before gathering, because the engine's own host wait at fetch
// time is engine behaviour, not a contract. Once the gather is enqueued, the read records the callback's
// consumer event, and the next onPostSolve waits on it before rewriting the buffer. This is the reverse
// edge of ADR-0008 Decision 7. The runtime owns both ends of that edge here, which the sim-mesh read over
// PhysX's buffers does not.

// Every skin-mesh ROW a scene offers, in emission order: volume bodies, then surface bodies, each in
// scene order, each body's skin meshes in authored order. ONE function for the read and for discovery,
// so the two cannot disagree (AC-5): a body with no skinned buffer and a skin mesh with an empty or
// out-of-range slice contribute to neither.
template <typename Fn>
void forEachSkinMeshRow(InternalScene* internalScene, Fn&& fn)
{
    auto visit = [&](InternalDeformableBody* internalBody, PxDeformableBody* deformableBody)
    {
        if (!internalBody || !deformableBody || !internalBody->mAllSkinnedVerticesD ||
            internalBody->mNumSkinMeshVertices == 0)
            return;
        // Filled together at parse, so the lengths are equal. The min keeps a later asymmetry in bounds.
        const size_t skinMeshCount =
            std::min({ internalBody->mSkinMeshKeys.size(), internalBody->mSkinMeshRanges.size(),
                       internalBody->mWorldToSkinMeshTransforms.size() });
        for (size_t skinMeshIndex = 0; skinMeshIndex < skinMeshCount; ++skinMeshIndex)
        {
            const carb::Uint2 range = internalBody->mSkinMeshRanges[skinMeshIndex];
            if (range.y == 0 ||
                uint64_t(range.x) + uint64_t(range.y) > uint64_t(internalBody->mNumSkinMeshVertices))
                continue;
            fn(internalBody, deformableBody, static_cast<uint32_t>(skinMeshIndex), range);
        }
    };
    for (InternalVolumeDeformableBody* volumeBody : internalScene->mVolumeDeformableBodies)
        if (volumeBody)
            visit(volumeBody, volumeBody->mDeformableVolume);
    for (InternalSurfaceDeformableBody* surfaceBody : internalScene->mSurfaceDeformableBodies)
        if (surfaceBody)
            visit(surfaceBody, surfaceBody->mDeformableSurface);
}

// Per-scene cache of the skin-mesh view. Within one attachment the record version alone invalidates it,
// since the slices live as long as their body and the skin-mesh list is fixed at parse. The version
// restarts with every attach and a new scene can take a retired scene's address, so ovxRetireSceneCaches
// erases the entry before its scene's context and skinned buffers are released.
struct SkinMeshReadCacheEntry
{
    uint64_t dbEpoch = 0;
    std::unique_ptr<omni::physx::tensors::GpuPointSetReadView> view;
    std::vector<ObjectKey> keys; // one per view row: the SKIN MESH prim
    std::vector<InternalDeformableBody*> ownerBodies; // ditto: the reframe matrix and the slice come from here
    std::vector<PxDeformableBody*> ownerPxBodies; // ditto, for isSleeping()
    std::vector<uint32_t> skinMeshIndices; // ditto: which of the owner's skin meshes this row is

    void clearRows()
    {
        view.reset();
        keys.clear();
        ownerBodies.clear();
        ownerPxBodies.clear();
        skinMeshIndices.clear();
    }
};
std::unordered_map<const PxScene*, SkinMeshReadCacheEntry> g_skinMeshCache;

// Build the view's rows for one scene, through the shared enumeration above so the rows, `keys` and
// `ownerBodies` stay index-aligned with what discovery counts.
void collectSkinMeshEntries(InternalScene* internalScene,
                            std::vector<omni::physx::tensors::PointSetReadEntry>& entries,
                            SkinMeshReadCacheEntry& cacheEntry)
{
    entries.clear();
    cacheEntry.clearRows();
    forEachSkinMeshRow(internalScene,
                       [&](InternalDeformableBody* internalBody, PxDeformableBody* deformableBody,
                           uint32_t skinMeshIndex, carb::Uint2 range)
    {
        omni::physx::tensors::PointSetReadEntry entry;
        entry.positions = internalBody->mAllSkinnedVerticesD + range.x; // PxVec3*, the view is built eVec3
        entry.velocities = nullptr; // skinning produces positions only, so the view never gathers this column
        entry.numPoints = range.y;
        entries.push_back(entry);
        cacheEntry.keys.push_back(internalBody->mSkinMeshKeys[skinMeshIndex]);
        cacheEntry.ownerBodies.push_back(internalBody);
        cacheEntry.ownerPxBodies.push_back(deformableBody);
        cacheEntry.skinMeshIndices.push_back(skinMeshIndex);
    });
}

// The skin-mesh sibling of failDeformableBackend: same per-CAUSE suppression and ERROR level, its own
// latch array (that one is indexed by body kind, which a skin mesh has none of).
void failSkinMeshBackend(ReadSession& session, PointSetFailure which)
{
    static bool logged[size_t(PointSetFailure::eCount)] = {};
    bool& seen = logged[size_t(which)];
    if (!seen)
    {
        seen = true;
        CARB_LOG_ERROR("ovphysx read: deformable skin-mesh column(s) could not be gathered (%s); they are omitted.",
                       pointSetFailureText(which));
    }
    session.backendFailed = true;
}

// True iff `pred` holds for the volume and the surface skinning callback. Both are asked whenever a scene
// has skinned rows. For the kind a scene lacks, the forward wait is a no-op and the reverse edge costs one
// event record per read.
template <typename Pred>
bool allSkinningCallbacks(InternalScene* internalScene, Pred&& pred)
{
    omni::physx::deformables::DeformablePostSolveCallback* callbacks[2] = {
        internalScene->mVolumeDeformablePostSolveCallback, internalScene->mSurfaceDeformablePostSolveCallback };
    for (omni::physx::deformables::DeformablePostSolveCallback* callback : callbacks)
        if (callback && !pred(*callback))
            return false;
    return true;
}

// FORWARD edge: the read's stream waits for the skinning that produces the buffer. A callback without an
// event leaves nothing to order against, and that is refused rather than gathered unordered.
bool orderAfterSkinning(InternalScene* internalScene, PxCudaContext* cudaContext, CUstream stream)
{
    return allSkinningCallbacks(internalScene, [&](omni::physx::deformables::DeformablePostSolveCallback& callback)
    {
        const CUevent skinningDoneEvent = callback.getSkinningDoneEvent();
        return skinningDoneEvent && cudaContext->streamWaitEvent(stream, skinningDoneEvent) == CUDA_SUCCESS;
    });
}

// REVERSE edge: hand the gather's completion to the producer, so the next skinning launch waits for it
// before rewriting the buffer. Refused on failure for the same reason as the forward edge.
bool orderNextSkinningAfterGather(InternalScene* internalScene, PxCudaContext* cudaContext, CUstream stream)
{
    return allSkinningCallbacks(internalScene, [&](omni::physx::deformables::DeformablePostSolveCallback& callback)
                                { return callback.recordConsumerDone(cudaContext, stream); });
}

void buildDeformableSkinMeshGroups(ReadSession& s,
                                   IPhysicsSource& source,
                                   AttachedStage& as,
                                   uint32_t scope,
                                   const std::vector<std::string>& names)
{
    // ovxReadAttributes reports every name attrNamesForType does not advertise as an unsupported attribute
    // and drops it before dispatch, so `points` is the only name that reaches this builder.
    if (std::find(names.begin(), names.end(), omni::physx::OvxAttr::kPoints) == names.end())
        return;

    InternalPhysXDatabase& db = as.getInternalPhysXDatabase();
    const uint64_t dbEpochNow = as.recordVersion.load(std::memory_order_relaxed);
    std::vector<PxScene*> live;

    for (const InternalDatabase::Record& rec : db.getRecords())
    {
        if (rec.mType != omni::physx::ePTScene || !rec.mInternalPtr)
            continue;
        InternalScene* sc = reinterpret_cast<InternalScene*>(rec.mInternalPtr);
        PxScene* scene = sc->getScene();
        if (!scene)
            continue;
        live.push_back(scene);

        // Per scene, like the sim-mesh read: the skinned buffers belong to this scene's context, which
        // under multi-GPU is not the process-default manager.
        PxCudaContextManager* ctxMgr = scene->getCudaContextManager();
        // No omission is reported, unlike the sim-mesh read: a scene without a CUDA context has no
        // deformable bodies, so it has no skin meshes either.
        if (!ctxMgr || !ctxMgr->getCudaContext())
            continue;
        // The skinning events are recorded outside any capture, so a captured read cannot order against them.
        // Checked before the view is touched, which a capture could not rebuild either.
        if (s.caller.capturing)
        {
            bool anyRow = false;
            forEachSkinMeshRow(sc, [&](InternalDeformableBody*, PxDeformableBody*, uint32_t, carb::Uint2)
                               { anyRow = true; });
            if (!anyRow)
                continue;
            s.refuse("the stream is being captured into a CUDA graph, and a deformable skin-mesh read orders "
                     "against the skinning of each step, which a capture cannot record");
            return;
        }
        PxScopedCudaLock _lock(*ctxMgr);
        // The column is gathered on the read's stream from a buffer the query holds (ADR-0055).
        const QueryDeviceBuffers::Key heldKey{ scene, nullptr, QueryDeviceBuffers::kReadSkinMeshColumns };

        SkinMeshReadCacheEntry& ce = g_skinMeshCache[scene];
        if (ce.dbEpoch != dbEpochNow)
            ce.clearRows();
        if (!ce.view)
        {
            std::vector<omni::physx::tensors::PointSetReadEntry> entries;
            collectSkinMeshEntries(sc, entries, ce);
            if (!entries.empty())
                ce.view.reset(new omni::physx::tensors::GpuPointSetReadView(
                    ctxMgr, entries, omni::physx::tensors::PointSetSourceLayout::eVec3));
            if (!ce.view || !ce.view->isUsable())
            {
                // Same split as the sim-mesh read. A scene with no skinned mesh produces no entries, which
                // is an answer. A non-empty entry set that yields an unusable view is a failure.
                if (!entries.empty())
                    failSkinMeshBackend(s, PointSetFailure::eViewUnbuildable);
                ce.clearRows();
                continue;
            }
            ce.dbEpoch = dbEpochNow;
        }

        const PxU32 numRows = ce.view->getCount();
        const PxU32 columnFloats = ce.view->columnFloats();
        if (numRows == 0 || columnFloats == 0)
            continue;

        // Resolved every read and never cached, for the same reason the sim-mesh read re-resolves its
        // matrices: the epoch above cannot see a transform change. One entry per ROW, so it is cheap. They
        // head the buffer the query holds for the column, uploaded only when they changed.
        std::vector<omni::physx::tensors::PointSetTransform> xf(numRows);
        for (PxU32 i = 0; i < numRows; ++i)
            toPointSetTransform(ce.ownerBodies[i]->mWorldToSkinMeshTransforms[ce.skinMeshIndices[i]], xf[i]);
        const uint8_t* const xfBytes = reinterpret_cast<const uint8_t*>(xf.data());
        std::vector<uint8_t> head(xfBytes, xfBytes + xf.size() * sizeof(omni::physx::tensors::PointSetTransform));
        const size_t columnBytes = size_t(columnFloats) * sizeof(float);
        const size_t scratchBytes = head.size();
        const uint64_t version = heldReadVersion(head, dbEpochNow, columnBytes ^ (uint64_t(scratchBytes) << 32));
        const size_t held =
            holdReadBuffer(s, ctxMgr, heldKey, columnBytes, scratchBytes, std::move(head), nullptr, 0, version);
        if (held == SIZE_MAX)
        {
            if (!s.refused)
                failSkinMeshBackend(s, PointSetFailure::eColumnAlloc);
            return;
        }
        const CUdeviceptr columnBase = s.held[held].buffer.data;
        const omni::physx::tensors::GpuPointSetReadView* const view = ce.view.get();
        PxCudaContextManager* const manager = ctxMgr;
        s.held[held].gathers.push_back(
            [view, manager, sc, columnBase, columnFloats](const omni::physx::tensors::OvStageDeviceReadArgs& args)
            {
                using Column = omni::physx::tensors::GpuPointSetReadView::Column;
                PxCudaContext* const cu = manager->getCudaContext();
                // Before any device work of this read: everything below runs on the read's stream after this wait.
                if (!orderAfterSkinning(sc, cu, args.stream))
                {
                    CARB_LOG_ERROR("ovphysx read: deformable skin mesh %s",
                                   pointSetFailureText(PointSetFailure::eSourceOrdering));
                    return false;
                }
                // Zeroed as the sim-mesh column is: the gather skips a null-source record.
                if (cu->memsetD32Async(columnBase, 0u, columnFloats, args.stream) != 0)
                {
                    CARB_LOG_ERROR("ovphysx read: %s", pointSetFailureText(PointSetFailure::eColumnZero));
                    return false;
                }
                const omni::physx::tensors::PointSetTransform* const transforms =
                    static_cast<const omni::physx::tensors::PointSetTransform*>(args.scratch);
                if (!view->readColumnOvStage(Column::ePoints, reinterpret_cast<void*>(columnBase), transforms, args))
                {
                    CARB_LOG_ERROR("ovphysx read: deformable skin mesh %s",
                                   pointSetFailureText(PointSetFailure::eGatherLaunch));
                    return false;
                }
                // The reverse edge, recorded the moment the gather is enqueued.
                if (!orderNextSkinningAfterGather(sc, cu, args.stream))
                {
                    CARB_LOG_ERROR("ovphysx read: deformable skin mesh %s",
                                   pointSetFailureText(PointSetFailure::eSourceOrdering));
                    return false;
                }
                return true;
            });
        const int devOrd = static_cast<int>(ctxMgr->getDevice());

        // ACTIVE scope follows the OWNER: a skin mesh has no sleep state of its own. Applied here, not in
        // the view, which is cached over the whole scene and must not depend on the active set.
        std::vector<ObjectKey> keys;
        std::vector<PxU32> rows;
        keys.reserve(numRows);
        rows.reserve(numRows);
        for (PxU32 i = 0; i < numRows; ++i)
        {
            if (scope == omni::physx::kOvxActive && ce.ownerPxBodies[i]->isSleeping())
                continue;
            if (s.selection.active() && !s.selection.admits(ce.keys[i]))
                continue; // prim-set selection: emit only admitted skin meshes (the column gather stays full)
            keys.push_back(ce.keys[i]);
            rows.push_back(i);
        }
        if (keys.empty())
            continue;

        GroupStore g;
        g.isArray = true;
        g.deviceOrdinal = devOrd;
        g.ctxMgr = ctxMgr;
        g.held = held;
        g.shapes.reserve(rows.size());
        g.tensors.reserve(rows.size());
        for (size_t r = 0; r < rows.size(); ++r)
        {
            const PxU32 i = rows[r];
            g.shapes.push_back(static_cast<int64_t>(ce.view->pointCountFor(i)));
            DLTensor t{};
            t.data = reinterpret_cast<void*>(columnBase + size_t(ce.view->setOffsetFloats(i)) * sizeof(float));
            t.device = DLDevice{ kDLCUDA, devOrd };
            t.ndim = 1;
            t.dtype = DLDataType{ kDLFloat, 32, 3 };
            t.shape = nullptr; // patched to &g.shapes[r] at fetch, where the address is stable
            t.strides = nullptr;
            t.byte_offset = 0;
            g.tensors.push_back(t);
        }
        if (!finalizeArrayGroup(s, source, std::move(g), omni::physx::OvxAttr::kPoints, keys))
        {
            CARB_LOG_ERROR("ovphysx read: could not publish the deformable skin-mesh %s column",
                           omni::physx::OvxAttr::kPoints);
            s.backendFailed = true;
        }
    }

    purgeDeadSceneEntries(g_skinMeshCache, live);
}

// ----------------------------------------------------------------------------
// Deformable materials (one fixed row per material prim)
// ----------------------------------------------------------------------------

// Read straight off `PxDeformableMaterial`, not through the tensor binding's `DeformableMaterialView`: the
// database record already carries everything needed -- `mPtr` IS the PhysX material and `mKey` IS the prim it
// was authored on -- so a view would add a build, an entry list and a lifetime to manage for data reachable in
// one dereference. Constructing a binding view is also not free of side effects, and a read may not have any.
//
// Host columns, and not as a deferral. Material properties are simulation INPUTS -- the caller
// authors them and PhysX never writes them back -- so there is no device copy for a device column to
// come from. That is REQ-TENSOR-CPU-ONLY-001 as REQ-READ-ATTRS-001 AC-8 applies it to the rigid-body
// properties, and the same reasoning lands here unchanged.

// Which getter serves an attribute, and whether the attribute exists on a volume material at all.
// Split by KIND rather than padded: PhysX puts thickness and the two bending terms on
// PxDeformableSurfaceMaterial only, and the tensor binding reports 0.0 for them on a volume material.
// This read omits the row instead -- REQ-READ-ATTRS-001 AC-9's rule that an object with no source
// for an attribute gets no value rather than a zero that reads as measured. A caller asking for
// `bendingStiffness` therefore gets a group covering the surface materials only, which is the same
// per-attribute prim subset the topology columns already produce.
struct MaterialAttributeRow
{
    const char* name;
    bool surfaceOnly;
    float (*read)(const PxDeformableMaterial&);
};

constexpr auto ioReadDeformableDynamicFriction = [](const PxDeformableMaterial& m) { return m.getDynamicFriction(); };
constexpr auto ioReadDeformableYoungsModulus = [](const PxDeformableMaterial& m) { return m.getYoungsModulus(); };
constexpr auto ioReadDeformablePoissonsRatio = [](const PxDeformableMaterial& m) { return m.getPoissons(); };
constexpr auto ioReadDeformableElasticityDamping = [](const PxDeformableMaterial& m) { return m.getElasticityDamping(); };
constexpr auto ioReadDeformableBendingStiffness = [](const PxDeformableMaterial& m) { return static_cast<const PxDeformableSurfaceMaterial&>(m).getBendingStiffness(); };
constexpr auto ioReadDeformableThickness = [](const PxDeformableMaterial& m) { return static_cast<const PxDeformableSurfaceMaterial&>(m).getThickness(); };
constexpr auto ioReadDeformableBendingDamping = [](const PxDeformableMaterial& m) { return static_cast<const PxDeformableSurfaceMaterial&>(m).getBendingDamping(); };

const MaterialAttributeRow kMaterialAttributes[] = {
#include "generated/kMaterialAttributes.inc"
};

const MaterialAttributeRow* materialRowFor(const std::string& name)
{
    for (const MaterialAttributeRow& row : kMaterialAttributes)
        if (name == row.name)
            return &row;
    return nullptr;
}

void buildDeformableMaterialGroups(ReadSession& s, IPhysicsSource& source, AttachedStage& as, const std::vector<std::string>& names)
{
    const size_t firstMaterialGroup = s.groups.size();

    // Exhaustive by NAME, never by position or width: every column here is a single f32, so nothing about a
    // value identifies which attribute it is. An unhandled name warns and yields nothing rather than falling
    // through to a neighbour (REQ-READ-ATTRS-001 AC-4).
    std::vector<const MaterialAttributeRow*> wanted;
    for (const std::string& nm : names)
    {
        if (const MaterialAttributeRow* row = materialRowFor(nm))
            wanted.push_back(row);
        else
            CARB_LOG_WARN("ovxReadAttributes: '%s' is not a deformable material attribute — skipped.", nm.c_str());
    }
    if (wanted.empty())
        return;

    // One walk for every requested attribute, not one per attribute.
    struct MaterialRow
    {
        ObjectKey key;
        const PxDeformableMaterial* material;
        bool isSurface;
    };
    std::vector<MaterialRow> materials;
    InternalPhysXDatabase& db = as.getInternalPhysXDatabase();
    for (const InternalDatabase::Record& rec : db.getRecords())
    {
        const bool recordSaysSurface = rec.mType == omni::physx::ePTDeformableSurfaceMaterial;
        if ((rec.mType != omni::physx::ePTDeformableVolumeMaterial && !recordSaysSurface) || !rec.mPtr)
            continue;
        const PxDeformableMaterial* material = static_cast<const PxDeformableMaterial*>(rec.mPtr);

        // Drop materials the selection excludes BEFORE computing or logging anything about them, so a
        // selected read's diagnostics cover only the materials it actually emits.
        if (s.selection.active() && !s.selection.admits(rec.mKey))
            continue; // prim-set selection: keep only admitted materials (enumerated fresh, no cache)

        // PhysX decides which kind this is, not the record. `isSurface` is what the three
        // surface-only getters downcast on, so deriving it from the record type would make a
        // mislabelled record undefined behaviour; asking PxBase::is<>() makes it an omitted row
        // instead, which is what AC-9 already says to do with a property an object does not have.
        const bool surface = material->is<PxDeformableSurfaceMaterial>();
        if (surface != recordSaysSurface)
        {
            CARB_LOG_WARN("ovxReadAttributes: deformable material is recorded as %s but PhysX reports "
                          "%s — its surface-only properties are omitted.",
                          recordSaysSurface ? "surface" : "volume", surface ? "surface" : "volume");
        }
        materials.push_back({ rec.mKey, material, surface });
    }
    if (materials.empty())
        return;

    // One prim list for the whole read where the prim sets coincide. They do not always: a
    // surface-only attribute covers a subset, and a shared list must describe exactly the prims its
    // group carries, so the sharing is keyed on which subset an attribute needs.
    ovx_primpath_list_t allList = OVX_INVALID_PRIMPATH_LIST;
    ovx_primpath_list_t surfaceList = OVX_INVALID_PRIMPATH_LIST;

    for (const MaterialAttributeRow* row : wanted)
    {
        GroupStore g;
        std::vector<ObjectKey> keys;
        keys.reserve(materials.size());
        g.floats.reserve(materials.size());
        for (const MaterialRow& m : materials)
        {
            if (row->surfaceOnly && !m.isSurface)
                continue; // AC-9: a volume material has no such property, so it contributes no row
            keys.push_back(m.key);
            g.floats.push_back(row->read(*m.material));
        }
        if (keys.empty())
            continue;

        // Keyed on WHICH subset the attribute takes, not on how many rows it happened to produce.
        // A count is identity by proxy: it is sound only while `surface` is the one proper subset,
        // and it says nothing about that -- add a volume-only property later and two different
        // subsets of equal size would share one list describing the wrong prims, silently, because
        // a shared list must describe exactly the prims its group carries. Costs one extra interned
        // list in the all-surface scene, where the two subsets coincide.
        if (!finalizeGroup(s, source, std::move(g), row->name, keys, static_cast<int64_t>(keys.size()), 1,
                           /*canonicalHandles*/ nullptr, row->surfaceOnly ? &surfaceList : &allList))
        {
            rollbackGroups(s, firstMaterialGroup);
            s.backendFailed = true;
            return;
        }
    }
}

// ----------------------------------------------------------------------------
// Particle sets (points / velocities — an array group per particle-set prim)
// ----------------------------------------------------------------------------

// Per scene: the read's own device view over this scene's particle sets, plus what the emit needs
// about each one. The object-lifetime epoch guards pointers; live row and omitted-set checks also
// catch resizes and newly available buffers without a database-record change.
struct ParticleReadCacheEntry
{
    uint64_t dbEpoch = 0;
    std::unique_ptr<omni::physx::tensors::GpuPointSetReadView> view;
    std::vector<ObjectKey> keys; // one per view row, in the view's order
    std::vector<InternalParticleSet*> sets; // ditto: the reframe matrix and the pending flags
    std::vector<InternalParticleSet*> omittedSets; // scene-owned sets with no readable row at build
    // What the view was BUILT from, kept so a read can tell whether it still holds. Not derivable
    // from the view: it uploads these to the device records and does not retain them. See the
    // re-validation in buildParticleGroups for why the object-lifetime epoch cannot cover this.
    std::vector<const ::physx::PxVec4*> builtPositions;
    std::vector<::physx::PxU32> builtCounts;

    // Drops the view and what it was built from.
    void drop()
    {
        view.reset();
        keys.clear();
        sets.clear();
        omittedSets.clear();
        builtPositions.clear();
        builtCounts.clear();
    }
};
std::unordered_map<const PxScene*, ParticleReadCacheEntry> g_particleReadCache;

// Whether `ps` belongs to `scene`: through its parent system's owning scene, which a runtime enable of the
// system does not change (the system's actor leaves and re-enters the PxScene, but the set stays the scene's).
bool particleSetInScene(const InternalParticleSet* ps, const PxScene* scene)
{
    const InternalPbdParticleSystem* system = ps->mParentParticleSystem;
    return system && system->mPS && system->mPhysXScene && system->mPhysXScene->getScene() == scene;
}

// Every particle set in `sc` that can actually serve, in a stable order.
//
// A set still pending its first upload IS included, with its device pointers like any other. The
// device buffer has not been written yet, so the gather fills its slice with whatever was there --
// and `patchPendingSets` below overwrites that slice with the authored host values afterwards.
//
// Dropping a pending set instead would break the contract: a pre-step read is REQUIRED to return the authored
// positions, exactly as rigid-body and deformable pre-step reads do (TestParticles asserts it by name --
// NvBugs 6481119).
//
// One walk over db.getRecords() PER SCENE rather than one per read bucketed by scene, because it runs only on
// a cache MISS and a particle set has no per-scene list to iterate the way `sc->mVolumeDeformableBodies`
// gives the deformable path one. If InternalScene ever grows a particle-set list, this should use it.
void collectParticleEntries(InternalScene* sc,
                            std::vector<omni::physx::tensors::PointSetReadEntry>& entries,
                            ParticleReadCacheEntry& ce)
{
    InternalPhysXDatabase& db = sc->getAttachedStage().getInternalPhysXDatabase();

    // Built from empty rather than appended to, so this function's result depends on the scene alone
    // and not on what the caller happened to leave behind -- the same contract collectDeformableEntries
    // states. Every push below adds to five parallel vectors, so one missed clear would desynchronise
    // them against each other, not merely lengthen them.
    entries.clear();
    ce.keys.clear();
    ce.sets.clear();
    ce.omittedSets.clear();
    ce.builtPositions.clear();
    ce.builtCounts.clear();

    // Sized off the record count on first use, not grown per push: a scene made mostly of particle
    // sets would otherwise reallocate its way up every time the epoch moves.
    bool reserved = false;
    for (const InternalDatabase::Record& rec : db.getRecords())
    {
        if (rec.mType != omni::physx::ePTParticleSet || !rec.mInternalPtr)
            continue;
        InternalParticleSet* ps = reinterpret_cast<InternalParticleSet*>(rec.mInternalPtr);

        // NOT filtered on mEnabled here. It is runtime-mutable and disabling a set retires no
        // database record, so the object-lifetime epoch guarding this cache cannot see it -- a set
        // disabled after the cache was built would keep being published. The live check is at the
        // emit instead. Counts and buffers decide whether a row exists now, but an omitted set is
        // retained for cache revalidation: resize can make a zero-particle set nonempty again.

        // Scene identity through the parent system, the same route the per-set CUDA context is
        // resolved by: a particle set has no scene of its own. The system's owning scene, not its
        // PxPBDParticleSystem::getScene(): disabling a system removes its actor from the scene, which
        // would drop its sets from a cached view that nothing invalidates (NVBug 7083790). Whether the
        // system is enabled is a live check at the emit, like mEnabled of the set.
        if (!particleSetInScene(ps, sc->getScene()))
            continue;

        if (ps->mNumParticles == 0 || !ps->mParticleBuffer)
        {
            ce.omittedSets.push_back(ps);
            continue;
        }

        omni::physx::tensors::PointSetReadEntry e;
        e.positions = reinterpret_cast<const PxVec4*>(ps->mParticleBuffer->getPositionInvMasses());
        e.velocities = reinterpret_cast<const PxVec4*>(ps->mParticleBuffer->getVelocities());
        e.numPoints = ps->mNumParticles;
        if (!e.positions || !e.velocities)
        {
            ce.omittedSets.push_back(ps);
            continue;
        }

        if (!reserved)
        {
            const size_t bound = db.getRecords().size();
            entries.reserve(bound);
            ce.keys.reserve(bound);
            ce.sets.reserve(bound);
            reserved = true;
        }
        // All five pushed together, below every `continue` above: they are parallel arrays indexed
        // by view row, so a push that some rows skip would desynchronise them against each other
        // rather than merely shorten one.
        entries.push_back(e);
        ce.keys.push_back(ps->mKey);
        ce.sets.push_back(ps);
        // PointSetReadEntry holds an untyped pointer. This view is eVec4, so the staleness check stores
        // the PxVec4 pointer it compares.
        ce.builtPositions.push_back(static_cast<const PxVec4*>(e.positions));
        ce.builtCounts.push_back(e.numPoints);
    }
}

} // namespace (reopened below)

namespace omni::physx::ovx
{
// The particle counterpart of instancerWriteTargets (ADR-0012). It hands back the SETS
// rather than a view, because the write's destination is each set's staging pair -- see
// ParticleWriteTargets for why that is the mechanism and not a shortcut.
//
// collectParticleEntries is called rather than reimplemented so the write inherits the read's
// admission rules whole: a set with no particles, no buffer, or belonging to another scene is
// skipped identically, and the ORDER matches, which is what lets a caller read a column and write it
// straight back.
//
// The scratch cache entry is deliberate. The enumeration fills one, and the write wants only three
// of its five parallel arrays; reusing the read's cached entry instead would mean this call could
// invalidate a read cache as a side effect.
bool particleWriteTargets(::physx::PxScene* scene, const uint32_t /*scope*/, ParticleWriteTargets& out)
{
    out.keys.clear();
    out.sets.clear();
    out.counts.clear();

    SourceContext ctx;
    if (!getSceneSourceContext(scene, "particleWriteTargets", ctx))
        return false;

    InternalScene* sc = nullptr;
    for (const ScenePair& pair : allPhysicsScenesWithInternal(*ctx.stage))
    {
        if (pair.first == scene)
        {
            sc = pair.second;
            break;
        }
    }
    if (!sc)
        return true; // not a live physics scene: no sets to offer, not a failure

    std::vector<omni::physx::tensors::PointSetReadEntry> entries;
    ParticleReadCacheEntry scratch;
    collectParticleEntries(sc, entries, scratch);

    out.keys = std::move(scratch.keys);
    out.sets = std::move(scratch.sets);
    out.counts.reserve(scratch.builtCounts.size());
    for (const PxU32 n : scratch.builtCounts)
        out.counts.push_back(uint32_t(n));
    return true;
}
} // namespace omni::physx::ovx

namespace
{

// A particle column that could not be gathered has to SAY so, for the reason spelled out at
// ReadSession::backendFailed: without it the read reports success and then runs out of groups.
// Suppression is per cause, because CARB_LOG_ERROR_ONCE latches at its single expansion point and
// would otherwise print only whichever cause fired first for the life of the process.
void failParticleBackend(ReadSession& session, PointSetFailure which)
{
    static bool logged[size_t(PointSetFailure::eCount)] = {};
    bool& seen = logged[size_t(which)];
    if (!seen)
    {
        seen = true;
        CARB_LOG_ERROR("ovphysx read: particle column(s) could not be gathered (%s); they are omitted.",
                       pointSetFailureText(which));
    }
    session.backendFailed = true;
}

// Whether `sc` holds a particle set: one of its particle systems has one. No walk of the object database.
bool sceneHoldsParticleSet(const InternalScene& sc)
{
    for (const InternalPbdParticleSystem* system : sc.mParticleSystems)
        if (system && !system->mParticleSets.empty())
            return true;
    return false;
}

void buildParticleGroups(ReadSession& s,
                         IPhysicsSource& source,
                         AttachedStage& as,
                         const std::vector<std::string>& names)
{
    bool wantPoints = false, wantVel = false;
    for (const std::string& nm : names)
    {
        if (nm == omni::physx::OvxAttr::kPoints || nm == omni::physx::OvxAttr::kPositions) wantPoints = true;
        else if (nm == omni::physx::OvxAttr::kVelocities) wantVel = true;
        // The public request is canonicalized before dispatch; only points is emitted.
        else CARB_LOG_WARN("ovxReadAttributes: '%s' is not a particle output attribute "
                           "(only points / positions / velocities) — skipped.", nm.c_str());
    }
    if (!wantPoints && !wantVel)
        return;

    InternalPhysXDatabase& db = as.getInternalPhysXDatabase();
    const uint64_t dbEpochNow = as.recordVersion.load(std::memory_order_relaxed);
    std::vector<PxScene*> live;

    for (const InternalDatabase::Record& rec : db.getRecords())
    {
        if (rec.mType != omni::physx::ePTScene || !rec.mInternalPtr)
            continue;
        InternalScene* sc = reinterpret_cast<InternalScene*>(rec.mInternalPtr);
        PxScene* scene = sc->getScene();
        if (!scene)
            continue;
        live.push_back(scene);
        // A scene holding no particle set has nothing to read, and the read outside a capture parks no buffer for
        // it, so a captured read skips it too. A view it kept from sets since removed is dropped outside a capture.
        if (!sceneHoldsParticleSet(*sc))
        {
            const std::unordered_map<const PxScene*, ParticleReadCacheEntry>::iterator kept =
                g_particleReadCache.find(scene);
            PxCudaContextManager* const keptCtx = scene->getCudaContextManager();
            if (!s.caller.capturing && kept != g_particleReadCache.end() && kept->second.view && keptCtx)
            {
                PxScopedCudaLock lock(*keptCtx);
                kept->second.drop();
            }
            continue;
        }

        if (!s.attributeResults.empty())
            for (const InternalDatabase::Record& particleRecord : db.getRecords())
            {
                if (particleRecord.mType != ePTParticleSet || !particleRecord.mInternalPtr)
                    continue;
                const InternalParticleSet* set = reinterpret_cast<InternalParticleSet*>(particleRecord.mInternalPtr);
                if (!particleSetInScene(set, scene) || !set->mParentParticleSystem->mEnabled ||
                    !s.selection.admits(set->mKey) || set->mNumParticles == 0)
                    continue;
                if (!set->mEnabled || !scene->getCudaContextManager() ||
                    !scene->getCudaContextManager()->getCudaContext())
                    s.omit(names, kOvxReadOmissionUnsupportedConfiguration);
                else if (!set->mParticleBuffer || !set->mParticleBuffer->getPositionInvMasses() ||
                         !set->mParticleBuffer->getVelocities())
                    s.omit(names, kOvxReadOmissionNotReady);
            }

        // Per scene rather than once for the read: under /physics/sceneMultiGPUMode scenes are
        // handed round-robin context managers, so the buffers below are not all on one device.
        PxCudaContextManager* ctxMgr = scene->getCudaContextManager();
        if (!ctxMgr || !ctxMgr->getCudaContext())
        {
            // Not a failure: particles are device-only by design (ADR-0008 Decision 9), so a sim
            // with no CUDA context cannot produce this column at all -- structural, not transient.
            CARB_LOG_WARN("ovxReadAttributes: particle read needs a CUDA context — none available.");
            continue;
        }
        PxScopedCudaLock _lock(*ctxMgr);
        // Every column is gathered on the read's stream from a buffer the query holds (ADR-0055).
        const QueryDeviceBuffers::Key heldKey{ scene, nullptr, QueryDeviceBuffers::kReadParticleColumns };
        // A captured read follows one outside the capture, which built the view it reads: building one allocates.
        if (s.caller.capturing && !(s.queryBuffers && s.queryBuffers->parked(heldKey)))
        {
            s.refuse(kCaptureNeedsHeldPlan);
            return;
        }

        ParticleReadCacheEntry& ce = g_particleReadCache[scene];
        bool stale = ce.view && ce.dbEpoch != dbEpochNow;

        // The epoch is NOT sufficient for this cache, and the difference is a dangling device
        // pointer rather than a stale filter.
        //
        // `InternalParticleSet::resize()` runs on an ordinary USD edit -- authoring `points` or
        // `velocities` on the set prim reaches it through updateParticlePositions -- and it mutates
        // both of the things a cached row is built from, in two ways that the object-lifetime epoch
        // cannot see because neither creates nor retires a record:
        //
        //   * a resize within mMaxParticles just assigns mNumParticles, so a cached `numPoints`
        //     over-reports (publishing retired particles as measured state) or under-reports
        //     (silently truncating the row);
        //   * a resize PAST mMaxParticles releases mParticleBuffer, builds a new one, and patches
        //     the database record in place (`objectRecord->mPtr = mParticleBuffer`) rather than
        //     retiring it. The record upload happens once at view construction and never again, so
        //     the gather would dereference the RELEASED buffer.
        //
        // So the cached rows are re-validated against the live set here, at O(numSets) -- the same
        // order as the mEnabled filter below, and for the same underlying reason that filter exists:
        // a runtime-mutable property the epoch is blind to. This one has to rebuild rather than
        // filter, because what changed is what the view was BUILT from. Only once the epoch holds: a retired set's
        // pointer is not followed.
        if (ce.view && !stale)
        {
            stale = ce.sets.size() != ce.builtPositions.size() || ce.sets.size() != ce.builtCounts.size();
            for (size_t i = 0; !stale && i < ce.sets.size(); ++i)
            {
                // mParticleBuffer only. Non-nullness is guaranteed at build by
                // collectParticleEntries, the same invariant the staging and emit loops rely on --
                // and this runs after the epoch check, so ps is no less resolved here than there.
                const InternalParticleSet* ps = ce.sets[i];
                if (!ps->mParticleBuffer)
                {
                    stale = true;
                    break;
                }
                // Both halves matter: the COUNT decides the row's length, and the BUFFER is what the
                // uploaded record points at.
                stale = ps->mNumParticles != ce.builtCounts[i] ||
                        reinterpret_cast<const PxVec4*>(ps->mParticleBuffer->getPositionInvMasses()) !=
                            ce.builtPositions[i];
            }
            for (const InternalParticleSet* ps : ce.omittedSets)
            {
                if (stale)
                    break;
                stale = ps->mNumParticles != 0 && ps->mParticleBuffer &&
                        ps->mParticleBuffer->getPositionInvMasses() && ps->mParticleBuffer->getVelocities();
            }
        }
        // Refused before the view is touched: tearing it down waits for the device and frees, and building one
        // allocates and uploads, none of which a capture can hold.
        if (s.caller.capturing && (!ce.view || stale))
        {
            s.refuse("an object was created or removed, or a particle set resized, since the query's last read "
                     "outside the capture, and a captured read cannot rebuild the particle view it reads");
            return;
        }
        if (stale)
            ce.drop();
        if (!ce.view)
        {
            std::vector<omni::physx::tensors::PointSetReadEntry> entries;
            collectParticleEntries(sc, entries, ce);
            if (!entries.empty())
                ce.view.reset(new omni::physx::tensors::GpuPointSetReadView(
                    ctxMgr, entries, omni::physx::tensors::PointSetSourceLayout::eVec4));
            if (!ce.view || !ce.view->isUsable())
            {
                // A scene holding no servable particle set is an ANSWER, not a failure -- and note
                // that "no servable set" includes every set still pending its first upload, which is
                // a transient state a caller should not see reported as a backend error.
                if (!entries.empty())
                    failParticleBackend(s, PointSetFailure::eViewUnbuildable);
                ce.drop();
                continue;
            }
            ce.dbEpoch = dbEpochNow;
        }

        const PxU32 numSets = ce.view->getCount();
        const PxU32 columnFloats = ce.view->columnFloats();
        if (numSets == 0 || columnFloats == 0)
            continue;

        // World -> prim-local, from the RUNTIME's own copy rather than by resolving the prim's transform out of
        // USD. InternalParticleSet::mWorldToLocal is maintained by the parse layer -- written at creation
        // (UsdInterfaceParticle.cpp) and rewritten on an xform change (UsdInterface.cpp) -- which is the same
        // guarantee InternalDeformableBody's mWorldToSimMesh carries, and the deformable read has always used it.
        //
        // Both are PxMat44d, so this is the element-wise narrow toPointSetTransform does, not a relayout: the
        // reframe moved off pxr's row-vector GfMatrix4f onto PhysX's column-vector PxMat44T, and a GfMatrix4f
        // wrapper here would have transposed the matrix silently.
        //
        // Resolved every read and never cached, for the reason the deformable path is not: moving the prim
        // changes this while creating and retiring nothing, so the object lifetime epoch guarding the view
        // cannot see it. One entry per SET, not per particle. They head the buffer the query holds for the
        // columns (ADR-0055), uploaded only when they changed.
        std::vector<omni::physx::tensors::PointSetTransform> xf(numSets);
        for (PxU32 i = 0; i < numSets; ++i)
            toPointSetTransform(ce.sets[i]->mWorldToLocal, xf[i]);
        uint32_t pointsColumn = 0, velocityColumn = 0;
        const uint32_t numColumns = (wantPoints ? 1u : 0u) + (wantVel ? 1u : 0u);
        const size_t totalFloats = size_t(columnFloats) * numColumns;
        uint32_t columnIdx = 0;
        pointsColumn = wantPoints ? columnIdx++ : 0u;
        velocityColumn = wantVel ? columnIdx++ : 0u;
        const int devOrd = static_cast<int>(ctxMgr->getDevice());

        // A set still pending its first upload has never had its device buffer written, so the gather fills its
        // slice with whatever was there. Its authored values live in the HOST buffer until the first step seeds
        // the device one, and a pre-step read has to return those -- so they are reframed here and copied over
        // that slice on the read's stream, which a capture cannot record. Reframed through
        // pointSetTransformPoint, the same function the kernel calls, so the two cannot disagree about a value
        // depending on which side of the first step it was read.
        struct PendingCopy
        {
            size_t dstFloats; // where this set's slice starts in the columns
            size_t offset;    // where its values start in `pending`, in floats
            size_t floats;
        };
        std::vector<PendingCopy> pendingCopies;
        std::vector<float> pending;
        const auto stagePendingSets = [&](uint32_t column, bool arePoints)
        {
            const uint32_t flag = arePoints ? ParticleBufferFlags::ePOSITIONS : ParticleBufferFlags::eVELOCITIES;
            for (PxU32 i = 0; i < numSets; ++i)
            {
                // Never null: collectParticleEntries skips a record with no mInternalPtr before pushing, so a
                // row exists only for a resolved set.
                InternalParticleSet* ps = ce.sets[i];
                const PxVec4* src = arePoints ? ps->mPositions : ps->mVelocities;
                const uint32_t n = ce.view->pointCountFor(i);
                if (!(ps->mUploadDirtyFlags & flag) || !src || n == 0)
                    continue;
                const size_t at = pending.size();
                pending.resize(at + size_t(n) * 3);
                for (uint32_t v = 0; v < n; ++v)
                {
                    const float src3[3] = { src[v].x, src[v].y, src[v].z };
                    // Velocities are WORLD on this path too -- the device column does not reframe them.
                    if (arePoints)
                        omni::physx::tensors::pointSetTransformPoint(xf[i], src3, &pending[at + v * 3]);
                    else
                        std::memcpy(&pending[at + v * 3], src3, sizeof(src3));
                }
                pendingCopies.push_back(
                    { size_t(column) * columnFloats + ce.view->setOffsetFloats(i), at, size_t(n) * 3 });
            }
        };
        if (wantPoints)
            stagePendingSets(pointsColumn, /*arePoints*/ true);
        if (wantVel)
            stagePendingSets(velocityColumn, /*arePoints*/ false);
        if (!pendingCopies.empty() && !s.hostReady("particle sets still pending their first upload", scene))
            return;

        const uint8_t* const xfBytes = reinterpret_cast<const uint8_t*>(xf.data());
        std::vector<uint8_t> head(xfBytes, xfBytes + xf.size() * sizeof(omni::physx::tensors::PointSetTransform));
        const size_t columnBytes = totalFloats * sizeof(float);
        const size_t scratchBytes = head.size();
        const uint64_t version =
            heldReadVersion(head, dbEpochNow, columnBytes ^ (uint64_t(scratchBytes) << 32));
        const size_t held =
            holdReadBuffer(s, ctxMgr, heldKey, columnBytes, scratchBytes, std::move(head), nullptr, 0, version);
        if (held == SIZE_MAX)
        {
            if (!s.refused)
                failParticleBackend(s, PointSetFailure::eColumnAlloc);
            return;
        }
        const CUdeviceptr columnBase = s.held[held].buffer.data;
        // Zeroed, for the same reason as the deformable path: a pending set's slice is patched onto the zero, so
        // a set the patch does not reach keeps whatever the zero left.
        const omni::physx::tensors::GpuPointSetReadView* const view = ce.view.get();
        PxCudaContextManager* const manager = ctxMgr;
        s.held[held].gathers.push_back(
            [view, manager, columnBase, totalFloats, columnFloats, wantPoints, wantVel, pointsColumn, velocityColumn,
             pendingCopies, pending](const omni::physx::tensors::OvStageDeviceReadArgs& args)
            {
                using Column = omni::physx::tensors::GpuPointSetReadView::Column;
                PxCudaContext* const cu = manager->getCudaContext();
                const auto columnPtr = [&](uint32_t idx)
                { return reinterpret_cast<void*>(columnBase + size_t(idx) * columnFloats * sizeof(float)); };
                if (cu->memsetD32Async(columnBase, 0u, totalFloats, args.stream) != 0)
                {
                    CARB_LOG_ERROR("ovphysx read: %s", pointSetFailureText(PointSetFailure::eColumnZero));
                    return false;
                }
                const omni::physx::tensors::PointSetTransform* const transforms =
                    static_cast<const omni::physx::tensors::PointSetTransform*>(args.scratch);
                bool ok = (!wantPoints ||
                           view->readColumnOvStage(Column::ePoints, columnPtr(pointsColumn), transforms, args)) &&
                          (!wantVel ||
                           view->readColumnOvStage(Column::eVelocities, columnPtr(velocityColumn), transforms, args));
                if (!ok)
                    CARB_LOG_ERROR("ovphysx read: particle %s", pointSetFailureText(PointSetFailure::eGatherLaunch));
                // A copy from pageable memory returns once it is staged, and lands before anything queued after it.
                for (const PendingCopy& copy : pendingCopies)
                {
                    if (ok && cu->memcpyHtoDAsync(columnBase + copy.dstFloats * sizeof(float), &pending[copy.offset],
                                                  copy.floats * sizeof(float), args.stream) != 0)
                    {
                        CARB_LOG_ERROR("ovphysx read: particle %s",
                                       pointSetFailureText(PointSetFailure::ePendingPatch));
                        ok = false;
                    }
                }
                return ok;
            });

        // ONE array group per attribute, carrying one tensor per prim -- not one group per set.
        //
        // The participating rows are resolved per READ, not taken from the cache, and that is a correctness
        // requirement: `mEnabled` flips at runtime (InternalParticleSet::setEnabled /
        // InternalPbdParticleSystem::setEnabled) and disabling a set creates and retires NO database record,
        // so `recordLifetimeEpoch` does not move and cached membership would never be rebuilt.
        //
        // What it does NOT have to guard is a dangling pointer: `setEnabled(false)` calls
        // PxPBDParticleSystem::removeParticleBuffer, which DETACHES the buffer but does not release
        // it -- the release is `SAFE_RELEASE(mParticleBuffer)` in ~InternalParticleSet, and that
        // destruction does retire a record and does move the epoch. So `PointSetReadEntry::positions`
        // stays valid across a disable; the gather may read a detached buffer's stale values for
        // that row, and this filter is what stops those values being published.
        //
        // The same shape the deformable path uses for `isSleeping()`, and for the same reason.
        std::vector<ObjectKey> keys;
        std::vector<PxU32> rows;
        keys.reserve(numSets);
        rows.reserve(numSets);
        for (PxU32 i = 0; i < numSets; ++i)
        {
            const InternalParticleSet* ps = ce.sets[i];
            // The set's and its system's mEnabled, and mParticleBuffer -- all flip at runtime without
            // retiring the record. Non-nullness of the parent system is guaranteed at build by
            // collectParticleEntries (particleSetInScene), so checking it here would imply a case
            // that cannot happen.
            if (!ps->mEnabled || !ps->mParentParticleSystem->mEnabled || !ps->mParticleBuffer)
                continue;
            if (s.selection.active() && !s.selection.admits(ce.keys[i]))
                continue; // prim-set selection: emit only admitted particle sets (gather stays full)
            keys.push_back(ce.keys[i]);
            rows.push_back(i);
        }
        if (keys.empty())
            continue; // every set in this scene is disabled -- an answer, not a failure

        ovx_primpath_list_t sharedList = OVX_INVALID_PRIMPATH_LIST;
        auto emit = [&](const char* name, uint32_t column)
        {
            GroupStore g;
            g.isArray = true;
            g.deviceOrdinal = devOrd;
            g.ctxMgr = ctxMgr;
            g.held = held;
            g.shapes.reserve(rows.size());
            g.tensors.reserve(rows.size());
            const CUdeviceptr base = columnBase + size_t(column) * columnFloats * sizeof(float);
            for (size_t r = 0; r < rows.size(); ++r)
            {
                const PxU32 i = rows[r];
                g.shapes.push_back(static_cast<int64_t>(ce.view->pointCountFor(i)));
                DLTensor t{};
                t.data = reinterpret_cast<void*>(base + size_t(ce.view->setOffsetFloats(i)) * sizeof(float));
                t.device = DLDevice{ kDLCUDA, devOrd };
                t.ndim = 1;
                t.dtype = DLDataType{ kDLFloat, 32, 3 };
                t.shape = nullptr; // patched to &g.shapes[r] at fetch, where the address is stable
                t.strides = nullptr;
                t.byte_offset = 0;
                g.tensors.push_back(t);
            }
            if (!finalizeArrayGroup(s, source, std::move(g), name, keys, nullptr, &sharedList))
            {
                // Publishing is where the prim list is built, so a failure here drops the whole
                // column. The drain would still reach END_OF_ITERATION, handing the caller a short
                // result that reads as a complete one -- so fail the read instead of omitting it.
                CARB_LOG_ERROR("ovphysx read: could not publish the %s column", name);
                s.backendFailed = true;
            }
        };

        // Emit in canonical request order.
        //
        // AC-9: a column the gather could not produce is OMITTED, never published zero-filled.
        for (const std::string& nm : names)
        {
            if (nm == omni::physx::OvxAttr::kPoints || nm == omni::physx::OvxAttr::kPositions)
                emit(nm.c_str(), pointsColumn);
            else if (nm == omni::physx::OvxAttr::kVelocities)
                emit(nm.c_str(), velocityColumn);
        }
    }

    purgeDeadSceneEntries(g_particleReadCache, live);
}

// Character controllers have no readable columns. Their pose is the rigid-body position and
// orientation of the controller prim, with the capsule-axis correction applied.
void warnCctHasNoReadableAttributes(const std::vector<std::string>& names)
{
    for (const std::string& name : names)
        CARB_LOG_WARN("ovxReadAttributes: '%s' is not a character-controller output attribute. "
                      "Read the controller prim as a rigid body. 'move' is write-only.",
                      name.c_str());
}

// ----------------------------------------------------------------------------
// Contact sensors (kOvxContactSensor)
// ----------------------------------------------------------------------------

// The PhysXScene owning `scene`, or null. Resolved once per scene: the read reads both this scene's last
// step dt (getCurrentTimeStep) and its own contact report (getContactReport) off it, rather than repeating
// the owner lookup for each.
const PhysXScene* contactPhysXScene(PxScene* scene)
{
    if (scene)
        return OmniPhysX::getInstance().getPhysXSetup().findPhysXScene(scene);
    return nullptr;
}

// The owning scene of `key` when it is a sensor row -- a body whose contacts PhysX reports (one carrying
// PhysxContactReportAPI, or a link of an articulation carrying it, which setupContactReportToArticulation
// registers), OR, on a host scene only, a collider carrying the schema (the binding admits it as its own
// sensor too) -- and null otherwise, or when it is in no scene. These are the kOvxContactSensor rows: the
// bodies the full contact report covers, plus a reporting collider on host scenes (collider rows are
// host-only, as the device reducer cannot serve a shape key). Resolved from the KEY (the identity the
// contact headers carry), not a record pointer, since callers do not filter by record type.
PxScene* reportingBodyScene(AttachedStage& as,
                            const ObjectDb& objectDb,
                            const std::vector<InternalDatabase::Record>& records,
                            const ObjectKey& key)
{
    using omni::physx::tensors::BaseSimulationView;
    if (objectDb.getSchemaAPIs(key) & SchemaAPIFlag::eContactReportAPI)
    {
        PxActor* actor = static_cast<PxActor*>(BaseSimulationView::resolvePhysXPtr(&as, key, omni::physx::ePTActor));
        if (!actor)
            actor = static_cast<PxActor*>(BaseSimulationView::resolvePhysXPtr(&as, key, omni::physx::ePTLink));
        if (actor)
            return actor->getScene();
        // A collider carrying the schema is its own sensor row -- but host-only. The host reducer attributes
        // each contact pair to both its actor's row and its collider's row (ContactReadReduction), so the
        // collider reads its own shape's contacts while its body keeps the aggregate. The device reducer
        // resolves no shape key, so a collider row would read a silent zero indistinguishable from "no
        // contact"; a DirectGPU scene therefore does not offer it as a row at all, as the event family is
        // omitted there rather than zero-filled.
        PxShape* const shape = static_cast<PxShape*>(BaseSimulationView::resolvePhysXPtr(&as, key, omni::physx::ePTShape));
        PxRigidActor* const shapeActor = shape ? shape->getActor() : nullptr;
        PxScene* shapeScene = shapeActor ? shapeActor->getScene() : nullptr;
        if (shape && !shape->isExclusive())
        {
            // Point-instancer prototypes share a shape across actors, so getActor() is null.
            // Its attachment-owned shape record retains the scene without scanning those actors.
            const InternalShape* const internalShape = reinterpret_cast<const InternalShape*>(
                getObjectDataOrID<ObjectDataQueryType::eINTERNAL_PTR>(
                    key, ePTShape, as.getInternalPhysXDatabase(), as));
            shapeScene = internalShape && internalShape->mPhysicsScene ? internalShape->mPhysicsScene->getScene() : nullptr;
        }
        if (shapeScene && shapeScene->getFlags().isSet(::physx::PxSceneFlag::eENABLE_DIRECT_GPU_API))
            return nullptr; // collider rows are host-only; the device cannot serve a shape key
        return shapeScene;
    }
    PxArticulationLink* const link =
        static_cast<PxArticulationLink*>(BaseSimulationView::resolvePhysXPtr(&as, key, omni::physx::ePTLink));
    if (!link)
        return nullptr;
    // An articulation's userData is its database record index, as a link's is.
    const size_t articulationRecord = reinterpret_cast<size_t>(link->getArticulation().userData);
    if (articulationRecord >= records.size() ||
        !(objectDb.getSchemaAPIs(records[articulationRecord].mKey) & SchemaAPIFlag::eContactReportAPI))
        return nullptr;
    return link->getScene();
}

// One scene's kOvxContactSensor rows for a read: the sensors in row order and, for a contact query, each
// sensor's filter keys row-major (empty for every other query).
struct ContactSceneRows
{
    PxScene* scene = nullptr;
    std::vector<ObjectKey> sensors;
    std::vector<ObjectKey> filters;
};

// The kOvxContactSensor rows of one read, grouped by owning scene: a group's residency is uniform (a
// DirectGPU scene and a host scene cannot share one) and each scene reduces with its own dt. This is the
// type's single enumeration -- the read and discovery both take their rows from here -- so
// total_prim_count equals the emitted fixed-column row total (REQ-READ-CONTACT-001 AC-5). A known
// backend failure rejects the entire read. Scenes come in first-seen order.
//   - Plain query (`spec` null): every reporting body, in database-record order, a reporting articulation
//     contributing its links in link order. A body's records can share one ObjectKey.handle -- one sensor
//     identity, the id a contact header carries -- so a body is one row.
//   - Contact query: the spec's sensors in query order, each carrying its filter row. The row rule is
//     applied here, at each read, so a sensor that stopped reporting contacts is not a row.
std::vector<ContactSceneRows> collectContactSensorRows(AttachedStage& as, const ContactQuerySpec* spec)
{
    std::vector<ContactSceneRows> byScene;
    const ObjectDb* const objectDb = as.getObjectDatabase();
    if (!objectDb)
        return byScene;
    // This attachment's own records: another attachment's bodies are never this read's rows.
    const std::vector<InternalDatabase::Record>& records = as.getInternalPhysXDatabase().getRecords();
    // scene -> its slot in byScene, so bucketing a row is O(1) rather than a scan of byScene.
    std::unordered_map<PxScene*, size_t> sceneSlot;
    const auto bucket = [&](PxScene* scene) -> ContactSceneRows&
    {
        std::unordered_map<PxScene*, size_t>::iterator it = sceneSlot.find(scene);
        if (it == sceneSlot.end())
        {
            it = sceneSlot.emplace(scene, byScene.size()).first;
            byScene.emplace_back();
            byScene.back().scene = scene;
        }
        return byScene[it->second];
    };

    if (spec)
    {
        const size_t f = spec->filterCount;
        for (size_t i = 0; i < spec->sensors.size(); ++i)
        {
            PxScene* const scene = reportingBodyScene(as, *objectDb, records, spec->sensors[i]);
            if (!scene)
                continue;
            ContactSceneRows& rows = bucket(scene);
            rows.sensors.push_back(spec->sensors[i]);
            rows.filters.insert(rows.filters.end(), spec->filters.begin() + i * f, spec->filters.begin() + (i + 1) * f);
        }
        return byScene;
    }

    std::unordered_set<uint64_t> emitted;
    const auto emit = [&](const ObjectKey& key)
    {
        if (emitted.count(key.handle))
            return;
        PxScene* const scene = reportingBodyScene(as, *objectDb, records, key);
        if (!scene)
            return; // not a sensor row (a non-reporting record, or in no scene)
        emitted.insert(key.handle);
        bucket(scene).sensors.push_back(key);
    };
    for (const InternalDatabase::Record& rec : records)
    {
        if (!rec.mPtr || !(objectDb->getSchemaAPIs(rec.mKey) & SchemaAPIFlag::eContactReportAPI))
            continue;
        if (rec.mType == omni::physx::ePTArticulation)
        {
            const PxArticulationReducedCoordinate* const articulation =
                static_cast<const PxArticulationReducedCoordinate*>(rec.mPtr);
            const PxU32 numLinks = articulation->getNbLinks();
            for (PxU32 l = 0; l < numLinks; ++l)
            {
                PxArticulationLink* link = nullptr;
                articulation->getLinks(&link, 1, l);
                const size_t linkRecord = link ? reinterpret_cast<size_t>(link->userData) : records.size();
                if (linkRecord < records.size())
                    emit(records[linkRecord].mKey);
            }
            continue;
        }
        emit(rec.mKey);
    }
    return byScene;
}

// The device reducer's entry for one sensor row and its filter row. Filled here rather than through
// getRigidContactSensorAtPath, which requires the schema on the prim itself and so would refuse a link that
// reports through its articulation -- the row rule has already decided the key is a sensor. A static body
// sets neither `link` nor `rd`, so the device reads zero for it, as the binding's GPU view does. Collider
// rows never reach the device path -- they are host-only, not enumerated on a DirectGPU scene (reportingBodyScene);
// on the host the reducer serves a collider its own shape's contacts (ADR-0044 2026-10-05 amendment). The
// filter fields mirror the binding's view
// construction: every column keeps its key and path, and a valid key maps its legacy id to its column.
omni::physx::tensors::RigidContactSensorEntry contactSensorEntry(AttachedStage& as,
                                                                 const ObjectKey& key,
                                                                 const ObjectKey* filterKeys,
                                                                 uint32_t filterCount)
{
    using omni::physx::tensors::BaseSimulationView;
    omni::physx::tensors::RigidContactSensorEntry e;
    const char* const path = as.textFor(key);
    e.path = path ? path : "";
    e.referentId = omni::physx::tensors::asInt(key);
    e.link = static_cast<PxArticulationLink*>(BaseSimulationView::resolvePhysXPtr(&as, key, omni::physx::ePTLink));
    if (!e.link)
    {
        PxActor* const actor =
            static_cast<PxActor*>(BaseSimulationView::resolvePhysXPtr(&as, key, omni::physx::ePTActor));
        if (actor && actor->getType() == PxActorType::eRIGID_DYNAMIC)
            e.rd = static_cast<PxRigidDynamic*>(actor);
    }
    e.filterKeys.assign(filterKeys, filterKeys + filterCount);
    e.filterPaths.resize(filterCount);
    for (uint32_t j = 0; j < filterCount; ++j)
    {
        const char* const filterPath = as.textFor(filterKeys[j]);
        e.filterPaths[j] = filterPath ? filterPath : "";
        if (filterKeys[j].valid())
            e.filterIndexMap[omni::physx::tensors::asInt(filterKeys[j])] = j;
    }
    return e;
}

// The DirectGPU contact reducer, cached across reads like the rigid superset view and the instancer device
// view. GpuRigidContactView's constructor builds device index maps sized to the whole sim's body/link index
// space (and, with filters, a per-sensor filter lookup) and H2D-copies them -- invariant while the rows and
// the sim indexing are -- so it is built once and reused, not re-cudaMalloc'd and re-copied every read.
//
// Per scene, one reducer for the full sensor population a plain query reads -- a prim-set selected query
// reads it too and compacts its rows out of the result, so a selection never keys a reducer
// (REQ-READ-SELECT-001 AC-5) -- and one per distinct contact-query rows, shared by every contact query that
// resolves to the same sensors and filters: the Python read opens a fresh query per call, and equivalent
// queries must not each build and upload their own maps. Reuse is gated on three things, checked every read:
//   - the backend generation: a bump means the parent sim view was rebuilt, which released this child and
//     reassigned the physx indices the maps encode. The child is already gone, so drop the pointer -- do
//     not follow or release it.
//   - the record-lifetime epoch: a filter's PxActor* is baked into the lookup, and a filter body removed
//     and re-added between reads can keep its key while the generation holds.
//   - the rows themselves, compared key for key. eContactReportAPI is a schema bit toggled on an
//     ALREADY-EXISTING body (add/removeSchemaAPI), which creates or retires no record and rebuilds no view,
//     so it moves neither the epoch nor the generation; a same-count membership swap would otherwise reduce
//     per the old rows while the group is labelled with the new keys.
// A mismatch releases the stale reducer and rebuilds.
struct ContactViewCacheEntry
{
    uint64_t generation = 0;
    uint64_t dbEpoch = 0;
    // The rows the reducer was built for -- the reuse guard (see above). Registered in the sim view's
    // mRcViews, so the view is parent-owned: the sim-view rebuild/teardown deletes it and release()
    // deregisters it, which is why a generation bump drops the pointer without releasing.
    std::vector<ObjectKey> sensors;
    std::vector<ObjectKey> filters;
    omni::physx::tensors::GpuRigidContactView* view = nullptr;
    // A contact-query reducer's users: the live contact queries whose latest read used this reducer.
    std::unordered_set<uint64_t> queries;
    // The contact reads of its attachment in a row that found it with no user (see purgeContactViewCache).
    uint32_t idleReads = 0;
};
// Device contact reducers built so far (see contactReducerBuildCount).
uint64_t g_contactReducerBuilds = 0;
// A scene's reducers: the plain queries' one, and the contact queries' ones, one per distinct rows. A list, so
// an entry stays put while a read uses it.
struct SceneContactReducers
{
    ContactViewCacheEntry plain;
    std::list<ContactViewCacheEntry> queries;
};
std::map<const PxScene*, SceneContactReducers> g_contactViewCache;

// Release a cached reducer through its still-live parent, when the generation still matches: a mismatch means
// the backend already released it with the old sim view.
void releaseContactReducer(omni::physx::tensors::SimulationBackend* backend,
                           PxScene* scene,
                           ContactViewCacheEntry& entry)
{
    uint64_t generation = 0;
    if (entry.view && backend && backend->acquireSceneView(scene, &generation) && generation == entry.generation)
        entry.view->release();
    entry.view = nullptr;
}

// The scene's reducer for a contact query's rows -- the one any contact query with the same sensors and filters
// took, else a new empty one -- with the query recorded as its user and dropped from the one its previous rows
// took.
ContactViewCacheEntry& contactQueryReducer(std::list<ContactViewCacheEntry>& reducers,
                                           uint64_t query,
                                           const ContactSceneRows& rows)
{
    ContactViewCacheEntry* match = nullptr;
    for (ContactViewCacheEntry& entry : reducers)
    {
        if (!match && entry.sensors == rows.sensors && entry.filters == rows.filters)
            match = &entry;
        else
            entry.queries.erase(query);
    }
    if (!match)
    {
        reducers.emplace_back();
        match = &reducers.back();
        match->sensors = rows.sensors;
        match->filters = rows.filters;
    }
    match->queries.insert(query);
    match->idleReads = 0;
    return *match;
}

// Drop the reducers of scenes that have gone away (their sim view, and these children with it, is already
// destroyed: the entries only hold dangling pointers), and retire the contact-query reducers no live query
// uses: one unused for more than kContactReducerIdleReads contact reads of its attachment in a row is
// released, unless a read takes it first. Liveness is global, as for purgeDeadSceneEntries: another
// attachment's live scene keeps its entries. Retiring is limited to the reading attachment's scenes, so a read
// never acquires or releases another attachment's views: those wait for that attachment's own contact reads,
// or for their scene's retirement. A nonzero readingQuery drops its previous claims in this attachment
// before idle accounting. The builder registers its current reducers again, so reducers in scenes
// absent from this read can become idle even while the query stays alive.
void purgeContactViewCache(omni::physx::tensors::SimulationBackend* backend,
                           AttachedStage& as,
                           uint64_t readingQuery)
{
    const std::vector<PxScene*> owned = allPhysicsScenes(as);
    for (std::map<const PxScene*, SceneContactReducers>::iterator it = g_contactViewCache.begin();
         it != g_contactViewCache.end();)
    {
        PxScene* const scene = const_cast<PxScene*>(it->first);
        if (!OmniPhysX::getInstance().getPhysXSetup().findPhysXScene(scene))
        {
            it = g_contactViewCache.erase(it);
            continue;
        }
        if (std::find(owned.begin(), owned.end(), scene) != owned.end())
        {
            std::list<ContactViewCacheEntry>& reducers = it->second.queries;
            for (std::list<ContactViewCacheEntry>::iterator r = reducers.begin(); r != reducers.end();)
            {
                if (readingQuery)
                    r->queries.erase(readingQuery);
                for (std::unordered_set<uint64_t>::iterator q = r->queries.begin(); q != r->queries.end();)
                    q = g_releasedContactQueries.count(*q) ? r->queries.erase(q) : std::next(q);
                r->idleReads = r->queries.empty() ? r->idleReads + 1u : 0u;
                if (r->idleReads <= kContactReducerIdleReads)
                {
                    ++r;
                    continue;
                }
                releaseContactReducer(backend, scene, *r);
                r = reducers.erase(r);
            }
        }
        ++it;
    }
    // Forget a released query once no reducer anywhere still lists it.
    std::unordered_set<uint64_t> listed;
    for (const std::pair<const PxScene* const, SceneContactReducers>& scene : g_contactViewCache)
        for (const ContactViewCacheEntry& entry : scene.second.queries)
            listed.insert(entry.queries.begin(), entry.queries.end());
    for (std::unordered_set<uint64_t>::iterator it = g_releasedContactQueries.begin();
         it != g_releasedContactQueries.end();)
        it = listed.count(*it) ? std::next(it) : g_releasedContactQueries.erase(it);
}

using omni::physx::tensors::ForceComponent;

// ContactColumn, ContactFamily, ContactArray and ContactEventArray are unscoped on purpose: they index their
// tables and the per-read arrays sized by them without casts.

// The fixed contact columns: one row per sensor, one quantity each. The net forces are served on every
// contact query form; the force matrices (REQ-READ-CONTACT-003) and the filtered detail's count companions
// (REQ-READ-CONTACT-004) on a contact query with filters. Each is reduced at most once per scene and
// published per occurrence.
enum ContactColumn : uint32_t
{
    kContactNetNormal,
    kContactNetFriction,
    kContactMatrixNormal,
    kContactMatrixFriction,
    kContactCountNormal,
    kContactCountFriction,
    kContactColumnCount
};
// A fixed column's row: a net force's 3 floats, a force matrix's F x 3 floats, or a count companion's F int32
// lanes.
enum class ContactRow
{
    eVec3,
    eFilterVec3,
    eFilterCount
};
struct ContactColumnRow
{
    const char* token;
    ContactRow row;
    ForceComponent component;
};
constexpr ContactColumnRow kContactColumns[kContactColumnCount] = {
    { OvxAttr::kNetNormalContactForce, ContactRow::eVec3, ForceComponent::eNormal },
    { OvxAttr::kNetFrictionContactForce, ContactRow::eVec3, ForceComponent::eFriction },
    { OvxAttr::kNormalContactForceMatrix, ContactRow::eFilterVec3, ForceComponent::eNormal },
    { OvxAttr::kFrictionContactForceMatrix, ContactRow::eFilterVec3, ForceComponent::eFriction },
    { OvxAttr::kFilteredContactCount, ContactRow::eFilterCount, ForceComponent::eNormal },
    { OvxAttr::kFilteredFrictionCount, ContactRow::eFilterCount, ForceComponent::eFriction },
};

// The contact arrays: one tensor per sensor, one element per contact point or friction anchor, in three
// families each reduced at most once per scene -- the filtered detail's normal and friction families
// (REQ-READ-CONTACT-004: one slot per filter column, on a contact query with filters) and the raw contacts
// (REQ-READ-CONTACT-005: one slot per sensor, on every query form). A family's float quantities, in table
// order, are laid out one after the other in its device element block, each `total * lanes` floats; the raw
// other body is a prim-handle column of its own.
enum ContactFamily : uint32_t
{
    kFamilyFilteredNormal,
    kFamilyFilteredFriction,
    kFamilyRaw,
    kContactFamilyCount
};
enum ContactArray : uint32_t
{
    kArrayFilteredContactForce,
    kArrayFilteredContactPoint,
    kArrayFilteredContactNormal,
    kArrayFilteredContactSeparation,
    kArrayFilteredFrictionForce,
    kArrayFilteredFrictionPoint,
    kArrayRawContactForce,
    kArrayRawContactPoint,
    kArrayRawContactNormal,
    kArrayRawContactSeparation,
    kArrayRawContactOtherBody,
    kContactArrayCount
};
struct ContactArrayRow
{
    const char* token;
    ContactFamily family;
    uint32_t lanes;
    bool handle; // a u64 prim-handle column rather than float32
};
constexpr ContactArrayRow kContactArrays[kContactArrayCount] = {
    { OvxAttr::kFilteredContactForce, kFamilyFilteredNormal, 1u, false },
    { OvxAttr::kFilteredContactPoint, kFamilyFilteredNormal, 3u, false },
    { OvxAttr::kFilteredContactNormal, kFamilyFilteredNormal, 3u, false },
    { OvxAttr::kFilteredContactSeparation, kFamilyFilteredNormal, 1u, false },
    { OvxAttr::kFilteredFrictionForce, kFamilyFilteredFriction, 3u, false },
    { OvxAttr::kFilteredFrictionPoint, kFamilyFilteredFriction, 3u, false },
    { OvxAttr::kRawContactForce, kFamilyRaw, 1u, false },
    { OvxAttr::kRawContactPoint, kFamilyRaw, 3u, false },
    { OvxAttr::kRawContactNormal, kFamilyRaw, 3u, false },
    { OvxAttr::kRawContactSeparation, kFamilyRaw, 1u, false },
    { OvxAttr::kRawContactOtherBody, kFamilyRaw, 1u, true },
};

// The contact events (REQ-READ-CONTACT-006): per-sensor arrays at three levels -- one element per event, per
// contact point or per friction anchor, a sensor's points and anchors concatenated in event order. Served on
// every query form, over host scenes only.
enum class EventLevel
{
    eEvent,
    ePoint,
    eAnchor
};
enum ContactEventArray : uint32_t
{
    kEventType,
    kEventSensorSide,
    kEventCollider,
    kEventOtherBody,
    kEventOtherCollider,
    kEventProtoIndex,
    kEventOtherProtoIndex,
    kEventPointCount,
    kEventAnchorCount,
    kEventPointPosition,
    kEventPointNormal,
    kEventPointImpulse,
    kEventPointSeparation,
    kEventPointFaceIndex,
    kEventPointOtherFaceIndex,
    kEventPointMaterial,
    kEventPointOtherMaterial,
    kEventAnchorPosition,
    kEventAnchorImpulse,
    kContactEventArrayCount
};
struct ContactEventArrayRow
{
    const char* token;
    EventLevel level;
    DLDataType type;
};
constexpr DLDataType kEventI32{ kDLInt, 32, 1 };
constexpr DLDataType kEventU32{ kDLUInt, 32, 1 };
constexpr DLDataType kEventHandle{ kDLUInt, 64, 1 };
constexpr DLDataType kEventF32{ kDLFloat, 32, 1 };
constexpr DLDataType kEventVec3{ kDLFloat, 32, 3 };
constexpr ContactEventArrayRow kContactEventArrays[kContactEventArrayCount] = {
    { OvxAttr::kContactEventType, EventLevel::eEvent, kEventI32 },
    { OvxAttr::kContactEventSensorSide, EventLevel::eEvent, kEventI32 },
    { OvxAttr::kContactEventCollider, EventLevel::eEvent, kEventHandle },
    { OvxAttr::kContactEventOtherBody, EventLevel::eEvent, kEventHandle },
    { OvxAttr::kContactEventOtherCollider, EventLevel::eEvent, kEventHandle },
    { OvxAttr::kContactEventProtoIndex, EventLevel::eEvent, kEventU32 },
    { OvxAttr::kContactEventOtherProtoIndex, EventLevel::eEvent, kEventU32 },
    { OvxAttr::kContactEventPointCount, EventLevel::eEvent, kEventI32 },
    { OvxAttr::kContactEventAnchorCount, EventLevel::eEvent, kEventI32 },
    { OvxAttr::kContactEventPointPosition, EventLevel::ePoint, kEventVec3 },
    { OvxAttr::kContactEventPointNormal, EventLevel::ePoint, kEventVec3 },
    { OvxAttr::kContactEventPointImpulse, EventLevel::ePoint, kEventVec3 },
    { OvxAttr::kContactEventPointSeparation, EventLevel::ePoint, kEventF32 },
    { OvxAttr::kContactEventPointFaceIndex, EventLevel::ePoint, kEventU32 },
    { OvxAttr::kContactEventPointOtherFaceIndex, EventLevel::ePoint, kEventU32 },
    { OvxAttr::kContactEventPointMaterial, EventLevel::ePoint, kEventHandle },
    { OvxAttr::kContactEventPointOtherMaterial, EventLevel::ePoint, kEventHandle },
    { OvxAttr::kContactEventAnchorPosition, EventLevel::eAnchor, kEventVec3 },
    { OvxAttr::kContactEventAnchorImpulse, EventLevel::eAnchor, kEventVec3 },
};

// The filtered family a count companion counts.
ContactFamily filteredFamily(ForceComponent component)
{
    return component == ForceComponent::eFriction ? kFamilyFilteredFriction : kFamilyFilteredNormal;
}

// Slots per sensor row of a family: one per filter column, or one for the raw contacts.
uint32_t familySlots(ContactFamily family, uint32_t filterCount)
{
    return family == kFamilyRaw ? 1u : filterCount;
}

// Floats before array `a` in its family's element block, per element; with `a` == kContactArrayCount, the
// block's floats per element for `family`.
uint32_t arrayLaneOffset(ContactFamily family, uint32_t a)
{
    uint32_t lanes = 0;
    for (uint32_t i = 0; i < a; ++i)
        if (kContactArrays[i].family == family && !kContactArrays[i].handle)
            lanes += kContactArrays[i].lanes;
    return lanes;
}

// A requested contact name: a fixed column, a contact array or a contact-event array.
struct ContactRequest
{
    enum Kind
    {
        eColumn,
        eArray,
        eEvent
    } kind;
    uint32_t index; // a ContactColumn, ContactArray or ContactEventArray, by kind
};

// The request a name makes, or false when it names no contact attribute.
bool contactRequestFor(const std::string& name, ContactRequest& out)
{
    for (uint32_t c = 0; c < kContactColumnCount; ++c)
        if (name == kContactColumns[c].token)
        {
            out = { ContactRequest::eColumn, c };
            return true;
        }
    for (uint32_t a = 0; a < kContactArrayCount; ++a)
        if (name == kContactArrays[a].token)
        {
            out = { ContactRequest::eArray, a };
            return true;
        }
    for (uint32_t e = 0; e < kContactEventArrayCount; ++e)
        if (name == kContactEventArrays[e].token)
        {
            out = { ContactRequest::eEvent, e };
            return true;
        }
    return false;
}

// Whether a request is only served on a contact query with filters.
bool perFilterRequest(const ContactRequest& r)
{
    switch (r.kind)
    {
    case ContactRequest::eColumn:
        return kContactColumns[r.index].row != ContactRow::eVec3;
    case ContactRequest::eArray:
        return kContactArrays[r.index].family != kFamilyRaw;
    case ContactRequest::eEvent:
        return false;
    }
    return false;
}

// Lanes per row of a fixed column over F filters.
uint32_t contactColumnWidth(ContactColumn c, uint32_t filterCount)
{
    switch (kContactColumns[c].row)
    {
    case ContactRow::eVec3:
        return 3u;
    case ContactRow::eFilterVec3:
        return filterCount * 3u;
    case ContactRow::eFilterCount:
        return filterCount;
    }
    return 0u;
}

DLDataType contactColumnDtype(ContactColumn c)
{
    return kContactColumns[c].row == ContactRow::eFilterCount ? DLDataType{ kDLInt, 32, 1 } :
                                                                DLDataType{ kDLFloat, 32, 1 };
}

// Publish one device occurrence of a fixed column from its already-filled master. A master's first
// occurrence takes it over; any later one gets its own column by device-to-device copy, because
// finalizeGroup owns each column and its completion event and two groups cannot share one. Hand-over is
// tracked per BUFFER (`handedOver`), so a zero column shared by every column before the first step is still
// given to only one group. The copies are stream-ordered on the null stream, so the read's per-context
// completion event covers them. Returns false on an allocation, copy or publish failure.
bool publishDeviceContactColumn(ReadSession& s,
                                IPhysicsSource& source,
                                PxCudaContextManager* ctxMgr,
                                PxCudaContext* cu,
                                int devOrd,
                                ContactColumn c,
                                uintptr_t master,
                                uint32_t filterCount,
                                const std::vector<ObjectKey>& subsetKeys,
                                std::vector<uintptr_t>& handedOver,
                                ovx_primpath_list_t& sharedList)
{
    const uint32_t width = contactColumnWidth(c, filterCount);
    const size_t bytes = subsetKeys.size() * width * 4u; // float32 or int32 lanes
    uintptr_t col = master;
    if (std::find(handedOver.begin(), handedOver.end(), master) != handedOver.end())
    {
        col = s.acquireColumn(ctxMgr, cu, bytes);
        if (!col)
            return false;
        if (cu->memcpyDtoDAsync(static_cast<CUdeviceptr>(col), static_cast<CUdeviceptr>(master), bytes, 0) != 0)
            return false;
    }
    else
    {
        handedOver.push_back(master);
    }
    GroupStore g;
    g.dtype = contactColumnDtype(c);
    g.deviceOrdinal = devOrd;
    g.ctxMgr = ctxMgr;
    g.deviceData = reinterpret_cast<void*>(col);
    return finalizeGroup(s, source, std::move(g), kContactColumns[c].token, subsetKeys,
                         static_cast<int64_t>(subsetKeys.size()), width, nullptr, &sharedList);
}

// One family's elements on the device: its per-slot counts, on the device and read back to the host, the float
// element block the fill wrote, and the raw family's other-body handles (each 0 when the step has no element).
struct DeviceElements
{
    uintptr_t countsDev = 0;
    const uint32_t* counts = nullptr; // pinned host copy of countsDev
    size_t total = 0;
    uintptr_t block = 0;
    uintptr_t otherBodies = 0;
};

// One family's per-slot counts, counted on the device into a column from the read's pool: all a read of the
// count companions alone needs. Stream-ordered, with no readback. Returns 0 on a failure.
uintptr_t countDeviceSlots(ReadSession& s,
                           PxCudaContextManager* ctxMgr,
                           PxCudaContext* cu,
                           const omni::physx::tensors::GpuRigidContactView& view,
                           ContactFamily family,
                           uint32_t rowCount,
                           uint32_t filterCount)
{
    const size_t slotBytes = size_t(rowCount) * familySlots(family, filterCount) * sizeof(uint32_t);
    const uintptr_t countsDev = s.acquireColumn(ctxMgr, cu, slotBytes);
    if (!countsDev)
        return 0;
    uint32_t* const counts = reinterpret_cast<uint32_t*>(countsDev);
    const bool counted =
        family == kFamilyRaw ?
            view.getRawContactCountsOvStage(counts) :
            view.getFilteredContactCountsOvStage(
                counts, family == kFamilyFilteredFriction ? ForceComponent::eFriction : ForceComponent::eNormal);
    return counted ? countsDev : 0;
}

// The wanted families' elements on the device: count on the device, read the counts back (one stream
// synchronization for every family -- the host needs them for the tensors' shapes anyway), size each family's
// element block exactly from them, and fill it. The fill is stream-ordered under the read's completion event
// like every other device column. Returns false on a failure.
bool reduceDeviceElements(ReadSession& s,
                          PxCudaContextManager* ctxMgr,
                          PxCudaContext* cu,
                          const omni::physx::tensors::GpuRigidContactView& view,
                          const bool (&want)[kContactFamilyCount],
                          uint32_t rowCount,
                          uint32_t filterCount,
                          float dt,
                          DeviceElements (&out)[kContactFamilyCount])
{
    uint32_t* starts[kContactFamilyCount] = {};
    for (uint32_t k = 0; k < kContactFamilyCount; ++k)
    {
        if (!want[k])
            continue;
        const ContactFamily family = static_cast<ContactFamily>(k);
        const size_t slots = size_t(rowCount) * familySlots(family, filterCount);
        const size_t slotBytes = slots * sizeof(uint32_t);
        size_t pinnedBytes = 0;
        uint32_t* const pinned = static_cast<uint32_t*>(s.acquirePinned(ctxMgr, cu, 2 * slotBytes, pinnedBytes));
        out[k].countsDev = countDeviceSlots(s, ctxMgr, cu, view, family, rowCount, filterCount);
        if (!pinned || !out[k].countsDev)
            return false;
        if (cu->memcpyDtoHAsync(pinned, static_cast<CUdeviceptr>(out[k].countsDev), slotBytes, 0) != 0)
            return false;
        out[k].counts = pinned;
        starts[k] = pinned + slots;
    }
    if (cu->streamSynchronize(0) != 0)
        return false;

    for (uint32_t k = 0; k < kContactFamilyCount; ++k)
    {
        if (!want[k])
            continue;
        const ContactFamily family = static_cast<ContactFamily>(k);
        const size_t slots = size_t(rowCount) * familySlots(family, filterCount);
        const size_t slotBytes = slots * sizeof(uint32_t);
        // Each slot starts where the previous slots' elements end: row-major, then slot within a row, as the
        // binding lays them out.
        size_t total = 0;
        for (size_t i = 0; i < slots; ++i)
        {
            starts[k][i] = static_cast<uint32_t>(total);
            total += out[k].counts[i];
        }
        if (total > UINT32_MAX)
        {
            CARB_LOG_ERROR("ovxReadAttributes: contact sensors: %zu contact elements exceed the device fill's "
                           "32-bit index.",
                           total);
            return false;
        }
        out[k].total = total;
        if (total == 0)
            continue; // nothing to fill, and no zero-byte column
        out[k].block = s.acquireColumn(ctxMgr, cu, total * arrayLaneOffset(family, kContactArrayCount) * sizeof(float));
        const uintptr_t startsDev = s.acquireColumn(ctxMgr, cu, slotBytes);
        const uintptr_t cursorDev = s.acquireColumn(ctxMgr, cu, slotBytes);
        if (!out[k].block || !startsDev || !cursorDev)
            return false;
        if (cu->memcpyHtoDAsync(static_cast<CUdeviceptr>(startsDev), starts[k], slotBytes, 0) != 0)
            return false;
        const auto at = [&](ContactArray a)
        { return reinterpret_cast<float*>(out[k].block) + total * arrayLaneOffset(family, a); };
        uint32_t* const cursor = reinterpret_cast<uint32_t*>(cursorDev);
        const uint32_t* const startsIn = reinterpret_cast<const uint32_t*>(startsDev);
        const uint32_t capacity = static_cast<uint32_t>(total);
        bool filled = false;
        if (family == kFamilyFilteredNormal)
        {
            filled = view.getFilteredContactDataOvStage(
                at(kArrayFilteredContactForce), at(kArrayFilteredContactPoint), at(kArrayFilteredContactNormal),
                at(kArrayFilteredContactSeparation), cursor, startsIn, capacity, dt);
        }
        else if (family == kFamilyFilteredFriction)
        {
            filled = view.getFilteredFrictionDataOvStage(
                at(kArrayFilteredFrictionForce), at(kArrayFilteredFrictionPoint), cursor, startsIn, capacity, dt);
        }
        else
        {
            // The fill writes each element's (sensor, other) identities; the other body becomes its own column.
            const uintptr_t pairs = s.acquireColumn(ctxMgr, cu, total * 2 * sizeof(uint64_t));
            out[k].otherBodies = s.acquireColumn(ctxMgr, cu, total * sizeof(uint64_t));
            filled =
                pairs && out[k].otherBodies &&
                view.getRawContactsOvStage(at(kArrayRawContactForce), at(kArrayRawContactPoint),
                                           at(kArrayRawContactNormal), at(kArrayRawContactSeparation),
                                           reinterpret_cast<uint64_t*>(pairs), cursor, startsIn, capacity, dt) &&
                omni::physx::tensors::fetchRawContactOtherBodyOvStage(reinterpret_cast<uint64_t*>(out[k].otherBodies),
                                                                      reinterpret_cast<const uint64_t*>(pairs),
                                                                      capacity);
        }
        if (!filled)
            return false;
    }
    return true;
}

// Install the prim-handle identities the device raw fill writes, once per reducer: the scene's actor table,
// its legacy ids (object keys) canonicalised to prim-path handles. Returns false on a failure.
bool installRawIdentities(IPhysicsSource& source, omni::physx::tensors::GpuRigidContactView& view)
{
    if (view.hasActorHandles())
        return true;
    std::vector<uint64_t> ids;
    if (!view.getLegacyActorIds(ids))
        return false;
    std::vector<ObjectKey> keys;
    keys.reserve(ids.size());
    for (const uint64_t id : ids)
        keys.push_back(omni::physx::tensors::keyFromLegacyId(id));
    std::vector<ovx_primpath_t> handles;
    ovx_path_dictionary_t* dict = nullptr;
    if (!omni::physics::ovstage::canonicalisePathHandles(source, keys.data(), keys.size(), handles, &dict))
        return false;
    std::vector<uint64_t> raw(handles.size());
    for (size_t i = 0; i < handles.size(); ++i)
        raw[i] = handles[i].raw_id;
    return view.setActorHandles(std::move(raw));
}

// The prim-path handles of contact-report ids (actor, collider and material ids: object keys), each distinct id
// canonicalised once and 0 kept as 0. Returns false for a non-ovstage source.
bool primHandlesForIds(IPhysicsSource& source, const std::vector<uint64_t>& ids, std::vector<uint64_t>& out)
{
    std::unordered_map<uint64_t, size_t> unique;
    std::vector<ObjectKey> keys;
    for (const uint64_t id : ids)
        if (unique.emplace(id, keys.size()).second)
            keys.push_back(omni::physx::tensors::keyFromLegacyId(id));
    std::vector<ovx_primpath_t> handles;
    ovx_path_dictionary_t* dict = nullptr;
    if (!omni::physics::ovstage::canonicalisePathHandles(source, keys.data(), keys.size(), handles, &dict))
        return false;
    out.resize(ids.size());
    for (size_t i = 0; i < ids.size(); ++i)
        out[i] = ids[i] ? handles[unique[ids[i]]].raw_id : 0u;
    return true;
}

// A host float array's values in its family's reduction.
std::vector<float>& hostArrayValues(omni::physx::contactread::ContactElements& elements, ContactArray a)
{
    switch (a)
    {
    case kArrayFilteredContactPoint:
    case kArrayFilteredFrictionPoint:
    case kArrayRawContactPoint:
        return elements.point;
    case kArrayFilteredContactNormal:
    case kArrayRawContactNormal:
        return elements.normal;
    case kArrayFilteredContactSeparation:
    case kArrayRawContactSeparation:
        return elements.separation;
    default:
        return elements.force;
    }
}

// The element type of a contact array.
DLDataType contactArrayType(ContactArray a)
{
    return kContactArrays[a].handle ? DLDataType{ kDLUInt, 64, 1 } :
                                      DLDataType{ kDLFloat, 32, static_cast<uint16_t>(kContactArrays[a].lanes) };
}

// Publish one occurrence of a per-sensor array: one tensor per row with at least one element, pointing at its
// run of the values -- elements of `type`, laid out row by row, `slots` counts per row in `counts`. A row
// without an element is absent, as is a row `admit` rejects (null admits every row), and so is the group when
// no row is left. On the host `g` carries the storage `base` points into (a host group owns its values); with
// `ctxMgr` set, `base` is a device address (kDLCUDA) and occurrences of one device buffer alias it, as the
// particle and instancer arrays alias their column -- the buffer is read-owned and outlives every group.
template <typename Count>
bool publishArrayRuns(ReadSession& s,
                      IPhysicsSource& source,
                      const char* attr,
                      DLDataType type,
                      const std::vector<ObjectKey>& rows,
                      const std::vector<bool>* admit,
                      uint32_t slots,
                      const Count* counts,
                      GroupStore&& g,
                      uintptr_t base,
                      PxCudaContextManager* ctxMgr,
                      int devOrd,
                      ovx_primpath_list_t& sharedList)
{
    const size_t elementBytes = size_t(type.bits / 8u) * type.lanes;
    g.isArray = true;
    g.dtype = type;
    if (ctxMgr)
    {
        g.deviceOrdinal = devOrd;
        g.ctxMgr = ctxMgr;
    }
    std::vector<ObjectKey> present;
    // The elements are laid out row by row, so a row's run starts where the previous rows' elements end.
    size_t start = 0;
    for (size_t r = 0; r < rows.size(); ++r)
    {
        size_t n = 0;
        for (uint32_t k = 0; k < slots; ++k)
            n += size_t(counts[r * slots + k]);
        const size_t rowStart = start;
        start += n;
        if (n == 0 || (admit && !(*admit)[r]))
            continue;
        present.push_back(rows[r]);
        g.shapes.push_back(static_cast<int64_t>(n));
        DLTensor t{};
        t.data = reinterpret_cast<void*>(base + rowStart * elementBytes);
        t.device = ctxMgr ? DLDevice{ kDLCUDA, devOrd } : DLDevice{ kDLCPU, 0 };
        t.ndim = 1;
        t.dtype = type;
        t.shape = nullptr; // patched to &g.shapes[i] at fetch, where the address is stable
        t.strides = nullptr;
        t.byte_offset = 0;
        g.tensors.push_back(t);
    }
    if (present.empty())
        return true; // no element this step -- an answer, not a failure
    return finalizeArrayGroup(s, source, std::move(g), attr, present, nullptr, &sharedList);
}

// Move (the last occurrence) or copy an event array's host values into `g`, resolving an identity array's ids
// to prim handles once (`handles`, filled on first use and reused by later occurrences). Called only for a
// level with at least one element; returns the values' address, or 0 when an identity array cannot be resolved
// (a non-ovstage source).
uintptr_t takeEventValues(IPhysicsSource& source,
                          omni::physx::contactread::ContactEvents& ev,
                          ContactEventArray e,
                          bool last,
                          std::vector<uint64_t>& handles,
                          GroupStore& g)
{
    const auto take = [last](auto& from, auto& to) -> uintptr_t
    {
        to = last ? std::move(from) : from;
        return reinterpret_cast<uintptr_t>(to.data());
    };
    const auto identity = [&](const std::vector<uint64_t>& ids) -> uintptr_t
    {
        if (handles.size() != ids.size() && !primHandlesForIds(source, ids, handles))
            return 0;
        return take(handles, g.u64s);
    };
    switch (e)
    {
    case kEventType:
        return take(ev.type, g.ints);
    case kEventSensorSide:
        return take(ev.sensorSide, g.ints);
    case kEventCollider:
        return identity(ev.collider);
    case kEventOtherBody:
        return identity(ev.otherBody);
    case kEventOtherCollider:
        return identity(ev.otherCollider);
    case kEventProtoIndex:
        return take(ev.protoIndex, g.u32s);
    case kEventOtherProtoIndex:
        return take(ev.otherProtoIndex, g.u32s);
    case kEventPointCount:
        return take(ev.pointCount, g.ints);
    case kEventAnchorCount:
        return take(ev.anchorCount, g.ints);
    case kEventPointPosition:
        return take(ev.pointPosition, g.floats);
    case kEventPointNormal:
        return take(ev.pointNormal, g.floats);
    case kEventPointImpulse:
        return take(ev.pointImpulse, g.floats);
    case kEventPointSeparation:
        return take(ev.pointSeparation, g.floats);
    case kEventPointFaceIndex:
        return take(ev.pointFaceIndex, g.u32s);
    case kEventPointOtherFaceIndex:
        return take(ev.pointOtherFaceIndex, g.u32s);
    case kEventPointMaterial:
        return identity(ev.pointMaterial);
    case kEventPointOtherMaterial:
        return identity(ev.pointOtherMaterial);
    case kEventAnchorPosition:
        return take(ev.anchorPosition, g.floats);
    case kEventAnchorImpulse:
        return take(ev.anchorImpulse, g.floats);
    case kContactEventArrayCount:
        break;
    }
    return 0;
}

// Compact a selected read's rows out of a full-population device column: `full` holds one `comp`-float row
// per row of the scene, `keep` the rows to emit, in order. The result is a fresh column from the read's pool,
// stream-ordered on the null stream under the read's completion event. Returns 0 on failure.
uintptr_t compactDeviceRows(ReadSession& s,
                            PxCudaContextManager* ctxMgr,
                            PxCudaContext* cu,
                            uintptr_t full,
                            const std::vector<size_t>& keep,
                            uint32_t comp)
{
    const size_t idxBytes = keep.size() * sizeof(uint32_t);
    size_t pinnedBytes = 0;
    uint32_t* const pinned = static_cast<uint32_t*>(s.acquirePinned(ctxMgr, cu, idxBytes, pinnedBytes));
    const uintptr_t idxDev = s.acquireColumn(ctxMgr, cu, idxBytes);
    const uintptr_t out = s.acquireColumn(ctxMgr, cu, keep.size() * comp * sizeof(float));
    if (!pinned || !idxDev || !out)
        return 0;
    for (size_t i = 0; i < keep.size(); ++i)
        pinned[i] = static_cast<uint32_t>(keep[i]);
    if (cu->memcpyHtoDAsync(static_cast<CUdeviceptr>(idxDev), pinned, idxBytes, 0) != 0)
        return 0;
    if (!omni::physx::tensors::compactContactSensorRowsOvStage(
            reinterpret_cast<float*>(out), reinterpret_cast<const float*>(full),
            reinterpret_cast<const uint32_t*>(idxDev), static_cast<uint32_t>(keep.size()), comp))
        return 0;
    return out;
}

// The contact columns per sensor. The fixed ones (kContactColumns): the net normal and net friction forces,
// summed from the contact report (getNetNormalContactForces' / getNetFrictionContactForces' quantities), and
// on a contact query with filters the normal and friction force matrices (getNormalContactForceMatrix' /
// getFrictionContactForceMatrix') and the filtered detail's count companions. The arrays (kContactArrays), one
// tensor per sensor sized to the step's elements: the raw contacts (getRawContactData's elements) on every
// query form, and on a contact query with filters the filtered detail (getNormalContactData' /
// getFrictionContactData' elements). The contact events (kContactEventArrays), the contact report's pairs per
// sensor, on every query form over a host scene.
//
// On a non-DirectGPU scene the report is host-resident and reduced on the host into kDLCPU columns
// (ContactReadReduction); on a DirectGPU scene the contact data is device-native, so the reductions run on
// the device (the reused legacy GpuRigidContactView, cached per scene and rows -- see g_contactViewCache)
// and stay there as kDLCUDA columns. Residency is uniform per group and each scene reduces with its own step
// dt, so the read emits one block of groups per owning scene, in request order. Request validation rejects
// duplicate canonical names (REQ-READ-ATTRS-001 AC-19).
//
// The rows are collectContactSensorRows': the reporting bodies for a plain query, the query's own rows for a
// contact query. A prim-set selection narrows them: the host reduces only the admitted rows, while the
// device reduces the scene's full population and publishes the admitted rows out of it (fixed columns
// compacted, arrays pointing at the admitted rows' runs), so the selection never becomes a reducer key. A
// selected query has no filters, so it never reads a per-filter column.
void buildContactSensorGroups(ReadSession& s,
                              IPhysicsSource& source,
                              AttachedStage& as,
                              const std::vector<std::string>& names)
{
    omni::physx::tensors::SimulationBackend* const backend = omni::physx::tensors::GetSimulationBackend();
    // Reconcile ownership even when no scene has reporting rows in this read.
    purgeContactViewCache(backend, as, s.contactSpec ? s.queryId : 0);

    // Record the validated names in request order. Duplicate names have already been rejected
    // (REQ-READ-ATTRS-001 AC-19). Each quantity is reduced at most once per scene. An unrecognised name
    // yields nothing rather than
    // a neighbour's column (AC-4); a per-filter name on a query without filters is not served there -- an
    // answer, not a failure.
    const uint32_t filterCount = s.contactSpec ? s.contactSpec->filterCount : 0u;
    std::vector<ContactRequest> requests;
    bool wanted[kContactColumnCount] = {};
    bool wantFamily[kContactFamilyCount] = {}; // its elements are needed: one of its arrays is requested
    bool wantCounts[kContactFamilyCount] = {}; // its counts are: its count companion is requested
    bool wantOtherBody = false;
    bool wantEvents = false;
    for (const std::string& nm : names)
    {
        ContactRequest r;
        if (!contactRequestFor(nm, r))
        {
            CARB_LOG_WARN("ovxReadAttributes: '%s' is not a contact-sensor attribute -- skipped.", nm.c_str());
            continue;
        }
        if (perFilterRequest(r) && filterCount == 0)
        {
            CARB_LOG_WARN_ONCE("ovxReadAttributes: contact force matrices and filtered contact detail are read on a "
                               "contact query with filters (ovxQueryContacts) -- skipped.");
            continue;
        }
        requests.push_back(r);
        if (r.kind == ContactRequest::eEvent)
        {
            wantEvents = true;
            continue;
        }
        if (r.kind == ContactRequest::eArray)
        {
            wantFamily[kContactArrays[r.index].family] = true;
            wantOtherBody = wantOtherBody || r.index == kArrayRawContactOtherBody;
            continue;
        }
        wanted[r.index] = true;
        if (kContactColumns[r.index].row == ContactRow::eFilterCount)
            wantCounts[filteredFamily(kContactColumns[r.index].component)] = true;
    }
    if (requests.empty())
        return;
    uint32_t widest = 0; // the widest fixed column requested, 0 when only arrays are
    for (const ContactRequest& r : requests)
        if (r.kind == ContactRequest::eColumn)
            widest = std::max(widest, contactColumnWidth(static_cast<ContactColumn>(r.index), filterCount));

    // Always emit per owning scene, never one global reduction: residency is uniform per group (a
    // DirectGPU scene reduces on the device, the rest on the host), and each scene's sensors are divided
    // by that scene's own step dt -- so a multi-scene read never applies one scene's rate, or an
    // unstepped scene's dt == 0, to another scene's sensors. For a single scene this is one group, the
    // same answer a global reduction would give.
    const std::vector<ContactSceneRows> byScene = collectContactSensorRows(as, s.contactSpec);

    for (const ContactSceneRows& rows : byScene)
    {
        PxScene* const scene = rows.scene;
        // The rows this read emits: all of them, or those a prim-set selection admits, in row order.
        std::vector<size_t> keep;
        std::vector<ObjectKey> admitted;
        if (s.selection.active())
        {
            keep = selectedIndices(s.selection, rows.sensors);
            if (keep.empty())
                continue;
            admitted = gatherByIndices(rows.sensors, keep);
        }
        const bool compact = s.selection.active() && keep.size() != rows.sensors.size();
        const std::vector<ObjectKey>& subsetKeys = s.selection.active() ? admitted : rows.sensors;
        if (subsetKeys.empty())
            continue; // defensive: collectContactSensorRows only makes a bucket when it has a row
        const uint32_t sensorCount = static_cast<uint32_t>(subsetKeys.size());
        // Resolve the owning PhysXScene once; its dt and (host) its contact report both come off it.
        const PhysXScene* const physxScene = contactPhysXScene(scene);
        // A scene's last step dt. PhysXScene seeds this to 1/60 and only ever reassigns it inside an
        // elapsedSecs > 0 guard, so it is never 0 for a live scene -- a zero-dt simulate() call is a skipped
        // no-op that leaves it unchanged, not a way to reach dt == 0. A pre-step scene reads zero because
        // its contact report is empty (host) or its partition is unready (GPU), not because of the dt. The
        // one way to reach dt == 0 is the `: 0.0f` fallback when a scene with a live view has no resolvable
        // PhysXScene; both branches guard it (host: `dt > 0 ? 1/dt : 0`; device: the async reductions' own
        // guard) so that degenerate case reads a zero column rather than dividing by zero into NaN.
        const float dt = physxScene ? physxScene->getCurrentTimeStep() : 0.0f;

        // Dispatch on the raw eENABLE_DIRECT_GPU_API flag, not sceneRunsDirectGpu (flag AND context
        // manager): a scene flagged DirectGPU but missing its context manager -- if that degenerate state
        // is even reachable -- must fail loud in the device branch's null-context check below, not fall to
        // the host branch and publish an all-zero kDLCPU column (its contacts are device-native, absent
        // from the host report) as a successful read.
        if (!scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API))
        {
            const float invDt = dt > 0.0f ? 1.0f / dt : 0.0f;
            // Reduce against THIS scene's own contact report, not getFullContactReport (default scene
            // only) -- otherwise a non-default host scene's sensors would find no contacts and read zero.
            const ContactReport* const cr = physxScene ? physxScene->getContactReport() : nullptr;
            omni::physx::contactread::ContactReportView report;
            if (cr)
            {
                report.headers = cr->getContactHeaderVector().data();
                report.numHeaders = static_cast<uint32_t>(cr->getContactHeaderVector().size());
                report.points = cr->getContactDataVector().data();
                report.anchors = cr->getFrictionAnchorsDataVector().data();
            }
            // Reduce each requested quantity once and publish in request order (AC-19).
            std::vector<float> reduced[kContactColumnCount];
            omni::physx::contactread::ContactElements elements[kContactFamilyCount];
            std::vector<uint64_t> otherBodies; // the raw other bodies as prim-path handles
            omni::physx::contactread::ContactEvents events;
            std::vector<uint64_t> eventHandles[kContactEventArrayCount]; // identity arrays, resolved on first use
            size_t remaining[kContactColumnCount] = {};
            size_t remainingArray[kContactArrayCount] = {};
            size_t remainingEvent[kContactEventArrayCount] = {};
            for (const ContactRequest& r : requests)
                ++(r.kind == ContactRequest::eColumn ? remaining[r.index] :
                   r.kind == ContactRequest::eArray  ? remainingArray[r.index] :
                                                       remainingEvent[r.index]);
            for (uint32_t c = 0; c < kContactColumnCount; ++c)
            {
                if (!wanted[c] || kContactColumns[c].row == ContactRow::eFilterCount)
                    continue;
                if (kContactColumns[c].row == ContactRow::eFilterVec3)
                    reduced[c] = omni::physx::contactread::reduceForceMatrix(
                        subsetKeys, rows.filters, filterCount, report, invDt, kContactColumns[c].component);
                else
                    reduced[c] = omni::physx::contactread::reduceNetForces(
                        subsetKeys, report, invDt, kContactColumns[c].component);
            }
            // A filtered family's count companion alone needs only its count pass, not its elements.
            for (const ForceComponent component : { ForceComponent::eNormal, ForceComponent::eFriction })
            {
                const ContactFamily family = filteredFamily(component);
                if (wantFamily[family])
                    elements[family] = omni::physx::contactread::reduceFilteredDetail(
                        subsetKeys, rows.filters, filterCount, report, invDt, component);
                else if (wantCounts[family])
                    elements[family].counts = omni::physx::contactread::countFilteredDetail(
                        subsetKeys, rows.filters, filterCount, report, component);
            }
            if (wantFamily[kFamilyRaw])
            {
                elements[kFamilyRaw] = omni::physx::contactread::reduceRawContacts(subsetKeys, report, invDt);
                if (wantOtherBody && !primHandlesForIds(source, elements[kFamilyRaw].other, otherBodies))
                {
                    CARB_LOG_ERROR("ovxReadAttributes: contact sensors: the raw contacts' other bodies could not be "
                                   "resolved to prim handles -- the active backend is not ovstage.");
                    s.backendFailed = true;
                    wantOtherBody = false;
                }
            }
            if (wantEvents)
                events = omni::physx::contactread::reduceContactEvents(subsetKeys, report);
            // A shared prim list per prim set, built by its first group and reused by the rest: the rows for
            // the fixed columns, and per family the rows with an element for its arrays.
            ovx_primpath_list_t sharedList = OVX_INVALID_PRIMPATH_LIST;
            ovx_primpath_list_t familyList[kContactFamilyCount] = { OVX_INVALID_PRIMPATH_LIST,
                                                                    OVX_INVALID_PRIMPATH_LIST,
                                                                    OVX_INVALID_PRIMPATH_LIST };
            ovx_primpath_list_t levelList[3] = { OVX_INVALID_PRIMPATH_LIST, OVX_INVALID_PRIMPATH_LIST,
                                                 OVX_INVALID_PRIMPATH_LIST };
            for (const ContactRequest& r : requests)
            {
                if (r.kind == ContactRequest::eEvent)
                {
                    const ContactEventArray e = static_cast<ContactEventArray>(r.index);
                    const EventLevel level = kContactEventArrays[e].level;
                    const std::vector<int32_t>& counts = level == EventLevel::eEvent ? events.eventCounts :
                                                         level == EventLevel::ePoint ? events.pointCounts :
                                                                                       events.anchorCounts;
                    const bool last = --remainingEvent[e] == 0u;
                    if (std::all_of(counts.begin(), counts.end(), [](int32_t n) { return n == 0; }))
                        continue; // no element at this level this step -- an answer, not a failure
                    GroupStore g;
                    const uintptr_t base = takeEventValues(source, events, e, last, eventHandles[e], g);
                    if (!base)
                    {
                        CARB_LOG_ERROR("ovxReadAttributes: contact sensors: '%s' could not be resolved to prim handles "
                                       "-- the active backend is not ovstage.",
                                       kContactEventArrays[e].token);
                        s.backendFailed = true;
                        continue;
                    }
                    if (!publishArrayRuns(s, source, kContactEventArrays[e].token, kContactEventArrays[e].type,
                                          subsetKeys, nullptr, 1u, counts.data(), std::move(g), base, nullptr, -1,
                                          levelList[static_cast<int>(level)]))
                        s.backendFailed = true;
                    continue;
                }
                if (r.kind == ContactRequest::eArray)
                {
                    const ContactArray a = static_cast<ContactArray>(r.index);
                    const ContactFamily family = kContactArrays[a].family;
                    omni::physx::contactread::ContactElements& e = elements[family];
                    const bool last = --remainingArray[a] == 0u;
                    GroupStore g;
                    uintptr_t base = 0;
                    if (a == kArrayRawContactOtherBody)
                    {
                        if (!wantOtherBody)
                            continue; // unresolvable: already reported
                        g.u64s = last ? std::move(otherBodies) : otherBodies;
                        base = reinterpret_cast<uintptr_t>(g.u64s.data());
                    }
                    else
                    {
                        std::vector<float>& values = hostArrayValues(e, a);
                        g.floats = last ? std::move(values) : values;
                        base = reinterpret_cast<uintptr_t>(g.floats.data());
                    }
                    if (!publishArrayRuns(s, source, kContactArrays[a].token, contactArrayType(a), subsetKeys, nullptr,
                                          familySlots(family, filterCount), e.counts.data(), std::move(g), base,
                                          nullptr, -1, familyList[family]))
                        s.backendFailed = true;
                    continue;
                }
                const ContactColumn c = static_cast<ContactColumn>(r.index);
                GroupStore g;
                g.dtype = contactColumnDtype(c);
                const bool last = --remaining[c] == 0u;
                if (kContactColumns[c].row == ContactRow::eFilterCount)
                    g.ints = elements[filteredFamily(kContactColumns[c].component)].counts; // copied: arrays read them
                else
                    g.floats = last ? std::move(reduced[c]) : reduced[c];
                if (!finalizeGroup(s, source, std::move(g), kContactColumns[c].token, subsetKeys,
                                   static_cast<int64_t>(sensorCount), contactColumnWidth(c, filterCount), nullptr,
                                   &sharedList))
                    s.backendFailed = true;
            }
            continue;
        }

        // DirectGPU scene: the reductions stay on the device (kDLCUDA), so both the pre-step zero column
        // and the stepped reductions need this scene's CUDA context. Take it up front, shared by both.
        PxCudaContextManager* const ctxMgr = scene->getCudaContextManager();
        if (!ctxMgr || !ctxMgr->getCudaContext())
        {
            CARB_LOG_WARN("ovxReadAttributes: contact sensors: no CUDA context for a DirectGPU scene.");
            s.backendFailed = true;
            continue;
        }
        PxCudaContext* const cu = ctxMgr->getCudaContext();
        PxScopedCudaLock _lock(*ctxMgr);
        if (wantEvents)
        {
            for (const ContactRequest& request : requests)
                if (request.kind == ContactRequest::eEvent)
                    s.omit(kContactEventArrays[request.index].token, kOvxReadOmissionUnsupportedConfiguration);
            CARB_LOG_WARN_ONCE("ovxReadAttributes: contact events are not served on a DirectGPU scene (its GPU "
                               "contact pairs carry no event type) -- skipped; the raw contacts carry its points.");
        }

        // Acquire the sim view up front: both the pre-step zero column and the stepped reduction label
        // their device column with this scene's device ordinal, and taking it from ONE source
        // (sv->getDeviceOrdinal(), the deviceMap-translated ordinal every other device column here uses)
        // is what keeps a sensor's device_id from disagreeing between a pre-step and a stepped read of the
        // same scene. The view's GPU simulation data is built from the scene's structure at attach, not
        // from a step, so the ordinal is valid before the first step.
        if (!backend)
        {
            CARB_LOG_WARN("ovxReadAttributes: contact sensors: no tensor backend for a DirectGPU scene.");
            s.backendFailed = true;
            continue;
        }
        uint64_t generation = 0;
        omni::physx::tensors::GpuSimulationView* const sv = backend->acquireSceneView(scene, &generation);
        if (!sv || !sv->getGpuSimulationData())
        {
            CARB_LOG_WARN("ovxReadAttributes: contact sensors: no GPU simulation data for a DirectGPU scene.");
            s.backendFailed = true;
            continue;
        }
        const int devOrd = sv->getDeviceOrdinal();
        std::vector<uintptr_t> handedOver;
        ovx_primpath_list_t sharedList = OVX_INVALID_PRIMPATH_LIST;

        // Before its first step a DirectGPU scene's contact partition holds no contacts
        // (directGpuPartitionUnready), but its sensors must still appear -- valued zero, exactly like the
        // host path's untouched-sensor rows (AC-7); discovery has already counted them (AC-5), so dropping
        // the scene would leave the read short of the rows the query reported. Hand over a zeroed device
        // column: kDLCUDA, the residency this scene reduces into once stepped, so the sensor's residency
        // does not flip across its first step. memsetD32(0u) is 0 in every float and int32 lane and is
        // stream-ordered on the null stream, so the read's per-context completion event covers it with no
        // host block. There is no element yet, so the arrays are absent, as on a stepped scene without
        // contacts. The step dt is not the gate: PhysXScene seeds it to 1/60 (never <= 0), so an unstepped
        // scene reads zero because its partition is empty, not because dt is zero.
        if (directGpuPartitionUnready(scene))
        {
            if (widest == 0)
                continue; // only arrays requested: nothing to emit
            // One zero column wide enough for every requested column; each occurrence after the first
            // copies its own width out of it.
            const size_t zeroLanes = size_t(sensorCount) * widest;
            const uintptr_t zeroBuf = s.acquireColumn(ctxMgr, cu, zeroLanes * 4u);
            if (!zeroBuf)
            {
                CARB_LOG_WARN("ovxReadAttributes: contact sensors: device allocation failed for a pre-step scene.");
                s.backendFailed = true;
                continue;
            }
            if (cu->memsetD32Async(static_cast<CUdeviceptr>(zeroBuf), 0u, zeroLanes, 0) != 0)
            {
                CARB_LOG_WARN("ovxReadAttributes: contact sensors: pre-step device zero-fill failed.");
                s.backendFailed = true;
                continue;
            }
            for (const ContactRequest& r : requests)
                if (r.kind == ContactRequest::eColumn && !publishDeviceContactColumn(s, source, ctxMgr, cu, devOrd,
                                                            static_cast<ContactColumn>(r.index), zeroBuf,
                                                            filterCount, subsetKeys, handedOver, sharedList))
                    s.backendFailed = true;
            continue;
        }

        // Reuse the cached reducer only while it still matches -- see ContactViewCacheEntry. A plain query
        // (selected or not) shares the scene's full-population reducer; a contact query shares the one its
        // rows took with every contact query that resolves to the same sensors and filters.
        const uint64_t dbEpoch = omni::physx::internal::recordLifetimeEpoch(scene);
        SceneContactReducers& reducers = g_contactViewCache[scene];
        ContactViewCacheEntry& ce =
            s.contactSpec ? contactQueryReducer(reducers.queries, s.queryId, rows) : reducers.plain;
        if (ce.view && ce.generation != generation)
        {
            ce.view = nullptr; // backend rebuilt the sim view and released this child with it -- drop, don't follow
        }
        else if (ce.view && (ce.dbEpoch != dbEpoch || ce.sensors != rows.sensors || ce.filters != rows.filters))
        {
            ce.view->release(); // same generation (parent alive), rows changed -- deregisters via ~view
            ce.view = nullptr;
        }
        if (!ce.view)
        {
            // One entry per row, in order, so the reduction's row i keys back to rows.sensors[i].
            std::vector<omni::physx::tensors::RigidContactSensorEntry> entries;
            entries.reserve(rows.sensors.size());
            for (size_t i = 0; i < rows.sensors.size(); ++i)
                entries.push_back(contactSensorEntry(as, rows.sensors[i],
                                                     filterCount ? &rows.filters[i * filterCount] : nullptr,
                                                     filterCount));
            // No detail capacity: the read sizes its outputs itself. The factory registers the view in the
            // sim view's mRcViews, so it is parent-owned; the cache holds it across reads and invalidation
            // above releases it. On stable rows every later read reuses it -- no per-read device alloc.
            ce.view = sv->createRigidContactViewFromEntries(std::move(entries), filterCount, 0u);
            if (!ce.view)
            {
                CARB_LOG_WARN("ovxReadAttributes: contact sensors: failed to build the device contact view.");
                s.backendFailed = true;
                continue;
            }
            ++g_contactReducerBuilds;
            ce.sensors = rows.sensors;
            ce.filters = rows.filters;
            ce.generation = generation;
            ce.dbEpoch = dbEpoch;
        }
        omni::physx::tensors::GpuRigidContactView* const view = ce.view; // borrowed -- owned by the cache/sim view

        // One master device column per requested force column, over the reducer's full rows, from the read's
        // per-context pool (ADR-0027); acquireColumn registers each for release and for the per-context
        // completion event finalizeGroup publishes. Per read, unlike the view: they carry this read's result.
        // Each is reduced once, then compacted to the admitted rows when a selection narrows them.
        const uint32_t fullCount = static_cast<uint32_t>(rows.sensors.size());
        uintptr_t masters[kContactColumnCount] = {};
        bool reduced = true;
        for (uint32_t ci = 0; ci < kContactColumnCount && reduced; ++ci)
        {
            const ContactColumn c = static_cast<ContactColumn>(ci);
            if (!wanted[c] || kContactColumns[c].row == ContactRow::eFilterCount)
                continue;
            const uint32_t width = contactColumnWidth(c, filterCount);
            masters[c] = s.acquireColumn(ctxMgr, cu, size_t(fullCount) * width * sizeof(float));
            if (!masters[c])
            {
                CARB_LOG_WARN("ovxReadAttributes: contact sensors: device allocation failed.");
                reduced = false;
                break;
            }

            omni::physics::tensors::TensorDesc td;
            td.numDims = 1;
            td.dims[0] = static_cast<int>(size_t(fullCount) * width);
            td.dtype = omni::physics::tensors::TensorDataType::eFloat32;
            td.device = devOrd;
            td.data = reinterpret_cast<void*>(masters[c]);

            // Async: both reductions enqueue on the null stream and do NOT block, so the read's per-context
            // completion event (recorded by finalizeGroup) orders and covers them -- like every other device
            // path here, no per-step CPU-GPU sync stall beyond the reducer's pair-count readback. Both guard
            // dt internally, so a scene that fell back to dt == 0 reads a zero column rather than a NaN one.
            const bool ok = kContactColumns[c].row == ContactRow::eFilterVec3 ?
                                view->getContactForceMatrixOvStage(&td, dt, kContactColumns[c].component) :
                                view->getNetContactForcesOvStage(&td, dt, kContactColumns[c].component);
            if (!ok)
            {
                CARB_LOG_WARN("ovxReadAttributes: contact sensors: device reduction failed.");
                reduced = false;
                break;
            }
            if (compact)
            {
                masters[c] = compactDeviceRows(s, ctxMgr, cu, masters[c], keep, width);
                if (!masters[c])
                {
                    CARB_LOG_WARN("ovxReadAttributes: contact sensors: selected-row compaction failed.");
                    reduced = false;
                }
            }
        }
        // The arrays and the count companions. The count companions are per filter, so never on a selected
        // (compacted) read; the arrays publish the admitted rows' runs out of the full reduction.
        DeviceElements elements[kContactFamilyCount];
        if (reduced && wantOtherBody && !installRawIdentities(source, *view))
        {
            CARB_LOG_WARN("ovxReadAttributes: contact sensors: the raw contacts' prim-handle table could not be "
                          "built.");
            reduced = false;
        }
        if (reduced &&
            (wantFamily[kFamilyFilteredNormal] || wantFamily[kFamilyFilteredFriction] || wantFamily[kFamilyRaw]))
        {
            reduced = reduceDeviceElements(s, ctxMgr, cu, *view, wantFamily, fullCount, filterCount, dt, elements);
            if (!reduced)
                CARB_LOG_WARN("ovxReadAttributes: contact sensors: device contact-element reduction failed.");
            masters[kContactCountNormal] = elements[kFamilyFilteredNormal].countsDev;
            masters[kContactCountFriction] = elements[kFamilyFilteredFriction].countsDev;
        }
        // A count companion without its family's arrays is published straight from the device count: no
        // readback, no synchronization, no element block.
        for (const ContactColumn c : { kContactCountNormal, kContactCountFriction })
        {
            const ContactFamily family = filteredFamily(kContactColumns[c].component);
            if (!reduced || !wantCounts[family] || wantFamily[family])
                continue;
            masters[c] = countDeviceSlots(s, ctxMgr, cu, *view, family, fullCount, filterCount);
            if (!masters[c])
            {
                CARB_LOG_WARN("ovxReadAttributes: contact sensors: device contact count failed.");
                reduced = false;
            }
        }
        if (!reduced)
        {
            s.backendFailed = true;
            continue;
        }
        std::vector<bool> admit;
        if (compact)
        {
            admit.assign(rows.sensors.size(), false);
            for (const size_t i : keep)
                admit[i] = true;
        }

        // One group per requested attribute, in request order (AC-19). Each quantity was filled once.
        ovx_primpath_list_t familyList[kContactFamilyCount] = { OVX_INVALID_PRIMPATH_LIST, OVX_INVALID_PRIMPATH_LIST,
                                                               OVX_INVALID_PRIMPATH_LIST };
        for (const ContactRequest& r : requests)
        {
            bool ok = true;
            if (r.kind == ContactRequest::eEvent)
                continue; // host scenes only
            if (r.kind == ContactRequest::eArray)
            {
                const ContactArray a = static_cast<ContactArray>(r.index);
                const ContactFamily family = kContactArrays[a].family;
                const DeviceElements& de = elements[family];
                if (de.total)
                {
                    const uintptr_t base = kContactArrays[a].handle ?
                                               de.otherBodies :
                                               de.block + de.total * arrayLaneOffset(family, a) * sizeof(float);
                    ok = publishArrayRuns(s, source, kContactArrays[a].token, contactArrayType(a), rows.sensors,
                                          compact ? &admit : nullptr, familySlots(family, filterCount), de.counts,
                                          GroupStore{}, base, ctxMgr, devOrd, familyList[family]);
                }
            }
            else
            {
                ok = publishDeviceContactColumn(s, source, ctxMgr, cu, devOrd, static_cast<ContactColumn>(r.index),
                                                masters[r.index], filterCount, subsetKeys, handedOver, sharedList);
            }
            if (!ok)
                s.backendFailed = true;
        }
    }
}

// ----------------------------------------------------------------------------
// Native PhysX pointer column (ADR-0044)
// ----------------------------------------------------------------------------

// True when this query type's only readable attribute is physxPointer.
bool pointerOnlyQueryType(uint32_t type)
{
    switch (type)
    {
    case kOvxScene:
    case kOvxPhysxMaterial:
    case kOvxShape:
    case kOvxCompoundShape:
    case kOvxRigidActor:
    case kOvxJoint:
    case kOvxCustomJoint:
    case kOvxParticleSystem:
    case kOvxPhysics:
        return true;
    default:
        return false;
    }
}

// Query types that already enumerate other columns and also publish physxPointer.
bool pointerOnExistingQueryType(uint32_t type)
{
    switch (type)
    {
    case kOvxArticulation:
    case kOvxArticulationLink:
    case kOvxArticulationJoint:
    case kOvxParticleSet:
        return true;
    default:
        return false;
    }
}

// The database record type whose mPtr is the borrowed SDK object for this query.
// kOvxPhysics has no record; the caller handles that singleton itself.
bool physxRecordTypeForQuery(uint32_t type, PhysXType& out)
{
    switch (type)
    {
    case kOvxScene: out = ePTScene; return true;
    case kOvxPhysxMaterial: out = ePTMaterial; return true;
    case kOvxShape: out = ePTShape; return true;
    case kOvxCompoundShape: out = ePTCompoundShape; return true;
    case kOvxRigidActor: out = ePTActor; return true;
    case kOvxJoint: out = ePTJoint; return true;
    case kOvxCustomJoint: out = ePTCustomJoint; return true;
    case kOvxArticulation: out = ePTArticulation; return true;
    case kOvxArticulationLink: out = ePTLink; return true;
    case kOvxArticulationJoint: out = ePTLinkJoint; return true;
    case kOvxParticleSystem: out = ePTParticleSystem; return true;
    case kOvxParticleSet: out = ePTParticleSet; return true;
    default: return false;
    }
}

std::vector<ObjectKey> collectMatchedKeys(AttachedStage& as, uint32_t type, uint32_t scope, bool* complete = nullptr);

// One host uint64 per matched object. The address is copied into session scratch.
// The PhysX object stays borrowed. Calling getPhysXPtr here would re-enter runtime
// admission, so this reads the same record pointer that lookup returns.
void buildPhysXPointerColumn(ReadSession& s,
                             IPhysicsSource& source,
                             AttachedStage& as,
                             uint32_t type,
                             uint32_t scope)
{
    if (type == kOvxPhysics)
    {
        ::physx::PxPhysics* const physics = OmniPhysX::getInstance().getPhysXSetup().getPhysics();
        if (!physics)
            return;
        ovx_path_dictionary_t* dict = sourceDictionary(source);
        ovx_primpath_t rootPath = OVX_INVALID_PRIMPATH;
        // The dictionary rejects a zero-length string. "/" is the absolute root and
        // is not a USD prim. path_to_string reports that same root for a zero-token path.
        const ovx_string_t root{ "/", 1 };
        if (!dict || ovx_path_dictionary_intern_path(dict, root, &rootPath) != OVX_OK ||
            rootPath == OVX_INVALID_PRIMPATH)
        {
            CARB_LOG_ERROR("ovxReadAttributes: physxPointer could not intern the PxPhysics root path.");
            s.backendFailed = true;
            return;
        }
        GroupStore g;
        g.dtype = DLDataType{ kDLUInt, 64, 1 };
        g.u64s.push_back(reinterpret_cast<uint64_t>(physics));
        const std::vector<ovx_primpath_t> handles{ rootPath };
        const std::vector<ObjectKey> dummy(1);
        if (!finalizeGroup(s, source, std::move(g), OvxAttr::kPhysXPointer, dummy, 1, 1, &handles))
            s.backendFailed = true;
        return;
    }

    PhysXType recordType = ePTRemoved;
    if (!physxRecordTypeForQuery(type, recordType))
        return;

    std::vector<ObjectKey> keys;
    std::vector<uint64_t> addresses;
    std::unordered_set<ObjectKey, ObjectKey::Hash> seen;
    auto consider = [&](const ObjectKey& key, void* ptr)
    {
        if (!ptr || !key.valid() || !s.selection.admits(key) || !seen.insert(key).second)
            return;
        keys.push_back(key);
        addresses.push_back(reinterpret_cast<uint64_t>(ptr));
    };

    if (pointerOnExistingQueryType(type))
    {
        for (const ObjectKey& key : collectMatchedKeys(as, type, scope))
        {
            void* const ptr = reinterpret_cast<void*>(getObjectDataOrID<ObjectDataQueryType::ePHYSX_PTR>(
                key, recordType, as.getInternalPhysXDatabase(), as));
            consider(key, ptr);
        }
    }
    else
    {
        // No active notion: ACTIVE and ALL enumerate the same records.
        for (const InternalDatabase::Record& rec : as.getInternalPhysXDatabase().getRecords())
            if (rec.mType == recordType)
                consider(rec.mKey, rec.mPtr);
    }

    if (keys.empty())
        return;

    GroupStore g;
    g.dtype = DLDataType{ kDLUInt, 64, 1 };
    g.u64s = std::move(addresses);
    if (!finalizeGroup(s, source, std::move(g), OvxAttr::kPhysXPointer, keys,
                       static_cast<int64_t>(keys.size()), 1))
        s.backendFailed = true;
}

// ----------------------------------------------------------------------------
// Per-type dispatch
// ----------------------------------------------------------------------------

// Whether a query of `type` may gather on the caller's stream (ADR-0055). Every column of the other types is read on
// the host or gathered on the legacy default stream.
bool streamOrderedReadType(uint32_t type)
{
    return type == kOvxRigidBody || type == kOvxArticulationLink || type == kOvxArticulation ||
           type == kOvxArticulationJoint || type == kOvxFixedTendon || type == kOvxSpatialTendon ||
           type == kOvxDeformableVolume || type == kOvxDeformableSurface || type == kOvxParticleSet ||
           type == kOvxDeformableSkinMesh;
}

void buildGroups(ReadSession& s,
                 IPhysicsSource& source,
                 AttachedStage& as,
                 uint32_t type,
                 uint32_t scope,
                 const std::vector<std::string>& names)
{
    using namespace omni::physx;
    std::vector<std::string> requested;
    requested.reserve(names.size());
    bool wantPointer = false;
    for (const std::string& name : names)
    {
        if (name == OvxAttr::kPhysXPointer)
            wantPointer = true;
        else
            requested.push_back(name);
    }

    if (wantPointer || !streamOrderedReadType(type))
        if (!s.hostReady(wantPointer ? "a physxPointer column" : "columns of this object type"))
            return;

    if (pointerOnlyQueryType(type))
    {
        for (const std::string& name : requested)
            CARB_LOG_WARN("ovxReadAttributes: '%s' is not a native-pointer attribute for this object type -- skipped.",
                          name.c_str());
        if (wantPointer)
            buildPhysXPointerColumn(s, source, as, type, scope);
        return;
    }

    switch (type)
    {
    case kOvxRigidBody:
        buildRigidBodyGroups(s, source, as, scope, requested);
        break;
    case kOvxArticulationLink:
        buildArticulationLinkGroups(s, source, as, scope, requested);
        break;
    case kOvxArticulationJoint:
        buildJointStateGroups(s, source, as, scope, requested);
        break;
    case kOvxArticulation:
        buildArticulationRootGroups(s, source, as, scope, requested);
        break;
    case kOvxVehicleWheel:
    case kOvxVehicle:
        buildVehicleGroups(s, source, as, scope, requested, type == kOvxVehicleWheel);
        break;
    case kOvxDeformableVolume:
    case kOvxDeformableSurface:
        buildDeformableGroups(s, source, as, type, scope, requested);
        break;
    case kOvxParticleSet:
        buildParticleGroups(s, source, as, requested);
        break;
    case kOvxDeformableMaterial:
        buildDeformableMaterialGroups(s, source, as, requested);
        break;
    case kOvxCharacterController:
        warnCctHasNoReadableAttributes(requested);
        break;
    case kOvxDeformableSkinMesh:
        buildDeformableSkinMeshGroups(s, source, as, scope, requested);
        break;
    case kOvxFixedTendon:
        buildTendonGroups(s, source, as, /*fixed=*/true, requested);
        break;
    case kOvxSpatialTendon:
        buildTendonGroups(s, source, as, /*fixed=*/false, requested);
        break;
    case kOvxContactSensor:
        buildContactSensorGroups(s, source, as, requested);
        break;
    default:
        CARB_LOG_WARN("ovxReadAttributes: object type %u not yet implemented.", type);
        break;
    }

    if (!wantPointer)
        return;
    if (pointerOnExistingQueryType(type))
        buildPhysXPointerColumn(s, source, as, type, scope);
    else
        CARB_LOG_WARN("ovxReadAttributes: 'physxPointer' is not an output attribute for object type %u -- skipped.",
                      type);
}

// Output attribute names available for a query type (for ovxFetchQueryResult).
std::vector<std::string> attrNamesForType(uint32_t type)
{
    using namespace omni::physx;
    switch (type)
    {
    // Derived from the tables that serve these types, so discovery cannot advertise a different set
    // from the one a read actually produces.
    case kOvxRigidBody:
    case kOvxArticulationLink:
    {
        std::vector<std::string> out;
        out.reserve(std::size(kRigidAttributes) + std::size(kArticulationLinkOnlyAttributes));
        for (const RigidAttributeRow& row : kRigidAttributes)
            out.emplace_back(row.token);
        // A link is a rigid body PLUS what only the articulation view serves, which is why the two
        // types share this branch. A plain rigid body has no inbound joint, so it must not advertise
        // a column the read would refuse to produce.
        if (type == kOvxArticulationLink)
        {
            for (const char* token : kArticulationLinkOnlyAttributes)
                out.emplace_back(token);
            out.emplace_back(OvxAttr::kPhysXPointer);
        }
        return out;
    }
    case kOvxArticulationJoint:
    {
        std::vector<std::string> out;
        out.reserve(std::size(kJointAttributes) + std::size(kJointPropertyAttributes));
        for (const JointAttributeRow& row : kJointAttributes)
            out.emplace_back(row.token);
        // BOTH joint tables, because buildJointState serves both: the state/control columns above and the
        // host-resident authored properties.
        for (const JointPropertyAttributeRow& row : kJointPropertyAttributes)
            out.emplace_back(row.token);
        out.emplace_back(OvxAttr::kPhysXPointer);
        return out;
    }
    case kOvxArticulation:
    {
        std::vector<std::string> out;
        out.reserve(std::size(kArticulationRootAttributes) + std::size(kArticulationDescriptors) + 1);
        for (const ArticulationRootAttributeRow& row : kArticulationRootAttributes)
            out.emplace_back(row.token);
        // Served by buildArticulationRoot's descriptor block, not the table above, so they are
        // advertised from the same descriptor list used by the read path.
        for (const ArticulationDescriptor& descriptor : kArticulationDescriptors)
            out.emplace_back(descriptor.token);
        out.emplace_back(OvxAttr::kPhysXPointer);
        return out;
    }
    case kOvxVehicleWheel:
    {
        std::vector<std::string> out = { OvxAttr::kPosition, OvxAttr::kOrientation };
        for (const VehicleWheelAttribute& row : kVehicleWheelStateAttrs)
            out.emplace_back(row.name);
        return out;
    }
    case kOvxVehicle:
    {
        std::vector<std::string> out;
        for (const VehicleDriveAttribute& row : kVehicleDriveAttrs)
            out.emplace_back(row.name);
        return out;
    }
    case kOvxDeformableVolume:
        // Split from the surface and particle cases rather than sharing one line: a volume body is
        // the only kind with a COLLISION mesh distinct from its simulation mesh, so it is the only
        // one that advertises collisionElementIndices. It is also the only deformable that can be
        // kinematically targeted (setKinematicTargetBufferD), so kinematicTarget is advertised here
        // too. Discovery has to say so -- AC-2 is about the advertised set matching the served one,
        // and the read refuses an attribute this type has no source for.
        return { OvxAttr::kPoints, OvxAttr::kVelocities, OvxAttr::kRestPoints, OvxAttr::kSimElementIndices,
                 OvxAttr::kCollisionElementIndices, OvxAttr::kKinematicTarget };
    case kOvxDeformableSurface:
        return { OvxAttr::kPoints, OvxAttr::kVelocities, OvxAttr::kRestPoints, OvxAttr::kSimElementIndices };
    case kOvxParticleSet:
        // `points` is the single advertised name for this quantity. The read also accepts `positions`
        // as a legacy alias and this list deliberately omits it, so discovery never offers one
        // quantity under two names -- see AC-19 and the prescan in buildParticleGroups.
        return { OvxAttr::kPoints, OvxAttr::kVelocities, OvxAttr::kPhysXPointer };
    case kOvxCharacterController:
    case kOvxSdfShape:
        return {};
    case kOvxDeformableMaterial:
    {
        // Derived from the table the READ walks, not restated. A hand-written list is a second place to
        // remember: add a row and it is served but never advertised, so a caller asking what the type offers
        // never learns to request it -- the defect AC-2 exists to make impossible.
        std::vector<std::string> out;
        out.reserve(std::size(kMaterialAttributes));
        for (const MaterialAttributeRow& row : kMaterialAttributes)
            out.emplace_back(row.name);
        return out;
    }
    case kOvxDeformableSkinMesh:
        // Skinning produces no velocity, and the rest pose of a skin mesh is authored geometry with no
        // runtime copy, so `points` is the whole advertised set (REQ-READ-SKIN-001 AC-1).
        return { OvxAttr::kPoints };
    case kOvxFixedTendon:
    case kOvxSpatialTendon:
    {
        // Same table for both kinds, filtered the same way the read filters it, so the two cannot
        // advertise a property the other would then refuse to produce.
        const bool fixed = (type == kOvxFixedTendon);
        std::vector<std::string> out;
        out.reserve(std::size(kTendonAttributes));
        for (const TendonAttributeRow& row : kTendonAttributes)
            if (fixed || !row.fixedOnly)
                out.emplace_back(row.token);
        out.emplace_back(OvxAttr::kTendonInstance);
        return out;
    }
    case kOvxContactSensor:
    {
        // Every contact-sensor query form serves the net forces, the raw contacts and the events (the events
        // over host scenes only); a contact query with filters adds its per-filter names (ovxFetchQueryResult).
        std::vector<std::string> out{ OvxAttr::kNetNormalContactForce, OvxAttr::kNetFrictionContactForce };
        for (const ContactArrayRow& array : kContactArrays)
            if (array.family == kFamilyRaw)
                out.emplace_back(array.token);
        for (const ContactEventArrayRow& event : kContactEventArrays)
            out.emplace_back(event.token);
        return out;
    }
    case kOvxDebugRender:
        return { "enabled", "scale", "worldAxes", "bodyAxes", "bodyMassAxes", "bodyLinearVelocity",
                 "bodyAngularVelocity", "contactPoint", "contactNormal", "contactError", "contactImpulse",
                 "frictionPoint", "frictionNormal", "frictionImpulse", "actorAxes", "collisionAABBs",
                 "collisionShapes", "collisionAxes", "collisionCompounds", "collisionFaceNormals",
                 "collisionEdges", "collisionStaticPruner", "collisionDynamicPruner", "jointLocalFrames",
                 "jointLimits", "cullBox", "mbpRegions", "simulationMesh", "sdf", "cullingBox", "scope",
                 "pointPosition", "pointColor", "linePosition", "lineColor", "trianglePosition", "triangleColor" };
    default:
        if (pointerOnlyQueryType(type))
            return { OvxAttr::kPhysXPointer };
        return {};
    }
}

// Distinct matched prims for a query type+scope (for ovxFetchQueryResult: count +
// a seed key to reach the dictionary).
// ----------------------------------------------------------------------------
// SDF shapes (kOvxSdfShape, ADR-0048)
// ----------------------------------------------------------------------------

// The rows of an SDF_SHAPE query, which are the SDF view's rows: with a selection, the selected prims in
// selection order -- explicit handles as given, a glob in the binding matcher's order -- and otherwise every
// shape record in database order; each kept once, and only when it is an SDF shape by the view's rule
// (tensors::sdfShapeFor). A selected prim that is not one is skipped with the view's warning, once per query.
std::vector<SdfShapeRow> collectSdfShapeRows(AttachedStage& as, const QueryState& q)
{
    std::vector<SdfShapeRow> rows;
    std::unordered_set<uint64_t> seen;
    const InternalPhysXDatabase& db = as.getInternalPhysXDatabase();
    const auto add = [&](const ObjectKey& key, bool warn)
    {
        if (!seen.insert(key.handle).second)
            return;
        PxShape* const shape = omni::physx::tensors::sdfShapeFor(&as, key, warn);
        if (!shape)
            return;
        // The shape's GPU index and SDF device data live in its actor's scene, so the evaluation's scene is the
        // actor's: an unowned collider follows its body into another scene (PhysicsCollisionAPI), and a collider
        // whose authored owner differs from its body's scene is still indexed where its body is. The shape record's
        // own PhysicsScene is only the fallback for a shared (instanced) shape, which has no single actor. An
        // exclusive shape whose actor is in no scene keeps a null scene, so it takes the cross-scene refusal rather
        // than being looked up in its record's scene.
        PxRigidActor* const actor = shape->getActor();
        PxScene* scene = actor ? actor->getScene() : nullptr;
        if (!actor)
        {
            const InternalShape* const internal = reinterpret_cast<const InternalShape*>(
                getObjectDataOrID<ObjectDataQueryType::eINTERNAL_PTR>(key, ePTShape, db, as));
            scene = internal && internal->mPhysicsScene ? internal->mPhysicsScene->getScene() : nullptr;
        }
        rows.push_back({ key, shape, scene });
    };
    if (q.hasSelection)
    {
        const bool warn = !q.sdfSkipsReported;
        q.sdfSkipsReported = true;
        for (const ObjectKey& key : q.selectionOrder)
            add(key, warn);
    }
    else
    {
        for (const InternalDatabase::Record& rec : db.getRecords())
            if (rec.mType == ePTShape && rec.mPtr)
                add(rec.mKey, false);
    }
    return rows;
}

// An SDF_SHAPE query's rows, resolved again only once the attachment has created or retired a record since the
// query last resolved them: a row's shape and scene live exactly as long as their records.
const std::vector<SdfShapeRow>& sdfShapeRows(AttachedStage& as, const QueryState& q)
{
    if (!q.sdfCache)
        q.sdfCache = std::make_unique<SdfEvaluationCache>();
    SdfEvaluationCache& cache = *q.sdfCache;
    const uint64_t version = as.recordVersion.load(std::memory_order_relaxed);
    if (cache.recordVersion != version)
    {
        cache.rows = collectSdfShapeRows(as, q);
        cache.recordVersion = version;
    }
    return cache.rows;
}

std::vector<ObjectKey> collectMatchedKeys(AttachedStage& as, uint32_t type, uint32_t scope, bool* complete)
{
    if (complete)
        *complete = true;
    ArticulationReadCache& cache = g_articulationReadCaches[as.getAttachHandle()];
    using namespace omni::physx;
    std::vector<ObjectKey> keys;
    InternalPhysXDatabase& db = as.getInternalPhysXDatabase();
    if (type == kOvxRigidBody)
    {
        std::vector<PxRigidBody*> bodies;
        std::vector<ObjectKey> standaloneKeys;
        // Once, not once per scene. The set is the union across every scene, so it never varied
        // with the loop it used to sit inside -- it was rebuilt whole for each iteration.
        const ActiveActorSet activeSet = (scope == kOvxActive) ? collectActiveActors(as) : ActiveActorSet{};
        for (PxScene* scene : allPhysicsScenes(as)) // all scenes' standalone bodies (query counts every match)
            enumerateStandaloneRigid(scope, scene, activeSet, bodies, standaloneKeys);
        for (const ObjectKey& k : standaloneKeys)
            keys.push_back(k);
        // Keys only: this is the query, and it wants nothing but which instancers matched -- no pose
        // readback and no per-instance reframe.
        std::vector<InstancerAccum> instancers;
        enumerateInstancers(as, scope, activeSet, instancers, nullptr, InstancerCollect::eKeysOnly);
        for (const InstancerAccum& a : instancers)
            keys.push_back(a.instancerKey);
    }
    else if (type == kOvxArticulationLink)
    {
        // Same predicate the read uses, and indexed rather than range-based because the active set
        // is keyed by record index.
        const ActiveActorSet activeSet = (scope == kOvxActive) ? collectActiveActors(as) : ActiveActorSet{};
        const std::vector<InternalDatabase::Record>& records = db.getRecords();
        for (size_t ri = 0; ri < records.size(); ++ri)
        {
            const InternalDatabase::Record& rec = records[ri];
            if (rec.mType != ePTLink || !rec.mPtr)
                continue;
            PxArticulationLink* const link = reinterpret_cast<PxRigidActor*>(rec.mPtr)->is<PxArticulationLink>();
            if (!link || !linkInScope(*link, ri, scope, activeSet))
                continue;
            keys.push_back(rec.mKey);
        }
    }
    else if (type == kOvxArticulation)
    {
        const std::vector<PxScene*> scenes = allPhysicsScenes(as);
        purgeDeadSceneEntries(cache.byScene, scenes);
        if (!refreshArticulationStructuralCache(as, scenes))
        {
            if (complete)
                *complete = false;
            OVX_RUNTIME_ERROR("Query membership could not refresh articulation records");
            return {};
        }

        std::unordered_map<const PxScene*, ActiveActorSet> activeByScene;
        if (scope == kOvxActive)
            activeByScene.reserve(scenes.size());
        for (const ArticulationStructuralRef& ref : cache.rootsInDatabaseOrder)
        {
            const std::unordered_map<const PxScene*, ArticulationReadCacheEntry>::const_iterator found =
                cache.byScene.find(ref.scene);
            if (found == cache.byScene.end() || ref.index >= found->second.rootKeys.size())
            {
                if (complete)
                    *complete = false;
                OVX_RUNTIME_ERROR("Query membership contains an invalid articulation reference");
                return {};
            }
            if (found->second.duplicateRootPointers)
            {
                if (complete)
                    *complete = false;
                OVX_RUNTIME_ERROR("Query membership contains ambiguous articulation root pointers");
                return {};
            }

            ActiveActorSet inactive;
            const ActiveActorSet* active = &inactive;
            if (scope == kOvxActive)
            {
                std::unordered_map<const PxScene*, ActiveActorSet>::iterator state = activeByScene.find(ref.scene);
                if (state == activeByScene.end())
                    state = activeByScene.emplace(ref.scene, collectActiveActorsForScene(ref.scene)).first;
                active = &state->second;
            }
            if (articulationRootInScope(found->second, ref.index, scope, *active, ref.scene))
                keys.push_back(found->second.rootKeys[ref.index]);
        }
    }
    else if (type == kOvxArticulationJoint)
    {
        const std::vector<PxScene*> scenes = allPhysicsScenes(as);
        purgeDeadSceneEntries(cache.byScene, scenes);
        if (!refreshArticulationStructuralCache(as, scenes))
        {
            if (complete)
                *complete = false;
            OVX_RUNTIME_ERROR("Query membership could not refresh articulation records");
            return {};
        }
        for (const ArticulationStructuralRef& ref : cache.jointsInDatabaseOrder)
        {
            const std::unordered_map<const PxScene*, ArticulationReadCacheEntry>::const_iterator found =
                cache.byScene.find(ref.scene);
            if (found == cache.byScene.end() || ref.index >= found->second.joints.size())
            {
                if (complete)
                    *complete = false;
                OVX_RUNTIME_ERROR("Query membership contains an invalid joint reference");
                return {};
            }
            keys.push_back(found->second.joints[ref.index].key);
        }
    }
    else if (type == kOvxVehicle)
    {
        const ActiveActorSet activeSet = scope == kOvxActive ? collectActiveActors(as) : ActiveActorSet{};
        for (const InternalDatabase::Record& record : db.getRecords())
        {
            if (record.mType != ePTVehicle || !record.mInternalPtr)
                continue;
            InternalVehicle& vehicle = *static_cast<InternalVehicle*>(record.mInternalPtr);
            PxRigidDynamic* actor = vehicle.getRigidDynamicActor();
            if (actor && vehicleActorInScope(*actor, scope, activeSet))
                keys.push_back(record.mKey);
        }
    }
    else if (type == kOvxVehicleWheel)
    {
        const ActiveActorSet activeSet = scope == kOvxActive ? collectActiveActors(as) : ActiveActorSet{};
        for (const ScenePair& sp : allPhysicsScenesWithInternal(as))
            for (InternalVehicle* vehicle : sp.second->mVehicles)
            {
                PxRigidDynamic* actor = vehicle ? vehicle->getRigidDynamicActor() : nullptr;
                if (actor && vehicleActorInScope(*actor, scope, activeSet))
                    forEachVehicleWheelRow(*vehicle, [&](uint32_t, const ObjectKey& key) { keys.push_back(key); });
            }
    }
    else if (type == kOvxDeformableVolume || type == kOvxDeformableSurface)
    {
        for (const InternalDatabase::Record& rec : db.getRecords())
        {
            if (rec.mType != ePTScene || !rec.mInternalPtr)
                continue;
            InternalScene* sc = reinterpret_cast<InternalScene*>(rec.mInternalPtr);
            // A disabled body is listed without an actor and has no sim mesh key. It is skipped in both
            // scopes, as in collectDeformableEntries, so disabled bodies do not inflate the query count.
            if (type == kOvxDeformableVolume)
            {
                for (InternalVolumeDeformableBody* body : sc->mVolumeDeformableBodies)
                    if (body && body->mDeformableVolume &&
                        (scope != kOvxActive || !body->mDeformableVolume->isSleeping()))
                        keys.push_back(body->mSimMeshKey);
            }
            else
            {
                for (InternalSurfaceDeformableBody* body : sc->mSurfaceDeformableBodies)
                    if (body && body->mDeformableSurface &&
                        (scope != kOvxActive || !body->mDeformableSurface->isSleeping()))
                        keys.push_back(body->mSimMeshKey);
            }
        }
    }
    else if (type == kOvxParticleSet)
    {
        for (const InternalDatabase::Record& rec : db.getRecords())
            if (rec.mType == ePTParticleSet && rec.mInternalPtr)
                keys.push_back(reinterpret_cast<InternalParticleSet*>(rec.mInternalPtr)->mKey);
    }
    else if (type == kOvxCharacterController)
    {
        std::vector<omni::physx::ovx::CctOvStageRow> rows;
        if (omni::physx::ovx::enumerateCctRows(as, scope, rows))
            for (const omni::physx::ovx::CctOvStageRow& row : rows)
                keys.push_back(row.key);
    }
    else if (type == kOvxDeformableMaterial)
    {
        // Both material kinds under one type, matching the read: IDeformableMaterialView is one
        // view over both, and the three surface-only properties are distinguished by which prims
        // carry a value rather than by a second object type.
        for (const InternalDatabase::Record& rec : db.getRecords())
            if ((rec.mType == ePTDeformableVolumeMaterial || rec.mType == ePTDeformableSurfaceMaterial) && rec.mPtr)
                keys.push_back(rec.mKey);
    }
    else if (type == kOvxDeformableSkinMesh)
    {
        // Through the read's own row enumeration (forEachSkinMeshRow), so discovery counts exactly the
        // rows a read would emit, in the same order.
        for (const InternalDatabase::Record& rec : db.getRecords())
        {
            if (rec.mType != ePTScene || !rec.mInternalPtr)
                continue;
            InternalScene* sc = reinterpret_cast<InternalScene*>(rec.mInternalPtr);
            forEachSkinMeshRow(sc,
                               [&](InternalDeformableBody* internalBody, PxDeformableBody* deformableBody,
                                   uint32_t skinMeshIndex, carb::Uint2)
                               {
                                   if (scope != kOvxActive || !deformableBody->isSleeping())
                                       keys.push_back(internalBody->mSkinMeshKeys[skinMeshIndex]);
                               });
        }
    }
    else if (type == kOvxFixedTendon || type == kOvxSpatialTendon)
    {
        // Through the read's own enumeration rather than a record filter of its own: the roots-only
        // rule and the "must be listed by its articulation" rule are what decide which records
        // become rows. queryMembership deduplicates keys because several tendon roots
        // can belong to one prim, while discovery counts distinct prim identities.
        const bool fixed = (type == kOvxFixedTendon);
        for (PxScene* scene : allPhysicsScenes(as))
        {
            std::vector<TendonRec> tendons;
            std::vector<PxArticulationReducedCoordinate*> artis;
            enumerateTendons(scene, fixed, tendons, artis);
            for (const TendonRec& tr : tendons)
                keys.push_back(tr.key);
        }
    }
    else if (type == kOvxContactSensor)
    {
        // The read's own per-scene enumeration, flattened: discovery has to count exactly the rows a
        // read emits, so it applies the same row rule the read does rather than filtering records on its
        // own (mirrors the tendon branch above). Both callers share this one enumeration, so
        // total_prim_count equals the emitted fixed-column row total (AC-5). A known scene backend
        // failure rejects the entire read.
        // A contact query's rows are counted by queryMembership from its own spec.
        for (const ContactSceneRows& rows : collectContactSensorRows(as, nullptr))
            keys.insert(keys.end(), rows.sensors.begin(), rows.sensors.end());
    }
    else if (PhysXType recordType{}; physxRecordTypeForQuery(type, recordType) && pointerOnlyQueryType(type))
    {
        // Same records the pointer column publishes, so discovery counts those rows.
        std::unordered_set<ObjectKey, ObjectKey::Hash> seen;
        for (const InternalDatabase::Record& rec : db.getRecords())
            if (rec.mType == recordType && rec.mPtr && rec.mKey.valid() && seen.insert(rec.mKey).second)
                keys.push_back(rec.mKey);
    }
    return keys;
}

// A query's membership: its (type, scope) enumeration narrowed to the keys its prim-set selection admits,
// or a contact query's own rows. Discovery reports this set and the kinematic update applies it, so the two
// cannot disagree. The filter runs on the returned list, never inside collectMatchedKeys's caches
// (REQ-READ-SELECT-001 AC-5).
std::vector<ObjectKey> queryMembership(AttachedStage& as, const QueryState& q, bool* complete = nullptr)
{
    if (complete)
        *complete = true;
    // PxPhysics is one row with no prim. Selection cannot name it.
    if (q.type == kOvxPhysics)
    {
        std::vector<ObjectKey> physicsRow;
        if (OmniPhysX::getInstance().getPhysXSetup().getPhysics())
            physicsRow.emplace_back();
        return physicsRow;
    }
    if (q.type == kOvxSdfShape)
    {
        // Its own rows, in selection order rather than the type enumeration's (ADR-0048), so discovery counts
        // exactly the rows an evaluation addresses.
        std::vector<ObjectKey> rows;
        for (const SdfShapeRow& row : sdfShapeRows(as, q))
            rows.push_back(row.key);
        return rows;
    }
    if (q.contactSpec)
    {
        // A contact query counts its own rows, through the same row rule its read applies; it carries no
        // selection.
        std::vector<ObjectKey> rows;
        for (const ContactSceneRows& scene : collectContactSensorRows(as, q.contactSpec.get()))
            rows.insert(rows.end(), scene.sensors.begin(), scene.sensors.end());
        return rows;
    }
    std::vector<ObjectKey> matched = collectMatchedKeys(as, q.type, q.scope, complete);
    if (q.hasSelection)
        matched.erase(std::remove_if(matched.begin(), matched.end(),
                                     [&](const ObjectKey& k)
                                     { return q.selectionKeys.find(k) == q.selectionKeys.end(); }),
                      matched.end());
    std::unordered_set<ObjectKey, ObjectKey::Hash> distinct;
    matched.erase(std::remove_if(matched.begin(), matched.end(),
                                 [&](const ObjectKey& key) { return !distinct.insert(key).second; }),
                  matched.end());
    return matched;
}

// One DirectGPU kinematic refresh ordered after the caller's stream (ADR-0052): it runs after the work queued there
// and the caller's wait event, the caller's stream waits for it, and the host does not. PhysX records `finish`, or a
// temporary event when null. The caller's stream is zero or belongs to the scene's context (CallerStream.h). Null
// `indices` refresh every articulation a write flagged. Call under the scene's context lock.
bool kinematicOnCallerStream(PxScene* scene,
                             const CallerStream& caller,
                             const PxArticulationGPUIndex* indices,
                             PxU32 count,
                             uintptr_t finish = 0)
{
    omni::physx::IOptionalCuda* const cuda = omni::physx::cudaShimWrappers::getCudaShim();
    int status = 0;
    if (!cuda || (caller.waitEvent && !cuda->streamWaitEvent(caller.stream, caller.waitEvent, 0, &status)))
        return false;
    uintptr_t start = 0;
    uintptr_t ownFinish = 0;
    bool ok = cuda->eventCreate(&start, CU_EVENT_DISABLE_TIMING, &status) &&
              (finish || cuda->eventCreate(&ownFinish, CU_EVENT_DISABLE_TIMING, &status));
    if (ok)
    {
        omni::physx::tensors::OvStageDeviceWriteArgs deviceArgs;
        deviceArgs.stream = reinterpret_cast<CUstream>(caller.stream);
        deviceArgs.fork = reinterpret_cast<CUevent>(start);
        deviceArgs.join = reinterpret_cast<CUevent>(finish ? finish : ownFinish);
        // A refresh with nothing flagged launches no kernel; PhysX still waits for `fork` and records `join`.
        ok = omni::physx::tensors::physxOnStream(deviceArgs, [&](CUevent fork, CUevent join) {
            return scene->getDirectGPUAPI().computeArticulationData(
                nullptr, indices, PxArticulationGPUAPIComputeType::eUPDATE_KINEMATIC, count, fork, join);
        });
    }
    if (start)
        cuda->eventDestroy(start, nullptr);
    if (ownFinish)
        cuda->eventDestroy(ownFinish, nullptr);
    return ok;
}

// Scene-wide eUPDATE_KINEMATIC refreshes every articulation in the scene. The cache's
// root pointers are the membership: duplicate object keys alias through getPhysXPtr,
// so a key count must not decide this.
bool dispatchSceneWideKinematic(PxScene* scene, const CallerStream& caller)
{
    PxCudaContextManager* const manager = scene->getCudaContextManager();
    PxCudaContext* const cuda = manager ? manager->getCudaContext() : nullptr;
    if (!manager || !cuda)
    {
        CARB_LOG_ERROR("ovxUpdateArticulationsKinematic: DirectGPU scene has no CUDA context.");
        return false;
    }
    PxScopedCudaLock cudaLock(*manager);
    if (!kinematicOnCallerStream(scene, caller, nullptr, 0))
    {
        CARB_LOG_ERROR("ovxUpdateArticulationsKinematic: DirectGPU FK refresh failed.");
        return false;
    }
    return true;
}

// Whether every articulation of every scene can take the scene-wide refresh: true with `out` set to the scenes holding
// articulations. Every scene is proven before any is refreshed, so a failed proof falls back without effects.
bool unselectedSceneWideKinematicScenes(const ArticulationReadCache& cache,
                                        const std::vector<PxScene*>& scenes,
                                        std::vector<PxScene*>& out)
{
    for (PxScene* scene : scenes)
    {
        const auto found = cache.byScene.find(scene);
        if (found == cache.byScene.end())
            return false;
        const ArticulationReadCacheEntry& entry = found->second;
        if (entry.rootArtis.empty())
            continue;
        // The cache holds every articulation recorded for the scene, so the scene's articulations are
        // among its roots and unique roots as many as the scene's articulations are all of them. Only a
        // structural change made through a PhysX pointer breaks this, after which reads and writes are not
        // guaranteed (ADR-0074).
        if (entry.duplicateRootPointers || entry.rootArtis.size() != scene->getNbArticulations() ||
            !scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API))
            return false;
    }

    out.clear();
    for (PxScene* scene : scenes)
        if (!cache.byScene.at(scene).rootArtis.empty())
            out.push_back(scene);
    return true;
}

// Whether the query's members are exactly every articulation of the scenes they are in, so each of those scenes takes
// the scene-wide refresh: true with `out` set to those scenes, empty when the query has no member. False when the
// refresh takes the indexed dispatch instead.
bool sceneWideKinematicScenes(AttachedStage& owner,
                              uint32_t scope,
                              const KeySelection& selection,
                              std::vector<PxScene*>& out)
{
    out.clear();
    const std::vector<PxScene*> scenes = allPhysicsScenes(owner);
    ArticulationReadCache& cache = g_articulationReadCaches[owner.getAttachHandle()];
    purgeDeadSceneEntries(cache.byScene, scenes);
    if (!refreshArticulationStructuralCache(owner, scenes))
        return false;

    if (scope == kOvxAll && !selection.active() && unselectedSceneWideKinematicScenes(cache, scenes, out))
        return true;

    // The cache entry and the DirectGPU flag belong to the scene. Reading them on every root
    // made one virtual scene call and one hash lookup per articulation. Roots still get their
    // own scope check and live getScene() membership check; a failed proof still falls through.
    struct SceneFacts
    {
        PxScene* scene = nullptr;
        const ArticulationReadCacheEntry* entry = nullptr;
        bool directGpu = false;
        uint32_t selected = 0;
        bool proven = true;
        bool anyInScope = false;
    };
    std::vector<SceneFacts> facts;
    facts.reserve(scenes.size());
    std::unordered_map<const PxScene*, ActiveActorSet> activeByScene;
    if (scope == kOvxActive)
        activeByScene.reserve(scenes.size());

    for (const ArticulationStructuralRef& ref : cache.rootsInDatabaseOrder)
    {
        uint32_t factIndex = 0;
        bool foundFact = false;
        for (; factIndex < facts.size(); ++factIndex)
        {
            if (facts[factIndex].scene == ref.scene)
            {
                foundFact = true;
                break;
            }
        }
        if (!foundFact)
        {
            SceneFacts created;
            created.scene = ref.scene;
            const std::unordered_map<const PxScene*, ArticulationReadCacheEntry>::const_iterator found =
                cache.byScene.find(ref.scene);
            if (found != cache.byScene.end() && !found->second.duplicateRootPointers)
            {
                created.entry = &found->second;
                created.directGpu = ref.scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API);
            }
            facts.push_back(created);
            factIndex = static_cast<uint32_t>(facts.size() - 1u);
        }
        SceneFacts& fact = facts[factIndex];
        if (!fact.entry || ref.index >= fact.entry->rootArtis.size())
            continue;

        ActiveActorSet inactive;
        const ActiveActorSet* active = &inactive;
        if (scope == kOvxActive)
        {
            std::unordered_map<const PxScene*, ActiveActorSet>::iterator state = activeByScene.find(ref.scene);
            if (state == activeByScene.end())
                state = activeByScene.emplace(ref.scene, collectActiveActorsForScene(ref.scene)).first;
            active = &state->second;
        }
        if (!articulationRootInScope(*fact.entry, ref.index, scope, *active, ref.scene))
            continue;
        // A root the query's selection does not admit is outside its membership, so a partial
        // selection counts short of getNbArticulations() and falls back to the indexed dispatch.
        if (selection.active() &&
            (ref.index >= fact.entry->rootKeys.size() || !selection.admits(fact.entry->rootKeys[ref.index])))
            continue;

        fact.anyInScope = true;
        if (!fact.proven)
            continue;
        PxArticulationReducedCoordinate* const articulation = fact.entry->rootArtis[ref.index];
        if (!articulation || articulation->getScene() != ref.scene || !fact.directGpu)
        {
            fact.proven = false;
            continue;
        }
        ++fact.selected;
    }

    bool anyInScope = false;
    bool proven = true;
    for (const SceneFacts& fact : facts)
    {
        if (!fact.anyInScope)
            continue;
        anyInScope = true;
        if (!fact.proven || fact.selected != static_cast<uint32_t>(fact.scene->getNbArticulations()))
            proven = false;
    }
    if (!anyInScope)
        return true;
    if (!proven)
        return false;

    for (const SceneFacts& fact : facts)
        if (fact.anyInScope)
            out.push_back(fact.scene);
    return true;
}

} // namespace

namespace omni::physx::ovx
{
void ovxRetireSceneCaches(const ::physx::PxScene* scene, uint64_t attach)
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    // GPU views borrow their context manager. Free their device records while
    // the retiring scene still guarantees that manager and its native objects.
    g_particleReadCache.erase(scene);
    g_volumeDeformableCache.erase(scene);
    g_surfaceDeformableCache.erase(scene);
    g_skinMeshCache.erase(scene);
    g_instancerViewCache.erase(scene);
    g_hostInstancerViewCache.erase(scene);
    g_linkScanCache.erase(scene);
    g_fixedTendonReadCache.erase(scene);
    g_spatialTendonReadCache.erase(scene);
    g_vehicleReadCache.erase(scene);
    g_contactViewCache.erase(scene);
    g_articulationReadCaches.erase(attach);
    // SDF_SHAPE queries keep their device buffers between evaluations; a retiring scene's rows die with it.
    for (std::pair<const uint64_t, QueryState>& query : g_queries)
    {
        const std::unique_ptr<SdfEvaluationCache>& sdf = query.second.sdfCache;
        if (sdf && (sdf->scene == scene ||
                    std::any_of(sdf->rows.begin(), sdf->rows.end(),
                                [&](const SdfShapeRow& row) { return row.scene == scene; })))
            query.second.sdfCache.reset();
    }
    for (auto it = g_rigidReadCache.begin(); it != g_rigidReadCache.end();)
        it = it->first.scene == scene ? g_rigidReadCache.erase(it) : std::next(it);
}
} // namespace omni::physx::ovx

namespace omni::physx::ovx
{
size_t attachmentReadCacheEntryCount()
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(outputCacheMutex());
    return sInstancedSets.size() + g_articulationReadCaches.size();
}

std::atomic<uint64_t> g_hostReplayCount{ 0 };

uint64_t hostReplayCount()
{
    return g_hostReplayCount.load(std::memory_order_relaxed);
}

size_t skinMeshReadCacheEntryCount()
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(outputCacheMutex());
    return g_skinMeshCache.size();
}

uint64_t contactReducerBuildCount()
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(outputCacheMutex());
    return g_contactReducerBuilds;
}

void retireAttachmentReadCaches(AttachHandle attach, bool retireReadMetadata)
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    sInstancedSets.erase(attach);
    g_articulationReadCaches.erase(attach);
    // A nonterminal release frees this attach's scenes and keeps its queries. A parked read refills
    // through those scenes, so it is dropped here, while the dictionary is still alive. An open read's
    // lists and columns stay: only terminal retirement ends those.
    for (std::pair<const uint64_t, QueryState>& entry : g_queries)
    {
        QueryState& query = entry.second;
        if (query.parkedHost.empty() || query.parkedHost.mapped().attach != attach)
            continue;
        endSessionLists(query.parkedHost.mapped(), true);
        query.parkedHost = std::unordered_map<uint64_t, ReadSession>::node_type();
    }
    if (!retireReadMetadata)
        return;
    // Terminal retirement still owns the source dictionary, including lists of
    // unfetched groups. Nonterminal scene rebuilds must preserve these snapshots.
    // Numeric columns, completion events and retained CUDA contexts stay read-owned.
    for (std::pair<const uint64_t, ReadSession>& entry : g_reads)
    {
        ReadSession& session = entry.second;
        if (session.attach != attach)
            continue;
        endSessionLists(session, true);
        session.dict = nullptr;
    }
}
}

namespace omni::physx
{

static AttachHandle queryOwner(OvxOutputQueryHandle query)
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    const auto it = g_queries.find(query);
    if (it == g_queries.end())
        return omni::physics::kNoAttach;
    if (it->second.type == kOvxDebugRender)
        return debug_render::currentAttach(it->second.debugOwner);
    return it->second.attach;
}
static AttachHandle readOwner(OvxReadHandle read)
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    const auto it = g_reads.find(read);
    return it == g_reads.end() ? omni::physics::kNoAttach : it->second.attach;
}

OvxOutputQueryHandle ovxOpenDebugRenderQuery(uint64_t instanceId, uint32_t scope)
{
    if (scope != kOvxAll && scope != kOvxActive)
        return 0;
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    const uint64_t handle = g_nextQuery++;
    QueryState query;
    query.type = kOvxDebugRender;
    query.scope = scope;
    query.debugOwner = instanceId;
    query.attach = debug_render::currentAttach(instanceId);
    g_queries.emplace(handle, std::move(query));
    return handle;
}

void ovxDebugRenderNoteAttach(uint64_t instanceId, uint64_t attach, int clearScope)
{
    debug_render::SavedState state;
    bool apply = false;
    {
        std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
        debug_render::setAttach(instanceId, attach, clearScope != 0);
        for (std::pair<const uint64_t, QueryState>& entry : g_queries)
        {
            if (entry.second.type == kOvxDebugRender && entry.second.debugOwner == instanceId)
                entry.second.attach = attach;
        }
        state = debug_render::copyState(instanceId);
        apply = state.present && attach != 0;
    }
    if (apply)
        debug_render::applyStored(state);
}

void ovxDebugRenderForget(uint64_t instanceId)
{
    debug_render::SavedState state = debug_render::take(instanceId);
    state.enabled = false;
    debug_render::applyStored(state);
}

// attachHeld: the caller's execution scope leases s.attach's published owner.
static bool releaseReadSession(ReadSession& s, bool attachHeld = false);

static std::vector<std::string> attrNamesForQuery(const QueryState& q)
{
    std::vector<std::string> names = attrNamesForType(q.type);
    if (q.contactSpec && q.contactSpec->filterCount)
    {
        for (const ContactColumnRow& column : kContactColumns)
            if (column.row != ContactRow::eVec3)
                names.emplace_back(column.token);
        for (const ContactArrayRow& array : kContactArrays)
            if (array.family != kFamilyRaw)
                names.emplace_back(array.token);
    }
    return names;
}

// attrNamesForQuery depends only on the type and whether a contact filter is set, so each answer is built once.
static const std::vector<std::string>& readableNamesForQuery(const QueryState& q)
{
    static std::mutex mutex;
    static std::map<std::pair<uint32_t, bool>, std::vector<std::string>> cache;
    const std::pair<uint32_t, bool> key{ q.type, q.contactSpec && q.contactSpec->filterCount };
    std::lock_guard<std::mutex> lock(mutex);
    auto it = cache.find(key);
    if (it == cache.end())
        it = cache.emplace(key, attrNamesForQuery(q)).first;
    return it->second;
}

static bool fillQuerySummary(QueryState& q, AttachedStage& stage, ovstage_query_result_t& summary,
                             std::vector<ovx_token_t>& attributes)
{
    bool complete = true;
    const std::vector<ObjectKey> members = queryMembership(stage, q, &complete);
    summary.total_prim_count = members.size();
    if (!complete)
        return false;
    std::vector<std::string> names = attrNamesForQuery(q);
    if (q.type == kOvxVehicle)
    {
        const std::unordered_set<ObjectKey, ObjectKey::Hash> selected(members.begin(), members.end());
        bool hasDrive = false;
        bool hasEngine = false;
        for (const InternalDatabase::Record& record : stage.getInternalPhysXDatabase().getRecords())
        {
            if (record.mType != ePTVehicle || !record.mInternalPtr || !selected.count(record.mKey))
                continue;
            const InternalVehicle& vehicle = *static_cast<const InternalVehicle*>(record.mInternalPtr);
            hasDrive = hasDrive || vehicle.hasDrive();
            hasEngine = hasEngine || vehicle.hasEngineDrive();
        }
        names.erase(std::remove_if(names.begin(), names.end(), [&](const std::string& name) {
            const VehicleDriveAttribute* row = vehicleDriveAttribute(name);
            return row && (VehicleView::driveStateColumnInfo(row->component).engineOnly ? !hasEngine : !hasDrive);
        }), names.end());
    }
    attributes.clear();
    for (const std::string& name : names)
    {
        const ovx_token_t token = internToken(q.dict, name);
        if (token == OVX_INVALID_TOKEN)
        {
            OVX_RUNTIME_ERROR("Query attribute '%s' could not be interned", name.c_str());
            return false;
        }
        attributes.push_back(token);
    }
    summary.attributes = attributes.empty() ? nullptr : attributes.data();
    summary.attribute_count = attributes.size();
    return true;
}

OvxOutputQueryHandle ovxQuery(uint64_t attachHandle, uint32_t type, uint32_t scope, ovstage_query_result_t* outSummary)
{
    if (outSummary)
        *outSummary = {};
    RuntimeExecutionScope execution(attachHandle);
    if (!execution)
        return 0;
    SourceContext ctx;
    if (!getSourceContext(attachHandle, "ovxQuery", ctx))
        return 0;

    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    const uint64_t h = g_nextQuery++;
    QueryState qs;
    qs.type = type;
    qs.scope = scope;
    qs.attach = ctx.stage->getAttachHandle();
    qs.dict = sourceDictionary(*ctx.source);
    ovstage_query_result_t summary{};
    if (outSummary && !fillQuerySummary(qs, *ctx.stage, summary, qs.creationAttrs))
        return 0;
    g_queries.emplace(h, std::move(qs));
    if (outSummary)
        *outSummary = summary;
    return h;
}

// Like ovxQuery, but narrowed to a prim-set selection for both read and write (ADR-0025 /
// REQ-READ-SELECT-001). A selected query has no scope: it always covers its whole prim set (kOvxAll), so
// a write opened over it never skips a selected prim for being asleep (AC-6). The selection is the
// caller's native prim handles OR a single glob -- precedence (prim_paths wins) is resolved at the public
// C boundary. Membership is resolved ONCE here, at query-open: handles map straight to keys, and a glob
// goes through the SAME two-pass resolver the tensor-binding views use (source-routed match + internal
// path<->object DB), so a pattern query matches a legacy binding -- replicator clones included.
OvxOutputQueryHandle ovxQuerySelected(uint64_t attachHandle, uint32_t type,
                                      const ovx_primpath_t* primPaths,
                                      size_t primPathCount,
                                      const ovx_string_t* pattern, ovstage_query_result_t* outSummary)
{
    if (outSummary)
        *outSummary = {};
    RuntimeExecutionScope execution(attachHandle);
    if (!execution)
        return 0;
    SourceContext ctx;
    if (!getSourceContext(attachHandle, "ovxQuerySelected", ctx))
        return 0;

    // The resolved key set is a superset filter -- it may name objects of any type; intersecting with the
    // type enumeration in the read/discovery drops the rest. An empty resolved set is a valid empty
    // query, not an error. An explicit prim-handle list wins over a pattern; the caller resolves the
    // precedence, so at most one arrives non-empty.
    std::unordered_set<ObjectKey, ObjectKey::Hash> selected;
    std::vector<ObjectKey> ordered; // the selection in the caller's order, for an SDF_SHAPE query
    if (primPaths && primPathCount > 0)
    {
        // Explicit list: native prim handles the caller already holds (dictionary-interned, e.g. from a
        // read group's prim list or ovstage). Mapped straight to keys through the source -- the caller
        // resolved the paths, so the runtime does not re-run the string matcher for them. The handles are
        // OVStage dictionary handles, so any other source fails the query rather than opening an empty one.
        std::vector<ObjectKey> keys;
        if (!omni::physics::ovstage::internHandles(*ctx.source, primPaths, primPathCount, keys))
        {
            OVX_RUNTIME_ERROR("ovxQuerySelected: prim_paths requires an OVStage source");
            return 0;
        }
        selected.insert(keys.begin(), keys.end());
        ordered = std::move(keys);
    }
    else if (pattern && pattern->ptr && pattern->length)
    {
        // Glob: resolved through the SAME matcher a pattern-bound tensor binding uses, so a pattern query
        // selects the identical prims.
        std::vector<std::string> pats{ std::string(pattern->ptr, pattern->length) };
        std::vector<std::vector<ObjectKey>> perPattern;
        omni::physx::tensors::resolveMatchingObjectKeysBatch(ctx.stage, pats, perPattern);
        for (const std::vector<ObjectKey>& v : perPattern)
        {
            selected.insert(v.begin(), v.end());
            ordered.insert(ordered.end(), v.begin(), v.end());
        }
    }

    // An articulation query also selects the articulation of every selected link or joint, as the
    // tensor-binding articulation view does (REQ-READ-SELECT-001 AC-7). An articulation's userData is its
    // record index, and that record's key is the one its rows are enumerated under.
    if (type == kOvxArticulation && !selected.empty())
    {
        const std::vector<InternalDatabase::Record>& records =
            ctx.stage->getInternalPhysXDatabase().getRecords();
        std::vector<ObjectKey> owners;
        for (const ObjectKey& key : selected)
        {
            const PxArticulationReducedCoordinate* arti =
                omni::physx::tensors::resolveOwningArticulation(ctx.stage, key);
            const size_t recordIndex = arti ? reinterpret_cast<size_t>(arti->userData) : records.size();
            if (recordIndex < records.size() && records[recordIndex].mType == omni::physx::ePTArticulation)
                owners.push_back(records[recordIndex].mKey);
        }
        selected.insert(owners.begin(), owners.end());
    }

    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    const uint64_t h = g_nextQuery++;
    QueryState qs;
    qs.type = type;
    qs.scope = kOvxAll;
    qs.attach = ctx.stage->getAttachHandle();
    qs.dict = sourceDictionary(*ctx.source);
    qs.hasSelection = true;
    qs.selectionKeys = std::move(selected);
    if (type == kOvxSdfShape)
        qs.selectionOrder = std::move(ordered);
    ovstage_query_result_t summary{};
    if (outSummary && !fillQuerySummary(qs, *ctx.stage, summary, qs.creationAttrs))
        return 0;
    g_queries.emplace(h, std::move(qs));
    if (outSummary)
        *outSummary = summary;
    return h;
}

namespace
{
// A contact query's distinct patterns, each resolved once (see ovxQueryContacts): pattern -> its matches.
struct ContactPatternMatches
{
    std::unordered_map<std::string, size_t> index;
    std::vector<std::vector<ObjectKey>> matches;
};
} // namespace

// One prim-set selection resolved to keys IN ORDER -- explicit handles in the caller's order, a glob in the
// binding resolver's match order, taken from the query's resolved patterns -- keeping duplicates for the
// caller to handle.
static bool resolveSelectionOrdered(const SourceContext& ctx,
                                    const OvxPrimSelection& selection,
                                    const ContactPatternMatches& patterns,
                                    std::vector<ObjectKey>& keys)
{
    keys.clear();
    if (selection.primPaths && selection.primPathCount > 0)
    {
        // Explicit handles map through an ovstage source only, as in ovxQuerySelected.
        if (!omni::physics::ovstage::internHandles(*ctx.source, selection.primPaths, selection.primPathCount, keys))
        {
            OVX_RUNTIME_ERROR("ovxQueryContacts: prim_paths requires an OVStage source");
            return false;
        }
    }
    else if (selection.pattern && selection.pattern->ptr && selection.pattern->length)
    {
        const std::unordered_map<std::string, size_t>::const_iterator it =
            patterns.index.find(std::string(selection.pattern->ptr, selection.pattern->length));
        if (it != patterns.index.end() && it->second < patterns.matches.size())
            keys = patterns.matches[it->second];
    }
    return true;
}

// The contact query (ADR-0044). Rows and filters are resolved ONCE here with the binding's rules
// (BaseSimulationView::findMatchingRigidContactSensors): a body already matched by an earlier selection is
// not repeated, and each filter selection must match one object, shared by every sensor of its selection,
// or exactly one per sensor, paired by position -- N being the de-duplicated match count, before the row
// rule is applied. Where the binding logs and drops a sensor selection it cannot pair, this refuses the
// query, since a dropped selection would shift every later row; likewise one sensor naming the same filter
// object twice, which the binding resolves by silently zeroing the earlier column.
OvxOutputQueryHandle ovxQueryContacts(uint64_t attachHandle,
                                      const OvxContactSensorSelection* selections,
                                      size_t selectionCount,
                                      uint32_t filterCount,
                                      ovstage_query_result_t* outSummary)
{
    if (outSummary)
        *outSummary = {};
    RuntimeExecutionScope execution(attachHandle);
    if (!execution)
        return 0;
    SourceContext ctx;
    if (!getSourceContext(attachHandle, "ovxQueryContacts", ctx))
        return 0;
    if (filterCount > kOvxMaxContactFilters)
    {
        OVX_RUNTIME_ERROR("ovxQueryContacts: %u filters per sensor exceeds the limit of %u.", filterCount,
                          kOvxMaxContactFilters);
        return 0;
    }
    if (selectionCount && !selections)
    {
        OVX_RUNTIME_ERROR("ovxQueryContacts: selections is null with a non-zero count.");
        return 0;
    }

    // Every distinct pattern of the query, sensor or filter, resolved once in one batch, as the binding resolves
    // its filter patterns (BaseSimulationView::processRigidContactViewEntries): a filter list shared by many
    // sensor selections would otherwise be matched again for each of them. Explicit handles map in order below.
    ContactPatternMatches patterns;
    std::vector<std::string> distinct;
    const auto addPattern = [&](const OvxPrimSelection& selection)
    {
        if ((selection.primPaths && selection.primPathCount > 0) || !selection.pattern || !selection.pattern->ptr ||
            !selection.pattern->length)
            return;
        std::string pattern(selection.pattern->ptr, selection.pattern->length);
        if (patterns.index.emplace(pattern, distinct.size()).second)
            distinct.push_back(std::move(pattern));
    };
    for (size_t si = 0; si < selectionCount; ++si)
    {
        addPattern(selections[si].sensors);
        if (selections[si].filters)
            for (uint32_t f = 0; f < filterCount; ++f)
                addPattern(selections[si].filters[f]);
    }
    if (!distinct.empty())
        omni::physx::tensors::resolveMatchingObjectKeysBatch(ctx.stage, distinct, patterns.matches);

    std::shared_ptr<ContactQuerySpec> spec = std::make_shared<ContactQuerySpec>();
    spec->filterCount = filterCount;
    std::unordered_set<uint64_t> seen;
    for (size_t si = 0; si < selectionCount; ++si)
    {
        const OvxContactSensorSelection& selection = selections[si];
        std::vector<ObjectKey> matchedSensors;
        if (!resolveSelectionOrdered(ctx, selection.sensors, patterns, matchedSensors))
            return 0;
        std::vector<ObjectKey> sensors;
        for (const ObjectKey& key : matchedSensors)
            if (seen.insert(key.handle).second)
                sensors.push_back(key);
        const size_t n = sensors.size();
        if (n == 0)
            continue; // a selection matching nothing adds no rows; there is nothing to pair its filters with
        if (filterCount && !selection.filters)
        {
            OVX_RUNTIME_ERROR("ovxQueryContacts: sensor selection %zu has no filters for %u filters per sensor.", si,
                              filterCount);
            return 0;
        }

        std::vector<ObjectKey> filters(n * filterCount);
        for (uint32_t f = 0; f < filterCount; ++f)
        {
            std::vector<ObjectKey> matched;
            if (!resolveSelectionOrdered(ctx, selection.filters[f], patterns, matched))
                return 0;
            if (matched.size() != 1 && matched.size() != n)
            {
                OVX_RUNTIME_ERROR("ovxQueryContacts: sensor selection %zu matched %zu sensors, but its filter %u "
                                  "matched %zu objects; a filter must match one object (shared by every sensor) "
                                  "or one object per sensor.",
                                  si, n, f, matched.size());
                return 0;
            }
            for (size_t i = 0; i < n; ++i)
                filters[i * filterCount + f] = matched.size() == 1 ? matched[0] : matched[i];
        }
        std::unordered_map<uint64_t, uint32_t> firstColumn; // filter object -> its first column in this row
        for (size_t i = 0; i < n && filterCount > 1; ++i)
        {
            firstColumn.clear();
            for (uint32_t f = 0; f < filterCount; ++f)
            {
                const std::pair<std::unordered_map<uint64_t, uint32_t>::iterator, bool> placed =
                    firstColumn.emplace(filters[i * filterCount + f].handle, f);
                if (!placed.second)
                {
                    const char* const path = ctx.stage->textFor(sensors[i]);
                    OVX_RUNTIME_ERROR("ovxQueryContacts: sensor '%s' of selection %zu names the same object as its "
                                      "filters %u and %u.",
                                      path ? path : "", si, placed.first->second, f);
                    return 0;
                }
            }
        }
        spec->sensors.insert(spec->sensors.end(), sensors.begin(), sensors.end());
        spec->filters.insert(spec->filters.end(), filters.begin(), filters.end());
    }

    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    const uint64_t h = g_nextQuery++;
    QueryState qs;
    qs.type = kOvxContactSensor;
    qs.scope = kOvxAll;
    qs.attach = ctx.stage->getAttachHandle();
    qs.dict = sourceDictionary(*ctx.source);
    qs.contactSpec = std::move(spec);
    ovstage_query_result_t summary{};
    if (outSummary && !fillQuerySummary(qs, *ctx.stage, summary, qs.creationAttrs))
        return 0;
    g_queries.emplace(h, std::move(qs));
    if (outSummary)
        *outSummary = summary;
    return h;
}

ovx_path_dictionary_t* ovxQueryDictionary(OvxOutputQueryHandle query)
{
    RuntimeExecutionScope execution = RuntimeExecutionScope::output(queryOwner(query), true);
    if (!execution)
        return nullptr;
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    auto it = g_queries.find(query);
    if (it == g_queries.end())
        return nullptr;
    if (it->second.type == kOvxDebugRender)
    {
        const uint64_t attach = debug_render::currentAttach(it->second.debugOwner);
        if (attach == 0 || !attachStillOwns(attach, "ovxQueryDictionary"))
            return nullptr;
        SourceContext stage;
        if (!getSourceContext(attach, "ovxQueryDictionary", stage))
            return nullptr;
        return sourceDictionary(*stage.source);
    }
    // Handing this out across a reattach is the whole bug in miniature: the caller would intern and
    // resolve paths through the previous attach's dictionary.
    if (!attachStillOwns(it->second.attach, "ovxQueryDictionary"))
        return nullptr;
    return it->second.dict;
}

bool ovxFetchQueryResult(OvxOutputQueryHandle query, ovstage_query_result_t* outResult)
{
    RuntimeExecutionScope execution = RuntimeExecutionScope::output(queryOwner(query));
    if (!execution)
        return false;
    if (!outResult)
        return false;
    *outResult = ovstage_query_result_t{};

    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    auto it = g_queries.find(query);
    if (it == g_queries.end())
    {
        CARB_LOG_ERROR("ovxFetchQueryResult: invalid query handle %llu.", (unsigned long long)query);
        return false;
    }
    QueryState& q = it->second;
    if (q.type == kOvxDebugRender)
    {
        outResult->all_handle = ovstage_query_handle_t{ query };
        return true;
    }
    SourceContext ctx;
    if (!getSourceContext(q.attach, "ovxFetchQueryResult", ctx))
        return false;
    // Before any use of q.dict, and before enumerating: the enumeration below walks the CURRENT
    // attach, so without this a stale query answers about attach B while its tokens belong to A.
    if (!attachStillOwns(q.attach, "ovxFetchQueryResult"))
        return false;

    ovstage_query_result_t result{};
    if (!fillQuerySummary(q, *ctx.stage, result, q.resultAttrs))
        return false;
    *outResult = result;
    return true;
}

bool ovxUpdateArticulationsKinematic(OvxOutputQueryHandle query, uint32_t flags, ovstage_cuda_sync_t sync)
{
    RuntimeExecutionScope execution = RuntimeExecutionScope::output(queryOwner(query));
    if (!execution)
        return false;
    constexpr uint32_t kPosition = 1u << 0;
    constexpr uint32_t kVelocity = 1u << 1;
    if (flags & ~(kPosition | kVelocity))
    {
        CARB_LOG_ERROR("ovxUpdateArticulationsKinematic: unsupported flags 0x%x.", flags);
        return false;
    }

    std::unique_lock<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    const std::unordered_map<uint64_t, QueryState>::const_iterator it = g_queries.find(query);
    if (it == g_queries.end())
    {
        CARB_LOG_ERROR(
            "ovxUpdateArticulationsKinematic: invalid query handle %llu.",
            static_cast<unsigned long long>(query));
        return false;
    }
    const QueryState& q = it->second;
    SourceContext ctx;
    if (!getSourceContext(q.attach, "ovxUpdateArticulationsKinematic", ctx))
        return false;
    if (!attachStillOwns(q.attach, "ovxUpdateArticulationsKinematic"))
        return false;
    if (q.type != kOvxArticulation)
    {
        CARB_LOG_ERROR("ovxUpdateArticulationsKinematic: query must select whole articulations.");
        return false;
    }
    if (!flags)
        return true;

    // Ordered on the device after the caller's stream (ADR-0052), so nothing here may block when that stream is
    // being captured. Resolved before any scene's context is pushed, as a commit resolves it, and before the scenes
    // are looked at, so a scene refreshed on the host is refused on a capturing stream too. A DirectGPU scene must
    // have stepped: nothing warms it up, as nothing warms one up for a write.
    const auto legacyHeld = []() {
        OVX_RUNTIME_ERROR("ovxUpdateArticulationsKinematic: the refresh would use the legacy default stream of a CUDA "
                          "context while a blocking stream of that context is being captured into a CUDA graph, which "
                          "CUDA refuses and which would invalidate that capture; nothing was updated. Refresh on a "
                          "stream of the scene's context, such as the capturing one, or after the capture.");
        return false;
    };
    CallerStream caller;
    int status = 0;
    if (!resolveCallerStream(sync.stream, sync.wait_event, caller, status))
    {
        if (status == CUDA_ERROR_STREAM_CAPTURE_IMPLICIT)
            return legacyHeld();
        if (status == CUDA_ERROR_STREAM_CAPTURE_UNSUPPORTED)
        {
            OVX_RUNTIME_ERROR("ovxUpdateArticulationsKinematic: stream 0x%llx is being captured into a CUDA graph, "
                              "which needs an NVIDIA driver for CUDA 12.5 or newer, and this driver supports CUDA "
                              "%d.%d; nothing was updated. The capture is still valid.",
                              static_cast<unsigned long long>(sync.stream), cudaDriverVersion() / 1000,
                              cudaDriverVersion() % 1000 / 10);
            return false;
        }
        OVX_RUNTIME_ERROR("ovxUpdateArticulationsKinematic: the caller's stream 0x%llx could not be resolved "
                          "(CUresult %d); nothing was updated.",
                          static_cast<unsigned long long>(sync.stream), status);
        return false;
    }
    // Articulations join their scenes when the stage's pending setup finishes, which the first step does. Finished
    // here as an articulation property query does, so a CPU scene refreshes before its first step too. A DirectGPU
    // scene still needs a step for the GPU indices the refresh uses.
    if (PhysXUsdPhysicsInterface* const setup = ctx.stage->getPhysXPhysicsInterface())
        setup->finishSetup(*ctx.stage);
    omni::physx::tensors::SimulationBackend* const backend = omni::physx::tensors::GetSimulationBackend();
    const bool stepped = backend && backend->getStepCount(q.attach) >= 1;
    const auto notStepped = []()
    {
        OVX_RUNTIME_ERROR("ovxUpdateArticulationsKinematic: a DirectGPU kinematic refresh requires at least one "
                          "simulation step. Call warmup() or step first; nothing was updated.");
        return false;
    };

    PxArticulationKinematicFlags pxFlags;
    if (flags & kPosition)
        pxFlags |= PxArticulationKinematicFlag::ePOSITION;
    if (flags & kVelocity)
        pxFlags |= PxArticulationKinematicFlag::eVELOCITY;

    // The scenes refreshed on the device -- each whole, or over the GPU indices of its selected articulations -- and
    // the articulations refreshed on the host. A selected query updates only the articulations its selection admits
    // (REQ-TENSOR-FK-001 AC-1, AC-4). Nothing is refreshed before the caller's stream is checked against those scenes.
    KeySelection selection;
    if (q.hasSelection)
        selection.keys = &q.selectionKeys;
    bool allOk = true;
    std::vector<PxScene*> deviceScenes;
    std::unordered_map<PxScene*, std::vector<PxArticulationGPUIndex>> gpuIndicesByScene;
    std::vector<PxArticulationReducedCoordinate*> hostArticulations;
    const bool sceneWide = sceneWideKinematicScenes(*ctx.stage, q.scope, selection, deviceScenes);
    if (sceneWide && !deviceScenes.empty() && !stepped)
        return notStepped();
    if (!sceneWide)
    {
        bool membershipComplete = true;
        const std::vector<ObjectKey> keys = queryMembership(*ctx.stage, q, &membershipComplete);
        if (!membershipComplete)
            return false;
        // Attempt every selected articulation rather than stopping at the first
        // unresolvable one: matches AC-3 ("every selected articulation receives the
        // backend's kinematic refresh") and the old binding-coupled implementation's
        // aggregate-failure behavior, so one stale member cannot silently skip the
        // update for the rest of the selection (including a whole DirectGPU batch
        // that would otherwise never be attempted).
        for (const ObjectKey& key : keys)
        {
            PxArticulationReducedCoordinate* articulation =
                reinterpret_cast<PxArticulationReducedCoordinate*>(getObjectDataOrID<ObjectDataQueryType::ePHYSX_PTR>(
                    key, ePTArticulation, ctx.stage->getInternalPhysXDatabase(), *ctx.stage));
            if (!articulation)
            {
                CARB_LOG_ERROR("ovxUpdateArticulationsKinematic: selected articulation could not be resolved.");
                allOk = false;
                continue;
            }
            PxScene* const scene = articulation->getScene();
            if (!scene)
            {
                CARB_LOG_ERROR("ovxUpdateArticulationsKinematic: selected articulation is not in a scene.");
                allOk = false;
                continue;
            }
            if (scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API))
            {
                // Before the first step no articulation has a GPU index yet.
                if (!stepped)
                    return notStepped();
                const PxArticulationGPUIndex gpuIndex = articulation->getGPUIndex();
                if (gpuIndex == 0xffffffffu)
                {
                    CARB_LOG_ERROR("ovxUpdateArticulationsKinematic: selected articulation has no GPU index.");
                    allOk = false;
                    continue;
                }
                gpuIndicesByScene[scene].push_back(gpuIndex);
            }
            else if (caller.capturing)
            {
                OVX_RUNTIME_ERROR("ovxUpdateArticulationsKinematic: a scene without the DirectGPU API refreshes on "
                                  "the host, so it cannot be updated on a stream being captured into a CUDA graph; "
                                  "nothing was updated.");
                return false;
            }
            else
            {
                hostArticulations.push_back(articulation);
            }
        }
        for (const std::pair<PxScene* const, std::vector<PxArticulationGPUIndex>>& entry : gpuIndicesByScene)
            deviceScenes.push_back(entry.first);
    }

    // Only the scenes refreshed on the device are checked: a scene the query does not reach, such as one on another
    // GPU, neither refuses a capture nor costs a host wait.
    bool otherContext = false;
    for (PxScene* scene : deviceScenes)
    {
        PxCudaContextManager* const manager = scene->getCudaContextManager();
        const bool shares = manager && caller.sharesContext(reinterpret_cast<uintptr_t>(manager->getContext()));
        otherContext = otherContext || (manager && !shares);
        if (caller.capturing && !shares)
        {
            OVX_RUNTIME_ERROR("ovxUpdateArticulationsKinematic: the caller's stream 0x%llx is being captured but "
                              "belongs to another CUDA context than the scene's, so the capture cannot record the "
                              "refresh; nothing was updated. Capture on a stream of the scene's context.",
                              static_cast<unsigned long long>(sync.stream));
            return false;
        }
        // A zero stream runs the refresh on the legacy default stream of the scene's context, and so does a stream of
        // another context, after its host wait below.
        if ((!sync.stream || !shares) && manager)
        {
            PxScopedCudaLock cudaLock(*manager);
            if (currentLegacyStreamHeldByCapture())
                return legacyHeld();
        }
    }
    // A stream of another context cannot carry the refresh (CallerStream.h): its producer is waited for on the host,
    // with the shared lock released as a commit releases it, and the refresh runs on each scene's own stream.
    if (otherContext)
    {
        lock.unlock();
        const bool waited = waitForCallerProducer(sync, "ovxUpdateArticulationsKinematic", "nothing was updated");
        lock.lock();
        if (!waited)
            return false;
        caller = CallerStream{};
    }
    const bool capturing = caller.capturing;

    for (PxArticulationReducedCoordinate* articulation : hostArticulations)
        articulation->updateKinematic(pxFlags);
    if (sceneWide)
    {
        for (PxScene* scene : deviceScenes)
            if (!dispatchSceneWideKinematic(scene, caller))
                allOk = false;
        return allOk;
    }

    // The query's reused device buffers. Without them (an unknown query) each index list is allocated and freed.
    const std::shared_ptr<QueryDeviceBuffers> buffers = gpuIndicesByScene.empty() ? nullptr : queryDeviceBuffers(query);
    const auto indexListVersion = [](const std::vector<PxArticulationGPUIndex>& indices)
    {
        uint64_t version = 1469598103934665603ull;
        for (const PxArticulationGPUIndex index : indices)
            version = (version ^ index) * 1099511628211ull;
        return version;
    };
    // A capture records every scene's refresh or none, so a failure is refused before anything is recorded. A captured
    // call may not allocate, upload or free: it runs only over the lists earlier refreshes left parked for these
    // articulations, and asks before taking them.
    if (capturing)
    {
        if (!allOk)
            return false;
        for (const std::pair<PxScene* const, std::vector<PxArticulationGPUIndex>>& entry : gpuIndicesByScene)
        {
            const QueryDeviceBuffers::Key bufferKey{ entry.first, nullptr,
                                                     QueryDeviceBuffers::kKinematicUpdateIndices };
            if (!(buffers && buffers->holds(bufferKey, entry.first->getCudaContextManager(),
                                            entry.second.size() * sizeof(PxArticulationGPUIndex),
                                            indexListVersion(entry.second))))
            {
                OVX_RUNTIME_ERROR("ovxUpdateArticulationsKinematic: a captured refresh cannot upload the query's "
                                  "articulation list, which no earlier refresh uploaded in its current form; nothing "
                                  "was updated. Refresh once outside the capture, over the same held query.");
                return false;
            }
        }
    }
    // A captured call frees nothing; the next call outside the capture drops them.
    if (buffers && !capturing && !buffers->dropRetiredScenes(allPhysicsScenes(*ctx.stage)))
    {
        CARB_LOG_ERROR("ovxUpdateArticulationsKinematic: could not reclaim the parked CUDA buffers of a retired "
                       "scene.");
        allOk = false;
    }
    for (const std::pair<PxScene* const, std::vector<PxArticulationGPUIndex>>& entry : gpuIndicesByScene)
    {
        PxScene* const scene = entry.first;
        const std::vector<PxArticulationGPUIndex>& indices = entry.second;
        PxCudaContextManager* const manager = scene->getCudaContextManager();
        PxCudaContext* const cuda = manager ? manager->getCudaContext() : nullptr;
        if (!manager || !cuda)
        {
            CARB_LOG_ERROR("ovxUpdateArticulationsKinematic: DirectGPU scene has no CUDA context.");
            allOk = false;
            continue;
        }

        PxScopedCudaLock cudaLock(*manager);
        // The index list is the query's reused buffer for this scene, parked again with the event recorded after
        // the refresh, so a held query updates through the same device pointer every call and uploads the list
        // only when it changes -- which a captured call cannot do (ADR-0052).
        omni::physx::IOptionalCuda* const shim = omni::physx::cudaShimWrappers::getCudaShim();
        const QueryDeviceBuffers::Key bufferKey{ scene, nullptr, QueryDeviceBuffers::kKinematicUpdateIndices };
        const size_t indexBytes = indices.size() * sizeof(PxArticulationGPUIndex);
        const uint64_t version = indexListVersion(indices);
        QueryDeviceBuffers::Buffer parked;
        bool freeFailed = false;
        const bool reused = buffers && buffers->take(bufferKey, manager, indexBytes, parked, freeFailed);
        // Here `recsVersion` is the content version of the index list `data` holds.
        bool ok = !freeFailed && shim;
        if (ok && !reused)
        {
            parked = QueryDeviceBuffers::Buffer();
            ok = cuda->memAlloc(&parked.data, indexBytes) == CUDA_SUCCESS && parked.data != 0;
        }
        if (ok && parked.recsVersion != version)
        {
            parked.recsVersion = 0;
            // A copy from pageable memory may return before it lands, and the refresh may run on the caller's
            // stream, which does not wait for the legacy default stream: the copy is waited for.
            ok = (!parked.ready || shim->eventSynchronize(parked.ready, nullptr)) &&
                 cuda->memcpyHtoD(parked.data, indices.data(), indexBytes) == CUDA_SUCCESS &&
                 shim->streamSynchronize(0, nullptr);
            if (ok)
                parked.recsVersion = version;
        }
        if (ok && !parked.ready)
            ok = shim->eventCreate(&parked.ready, CU_EVENT_DISABLE_TIMING, nullptr);
        // PhysX records `parked.ready` when the refresh completes. A captured refresh runs later, from the graph,
        // and records nothing the host could wait on: the caller keeps the query alive while it replays.
        if (ok)
            ok = kinematicOnCallerStream(scene, caller, reinterpret_cast<const PxArticulationGPUIndex*>(parked.data),
                                         static_cast<PxU32>(indices.size()), capturing ? 0 : parked.ready);
        if (parked.data)
        {
            // A captured call parks the list again even when it failed: a free would wait and free inside the
            // capture, and a later captured refresh needs the list there.
            if ((ok || capturing) && buffers)
            {
                if (!buffers->give(bufferKey, manager, indexBytes, parked))
                    ok = false;
            }
            else if (!QueryDeviceBuffers::freeBuffer(parked))
            {
                ok = false;
            }
        }
        if (!ok)
        {
            CARB_LOG_ERROR("ovxUpdateArticulationsKinematic: DirectGPU FK refresh failed.");
            allOk = false;
        }
    }
    return allOk;
}


namespace
{
// The extents of an SDF evaluation tensor: float32 [N, Q, lanes], C-contiguous, on a CUDA device. False with the
// reason in `why` otherwise.
bool sdfTensorExtents(const DLTensor* t, const char* name, int64_t lanes, int64_t& n, int64_t& q, int& device,
                      std::string& why)
{
    if (!t || !t->data)
    {
        why = std::string(name) + " is null";
        return false;
    }
    if (t->ndim != 3 || !t->shape || t->shape[2] != lanes)
    {
        why = std::string(name) + " must have shape [N, Q, " + std::to_string(lanes) + "]";
        return false;
    }
    if (t->dtype.code != kDLFloat || t->dtype.bits != 32 || t->dtype.lanes != 1)
    {
        why = std::string(name) + " must be float32";
        return false;
    }
    if (t->device.device_type != kDLCUDA && t->device.device_type != kDLCUDAManaged)
    {
        why = std::string(name) + " must be on a CUDA device";
        return false;
    }
    // Bounded before any arithmetic on them: the stride check below multiplies the extents.
    if (t->shape[0] < 0)
    {
        why = std::string(name) + " must have a non-negative N";
        return false;
    }
    if (t->shape[0] > kOvxMaxSdfShapesPerEvaluation)
    {
        why = std::string(name) + " has " + std::to_string(t->shape[0]) + " rows; one evaluation addresses at most " +
              std::to_string(kOvxMaxSdfShapesPerEvaluation) +
              " SDF shapes (PhysX launches one CUDA grid row per shape). Split the selection";
        return false;
    }
    if (t->shape[1] < 1 || t->shape[1] > kOvxMaxSdfPointsPerEvaluation)
    {
        why = std::string(name) + ": Q must be between 1 and " + std::to_string(kOvxMaxSdfPointsPerEvaluation) +
              ", not " + std::to_string(t->shape[1]);
        return false;
    }
    if (t->strides)
    {
        // A dimension of extent 1 may carry any stride and stay contiguous. The rows' stride is lanes x Q, which the
        // bounds above keep far from overflow.
        const int64_t expected[3] = { lanes * t->shape[1], lanes, 1 };
        for (int d = 0; d < 3; ++d)
            if (t->shape[d] != 1 && t->strides[d] != expected[d])
            {
                why = std::string(name) + " must be C-contiguous";
                return false;
            }
    }
    n = t->shape[0];
    q = t->shape[1];
    device = t->device.device_id;
    return true;
}
} // namespace

// ovxEvaluateSdfShapes, or with `checkOnly` its refusals that need no stepped scene and no device: the query, the
// tensors' form and the rows. A check reads neither tensor's data and waits for no producer.
static bool evaluateSdfShapes(OvxOutputQueryHandle query,
                              const DLTensor* points,
                              DLTensor* out,
                              ovstage_cuda_sync_t pointsReady,
                              bool checkOnly)
{
    RuntimeExecutionScope execution = RuntimeExecutionScope::output(queryOwner(query));
    if (!execution)
        return false;
    // The caller's producer finishes before anything reads the points, and before the shared lock is taken, as
    // ovxCommitGroup honours its handoff: other owners progress while this one waits.
    if (!checkOnly && !waitForCallerProducer(pointsReady, "ovxEvaluateSdfShapes", "nothing was evaluated"))
        return false;

    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    const std::unordered_map<uint64_t, QueryState>::const_iterator it = g_queries.find(query);
    if (it == g_queries.end())
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: invalid query handle %llu.", static_cast<unsigned long long>(query));
        return false;
    }
    const QueryState& q = it->second;
    // A stale query is refused naming the cause, as every other refusal here is: the shared guards only log.
    SourceContext ctx;
    if (!attachStillOwns(q.attach, "ovxEvaluateSdfShapes") || !getSourceContext(q.attach, "ovxEvaluateSdfShapes", ctx))
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: the query's attachment is no longer attached; release the query.");
        return false;
    }
    if (q.type != kOvxSdfShape)
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: the query must have type kOvxSdfShape (24), not %u.", q.type);
        return false;
    }

    int64_t n = 0, pointCount = 0, outRows = 0, outPointCount = 0;
    int pointsDevice = -1, outDevice = -1;
    std::string why;
    if (!sdfTensorExtents(points, "points", 3, n, pointCount, pointsDevice, why) ||
        !sdfTensorExtents(out, "out", 4, outRows, outPointCount, outDevice, why))
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: %s.", why.c_str());
        return false;
    }
    if (outRows != n || outPointCount != pointCount)
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: points [N, Q, 3] and out [N, Q, 4] must agree on N and Q "
                          "(points is %lld x %lld, out is %lld x %lld).",
                          static_cast<long long>(n), static_cast<long long>(pointCount),
                          static_cast<long long>(outRows), static_cast<long long>(outPointCount));
        return false;
    }
    if (pointsDevice != outDevice)
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: points and out must be on the same CUDA device.");
        return false;
    }
    // N and Q are bounded separately above, so their product cannot overflow; the total has a bound of its own.
    if (n * pointCount > static_cast<int64_t>(kOvxMaxSdfPointsPerEvaluation))
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: N x Q is %lld points; one evaluation addresses at most %u (PhysX "
                          "indexes them in 32-bit arithmetic). Split the selection or the points.",
                          static_cast<long long>(n * pointCount), kOvxMaxSdfPointsPerEvaluation);
        return false;
    }

    const std::vector<SdfShapeRow>& rows = sdfShapeRows(*ctx.stage, q);
    if (rows.empty())
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: the query did not match any SDF shapes.");
        return false;
    }
    if (rows.size() > kOvxMaxSdfShapesPerEvaluation)
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: the query has %zu SDF shapes; one evaluation addresses at most %u "
                          "(PhysX launches one CUDA grid row per shape). Split the selection.",
                          rows.size(), kOvxMaxSdfShapesPerEvaluation);
        return false;
    }
    if (static_cast<size_t>(n) != rows.size())
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: points and out have %lld rows, but the query has %zu SDF shapes.",
                          static_cast<long long>(n), rows.size());
        return false;
    }
    // One evaluation addresses one scene's GPU shape indices; a shape of another scene would be looked up in the
    // wrong scene's index space.
    PxScene* const scene = rows.front().scene;
    for (const SdfShapeRow& row : rows)
        if (!row.scene || row.scene != scene)
        {
            OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: the SDF shapes are not all in one scene; evaluate each scene's "
                              "shapes with a query of its own.");
            return false;
        }
    if (!scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API))
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: SDF evaluation requires a DirectGPU scene; CPU SDF evaluation is "
                          "not implemented.");
        return false;
    }
    if (checkOnly)
        return true;
    // PhysX hands an inserted shape its GPU index at once, but uploads its data and grows the device shape buffer
    // only in the scene's next simulate: the scene must have simulated since the attachment last changed a record.
    // A scene that never simulated keeps the SDF view's message; the public call warms it up.
    omni::physx::tensors::SimulationBackend* const backend = omni::physx::tensors::GetSimulationBackend();
    const PhysXScene* const physxScene = OmniPhysX::getInstance().getPhysXSetup().findPhysXScene(scene);
    const uint64_t simulatedAt = physxScene ? physxScene->recordVersionAtLastSimulate() : 0;
    if (!backend || simulatedAt == 0)
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: SDF evaluation needs at least one simulation step first.");
        return false;
    }
    if (simulatedAt != ctx.stage->recordVersion.load(std::memory_order_relaxed))
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: physics objects were created, released, or transferred between scenes since the scene last "
                          "simulated, and PhysX uploads shape data to the GPU only when it simulates; step once "
                          "before evaluating.");
        return false;
    }
    std::vector<PxShapeGPUIndex> indices;
    indices.reserve(rows.size());
    for (const SdfShapeRow& row : rows)
    {
        indices.push_back(row.shape->getGPUIndex());
        if (indices.back() == 0xffffffffu)
        {
            const char* const path = ctx.stage->textFor(row.key);
            OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: SDF shape '%s' has no GPU index.", path ? path : "");
            return false;
        }
    }
    omni::physx::tensors::GpuSimulationView* const sv = backend->acquireSceneView(scene);
    if (!sv)
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: no GPU simulation view for the scene.");
        return false;
    }
    if (sv->getDeviceOrdinal() != pointsDevice)
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: points and out must be on the scene's CUDA device %d, not %d.",
                          sv->getDeviceOrdinal(), pointsDevice);
        return false;
    }
    PxCudaContextManager* const manager = scene->getCudaContextManager();
    PxCudaContext* const cuda = manager ? manager->getCudaContext() : nullptr;
    if (!manager || !cuda)
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: the DirectGPU scene has no CUDA context.");
        return false;
    }
    // In abort mode the context's operations do no work and return an earlier result, which can be success: an
    // evaluation would report success with `out` untouched.
    if (cuda->isInAbortMode())
    {
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: the scene's CUDA context is in abort mode after an earlier CUDA "
                          "failure; nothing was evaluated.");
        return false;
    }

    // PhysX reads the points as PxVec4 and one point count per shape; the output is written in place, already in
    // the caller's [N, Q, 4] layout. The indices, counts and points buffers and the events are the query's, kept
    // between calls and rebuilt only when what they hold changes.
    const PxU32 shapeCount = static_cast<PxU32>(rows.size());
    const PxU32 q32 = static_cast<PxU32>(pointCount);
    const size_t pointTotal = size_t(shapeCount) * q32;
    const PxVec3* const src =
        reinterpret_cast<const PxVec3*>(static_cast<const char*>(points->data) + points->byte_offset);
    PxVec4* const dst = reinterpret_cast<PxVec4*>(static_cast<char*>(out->data) + out->byte_offset);

    SdfEvaluationCache& cache = *q.sdfCache;
    if (cache.scene != scene || cache.manager != manager)
    {
        cache.releaseDevice();
        cache.scene = scene;
        cache.manager = manager;
        manager->acquireReference(); // dropped by releaseDevice, after the frees
    }
    PxScopedCudaLock cudaLock(*manager);
    bool ok = true;
    if (!cache.startEvent)
        ok = cuda->eventCreate(&cache.startEvent, CU_EVENT_DISABLE_TIMING) == CUDA_SUCCESS && cache.startEvent &&
             cuda->eventCreate(&cache.finishEvent, CU_EVENT_DISABLE_TIMING) == CUDA_SUCCESS && cache.finishEvent;
    if (ok && cache.indices != indices)
    {
        if (cache.indices.size() != indices.size())
        {
            for (CUdeviceptr* const ptr : { &cache.indicesDevice, &cache.countsDevice })
                if (*ptr && cuda->memFree(*ptr) == CUDA_SUCCESS)
                    *ptr = 0;
            cache.countsQ = 0;
            ok = !cache.indicesDevice && !cache.countsDevice &&
                 cuda->memAlloc(&cache.indicesDevice, indices.size() * sizeof(PxShapeGPUIndex)) == CUDA_SUCCESS &&
                 cache.indicesDevice &&
                 cuda->memAlloc(&cache.countsDevice, indices.size() * sizeof(PxU32)) == CUDA_SUCCESS &&
                 cache.countsDevice;
        }
        if (ok)
            ok = cuda->memcpyHtoD(cache.indicesDevice, indices.data(), indices.size() * sizeof(PxShapeGPUIndex)) ==
                 CUDA_SUCCESS;
        cache.indices = ok ? indices : std::vector<PxShapeGPUIndex>();
    }
    if (ok && cache.countsQ != q32)
    {
        const std::vector<PxU32> counts(shapeCount, q32);
        ok = cuda->memcpyHtoD(cache.countsDevice, counts.data(), counts.size() * sizeof(PxU32)) == CUDA_SUCCESS;
        cache.countsQ = ok ? q32 : 0;
    }
    if (ok && cache.pointsCapacity < pointTotal)
    {
        if (cache.pointsDevice && cuda->memFree(cache.pointsDevice) == CUDA_SUCCESS)
            cache.pointsDevice = 0;
        cache.pointsCapacity = 0;
        ok = !cache.pointsDevice &&
             cuda->memAlloc(&cache.pointsDevice, pointTotal * sizeof(PxVec4)) == CUDA_SUCCESS && cache.pointsDevice;
        if (ok)
            cache.pointsCapacity = pointTotal;
    }
    if (ok)
        ok = omni::physx::tensors::packSdfQueryPointsOvStage(reinterpret_cast<PxVec4*>(cache.pointsDevice), src,
                                                            static_cast<PxU32>(pointTotal)); // at most 2^31 - 1
    // PhysX evaluates on a stream of its own: the start event orders it after the packing on the null stream.
    if (ok)
        ok = cuda->eventRecord(cache.startEvent, 0) == CUDA_SUCCESS;
    if (ok)
        ok = scene->getDirectGPUAPI().evaluateSDFDistances(
            dst, reinterpret_cast<const PxShapeGPUIndex*>(cache.indicesDevice),
            reinterpret_cast<const PxVec4*>(cache.pointsDevice), reinterpret_cast<const PxU32*>(cache.countsDevice),
            shapeCount, q32, cache.startEvent, cache.finishEvent);
    if (ok)
        ok = cuda->eventSynchronize(cache.finishEvent) == CUDA_SUCCESS;
    // A failure on the way can put the context in abort mode, after which its calls report success doing nothing.
    const bool aborted = cuda->isInAbortMode();
    if (!ok || aborted)
    {
        // Nothing half-built is reused: the next call starts from empty buffers.
        cache.releaseDevice();
        OVX_RUNTIME_ERROR("ovxEvaluateSdfShapes: the DirectGPU SDF evaluation failed%s.",
                          aborted ? "; the scene's CUDA context entered abort mode" : "");
        return false;
    }
    return true;
}

bool ovxEvaluateSdfShapes(OvxOutputQueryHandle query,
                          const DLTensor* points,
                          DLTensor* out,
                          ovstage_cuda_sync_t pointsReady)
{
    return evaluateSdfShapes(query, points, out, pointsReady, /*checkOnly=*/false);
}

bool ovxCheckSdfShapes(OvxOutputQueryHandle query, const DLTensor* points, const DLTensor* out)
{
    // A check writes nothing to `out`.
    return evaluateSdfShapes(query, points, const_cast<DLTensor*>(out), {}, /*checkOnly=*/true);
}

namespace
{
// The scenes a read over `q` may hold rows in (ADR-0055): those its last complete read held rows in, while no object
// was created or removed since and each still lives, else every scene of the stage.
std::vector<PxScene*> scenesReadBy(const QueryState& q, AttachedStage& stage)
{
    const bool current =
        q.readScenesKnown && q.readScenesRecordVersion == stage.recordVersion.load(std::memory_order_relaxed) &&
        std::all_of(q.readScenes.begin(), q.readScenes.end(), [](PxScene* scene)
                    { return OmniPhysX::getInstance().getPhysXSetup().findPhysXScene(scene) != nullptr; });
    return current ? q.readScenes : allPhysicsScenes(stage);
}

// Whether a read waits on the host for the caller's producer before it is planned (ADR-0055): it holds data read on
// the host or gathered on the legacy default stream, or a scene in another CUDA context than the caller's stream.
// Decided before the shared lock is held for the read, so the wait does not hold it. Conservative where it cannot
// tell; a builder reaching such data anyway waits itself, under the lock (ReadSession::hostReady). Call under the
// shared lock.
bool readWaitsOnHost(OvxOutputQueryHandle query,
                     const ovx_token_or_string_t* attrs,
                     size_t attrCount,
                     const CallerStream& caller)
{
    const std::unordered_map<uint64_t, QueryState>::const_iterator it = g_queries.find(query);
    if (it == g_queries.end() || attrCount == 0)
        return false; // the read itself reports the handle, and an empty read reads nothing
    const QueryState& q = it->second;
    if (!streamOrderedReadType(q.type))
        return true;
    for (size_t i = 0; i < attrCount; ++i)
    {
        // A non-NULL string wins; otherwise the token names the attribute.
        ovx_string_t name = attrs[i].string;
        if (!name.ptr && attrs[i].token != OVX_INVALID_TOKEN &&
            (!q.dict || ovx_path_dictionary_token_to_string(q.dict, attrs[i].token, &name) != OVX_OK))
            return true;
        if (!name.ptr)
            return true;
        const std::string_view token(name.ptr, name.length);
        if (q.type == kOvxArticulation)
        {
            const ArticulationRootAttributeRow* const row = findArticulationRootAttribute(token);
            if (!row || row->hostOnly || row->gpuColumn == ArtiGpuColumn::eNone)
                return true;
            continue;
        }
        if (q.type == kOvxArticulationJoint)
        {
            if (!findJointAttribute(token))
                return true;
            continue;
        }
        if (q.type == kOvxFixedTendon || q.type == kOvxSpatialTendon)
        {
            if (!findTendonAttribute(token, q.type == kOvxFixedTendon))
                return true;
            continue;
        }
        // The simulated point-set columns; a deformable's topology columns are read on the host.
        if (q.type == kOvxDeformableVolume || q.type == kOvxDeformableSurface || q.type == kOvxParticleSet)
        {
            const bool simulated = token == OvxAttr::kPoints || token == OvxAttr::kVelocities ||
                                   (q.type == kOvxDeformableVolume && token == OvxAttr::kKinematicTarget) ||
                                   (q.type == kOvxParticleSet && token == OvxAttr::kPositions);
            if (!simulated)
                return true;
            continue;
        }
        // A skin mesh serves `points` alone.
        if (q.type == kOvxDeformableSkinMesh)
        {
            if (token != OvxAttr::kPoints)
                return true;
            continue;
        }
        const RigidAttributeRow* const row = findRigidAttribute(token);
        const bool linkForce = q.type == kOvxArticulationLink && token == OvxAttr::kLinkIncomingJointForce;
        if (!linkForce && (!row || row->hostOnly))
            return true;
    }
    UsdLoad* const usdLoad = UsdLoad::getUsdLoad();
    AttachedStage* const stage = usdLoad ? usdLoad->getAttachedStageByHandle(q.attach) : nullptr;
    if (!stage)
        return false;
    for (PxScene* const scene : scenesReadBy(q, *stage))
    {
        if (!sceneRunsDirectGpu(scene) ||
            !caller.sharesContext(reinterpret_cast<uintptr_t>(scene->getCudaContextManager()->getContext())))
            return true;
    }
    return false;
}
} // namespace

namespace
{
bool attachIsLive(uint64_t attach)
{
    UsdLoad* const usdLoad = UsdLoad::getUsdLoad();
    return usdLoad && attach != UsdLoad::kNoAttachHandle && usdLoad->getAttachedStageByHandle(attach) != nullptr;
}

void dropParkedHost(const QueryState& q)
{
    if (q.parkedHost.empty())
        return;
    ReadSession& parked = q.parkedHost.mapped();
    endSessionLists(parked, attachIsLive(parked.attach));
    q.parkedHost = std::unordered_map<uint64_t, ReadSession>::node_type();
}

// Moves a finished host read out of g_reads onto its query. Its prim lists stay allocated, whether or
// not the caller released the groups (ovxReleaseGroup keeps them on a replayable read), and the next read
// of the same tokens refills the columns and hands the same groups out. The park owns the lists from
// here: dropParkedHost, terminal retirement, a nonterminal physics-object release, or the
// replayed read's own release destroys them. False
// leaves the read in g_reads for the caller to release.
bool parkHostRead(std::unordered_map<uint64_t, ReadSession>::iterator read, const RuntimeExecutionScope& execution)
{
    const ReadSession& s = read->second;
    if (!s.hostReplay.valid || s.queryId == 0 || s.backendFailed || s.refused || s.captured || !s.dict)
        return false;
    if (!s.deviceAllocs.empty() || !s.held.empty() || s.groups.empty())
        return false;
    for (const GroupStore& group : s.groups)
        if (group.list == OVX_INVALID_PRIMPATH_LIST)
            return false;
    if (!execution.holdsPublished(s.attach) && !attachIsLive(s.attach))
        return false;
    const std::unordered_map<uint64_t, QueryState>::iterator it = g_queries.find(s.queryId);
    if (it == g_queries.end() || it->second.attach != s.attach)
        return false;
    dropParkedHost(it->second);
    it->second.parkedHost = g_reads.extract(read);
    return true;
}

// Writes post-step values into the parked columns. False when the view or the rows have moved; the
// caller drops the park and rebuilds.
bool refreshParkedHost(const QueryState& q, ReadSession& parked)
{
    omni::physx::tensors::SimulationBackend* const backend = omni::physx::tensors::GetSimulationBackend();
    if (!backend)
        return false;
    for (const HostReplayScene& part : parked.hostReplay.scenes)
    {
        if (part.columns.empty() || part.columns.size() > 8 || !part.scene)
            return false;
        uint64_t generation = 0;
        omni::physx::tensors::CpuSimulationView* const view = backend->acquireCpuSceneView(part.scene, &generation);
        if (!view || generation != part.viewGeneration)
            return false;
        const std::unordered_map<const PxArticulationReducedCoordinate*, PxU32>* rowMap = nullptr;
        const std::vector<omni::physx::tensors::ArticulationEntry>* entries = nullptr;
        omni::physx::tensors::CpuArticulationView* const cpuView = view->supersetArticulationView(&rowMap, &entries);
        if (!cpuView)
            return false;

        bool got = false;
        if (part.kind == HostReplayScene::Kind::kDofState)
        {
            const omni::physx::tensors::ArticulationDofOvStageRecord* recs = nullptr;
            if (part.selected)
            {
                const std::unordered_map<const PxScene*, SelectedJointRows>::const_iterator sel =
                    q.selectedJoints.find(part.scene);
                if (sel == q.selectedJoints.end() || sel->second.sourceVersion != part.recsVersion ||
                    sel->second.sourceGeneration != part.viewGeneration || sel->second.recs.size() != part.numRows)
                    return false;
                ArticulationReadCacheEntry* const cache = omni::physx::ovx::articulationCacheEntry(part.scene);
                if (!cache || cache->recsVersion != part.recsVersion)
                    return false;
                recs = sel->second.recs.data();
            }
            else
            {
                ArticulationReadCacheEntry* const cache = omni::physx::ovx::articulationCacheEntry(part.scene);
                if (!cache || cache->recsVersion != part.recsVersion || cache->recs.size() != part.numRows)
                    return false;
                recs = cache->recs.data();
            }
            omni::physics::tensors::TensorDesc descs[8] = {};
            omni::physx::tensors::BaseArticulationView::DofStateColumn columns[8];
            for (size_t i = 0; i < part.columns.size(); ++i)
            {
                const HostReplayColumn& col = part.columns[i];
                if (col.groupIndex >= parked.groups.size())
                    return false;
                GroupStore& group = parked.groups[col.groupIndex];
                if (group.floats.size() != part.numRows || !group.floats.data())
                    return false;
                omni::physics::tensors::TensorDesc& desc = descs[i];
                desc.device = -1;
                desc.dtype = omni::physics::tensors::TensorDataType::eFloat32;
                desc.numDims = 1;
                desc.dims[0] = part.numRows;
                desc.data = group.floats.data();
                columns[i].quantity = col.dof;
                columns[i].dst = &desc;
            }
            got = cpuView->getDofStateColumnsOvStage(columns, static_cast<PxU32>(part.columns.size()), recs,
                                                     part.numRows);
        }
        else
        {
            if (part.rootRows.size() < part.numRows)
                return false;
            omni::physics::tensors::TensorDesc descs[8] = {};
            omni::physx::tensors::BaseArticulationView::RootStateColumn columns[8];
            for (size_t i = 0; i < part.columns.size(); ++i)
            {
                const HostReplayColumn& col = part.columns[i];
                if (col.groupIndex >= parked.groups.size() || col.width == 0)
                    return false;
                GroupStore& group = parked.groups[col.groupIndex];
                if (group.floats.size() != size_t(part.numRows) * col.width || !group.floats.data())
                    return false;
                omni::physics::tensors::TensorDesc& desc = descs[i];
                desc.device = -1;
                desc.dtype = omni::physics::tensors::TensorDataType::eFloat32;
                desc.numDims = 2;
                desc.dims[0] = part.numRows;
                desc.dims[1] = col.width;
                desc.data = group.floats.data();
                columns[i].quantity = col.root;
                columns[i].dst = &desc;
            }
            got = cpuView->getRootStateColumnsOvStage(columns, static_cast<PxU32>(part.columns.size()),
                                                      part.rootRows.data(), part.numRows);
        }
        if (!got)
            return false;
    }
    return !parked.hostReplay.scenes.empty();
}

// The held-query hit. Returns 0 without consuming the park when this call is not the same host read;
// drops the park and returns 0 when the rows have changed so the rebuild below starts clean.
OvxReadHandle tryReplayHostRead(const QueryState& q, const ovx_token_or_string_t* attrs, size_t attrCount,
                                OvxReadResult* outSummary, ovstage_cuda_sync_t sync, const CallerStream& caller,
                                uint64_t recordVersion)
{
    if (q.parkedHost.empty())
        return 0;
    ReadSession& parked = q.parkedHost.mapped();
    const HostReplay& plan = parked.hostReplay;
    if (!plan.valid || sync.stream != 0 || sync.wait_event != 0)
        return 0;
    if (!plan.tokenKeyed || attrCount != plan.tokens.size() || (outSummary && !plan.hasSummary))
        return 0;
    if (!attrs && attrCount)
        return 0;
    for (size_t i = 0; i < attrCount; ++i)
        if (attrs[i].string.ptr || attrs[i].token.raw_id != plan.tokens[i].raw_id)
            return 0;
    bool listsValid = parked.dict != nullptr;
    for (const GroupStore& group : parked.groups)
        listsValid = listsValid && group.list != OVX_INVALID_PRIMPATH_LIST;
    if (!listsValid || recordVersion != plan.recordVersion || !refreshParkedHost(q, parked))
    {
        dropParkedHost(q);
        return 0;
    }

    parked.cursor = 0;
    parked.producer = sync;
    parked.caller = caller;
    parked.producerWaited = true;
    if (streamOrderedReadType(q.type) && !parked.scenes.empty())
    {
        q.readScenes = parked.scenes;
        q.readScenesRecordVersion = recordVersion;
        q.readScenesKnown = true;
    }
    const uint64_t handle = g_nextRead++;
    ovx::g_hostReplayCount.fetch_add(1, std::memory_order_relaxed);
    q.parkedHost.key() = handle;
    const std::unordered_map<uint64_t, ReadSession>::iterator inserted = g_reads.insert(std::move(q.parkedHost)).position;
    if (outSummary)
    {
        const ReadSession& stored = inserted->second;
        outSummary->totalPrimCount = stored.hostReplay.totalPrimCount;
        outSummary->attributeCount = stored.attributeResults.size();
        outSummary->attributes = stored.attributeResults.empty() ? nullptr : stored.attributeResults.data();
    }
    return handle;
}

void commitHostReplay(ReadSession& s, uint64_t recordVersion, size_t totalPrimCount, bool summary)
{
    HostReplay& plan = s.hostReplay;
    if (plan.disqualified || !plan.tokenKeyed || plan.scenes.empty() || s.groups.empty() || s.captured ||
        s.refused || s.backendFailed || !s.deviceAllocs.empty() || !s.held.empty())
        return;
    std::vector<uint8_t> seen(s.groups.size(), 0);
    for (const HostReplayScene& part : plan.scenes)
    {
        if (!part.scene || part.numRows == 0 || part.columns.empty())
            return;
        for (const HostReplayColumn& col : part.columns)
        {
            if (col.groupIndex >= s.groups.size() || seen[col.groupIndex])
                return;
            const GroupStore& group = s.groups[col.groupIndex];
            if (group.deviceOrdinal >= 0 || group.deviceData || group.held != SIZE_MAX || group.isArray ||
                group.floats.empty())
                return;
            seen[col.groupIndex] = 1;
        }
    }
    for (uint8_t bit : seen)
        if (!bit)
            return;
    plan.valid = true;
    plan.recordVersion = recordVersion;
    plan.totalPrimCount = totalPrimCount;
    plan.hasSummary = summary;
}
} // namespace

OvxReadHandle ovxReadAttributes(OvxOutputQueryHandle query, const ovx_token_or_string_t* attrs, size_t attrCount,
                                OvxReadResult* outSummary, ovstage_cuda_sync_t sync)
{
    if (outSummary)
        *outSummary = {};
    RuntimeExecutionScope execution = RuntimeExecutionScope::output(queryOwner(query));
    if (!execution)
        return 0;
    if (attrCount && !attrs)
    {
        CARB_LOG_ERROR("ovxReadAttributes: attrs must be non-null when attrCount (%zu) > 0.", attrCount);
        return 0;
    }
    // The caller's producer handoff (ADR-0055). Stream-ordered gathers run on the caller's stream after it; a read
    // holding anything else waits for it on the host first, without the shared lock, which a stream being captured
    // into a CUDA graph cannot do. Resolved before the scene's context is pushed, as a commit resolves it.
    CallerStream caller;
    int status = 0;
    if (!resolveCallerStream(sync.stream, sync.wait_event, caller, status))
    {
        if (status == CUDA_ERROR_STREAM_CAPTURE_IMPLICIT)
            OVX_RUNTIME_ERROR("ovxReadAttributes: the legacy default stream cannot be used while a blocking stream of "
                              "its CUDA context is being captured into a CUDA graph, and using it would invalidate "
                              "that capture; nothing was read.");
        else if (status == CUDA_ERROR_STREAM_CAPTURE_UNSUPPORTED)
            OVX_RUNTIME_ERROR("ovxReadAttributes: stream 0x%llx is being captured into a CUDA graph, which needs an "
                              "NVIDIA driver for CUDA 12.5 or newer, and this driver supports CUDA %d.%d; nothing was "
                              "read. The capture is still valid.",
                              static_cast<unsigned long long>(sync.stream), cudaDriverVersion() / 1000,
                              cudaDriverVersion() % 1000 / 10);
        else
            OVX_RUNTIME_ERROR("ovxReadAttributes: the caller's stream 0x%llx could not be resolved (CUresult %d); "
                              "nothing was read.",
                              static_cast<unsigned long long>(sync.stream), status);
        return 0;
    }
    bool producerWaited = sync.stream == 0 && sync.wait_event == 0;
    if (!producerWaited)
    {
        bool waits = true;
        {
            std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
            waits = readWaitsOnHost(query, attrs, attrCount, caller);
        }
        if (waits)
        {
            if (caller.capturing)
            {
                OVX_RUNTIME_ERROR("ovxReadAttributes: stream 0x%llx is being captured into a CUDA graph, and this "
                                  "read holds columns read on the host or on the legacy default stream, or a scene "
                                  "in another CUDA context, which a capture cannot record; nothing was read.",
                                  static_cast<unsigned long long>(sync.stream));
                return 0;
            }
            if (!waitForCallerProducer(sync, "ovxReadAttributes", "nothing was read"))
                return 0;
            producerWaited = true;
        }
    }
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    auto it = g_queries.find(query);
    if (it == g_queries.end())
    {
        CARB_LOG_ERROR("ovxReadAttributes: invalid query handle %llu.", (unsigned long long)query);
        return 0;
    }
    // The token resolution below goes through q.dict, and the gather below that enumerates the
    // CURRENT attach. Both are wrong for a query minted against a previous one. A debug-render
    // query is valid with no stage; its own branch checks the live attach.
    if (it->second.type != kOvxDebugRender && !execution.holdsPublished(it->second.attach) &&
        !attachStillOwns(it->second.attach, "ovxReadAttributes"))
        return 0;
    // Bound by reference, not copied: g_mutex is held for the whole function and g_queries is never
    // mutated past the find above, so it->second stays valid -- and a copy would clone the query's
    // selectionKeys (an unordered_set) on every selected read.
    const QueryState& q = it->second;
    if (q.type == kOvxDebugRender)
    {
        const uint64_t attach = debug_render::currentAttach(q.debugOwner);
        if (attach != 0 && !attachStillOwns(attach, "ovxReadAttributes"))
            return 0;
        ovx_path_dictionary_t* dictionary = nullptr;
        if (attach != 0)
        {
            SourceContext stage;
            if (getSourceContext(attach, "ovxReadAttributes", stage))
                dictionary = sourceDictionary(*stage.source);
        }
        std::vector<debug_render::HostColumn> columns;
        std::string error;
        if (!debug_render::buildRead(q.debugOwner, attach, dictionary, attrs, attrCount, columns, error))
        {
            OVX_RUNTIME_ERROR("%s", error.c_str());
            return 0;
        }
        ReadSession session;
        session.attach = attach;
        session.debugRender = true;
        session.dict = dictionary;
        for (debug_render::HostColumn& column : columns)
        {
            GroupStore group;
            group.bytes = std::move(column.bytes);
            group.dtype = column.dtype;
            group.isArray = column.isArray;
            group.semantic = column.semantic;
            group.attribute = column.attribute;
            group.shapes.push_back(column.shape[0]);
            if (column.ndim > 1)
                group.shapes.push_back(column.shape[1]);
            group.tensors.assign(1, DLTensor{});
            DLTensor& tensor = group.tensors[0];
            tensor.data = group.bytes.empty() ? nullptr : static_cast<void*>(group.bytes.data());
            tensor.device = DLDevice{ kDLCPU, 0 };
            tensor.ndim = column.ndim;
            tensor.dtype = group.dtype;
            tensor.strides = nullptr;
            tensor.byte_offset = 0;
            session.groups.push_back(std::move(group));
        }
        if (outSummary)
        {
            session.attributeResults.resize(session.groups.size());
            for (size_t i = 0; i < session.groups.size(); ++i)
            {
                session.attributeResults[i].attribute = session.groups[i].attribute;
                session.attributeResults[i].groupCount = 1;
                session.attributeResults[i].omissionReasons = 0;
            }
        }
        const uint64_t handle = g_nextRead++;
        const std::unordered_map<uint64_t, ReadSession>::iterator inserted =
            g_reads.emplace(handle, std::move(session)).first;
        if (outSummary)
        {
            const ReadSession& stored = inserted->second;
            outSummary->totalPrimCount = 0;
            outSummary->attributeCount = stored.attributeResults.size();
            outSummary->attributes = stored.attributeResults.empty() ? nullptr : stored.attributeResults.data();
        }
        return handle;
    }
    SourceContext ctx;
    if (!getSourceContext(execution, q.attach, "ovxReadAttributes", ctx))
        return 0;
    // Taken once: `execution` admits one operation at a time on this attachment, so no population or
    // step can change the stage's objects before the rebuild below records the same value onto a park.
    const uint64_t recordVersion = ctx.stage->recordVersion.load(std::memory_order_relaxed);
    if (OvxReadHandle replayed =
            tryReplayHostRead(q, attrs, attrCount, outSummary, sync, caller, recordVersion))
        return replayed;

    // A read on a DirectGPU scene's legacy default stream -- a zero stream, or one of another context -- is refused
    // before it builds anything while a blocking stream of that context is being captured: building a view or
    // refreshing its rows queues work there, which would invalidate the capture. Asking needs the context current,
    // not the context manager's lock, which another instance sharing the manager may hold while it steps. Every scene
    // is asked, not only those the last read reached: ACTIVE rows can appear in another with no object created.
    for (PxScene* const scene : allPhysicsScenes(*ctx.stage))
    {
        PxCudaContextManager* const manager = scene->getCudaContextManager();
        if (!sceneRunsDirectGpu(scene) || !manager->getCudaContext() ||
            (sync.stream != 0 && caller.sharesContext(reinterpret_cast<uintptr_t>(manager->getContext()))))
            continue;
        const omni::physx::tensors::CudaContextGuard current(manager->getContext());
        if (currentLegacyStreamHeldByCapture())
        {
            OVX_RUNTIME_ERROR("ovxReadAttributes: the legacy default stream cannot be used while a blocking stream of "
                              "its CUDA context is being captured into a CUDA graph, and using it would invalidate "
                              "that capture; nothing was read.");
            return 0;
        }
    }

    // Canonicalize before gathering so aliases and mixed string/token requests
    // have one identity. Unknown strings stay distinct and are never interned.
    ReadSession s;
    s.hostReplay.tokenKeyed = true;
    s.hostReplay.tokens.reserve(attrCount);
    const std::vector<std::string>& supported = readableNamesForQuery(q);
    std::unordered_set<std::string> requested;
    std::vector<std::string> names;
    names.reserve(attrCount);
    if (outSummary)
        s.attributeResults.resize(attrCount);
    for (size_t i = 0; i < attrCount; ++i)
    {
        if (attrs[i].string.ptr)
            s.hostReplay.tokenKeyed = false;
        s.hostReplay.tokens.push_back(attrs[i].token);
        // A non-NULL string wins; otherwise the token names the attribute.
        ovx_string_t resolved = attrs[i].string;
        if (!resolved.ptr && attrs[i].token != OVX_INVALID_TOKEN &&
            (!q.dict || ovx_path_dictionary_token_to_string(q.dict, attrs[i].token, &resolved) != OVX_OK ||
             !resolved.ptr || !resolved.length))
        {
            OVX_RUNTIME_ERROR("Read attribute at index %zu has an unresolvable token", i);
            return 0;
        }
        if (!resolved.ptr || !resolved.length || std::memchr(resolved.ptr, 0, resolved.length))
        {
            OVX_RUNTIME_ERROR("Read attribute at index %zu has an invalid name", i);
            return 0;
        }
        std::string name(resolved.ptr, resolved.length);
        if (q.type == kOvxParticleSet && name == "positions")
            name = OvxAttr::kPoints;
        if (!requested.insert(name).second)
        {
            OVX_RUNTIME_ERROR("Read attribute at index %zu duplicates an earlier request", i);
            return 0;
        }
        const bool readable = std::find(supported.begin(), supported.end(), name) != supported.end();
        if (outSummary)
        {
            s.attributeResults[i] = { readable ? internToken(q.dict, name) : OVX_INVALID_TOKEN, 0,
                readable ? 0u : static_cast<uint32_t>(kOvxReadOmissionUnsupportedAttribute) };
            if (readable && s.attributeResults[i].attribute == OVX_INVALID_TOKEN)
            {
                OVX_RUNTIME_ERROR("Read attribute at index %zu could not be interned", i);
                return 0;
            }
            s.attributeIndices.emplace(name, i);
        }
        if (readable)
            names.push_back(std::move(name));
    }

    bool membershipComplete = true;
    const size_t totalPrimCount = outSummary ? queryMembership(*ctx.stage, q, &membershipComplete).size() : 0;
    if (!membershipComplete)
        return 0;

    // Reclaim any output-column pool whose context died since the last read, before this read
    // allocates against the live ones. A captured read frees nothing.
    if (!caller.capturing)
        flushStaleColumnPools();

    // Carry the query's resolved prim-set selection into the builders (null when the query is the whole
    // (type, scope) set). `&q.selectionKeys` stays valid through buildGroups: q is the reference bound
    // above, alive for the whole locked function.
    if (q.hasSelection)
        s.selection.keys = &q.selectionKeys;
    s.selectedJoints = &q.selectedJoints;
    s.attach = ctx.stage->getAttachHandle();
    s.contactSpec = q.contactSpec.get();
    s.queryId = query;
    s.producer = sync;
    s.caller = caller;
    s.producerWaited = producerWaited;
    s.queryBuffers = queryDeviceBuffers(query);
    // A captured read frees nothing; the next read outside the capture drops what a retired scene left parked, and the
    // joints a selection kept for it.
    if (!caller.capturing)
    {
        const std::vector<PxScene*> liveScenes = allPhysicsScenes(*ctx.stage);
        if (s.queryBuffers && !s.queryBuffers->dropRetiredScenes(liveScenes))
            CARB_LOG_ERROR("ovxReadAttributes: could not reclaim the parked CUDA buffers of a retired scene.");
        for (std::unordered_map<const PxScene*, SelectedJointRows>::iterator it = q.selectedJoints.begin();
             it != q.selectedJoints.end();)
            it = std::find(liveScenes.begin(), liveScenes.end(), it->first) == liveScenes.end() ?
                     q.selectedJoints.erase(it) :
                     std::next(it);
    }
    try
    {
        if (!names.empty())
            buildGroups(s, *ctx.source, *ctx.stage, q.type, q.scope, names);
        // Every builder has planned; only now is device work queued on the read's stream, so a refused capture
        // records nothing.
        if (!s.refused && !s.backendFailed && !dispatchHeldReads(s))
            s.backendFailed = true;

        // The pooled device columns -- a contact read's -- were produced by stream-ordered work on their own
        // context's null stream, and nothing blocked the host for it; held columns carry the event recorded on
        // the read's stream (dispatchHeldReads). Record one event per context covering that context's work;
        // the consumer waits on it through data.cuda_sync instead of the read waiting on their behalf
        // (ADR-0008). An event only orders work in the context that recorded it, so a read spanning
        // several devices needs one each.
        for (DeviceContextAllocs& alloc : s.deviceAllocs)
        {
            if (!alloc.ctxMgr || !alloc.ctxMgr->getCudaContext())
            {
                alloc.completionUnknown = true;
                s.backendFailed = true;
                continue;
            }
            PxScopedCudaLock _lock(*alloc.ctxMgr);
            PxCudaContext* cu = alloc.ctxMgr->getCudaContext();
            CUevent evt = nullptr;
            if (cu->eventCreate(&evt, CU_EVENT_DISABLE_TIMING) == CUDA_SUCCESS && evt)
            {
                if (cu->eventRecord(evt, 0) == CUDA_SUCCESS)
                {
                    alloc.event = reinterpret_cast<uintptr_t>(evt);
                }
                else
                {
                    cu->eventDestroy(evt);
                }
            }
            if (!alloc.event)
            {
                // Could not signal completion asynchronously; fall back to blocking so the columns
                // are complete when handed out rather than emitting a sync token the consumer
                // cannot honour.
                //
                // The fallback's own result is the last thing standing between a consumer and an
                // incomplete tensor: with no event AND no successful drain there is nothing ordering
                // the gather before the caller reads the column, so the read has to fail rather than
                // publish groups whose completion nobody can establish.
                if (cu->streamSynchronize(0) != CUDA_SUCCESS)
                {
                    CARB_LOG_ERROR("ovxReadAttributes: could not record a completion event for a device "
                                   "context, and the blocking fallback failed; this context's columns are "
                                   "suppressed and its buffers will be quarantined rather than handed out "
                                   "or freed with their completion unknown.");
                    // Cleanup may reclaim these buffers only after a successful drain.
                    alloc.completionUnknown = true;
                    s.backendFailed = true;
                }
            }
        }
        s.selection.keys = nullptr;
        s.selectedJoints = nullptr;
        s.contactSpec = nullptr;
        if (s.refused || s.backendFailed)
        {
            s.keepCapturedFromQuery();
            releaseReadSession(s);
            // A refusal already reported why.
            if (!s.refused)
                OVX_RUNTIME_ERROR("Read session could not produce the requested attributes");
            return 0;
        }
        // A read that held no row says nothing of where the next one will.
        if (streamOrderedReadType(q.type) && !s.scenes.empty())
        {
            q.readScenes = s.scenes;
            q.readScenesRecordVersion = recordVersion;
            q.readScenesKnown = true;
        }
        commitHostReplay(s, recordVersion, totalPrimCount, outSummary != nullptr);
        const uint64_t h = g_nextRead++;
        const std::unordered_map<uint64_t, ReadSession>::iterator inserted = g_reads.try_emplace(h).first;
        inserted->second = std::move(s);
        const ReadSession& stored = inserted->second;
        if (outSummary)
        {
            outSummary->totalPrimCount = totalPrimCount;
            outSummary->attributeCount = stored.attributeResults.size();
            outSummary->attributes = stored.attributeResults.empty() ? nullptr : stored.attributeResults.data();
        }
        return h;
    }
    catch (...)
    {
        // A throwing host allocation can follow device work. Mark completion as
        // unknown so cleanup drains before returning any temporary allocation.
        for (DeviceContextAllocs& alloc : s.deviceAllocs)
            alloc.completionUnknown = true;
        s.keepCapturedFromQuery();
        releaseReadSession(s);
        throw;
    }
}

OvxReadStatus ovxFetchReadNext(OvxReadHandle read, ovstage_read_group_t* outGroup)
{
    RuntimeExecutionScope execution = RuntimeExecutionScope::output(readOwner(read));
    if (!execution)
        return kOvxReadStatusBusy;
    if (!outGroup)
        return kOvxReadStatusError;
    *outGroup = ovstage_read_group_t{};

    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    auto it = g_reads.find(read);
    if (it == g_reads.end())
    {
        CARB_LOG_ERROR("ovxFetchReadNext: invalid read handle %llu.", (unsigned long long)read);
        return kOvxReadStatusError;
    }
    ReadSession& s = it->second;
    // Groups already handed out stay valid -- their tensors are session-owned memory. What must not
    // happen is handing out MORE of them once the attach they describe is gone: prims.list refers to
    // the previous attach's dictionary, so the caller would resolve paths through freed storage.
    // A detached debug-render read has no path dictionary.
    if (!(s.debugRender && s.attach == 0) && !execution.holdsPublished(s.attach) &&
        !attachStillOwns(s.attach, "ovxFetchReadNext"))
        return kOvxReadStatusError;
    if (s.cursor >= s.groups.size())
        return kOvxReadStatusEndOfIteration;

    GroupStore& g = s.groups[s.cursor];
    // Stable addresses inside the stored group, patched here because the vector may have grown
    // since the tensors were built.
    for (size_t ti = 0; ti < g.tensors.size(); ++ti)
        g.tensors[ti].shape = &g.shapes[ti];

    // Every group carries one attribute column; ovstage allows single-column groups.
    ovstage_read_column_t& column = g.column;
    column = ovstage_read_column_t{};
    column.attribute = g.attribute;
    column.is_array = g.isArray;
    column.semantic = g.semantic;
    column.data.tensors = g.tensors.data();
    column.data.tensor_count = static_cast<uint32_t>(g.tensors.size());
    // Device columns carry the completion event of the context they were gathered in; the consumer
    // must wait on it before reading. Event only, no stream: ovstage treats a non-zero `stream` as a
    // host-side drain of everything queued on it, which is a heavier barrier than this handoff
    // needs. Host columns are already complete and keep {0, 0}.
    if (g.held != SIZE_MAX)
    {
        // A captured read's consumers in the graph are ordered by its stream.
        if (!s.captured && g.held < s.held.size())
            column.data.cuda_sync = ovstage_cuda_sync_t{ 0, s.held[g.held].buffer.ready };
    }
    else if (g.deviceOrdinal >= 0 && g.ctxMgr)
    {
        for (const DeviceContextAllocs& alloc : s.deviceAllocs)
        {
            if (alloc.ctxMgr == g.ctxMgr && alloc.event)
            {
                column.data.cuda_sync = ovstage_cuda_sync_t{ 0, alloc.event };
                break;
            }
        }
    }
    if (!g.indexMap.empty())
    {
        column.data.count = (uint32_t)g.indexMap.size();
        column.data.index_map = g.indexMap.data();
    }

    outGroup->read_group_id = ovstage_read_group_id_t{ s.cursor + 1 };
    outGroup->prims = ovstage_prim_group_t{ g.list, 0, g.primCount, nullptr };
    outGroup->columns = &column;
    outGroup->column_count = 1;
    ++s.cursor;
    return kOvxReadStatusOk;
}

// Drop this group's stage-derived handles. Split out from ovxReleaseRead because the two have
// different owners: a prim list belongs to the SOURCE's path dictionary, which the stage owner
// destroys, while the device columns belong to this session and outlive the read whenever a
// consumer is still borrowing one. Releasing the session is therefore deferred until the last
// borrow drops -- potentially after the stage is gone -- so the dictionary-dependent half has to
// be freed here instead, at a point where the caller still guarantees a live stage. Idempotent:
// the list handle is cleared so ovxReleaseRead does not destroy it a second time.
bool ovxReleaseGroup(OvxReadHandle read, const ovstage_read_group_t* group)
{
    RuntimeExecutionScope execution = RuntimeExecutionScope::output(readOwner(read), true);
    if (!execution)
        return false;
    if (!group || group->prims.list == OVX_INVALID_PRIMPATH_LIST)
        return true;
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    auto it = g_reads.find(read);
    if (it == g_reads.end())
        return true;
    ReadSession& s = it->second;
    if (!s.dict)
        return true;
    // Terminal retirement normally releases these lists while the source is alive.
    // A stale attachment no longer guarantees dictionary lifetime; this fallback
    // forgets unreachable claims rather than dereferencing a potentially freed dictionary.
    if (!execution.holdsPublished(s.attach) && !attachStillOwns(s.attach, "ovxReleaseGroup"))
    {
        endSessionLists(s, false);
        s.dict = nullptr;
        return true;
    }
    // Groups covering one prim set share a list, so this releases THIS group's claim and destroys
    // the list only once nothing else holds it. Destroying on the first release would leave the
    // remaining groups pointing at freed memory.
    //
    // The group is identified by its id, not by matching the list value: with a shared list every group
    // matches, so a repeated release of one group would retire a DIFFERENT group's claim and bring the list
    // down while that group is still held. By id a repeated release is a no-op.
    const uint64_t groupId = group->read_group_id.raw_id;
    if (groupId == 0 || static_cast<size_t>(groupId) > s.groups.size())
        return true;
    GroupStore& g = s.groups[static_cast<size_t>(groupId) - 1];
    if (g.list == OVX_INVALID_PRIMPATH_LIST)
        return true; // already released

    // Id resolves the slot; the list value proves the caller handed us a group FROM THIS READ. Ids
    // are per-read ordinals, so group 3 of read A and group 3 of read B are both "3" -- passing A's
    // group with B's handle would otherwise retire B's third group's claim and could destroy a list
    // B is still handing out. The public sidecar normally resolves ids inside the target read, so
    // this is defence for the internal contract rather than a reachable public bug.
    if (g.list != static_cast<ovx_primpath_list_t>(group->prims.list))
    {
        CARB_LOG_ERROR_ONCE("ovxReleaseGroup: group id %llu does not belong to this read; ignoring the "
                            "release rather than retiring another group's prim list.",
                            static_cast<unsigned long long>(groupId));
        return true;
    }

    // A replayable read is parked at its release and hands these groups out again, so the release only
    // drops the caller's claim. The list stays valid until the session or its park ends.
    if (s.hostReplay.valid)
        return true;
    const ovx_primpath_list_t released = g.list;
    g.list = OVX_INVALID_PRIMPATH_LIST;
    const std::unordered_map<ovx_primpath_list_t, uint32_t>::iterator ref = s.listRefs.find(released);
    if (ref == s.listRefs.end())
        return true; // untracked: nothing to destroy, and nothing to double-free
    if (--ref->second > 0)
        return true; // another group still holds it
    s.listRefs.erase(ref);
    ovx_path_dictionary_destroy_path_list(s.dict, released);
    return true;
}

static bool releaseReadSession(ReadSession& s, bool attachHeld)
{
    bool released = true;
    // Usually already empty: the owner releases each group (and, before tearing down the stage,
    // every remaining handle) while the dictionary is guaranteed live. This is the fallback for a
    // session released with the stage still up.
    // One pass over the distinct lists rather than a nested walk over groups.
    //
    // Only when the attach that owns them is still live. Terminal retirement normally cleared
    // these claims already; otherwise detach ends our guarantee of dictionary lifetime. The
    // device buffers below are NOT affected -- they belong to the CUDA context,
    // which each borrow keeps alive independently of the attach -- so they are still freed.
    if (s.dict && !attachHeld && !attachStillOwns(s.attach, "ovxReleaseRead"))
        s.dict = nullptr;
    endSessionLists(s, s.dict != nullptr);
    // Held buffers go back to the query with the event recorded after the read's last use -- by its last replay, for
    // a captured read -- which their next user waits on, so release does not wait unless it frees them instead
    // (QueryDeviceBuffers::give, ADR-0055).
    for (HeldReadBuffer& h : s.held)
    {
        bool reclaimed = false;
        if (h.ctxMgr->getCudaContext())
        {
            PxScopedCudaLock lock(*h.ctxMgr);
            if (h.settled)
                reclaimed = s.queryBuffers ? s.queryBuffers->give(h.key, h.ctxMgr, h.bytes, h.buffer) :
                                             QueryDeviceBuffers::freeBuffer(h.buffer, h.ctxMgr);
        }
        if (!reclaimed)
        {
            released = false;
            OVX_RUNTIME_ERROR("Read release could not confirm its device gathers completed; their buffers are "
                              "quarantined rather than reused or freed while possibly in use.");
        }
        h.ctxMgr->release();
        h.ctxMgr = nullptr;
    }
    s.held.clear();
    // Each context frees its own: a device pointer and an event are only valid in the context that
    // produced them, so the manager that allocated the buffers is the one that must free them.
    for (DeviceContextAllocs& alloc : s.deviceAllocs)
    {
        if (!alloc.ctxMgr || !alloc.ctxMgr->getCudaContext())
        {
            released = false;
            for (std::unique_ptr<float[]>& buffer : alloc.pageable)
                buffer.release();
            OVX_RUNTIME_ERROR("Read release lost its CUDA context; buffers are quarantined");
            continue;
        }
        PxScopedCudaLock _lock(*alloc.ctxMgr);
        PxCudaContext* cu = alloc.ctxMgr->getCudaContext();
        // The read handed out its columns without blocking, so the gathers that fill them may
        // still be in flight. Wait for this session's own work before freeing what it writes
        // into. This is the one place the read blocks, and it is at release, not at read.
        // Starts false where completion is unknown. It used to start true unconditionally and be
        // reconsidered only inside `if (alloc.event)`, so the one case with no event AND no
        // successful drain -- the case that most needs the guard -- walked straight into the frees.
        bool drained = !alloc.completionUnknown;
        if (alloc.completionUnknown)
        {
            // One more attempt, because release happens later than the read: whatever made the
            // producer's drain fail may have cleared, and a successful drain here is the difference
            // between reclaiming the memory and leaking it for the life of the process.
            drained = cu->streamSynchronize(0) == CUDA_SUCCESS;
        }
        if (alloc.event)
        {
            CUevent evt = reinterpret_cast<CUevent>(alloc.event);
            // The wait's result decides whether the frees below are safe. Freeing after a FAILED
            // wait hands back memory a gather may still be writing into, which the allocator can
            // then reissue -- silent corruption in whatever gets it next.
            drained = cu->eventSynchronize(evt) == CUDA_SUCCESS;
            if (!drained)
            {
                // One fallback: drain the whole context. Nothing finer is available once the event
                // itself is unusable.
                drained = cu->streamSynchronize(0) == CUDA_SUCCESS;
            }
            if (cu->eventDestroy(evt) != CUDA_SUCCESS)
            {
                released = false;
                OVX_RUNTIME_ERROR("Read release could not destroy its completion event");
            }
            alloc.event = 0;
        }

        if (!drained)
        {
            // QUARANTINE. Leaking these buffers is the lesser fault: the process has a CUDA error
            // it has not cleared, the completion of the work writing into them is unknown, and a
            // freed-but-live destination is unrecoverable where a leak is merely expensive.
            released = false;
            for (std::unique_ptr<float[]>& buffer : alloc.pageable)
                buffer.release();
            OVX_RUNTIME_ERROR("ovphysx read release: could not confirm the device gather completed; %zu device "
                           "buffer(s) are deliberately not freed rather than freed while possibly in use.",
                           alloc.buffers.size());
            continue;
        }

        // Returned to the per-context pool for the next read to reuse, not freed.
        // This is past the completion wait above, so each buffer is idle -- the same guarantee that
        // made freeing it here safe, and it covers the pinned staging too: those are the sources of the
        // read's async HtoD copies, so they are only idle once this context's work has completed. A
        // quarantined context took the `continue` above and never reaches this, so neither a device
        // destination nor a pinned source still in flight is ever pooled.
        const auto returnColumn = [&](const PooledColumn& column, bool pinned)
        {
            bool ok = false;
            try
            {
                ok = pinned ? poolReleasePinned(alloc.ctxMgr, cu, column.ptr, column.bytes)
                            : poolReleaseColumn(alloc.ctxMgr, cu, column.ptr, column.bytes);
            }
            catch (...)
            {
                // A pool allocation failure leaves this idle column unpooled.
                ok = pinned ? cu->memFreeHost(reinterpret_cast<void*>(column.ptr)) == CUDA_SUCCESS
                            : cu->memFree(column.ptr) == CUDA_SUCCESS;
            }
            if (!ok)
            {
                released = false;
                OVX_RUNTIME_ERROR("Read release could not reclaim a completed CUDA buffer");
            }
        };
        for (const PooledColumn& column : alloc.buffers)
            returnColumn(column, false);
        for (const PooledColumn& column : alloc.pinned)
            returnColumn(column, true);
    }

    // Match every acquireReference() from deviceAllocsFor(), in a pass of its own so the balance
    // does not depend on which exit the loop above took -- a context with no CUDA context, and a
    // quarantined one whose buffers were deliberately not freed, both skip it via `continue`.
    //
    // The quarantine case releases too: the reference exists to keep the manager alive while this
    // session still owes it a free, and a session that has given up on freeing owes it nothing.
    // Pinning the manager for the process lifetime would leak it on top of the buffers.
    for (DeviceContextAllocs& alloc : s.deviceAllocs)
    {
        if (alloc.ctxMgr)
        {
            alloc.ctxMgr->release();
            alloc.ctxMgr = nullptr;
        }
    }

    return released;
}

bool ovxReleaseRead(OvxReadHandle read)
{
    RuntimeExecutionScope execution = RuntimeExecutionScope::output(readOwner(read), true);
    if (!execution)
        return false;
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    auto it = g_reads.find(read);
    if (it == g_reads.end())
        return true;
    if (parkHostRead(it, execution))
        return true;
    ReadSession& s = it->second;
    const bool released = releaseReadSession(s, execution.holdsPublished(s.attach));
    g_reads.erase(it);
    return released;
}


bool ovxReleaseQuery(OvxOutputQueryHandle query)
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    // No attach guard needed. dropParkedHost looks the attach up and, when it is still live, destroys a
    // parked read's prim lists through its dictionary. The rest of QueryState is its own vectors, a
    // BORROWED dict pointer, an SDF_SHAPE query's device buffers (already freed if their scene retired) and
    // the device buffers its operations park for reuse, all of which hold their own reference on their context
    // manager, so erasing is safe whether or not the attach that minted it is still live -- and it must stay
    // safe, since dropping a stale query is exactly what a caller does after the guards above reject one. A
    // contact query stops using its cached device reducer at its attachment's next contact read; a later one
    // releases the reducer if it stays unused, touching the sim view.
    std::unordered_map<uint64_t, QueryState>::iterator it = g_queries.find(query);
    if (it == g_queries.end())
        return true;
    if (it->second.contactSpec)
        g_releasedContactQueries.insert(query);
    // The buffers its operations parked go with the query unless an open write or read still shares them; that
    // operation's release frees them instead. Freed here -- a read's back to the read buffer pool -- a failed free still fails
    // this release.
    const std::shared_ptr<QueryDeviceBuffers> buffers = std::move(it->second.deviceBuffers);
    dropParkedHost(it->second);
    g_queries.erase(it);
    if (buffers && buffers.use_count() == 1 && !buffers->drain())
    {
        OVX_RUNTIME_ERROR("Query release could not reclaim its parked CUDA buffers");
        return false;
    }
    return true;
}

} // namespace omni::physx

namespace omni::physx::ovx
{

// Declared in OvxPhysicsShared.h; see there for why one counter serves both directions. Forwards to
// the tensors-layer counter that is homed next to the row cache it identifies, so the reads, the
// loose-rigid write, and the point-instancer write (which mints directly) all share ONE keyspace.
uint64_t nextRowsVersion()
{
    return tensors::nextOvStageRowsVersion();
}

// Declared in QueryDeviceBuffers.h: the read buffer pool for the buffers a query's reads hold.
CUdeviceptr takeFromReadPool(PxCudaContextManager* ctxMgr,
                             size_t bytes,
                             size_t& capacityOut,
                             uint64_t version,
                             uint64_t* versionOut)
{
    if (versionOut)
        *versionOut = 0;
    return static_cast<CUdeviceptr>(poolAcquireColumn(ctxMgr, bytes, capacityOut, version, versionOut));
}

bool returnToReadPool(PxCudaContextManager* ctxMgr, CUdeviceptr ptr, size_t bytes, uint64_t version) noexcept
{
    PxCudaContext* const cu = ctxMgr ? ctxMgr->getCudaContext() : nullptr;
    try
    {
        return poolReleaseColumn(ctxMgr, cu, static_cast<uintptr_t>(ptr), bytes, version);
    }
    catch (...)
    {
        // Out of host memory recording it: freed rather than pooled.
        return cu && cu->memFree(ptr) == CUDA_SUCCESS;
    }
}

// Declared in OvxPhysicsShared.h for the write session; see there for the lock-order note.
bool queryTypeScope(uint64_t query, uint64_t& outAttach, uint32_t& outType, uint32_t& outScope)
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    const std::unordered_map<uint64_t, QueryState>::const_iterator it = g_queries.find(query);
    if (it == g_queries.end())
        return false;
    if (it->second.type == kOvxDebugRender)
    {
        outAttach = debug_render::currentAttach(it->second.debugOwner);
        outType = it->second.type;
        outScope = it->second.scope;
        return outAttach == 0 || attachStillOwns(outAttach, "write query");
    }
    if (!attachStillOwns(it->second.attach, "write query"))
        return false;
    outAttach = it->second.attach;
    outType = it->second.type;
    outScope = it->second.scope;
    return true;
}

bool debugRenderQuery(uint64_t query, uint64_t& outInstance, uint64_t& outAttach)
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    const std::unordered_map<uint64_t, QueryState>::const_iterator it = g_queries.find(query);
    if (it == g_queries.end() || it->second.type != kOvxDebugRender)
        return false;
    outInstance = it->second.debugOwner;
    outAttach = debug_render::currentAttach(it->second.debugOwner);
    return true;
}

bool queryTotalPrimCountLocked(uint64_t query, size_t& outCount)
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(outputCacheMutex());
    const auto it = g_queries.find(query);
    if (it == g_queries.end() || !attachStillOwns(it->second.attach, "query count"))
        return false;
    SourceContext ctx;
    if (!getSourceContext(it->second.attach, "query count", ctx))
        return false;
    bool complete = true;
    outCount = queryMembership(*ctx.stage, it->second, &complete).size();
    return complete;
}

bool queryMembershipLocked(uint64_t query, std::unordered_set<ObjectKey, ObjectKey::Hash>& outKeys)
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(outputCacheMutex());
    const auto it = g_queries.find(query);
    if (it == g_queries.end() || !attachStillOwns(it->second.attach, "query membership"))
        return false;
    SourceContext ctx;
    if (!getSourceContext(it->second.attach, "query membership", ctx))
        return false;
    bool complete = true;
    const std::vector<ObjectKey> keys = queryMembership(*ctx.stage, it->second, &complete);
    if (!complete)
        return false;
    outKeys = std::unordered_set<ObjectKey, ObjectKey::Hash>(keys.begin(), keys.end());
    return true;
}

ovx_path_dictionary_t* queryDictionaryLocked(uint64_t query)
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(outputCacheMutex());
    const auto it = g_queries.find(query);
    return it != g_queries.end() && attachStillOwns(it->second.attach, "query dictionary") ?
        it->second.dict : nullptr;
}

const std::unordered_set<ObjectKey, ObjectKey::Hash>* querySelectionLocked(uint64_t query)
{
    const std::unordered_map<uint64_t, QueryState>::const_iterator it = g_queries.find(query);
    if (it == g_queries.end() || !it->second.hasSelection)
        return nullptr;
    return &it->second.selectionKeys;
}

std::shared_ptr<QueryDeviceBuffers> queryDeviceBuffers(uint64_t query)
{
    std::lock_guard<carb::tasking::RecursiveMutexWrapper> lock(omni::physx::ovx::outputCacheMutex());
    const std::unordered_map<uint64_t, QueryState>::iterator it = g_queries.find(query);
    if (it == g_queries.end())
        return nullptr;
    if (!it->second.deviceBuffers)
        it->second.deviceBuffers = std::make_shared<QueryDeviceBuffers>();
    return it->second.deviceBuffers;
}

} // namespace omni::physx::ovx
