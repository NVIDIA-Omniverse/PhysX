// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/** @implements REQ-PARSE-FEED-006
 * @covers AC-1
 *
 * @implements REQ-SIM-OVSTAGE-WRITEAPPLY-001
 * @covers AC-20
 */

#pragma once

#include "Handles.h"

#include <cstddef>
#include <cstdint>
#include <functional>

namespace omni
{
namespace physics
{
namespace parse
{

/// @brief Element type carried by a ColumnView.
enum class ColumnType : uint8_t
{
    eNone,
    eBool,
    eInt32,
    eInt64,
    eFloat,
    eDouble,
    eFloat2,
    eFloat3,
    eFloat4,
    eToken,     //!< TokenId payload
    eObjectKey, //!< ObjectKey payload (used by the `keys` column)
};

/// @brief A typed, possibly device-resident column delivered by the feed.
///
/// `data` points to `count` contiguous elements of `type`; `device == -1`
/// means host/CPU, `>= 0` is a GPU device ordinal. The view is owned by the
/// feed and valid only for the duration of the OnChangeFn callback — callers
/// that need to retain it must copy (host) or take a tensor reference (GPU).
///
/// This is the parse-lib's minimal stand-in for a DLPack tensor; it is a
/// strict subset of ovstage's `ovstage_tensor_t` so an ovstage backend can
/// populate it from a read-group's `data` with no copy.
struct ColumnView
{
    ColumnType  type   = ColumnType::eNone;
    int         device = -1;
    size_t      count  = 0;
    const void* data   = nullptr;
    //! Producer-ordering handles for a device column (`device >= 0`), mirroring
    //! ovstage's `ovstage_cuda_sync_t { stream, wait_event }` as opaque values so
    //! this parse interface stays CUDA-free. A consumer that borrows the device
    //! buffer must wait on `deviceWaitEvent` (on its own stream) before reading
    //! it, so its work is ordered behind the producer that filled the column.
    //! Both `0` ⇒ host-resident or already-synchronized data (no wait needed).
    uint64_t    deviceStream    = 0;
    uint64_t    deviceWaitEvent = 0;
    //! Optional HOST indirection array of `count` indices into `data`'s rows. When non-null, logical
    //! row `i`'s element is at `data[rowMap[i]]` (so `data` addresses a shared buffer of more than
    //! `count` rows); when null, `data` is the ordinary `count` contiguous elements. It lets a feed that
    //! cannot compact a device buffer itself (it holds no device context) deliver a SELECTION of a shared
    //! device column without a copy — a device consumer uploads `rowMap` and gathers through it. The
    //! array, like `data`, is valid only for the OnChangeFn callback. Stays CUDA-free: it is plain host
    //! indices, not a device pointer.
    const uint32_t* rowMap = nullptr;
};

/// @brief One change group, delivered per (objectType, property).
///
/// Sparsity is expressed in one of two mutually exclusive forms, mirroring
/// ovstage's read-group struct: `changedIndices` (gather — `data[j]` maps to
/// `keys[changedIndices[j]]`) or `mask` (dense bitmask — `data[i]` valid iff
/// bit `i` set). Both null ⇒ all rows in the group changed.
///
/// Structural vs value change (resolves ADR-0001 §9 / ADR-0002 open question):
///   - value change  → valid `property`, populated `values` column.
///   - structural     → `isDelete == true` (objects removed; `keys` lists
///                       them), or — where the backend models prim type /
///                       applied schemas as attributes (ovstage v2) — a value
///                       change on those attributes. No per-object kind enum.
struct ChangeBatch
{
    ObjectKey         objectType;             //!< schema/type bucket this group belongs to
    TokenId           property;               //!< changed property; invalid ⇒ structural change
    bool              isDelete      = false;  //!< true ⇒ tombstone group (objects removed)
    size_t            numChanges    = 0;
    ColumnView        values;                 //!< changed values; empty when property invalid / isDelete
    ColumnView        keys;                   //!< ObjectKey per row
    const ColumnView* changedIndices = nullptr; //!< sparse gather indices, or nullptr
    const ColumnView* mask           = nullptr; //!< dense bitmask, or nullptr (exclusive with changedIndices)
    uint64_t          userData       = 0;     //!< value passed at registration
    //! Ragged (variable-length-per-prim) values, as for a deformable's per-vertex points. When
    //! non-null, this points at `numChanges + 1` CSR offsets measured in ELEMENTS of `values.type`
    //! (e.g. vec3 rows): prim `i` owns `values[valueRowOffsets[i] : valueRowOffsets[i + 1]]`, and the
    //! final offset equals `values.count`. Null means fixed-width rows (the ordinary case). A consumer
    //! that does not support ragged rows MUST reject a non-null offset table -- reading `values` as a
    //! flat, fixed-width column would misassociate values with prims once the row widths vary.
    const uint32_t*   valueRowOffsets = nullptr;
};

/// @brief Callback invoked by the feed for each matching change group.
///
/// Returns whether the batch was consumed. `true` (the ordinary outcome — applied, fell back, or a
/// no-op) lets a pull feed advance its cursor past the batch. `false` means the consumer committed
/// part of the batch and then failed partway: the batch was neither fully applied nor safely
/// skippable, so a pull feed must HOLD its cursor at this batch (not advance the external ordinal)
/// so the same range is redelivered on the next drain. A push feed (USD), which buffers its own
/// window and has no external ordinal to hold, ignores the result.
using OnChangeFn = std::function<bool(const ChangeBatch&)>;

/// @brief Callback invoked once at the end of each delivery group, after all
/// of the group's `OnChangeFn`s have fired: for a push backend (USD) at the
/// end of each source notice, for a pull backend at the end of each `drain()`.
/// Lets a consumer run per-group finalization that must happen exactly once
/// after the group's changes are applied — e.g. flushing a set of transform
/// changes accumulated across the group.
using OnGroupCompleteFn = std::function<void()>;

/// @brief Backend-neutral feed of runtime change deltas.
///
/// A separate observer interface, deliberately not folded into IPhysicsSource
/// (which is a pull-only, const, stateless-per-call reader). The feed is push,
/// stateful, and optional, so it lives beside the source. A source backend
/// optionally vends one via `IPhysicsSource::createChangeFeed()`.
class IChangeFeed
{
public:
    virtual ~IChangeFeed() = default;

    /// @brief Declare interest in property `prop`, delivered to `cb`.
    /// `userData` is echoed back in every ChangeBatch. Pass an invalid `prop`
    /// to be notified of structural (resync) changes.
    ///
    /// `objectType` and `device` (-1 CPU, >=0 GPU ordinal) describe the intended
    /// type-scoped / GPU delivery contract for a columnar backend, but the
    /// current USD backend matches registrations purely by `prop`: it neither
    /// filters by `objectType` nor honors `device`, and does not populate
    /// `ChangeBatch::objectType`. A backend needing per-type or device routing
    /// must implement that filtering and populate the batch fields.
    virtual void registerInterest(ObjectKey objectType,
                                  TokenId prop,
                                  int device,
                                  OnChangeFn cb,
                                  uint64_t userData) = 0;

    /// @brief Register the per-group finalization callback (see
    /// OnGroupCompleteFn). At most one is used; the last registered wins.
    virtual void registerGroupComplete(OnGroupCompleteFn cb) = 0;

    /// @brief Process all changes accumulated since the last drain, invoking
    /// the registered callbacks in dependency-safe order (structural groups
    /// before value groups for the same type). Returns false if the backend
    /// cannot produce an incremental delta and a full rescan is required.
    virtual bool drain() = 0;

    /// @brief Process the changes within an explicit producer-supplied version
    /// range [from, to] (pull backends whose discovery is version/ordinal keyed,
    /// e.g. ovstage's range read). The default ignores the range and falls back
    /// to drain() — correct for push backends (USD), which buffer their own window.
    ///
    /// `false` carries TWO meanings with OPPOSITE recoveries, and the return alone
    /// does not distinguish them:
    ///   - HOLD — a consumer committed part of a batch and then failed (an OnChangeFn
    ///     returned false). The range is still valid; the caller must hold its cursor
    ///     and REDELIVER the same range on the next drain (retry).
    ///   - UNSERVABLE — the range cannot be served: a read/enqueue/fetch failed, or the
    ///     backend cannot tell how much history it retains. Retrying the same range never
    ///     succeeds; the caller must RE-ATTACH (re-parse from a fresh sealed ordinal).
    ///     A `from` below the retained-history frontier is not unservable by itself: the
    ///     ovstage feed drains it and sweeps the known prims for removals, or returns false
    ///     until `to` reaches the newest structural seal (REQ-PARSE-FEED-003 AC-19).
    /// The caller distinguishes them out of band — e.g. re-attach after N consecutive
    /// failures. Folding the distinction into the result (an {Ok, Hold, Unservable}
    /// status) so the caller can auto-recover is the open question ADR-0003 tracks; today
    /// `updateFromOvStage` treats every false as HOLD, so an unservable range stalls
    /// until a re-attach is triggered out of band.
    virtual bool drainRange(uint64_t from, uint64_t to)
    {
        (void)from;
        (void)to;
        return drain();
    }

    /// @brief Pause/resume change accumulation without dropping registrations.
    virtual void setEnabled(bool enabled) = 0;

    /// @brief Declare the consumer's residency for value delivery: `-1` host
    /// (default), `>= 0` a CUDA device ordinal. A columnar backend that can read
    /// device-resident may then deliver value columns straight from device memory
    /// (with `ColumnView::device`/`deviceWaitEvent` set) so the consumer borrows
    /// them with no host copy. Set per drain by the engine, which learns the sim's
    /// residency only once its scenes exist. The default is a no-op — a backend
    /// that only produces host columns (USD) ignores it.
    virtual void setDeviceOrdinal(int ordinal)
    {
        (void)ordinal;
    }

    /// Opt in only when all consumers initialize added prims from a full source
    /// resync before completing the update. A supporting backend may omit initial
    /// property and transform deltas after every structural-add callback accepts.
    /// Existing-object edits and structural events remain required. Disabled by
    /// default; backends that do not support the optimization ignore this hint.
    /// Change this setting only between drains, under the consumer's admission.
    virtual void setAddedPrimPropertiesCoveredByResync(bool covered) { (void)covered; }
};

} // namespace parse
} // namespace physics
} // namespace omni
