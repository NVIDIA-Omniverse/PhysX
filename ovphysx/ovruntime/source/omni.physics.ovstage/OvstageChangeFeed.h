// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/** @implements REQ-CACHE-ATTACH-001
 * @covers AC-9
 */

/** @implements REQ-PARSE-FEED-006
 * @covers AC-1 AC-2 AC-3 AC-8
 */

/**
 * @implements REQ-CUSTOM-LIFETIME-001
 * @covers AC-6
 *
 * @implements REQ-PARSE-FEED-002
 * @covers AC-3
 *
 * @implements REQ-PARSE-FEED-003
 * @covers AC-6 AC-7 AC-16
 *
 * @implements REQ-PARSE-FEED-004
 * @covers AC-3
 */
#pragma once

#include "OvstageSource.h"

#include <omni/physics/parse/IChangeFeed.h>

#include <ovstage/ovstage.h>
#include <ovstage/ovx_path_dictionary.h>

#include <array>
#include <algorithm>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace omni::physics::ovstage
{
using namespace omni::physics::parse;

class OvstageChangeFeed final : public IChangeFeed
{
public:
    // `source` must outlive the feed (it owns the path/token tables the feed
    // resolves through). `instance`/`dict` are the same non-owning handles the
    // source reads from.
    OvstageChangeFeed(OvstageSource& source,
                      ovstage_instance_t* instance,
                      ovx_path_dictionary_t* dict,
                      bool deferBaseline = false);
    ~OvstageChangeFeed() override;

    OvstageChangeFeed(const OvstageChangeFeed&) = delete;
    OvstageChangeFeed& operator=(const OvstageChangeFeed&) = delete;

    // Compiled attachment restores the exact initial membership under its
    // content identity. Misses initialize from the live source before publication.
    void initializeBaseline();
    bool baselineInitialized() const
    {
        return mBaselineInitialized;
    }
    // Visit the initial physics membership, or the selected paths that belong to
    // it. Each path is valid during its call only. False while the membership is
    // not exactly known.
    bool forEachBaselinePath(const std::function<void(std::string_view)>& visit) const;
    bool forEachBaselinePath(const std::vector<std::string>& selected,
                             const std::function<void(std::string_view)>& visit) const;
    bool restoreBaseline(const std::vector<std::string_view>& paths);
    // What restoreBaseline adopts for a membership: the physics paths, their ancestor-closed
    // transform paths and each transform path's reference count. It is built from the paths
    // alone, so a caller can prepare it on another thread ahead of the adoption.
    struct PreparedBaseline
    {
        std::unordered_set<std::string> physics, transforms;
        std::unordered_map<std::string, size_t> transformRefCounts;
        bool valid = false; // false for a membership naming a path twice
    };
    static PreparedBaseline prepareBaseline(const std::vector<std::string_view>& paths);
    bool restoreBaseline(PreparedBaseline&& baseline);

    // --- IChangeFeed ---
    void registerInterest(ObjectKey objectType, TokenId prop, int device, OnChangeFn cb, uint64_t userData) override;
    void registerGroupComplete(OnGroupCompleteFn cb) override;
    bool drain() override; // no-op for the pull feed; the range comes via drainRange
    void setEnabled(bool enabled) override;
    void setDeviceOrdinal(int ordinal) override;
    void setAddedPrimPropertiesCoveredByResync(bool covered) override { mAddedPropertiesCovered = covered; }

    // Read every changed column in the ordinal interval [ord0, ord1] and deliver
    // each as a ChangeBatch to the matching registrations, then fire the
    // group-complete callback once. Returns false if the range could not be read
    // (a read failed or the oldest preserved ordinal is unknown -> caller must re-attach).
    // A range that starts below the oldest preserved ordinal is drained like any other, plus
    // a sweep of the known prims for removals whose record is gone; while a structural seal
    // lies past ord1 it is held instead, and a range that reaches that seal applies it
    // (REQ-PARSE-FEED-003 AC-19).
    // This is the ovstage realization of IChangeFeed::drainRange; the engine entry
    // IPhysxSimulation::updateFromOvStage forwards the producer's [ord0, ord1].
    bool drainRange(uint64_t ord0, uint64_t ord1) override;

private:
    struct Registration
    {
        ObjectKey  objectType;
        TokenId    prop;
        OnChangeFn cb;
        uint64_t   userData = 0;
    };

    struct CachedFilterQuery
    {
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        bool dirty = true;
        std::vector<ovx_token_t> discoveredValueAttributes;
        // Prims the filter matched when the handle was built. A re-execution that
        // disagrees means the family gained members (reconcileStructuralChanges).
        size_t primCount = 0;
    };

    // A known-path query kept as an immutable base plus a small delta of the paths added since
    // the last fold, so a structural add costs O(|added|) instead of re-interning n paths. The
    // adds are recorded at the insert site (noteAdded); a wholesale replacement of the set (seed,
    // rescan) or removal of a base path needs the base rebuilt (noteReplaced).
    // A path-list query plus the list it wraps. The list is ours and immutable, so its
    // entries are captured once at build time: a read group over `list` (O(1) handle
    // compare), or over ovstage's equally sized copy of it, maps rows to paths by index
    // instead of re-fetching the list per group.
    struct PathListHandle
    {
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST; // our reference, held for the query's lifetime
        std::vector<ovx_primpath_t> paths;                     // list order
        bool valid() const
        {
            return query != OVSTAGE_INVALID_QUERY_HANDLE;
        }
    };

    struct PathListQuery
    {
        // A large addition seals a segment; the next one past the cap folds them all.
        static constexpr size_t kMaxSegments = 8;
        // Smaller batches do not amortize the extra read calls of a retained segment.
        static constexpr size_t kMinSegmentPaths = 64;
        PathListHandle base;
        PathListHandle delta;
        std::vector<PathListHandle> segments; // bounded immutable batches of prior additions
        std::vector<std::string> deltaPaths; // paths not yet sealed in the base/segments
        bool dirty = true;                    // `delta` does not match deltaPaths yet
        bool fold = true;                     // the set was replaced: rebuild `base` over all of it
        // Base, segments and delta in read order. A drain walks them several times,
        // so listing them allocates nothing.
        struct Handles
        {
            std::array<const PathListHandle*, kMaxSegments + 2> items{};
            size_t count = 0;
            const PathListHandle* const* begin() const
            {
                return items.data();
            }
            const PathListHandle* const* end() const
            {
                return items.data() + count;
            }
        };
        Handles handles() const
        {
            CARB_ASSERT(segments.size() <= kMaxSegments);
            Handles result;
            result.items[result.count++] = &base;
            for (size_t i = 0; i < segments.size() && i < kMaxSegments; ++i)
                result.items[result.count++] = &segments[i];
            result.items[result.count++] = &delta;
            return result;
        }
        void noteAdded(const std::string& path)
        {
            deltaPaths.push_back(path);
            dirty = true;
        }
        void noteRemoved(const std::string& path)
        {
            if (fold)
                return; // A pending replacement already rebuilds from the surviving set.
            const auto it = std::find(deltaPaths.begin(), deltaPaths.end(), path);
            if (it == deltaPaths.end())
                noteReplaced(); // A base path left: neither immutable handle may retain it.
            else
            {
                deltaPaths.erase(it);
                dirty = true;
            }
        }
        void noteReplaced()
        {
            deltaPaths.clear();
            fold = true;
            dirty = true;
        }
        bool valid() const
        {
            return base.valid() || delta.valid();
        }
    };

    // Fan the batch out to the matching registrations. Returns false if a consumer signaled a
    // partial-commit failure (its OnChangeFn returned false) -- the drain must then hold the cursor
    // and redeliver the range. Returns true when every consumer accepted the batch.
    bool dispatch(const ChangeBatch& batch) const;
    void refreshCustomFamilies();
    uint64_t mCustomTokenGeneration=UINT64_MAX;
    std::vector<std::string> mPhysicsTypeNames, mPhysicsSchemaNames;
    std::vector<ovx_string_t> mPhysicsPrimTypes, mPhysicsSchemas;
    void seedKnownPhysicsPaths();
    bool collectKnownPathsFromTypes(std::unordered_set<std::string>& physicsPaths,
                                   std::unordered_set<std::string>& transformPaths,
                                   std::vector<ObjectKey>* newKeys = nullptr,
                                   const std::unordered_set<std::string>* oldPhysicsPaths = nullptr);
    bool collectKnownPathsFromFilter(const char* attrName,
                                     ovstage_filter_op_t op,
                                     const ovx_string_t* values,
                                     size_t valueCount,
                                     CachedFilterQuery& query,
                                     std::unordered_set<std::string>& physicsPaths,
                                     std::unordered_set<std::string>& transformPaths,
                                     std::vector<ObjectKey>* newKeys = nullptr,
                                     const std::unordered_set<std::string>* oldPhysicsPaths = nullptr);
    void releaseCachedQuery(ovstage_query_handle_t& query);
    void releaseCachedQuery(CachedFilterQuery& query);
    void releaseCachedQuery(PathListHandle& handle);
    void releaseCachedQuery(PathListQuery& query);
    void dirtyCachedFamilyQueries();
    ovstage_query_handle_t queryForFilter(const char* attrName,
                                          ovstage_filter_op_t op,
                                          const ovx_string_t* values,
                                          size_t valueCount,
                                          CachedFilterQuery& query);
    // Executes the family filter once more as a throwaway query and reports how many
    // prims it matches now. With `refreshDiscovery` the cached discovered-attribute
    // set is replaced from the result; the cached query handle itself is untouched.
    bool executeFamilyQuery(const char* attrName,
                            ovstage_filter_op_t op,
                            const ovx_string_t* values,
                            size_t valueCount,
                            CachedFilterQuery& query,
                            bool refreshDiscovery,
                            size_t& primCount);
    bool familyMembershipUnchanged(bool& unchanged);
    // Rows of the structural columns written in the drained range, from one whole-stage
    // change-range read: the hierarchy delta, the growth verdict and the family
    // classification of every unfamiliar prim all come from the same rows. Tombstone groups
    // carry no live row -- the HAS(usd-path) query only matches live prims, so a delete cannot
    // be learned here (refreshHierarchyCache falls back to a full drop for it).
    struct StructuralRows
    {
        struct Row
        {
            ovx_primpath_t raw = OVX_INVALID_PRIMPATH; // first handle seen for the path (resolveGroupPathKey input)
            std::string path;
            bool bySchemas = false; // usd-schemas row names a known physics schema
            bool byType = false;    // usd-prim-type row is a known physics type
            bool hasAuthoredType = false;
            bool physics() const { return bySchemas || byType; }
        };
        // Count every returned row, including tombstones and undecodable rows. Pure removal
        // requires an empty live-stage probe, not just an empty vector of decoded live prims.
        size_t rowCount = 0;
        std::vector<ovx_primpath_t> added; // every live row (hierarchy delta; aliases allowed)
        // Live rows on paths outside mKnownPhysicsPaths. Deduped by path string, not handle:
        // get_paths / intern_path can hand back distinct handles for one path (OvstageSource.h,
        // canonicalKey), and the two columns come back in independent groups.
        std::vector<Row> unfamiliar;
        // The post-write usd-schemas list / usd-prim-type of every prim the range touched (empty
        // / 0 for a tombstone), for the source's schema-membership and prim-type patches.
        // Meaningful only when `exact`.
        std::vector<SchemaRowDelta> schemas;
        std::vector<PrimTypeRowDelta> types;
        std::vector<OvstageSource::SharedInputTypeRow> sharedTypes;
        // Known paths the read saw tombstoned (known-rows mode only).
        std::vector<ovx_primpath_t> tombstoned;
        // false: a row the classifier cannot decide (undecodable payload, packed array
        // transport, a known path in a group when known rows are not expected) -> full rescan.
        bool exact = true;
        void clear()
        {
            rowCount = 0;
            added.clear();
            unfamiliar.clear();
            schemas.clear();
            types.clear();
            sharedTypes.clear();
            tombstoned.clear();
            exact = true;
        }
    };
    // `knownRowsExpected`: the range is known to carry known-prim changes (the exact known-path
    // read saw them), so a known row is a patch input rather than a classification failure.
    bool readStructuralRows(uint64_t ord0, uint64_t ord1, StructuralRows& out, bool knownRowsExpected = false);
    void classifyStructuralGroup(const ReadGroupColumn& group,
                                 ReadListMemo& listMemo,
                                 ovx_token_t schemasTok,
                                 ovx_token_t primTypeTok,
                                 std::unordered_map<std::string, size_t>& rowIndex,
                                 StructuralRows& out,
                                 bool knownRowsExpected);
    // Interned ids of kKnownPhysicsSchemas / kKnownPhysicsPrimTypes, built once: the probe
    // classifies rows by id compare through the same dictionary the producer wrote through.
    bool buildKnownFamilyTokens();
    // Exact, cheap in steady state: a change-range read of the structural columns over a
    // whole-stage query into mStructuralRows. Returns false if the probe could not run
    // (caller falls back to the family count compare).
    bool structuralGrowthProbe(uint64_t ord0, uint64_t ord1);
    // Whole-stage rebuild of the known sets from the family filters; reconciles known-prim
    // edits and removals that cannot take the exact pure-removal path. Resets the self-heal counter. Drops the
    // source's schema and hierarchy caches unless the known-change read patched them exactly
    // (`exactPatch`) and the rescan found nothing the drained rows did not show: every removed
    // known path was a tombstone that read saw, every new key a live row of the range.
    bool rescanKnownPaths(uint64_t ord0,
                          uint64_t ord1,
                          std::unordered_set<std::string>& deletedPaths,
                          bool cachesInvalidated,
                          bool exactPatch);
    // Insert the probe's physics rows into the known sets without a rescan, patching the
    // source's schema memo and hierarchy cache from the same rows.
    bool applyIncrementalGrowth(uint64_t ord0, uint64_t ord1);
    // Remove proven-dead known prims after the delete batch is accepted. Release their
    // transform-ancestor references without visiting unrelated surviving physics paths.
    bool applyIncrementalRemoval(const std::unordered_set<std::string>& deletedPaths);
    // For a range that starts below the retained-history frontier: remove the known prims that
    // have no structural row as of ord1 and no usd-path row, i.e. whose delete record ovstage
    // may have discarded. Adds nothing: creations still show in the ranged reads. False when a
    // read fails, as it does when a known prim's structural column changed after ord1.
    bool sweepDiscardedRemovals(uint64_t ord1);
    // Collect the paths with a live row of any of `attrs` in a snapshot at `endOrdinal`.
    bool readLiveRowPaths(const PathListHandle& handle,
                          const ovx_token_t* attrs,
                          size_t attrCount,
                          ovstage_ordinal_t endOrdinal,
                          std::unordered_set<std::string>& live);
    // Patch the source's schema / type / hierarchy / existence memos from mStructuralRows (drops
    // the schema caches when a row cannot be applied exactly). Every path that reads the range's
    // structural rows and keeps the caches goes through it, physics family growth or not.
    void patchSourceFromStructuralRows(uint64_t ord0, uint64_t ord1);
    // False if a consumer rejected the batch (see dispatch()).
    bool dispatchStructuralAdds(const std::vector<ObjectKey>& newKeys);
    // Full drop of the source's schema / type / existence memos and hierarchy cache, for a change
    // no drained range showed; the rebuild reads latest, so it also closes any ordinal gap.
    void dropSourceCaches();
    // Patch the source's hierarchy cache from the structural rows (reusing the probe's read
    // when it ran), or drop it when the delta cannot be exact: known tombstones the source did
    // not remove exactly, a failed read, or a delta the source rejects.
    void refreshHierarchyCache(uint64_t ord0,
                               uint64_t ord1,
                               const std::unordered_set<std::string>& knownDeletedPaths,
                               bool knownRowsExpected = false);
    // Discovery over both handles as one union; fails closed (previous set stands) if either fetch fails.
    bool refreshDiscoveryFromQuery(const PathListQuery& query);
    bool setDiscoveredValueAttributes(std::vector<ovx_token_t>& target, const ovx_token_t* attrs, size_t count);
    PathListHandle buildPathListQuery(const std::vector<const std::string*>& paths);
    // Bring `query` up to date with `paths`: rebuild only the delta from the recorded adds while
    // it stays small, else fold everything into a new base. False leaves it dirty.
    // With allowDeferredAdds, accepted new-only deltas may remain dirty and unbuilt.
    bool syncPathListQuery(const std::unordered_set<std::string>& paths, PathListQuery& query, bool allowDeferredAdds = false);
    // Runs `read(handle, attrs, err)` over base then delta; a WRITE_FLOOR_VIOLATION /
    // OP_FAILED retries only that handle with the sealed subset (computed once).
    template <class ReadFn>
    bool readPathListQuery(const PathListQuery& query,
                           const std::vector<ovx_token_t>& attrs,
                           uint64_t ord0,
                           ReadFn read, bool omitAdded = false);
    ovx_token_t internOvxToken(std::string_view attrName) const;
    ObjectKey resolveGroupPathKey(ovx_primpath_t raw);
    TokenId propertyTokenFor(ovx_token_t attr);
    // Rows -> keys. A group over `handle`'s own list, or over ovstage's same-sized copy of it,
    // indexes the captured paths; any other list is fetched from the dictionary once per read.
    // `skipMaskedRows` drops rows the group's data mask marks absent (a caller that needs only the
    // rows actually carrying a value); off by default, so the keys stay aligned with the data rows.
    // `keptRows`, when given, receives each kept key's logical row, so a caller that skips rows can
    // still map every key back to its data row.
    void collectGroupKeys(const ReadGroupColumn& group,
                          std::vector<ObjectKey>& keys,
                          const PathListHandle* handle = nullptr,
                          bool skipMaskedRows = false,
                          std::vector<uint32_t>* keptRows = nullptr);
    void rebuildRegisteredAttributeTokens();
    void rebuildValueReadAttributes();
    std::vector<ObjectKey> collectPathsFromGroup(const ReadGroupColumn& group,
                                                 ReadListMemo& listMemo,
                                                 std::unordered_set<std::string>& physicsPaths,
                                                 std::unordered_set<std::string>& transformPaths,
                                                 const std::unordered_set<std::string>* oldPhysicsPaths);
    // The attribute's write floor; false when it cannot be read.
    bool attributeWriteFloor(ovx_token_t attr, ovstage_ordinal_t& floor) const;
    bool hasAttributeFloorAtOrAfter(ovx_token_t attr, uint64_t ordinal) const;
    // ovstage's retained-history frontier (get_oldest_preserved_ordinal). Change membership
    // is only exact at/above that frontier; older history may be coalesced or discarded.
    // False when the frontier cannot be determined.
    bool retainedHistoryFrontier(ovstage_ordinal_t& oldest) const;
    bool structuralAttributesChanged(uint64_t ordinal);
    // True when a structural column's write floor is above `ordinal`, or cannot be read.
    bool structuralAttributesSealedAfter(uint64_t ordinal);
    // `belowFrontier`: the range starts below the retained-history frontier, so after the
    // ranged reconcile the known prims are swept for removals (sweepDiscardedRemovals) unless
    // that reconcile rescanned them.
    bool reconcileStructuralChanges(uint64_t ord0, uint64_t ord1, bool belowFrontier);
    bool reconcileRangedStructuralChanges(uint64_t ord0, uint64_t ord1);
    // `outExactPatch`: the source's schema / type / existence memos were patched exactly from the
    // known rows and tombstones (else they were dropped). `outPureRemoval` requires that all
    // known structural groups were tombstones and every affected prim was proved no longer live.
    bool readKnownStructuralChanges(uint64_t ord0,
                                    uint64_t ord1,
                                    bool* sawChange,
                                    std::unordered_set<std::string>& deletedPaths,
                                    bool* outInvalidatedCaches = nullptr,
                                    bool* outExactPatch = nullptr,
                                    bool* outPureRemoval = nullptr);
    void rebuildTransformPathRefCounts();
    template <typename Paths>
    static void countTransformPaths(const Paths& physicsPaths, std::unordered_map<std::string, size_t>& counts);
    bool rememberTransformPathAndAncestors(std::string_view path);
    bool rememberTransformPathAndAncestors(std::unordered_set<std::string>& paths,
                                           std::string_view path);
    bool readValueChanges(uint64_t ord0, uint64_t ord1);
    bool mAddedPropertiesCovered = false;
    bool mCollectAddedPaths = false;
    // Type memos advance before dispatch; retain notifications until the drain is accepted.
    std::unordered_set<uint64_t> mPendingAuthoredTypeChanges;
    std::unordered_set<std::string> mAddedPhysicsPaths;
    std::unordered_set<std::string> mAddedTransformPaths;
    const std::vector<ovx_token_t>& transformAttrTokens();
    bool readKnownTransformChanges(uint64_t ord0, uint64_t ord1);

    OvstageSource&            mSource;
    ovstage_instance_t*       mInstance = nullptr;
    ovx_path_dictionary_t*    mDict = nullptr;
    std::vector<Registration> mRegistrations;
    std::vector<ovx_token_t> mRegisteredAttributeTokens;
    bool mRegisteredAttributeTokensDirty = true;
    bool mHasWildcardRegistration = false;
    // Registered attributes actually authored on the known physics prims: the only
    // columns a change-range read can return, so the only ones worth asking for.
    std::vector<ovx_token_t> mValueReadAttrs;
    bool mValueReadAttrsDirty = true;
    std::vector<ovx_token_t> mPathListDiscoveredAttrs;
    // Raw metadata whose token names were all successfully classified.
    std::vector<ovx_token_t> mLastPathListAttributes;
    bool mUsePathListDiscovery = false;
    // Read groups are held for the duration of a read and released together (see the
    // definition for why the order matters).
    void releaseDeferredGroups();
    // false once a family query reported zero matched prims while its read produced
    // rows; the count compare is then untrustworthy and a floor advance always rescans.
    bool mFamilyPrimCountReliable = true;
    // Pure removals do not read the old per-column membership, so the family counts are not
    // comparable until a successful rescan refreshes them. Never compare stale counts.
    bool mFamilyCountsCurrent = true;
    std::vector<ovx_token_t> mTransformAttrToks;
    std::unordered_map<ovx_token_t, TokenId> mPropertyTokens;
    std::vector<ObjectKey> mGroupKeys;
    // The current group's list entries as collectGroupKeys resolved them (a view into the
    // handle's captured paths, or into the per-read memo), for the bucket seed.
    const ovx_primpath_t* mGroupListPaths = nullptr;
    size_t mGroupListCount = 0;
    // Per read, per foreign list handle: either "same size as the query list, index the
    // captured entries" or the entries fetched once. Cleared with the deferred groups.
    struct ListMemo
    {
        bool sameAsHandle = false;
        std::vector<ovx_primpath_t> paths;
    };
    std::unordered_map<ovx_primpath_list_t, ListMemo> mListMemo;
    std::vector<ovstage_read_group_t> mDeferredGroups;
    // Every insert into a path set must reach the matching query's noteAdded, every wholesale
    // replacement its noteReplaced, or the base/delta handles silently stop covering the set.
    bool mBaselineInitialized = false;
    std::unordered_set<std::string> mKnownPhysicsPaths;
    std::unordered_set<std::string> mKnownTransformPaths;
    // Rescan additions may have been partially applied before rejection. Keep them
    // separate from known membership so live additions are redelivered on retry.
    std::unordered_set<std::string> mPendingRescanAddedPaths;
    // Number of watched physics paths using each transform path (including itself).
    std::unordered_map<std::string, size_t> mTransformPathRefCounts;
    PathListQuery              mKnownPhysicsQuery;
    PathListQuery              mKnownTransformQuery;
    CachedFilterQuery          mSchemaFamilyQuery;
    CachedFilterQuery          mTypeFamilyQuery;
    std::unordered_map<uint64_t, ObjectKey> mResolvedPathKeys;
    // Per-drain: the structural rows the growth probe read, kept so the hierarchy
    // refresh applies them without a second ovstage read.
    StructuralRows            mStructuralRows;
    bool                      mStructuralRowsValid = false;
    std::vector<ovx_token_t>  mKnownSchemaTokens; // sorted
    std::vector<ovx_token_t>  mKnownTypeTokens;   // sorted
    bool                      mKnownFamilyTokensBuilt = false;
    // False while the known sets may be partial (a seed or rescan scan failed): the next
    // drain then rescans before its value and transform reads instead of extending a set
    // it cannot trust.
    bool                      mKnownSetAuthoritative = false;
    // Incremental reconciles since the last full rescan. Every K-th classified structural
    // drain (an unfamiliar row or an exact pure removal) rescans instead, so a
    // membership change the probe cannot see -- a classifier/filter divergence, or a
    // structural write in an ordinal the caller never passed to updateFromOvStage -- is
    // healed within K classified drains, and never if no further classified drain occurs.
    // Value-only and transform-only drains do not count and never trigger a rescan.
    uint32_t                  mIncrementalReconciles = 0;
    static constexpr uint32_t kStructuralSelfHealPeriod = 64;
    // End of the last successfully drained range (the attach ordinal before any drain). A drain
    // that does not start at mLastDrainedOrd1 + 1 skipped ordinals whose known-prim edits no
    // read of ours saw: the memos then stay suspect (mRangeGapSinceDrop) until a rescan drops
    // them, and no rescan in between may keep its exact patch.
    uint64_t                  mLastDrainedOrd1 = 0;
    bool                      mRangeGapSinceDrop = false;
    // rescanKnownPaths ran in the structural reconcile of the current drain.
    bool                      mRescannedInDrain = false;
    OnGroupCompleteFn         mGroupComplete;
    bool                      mEnabled = true;
    // Consumer residency for value delivery: -1 host, >=0 a CUDA device ordinal.
    // When >=0 and the ovstage device-read hook is present, the value drain reads a device-eligible
    // attribute on device over the drained range (a change-range read, same as the host path) and
    // delivers it as a borrowable device column instead of staging it host-side.
    int                       mDeviceOrdinal = -1;
};

} // namespace omni::physics::ovstage
