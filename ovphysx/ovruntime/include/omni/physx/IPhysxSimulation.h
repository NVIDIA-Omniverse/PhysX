// SPDX-FileCopyrightText: Copyright (c) 2022-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// @implements REQ-OMNIPVD-CONTROL-001
// @covers AC-1 AC-2 AC-4 AC-5

// @implements REQ-OMNIPVD-CAPTURE-001
// @covers AC-1 AC-2

// @implements REQ-ATTACH-LIFETIME-001
// @covers AC-1 AC-3 AC-4

/**
 * @implements REQ-SIM-OVSTAGE-ATTACH-001
 * @covers AC-1 AC-3
 *
 * @implements REQ-SIM-OVSTAGE-UPDATE-001
 * @covers AC-1 AC-2 AC-3
 */

/**
 * @implements REQ-PUBLICAPI-002
 * @covers AC-3
 * @implements REQ-OMNIPVD-LATE-001
 * @covers AC-3 AC-4 AC-5 AC-6
 */
/**
 * @implements REQ-ATTACH-EXECUTION-001
 * @covers AC-1 AC-2 AC-3 AC-4
 */

#pragma once

#include <carb/Defines.h>
#include <carb/Types.h>

#include <omni/physics/AttachHandle.h>

#include "ContactEvent.h"
#include "RuntimeResult.h"
#include "TriggerEvent.h"
#include "AttachOptions.h"

namespace physx
{
struct PxOmniPvdFilterDesc;
}

namespace omni
{

namespace physx
{

/// Simulation output type
struct SimulationOutputType
{
    enum Enum
    {
        /**
        \brief Transformation updates

        \note Currently supported for RigidBodies and Vehicles.
        */
        eTRANSFORMATION = 0,

        /**
        \brief Velocity updates

        \note Currently supported for RigidBodies.
        */
        eVELOCITY,

        /**
        \brief Points attribute for UsdGeomPoints-derived types

        \note Currently not used
        */
        ePOINTS
    };
};

/// Simulation output flags that can be set globally for a given SimulationOutputType
struct SimulationOutputFlag
{
    enum Enum
    {
        /**
        \brief Disables output for the given type

        <b>Default:</b> False
        */
        eSKIP_WRITE = 1 << 0,

        /**
        \brief Enables output notification for the given type

        <b>Default:</b> False
        */
        eNOTIFY_UPDATE = 1 << 1,

        /**
        \brief Enables output notification in radians rather then degree for the given type

        \note Currently used for velocity update.

        <b>Default:</b> False
        */
        eNOTIFY_IN_RADIANS = 1 << 2,
    };
};

/// Simulation flags that can be setup per SdfPath
/// DEPRECATED, please use the SimulationOutputType and SimulationOutputFlag
struct SimulationFlag
{
    enum Enum
    {
        /**
        \brief Disables transformation update on given SdfPath

        \note Currently supported for RigidBodies and Vehicles. The provided SdfPath is
        expected on a prim with RigidBodyAPI or VehicleAPI

        <b>Default:</b> False
        */
        eSKIP_TRANSFORM_WRITE = 1 << 0,

        /**
        \brief Enables transformation notification through a simulation callback on given SdfPath

        \note Currently supported for RigidBodies and Vehicles. The provided SdfPath is
        expected on a prim with RigidBodyAPI or VehicleAPI.
        \note If set in a VehicleAPI the transform notify is send for each WheelAttachmentAPI prim

        <b>Default:</b> False
        */
        eNOTIFY_TRANSFORM_UPDATE = 1 << 1,
    };
};

/// Force mode
struct ForceModeType
{
    enum Enum
    {
        eFORCE, //!< parameter has unit of mass * distance/ time^2, i.e. a force
        eIMPULSE, //!< parameter has unit of mass * distance /time (not used for angular)
        eVELOCITY_CHANGE, //!< parameter has unit of distance / time, i.e. the effect is mass independent: a velocity
                          //!< change.
        eACCELERATION //!< parameter has unit of distance/ time^2, i.e. an acceleration. It gets treated just like a
                      //!< force except the mass is not divided out before integration.
    };
};

/// Transformation update notification function issued for transformation change by omni.physx
///
/// \note SimulationOutputFlag::eNOTIFY_UPDATE should be set for SimulationOutputType::eTRANSFORMATION
///
/// \param[in] sdfPath The prim that changed transformation, as an `omni::physics::parse::ObjectKey::handle`
/// value -- NOT a legacy SdfPath-bit encoding (2026-08-29, ADR-0018: breaking change). A handle is only
/// valid against the Source instance that minted it: caching one across a detach/reattach silently stops
/// matching rather than erroring (see ADR-0021).
/// \param[in] pos New position
/// \param[in] rot New rotation
/// \param[in] userData User data passed to ISimulationCallback struct
using TransformUpdateNotificationFn =
    std::function<void(uint64_t sdfPath, const carb::Float3& pos, const carb::Float4& rot, void* userData)>;

/// Velocity update notification function issued for active rigid bodies.
///
/// \note SimulationOutputFlag::eNOTIFY_UPDATE should be set for SimulationOutputType::eVELOCITY
///
/// \param[in] sdfPath The prim that changed transformation, as an `omni::physics::parse::ObjectKey::handle`
/// value -- NOT a legacy SdfPath-bit encoding (2026-08-29, ADR-0018: breaking change). A handle is only
/// valid against the Source instance that minted it: caching one across a detach/reattach silently stops
/// matching rather than erroring (see ADR-0021).
/// \param[in] linVelocity New linear velocity
/// \param[in] angVelocity New angular velocity (default in degree see: SimulationOutputFlag::eNOTIFY_IN_RADIANS)
/// \param[in] userData User data passed to ISimulationCallback struct
using VelocityUpdateNotificationFn =
    std::function<void(uint64_t sdfPath, const carb::Float3& linVelocity, const carb::Float3& angVelocity, void* userData)>;

/// Physics transformation update callback. Called after fetch results, when transformations are available for read.
///
/// \param[in] timeStep Time step used for simulation
/// \param[in] currentTime Current global time
/// \param[in] userData User data passed to ISimulationCallback struct
using TransformUpdateFn = std::function<void(float timeStep, float currentTime, void* userData)>;

/// Simulation callback structure holding function pointers for callbacks
struct ISimulationCallback
{
    TransformUpdateNotificationFn transformationWriteFn = { nullptr };
    VelocityUpdateNotificationFn velocityWriteFn = { nullptr };
    TransformUpdateFn transformationUpdateFn = { nullptr };

    void* userData = { nullptr };
};

enum class OmniPvdRecordingResult : uint32_t
{
    eSuccess = 0,
    eInvalidState,
    eNotSupported,
    eError,
    eNotCapable,
    eBusy,
};


// NOTE: the ovstage-shaped physics output read (ADR-0007) lives in the
// standalone, non-carb header omni/physx/IOvxPhysicsRead.h — it returns
// ovstage-native types (ovx_primpath_list_t / DLTensor) and so does not belong
// on this carb interface. It is available only under the ovstage backend.

struct IPhysxSimulation
{
    /// Attach a developer USD stage and realize a private candidate using copied options.
    /// id is the stage-cache identifier. Returns its new attachment handle, or kNoAttach
    /// on invalid input, failed realization or busy admission. Existing owners are preserved.
    AttachHandle(CARB_ABI* attachStage)(long id, const PhysxAttachOptions& options);

    /// Retire exactly one attachment and drain only its outstanding simulation.
    /// Returns busy during callback reentry, conflicting owner entry, or runtime configuration work.
    /// Drains this owner even while a peer has pending simulation.
    RuntimeResult(CARB_ABI* detachStage)(AttachHandle attach);

    /// Sets simulation callbacks for omni.physx
    ///
    /// The callback belongs to the selected attachment. Set it after attaching; retiring
    /// that attachment discards it. Other attachments retain their own callbacks.
    ///
    /// \param[in] callback ISimulationCallback structure with callback functions
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    void(CARB_ABI* setSimulationCallback)(AttachHandle attachHandle, const ISimulationCallback& callback);


    /// Sets simulation output flags for the attachment, replacing whatever was set before
    ///
    /// /note Simulation flags are reset each attach/detachStage call, it is expected
    /// to set a simulation flag after attachStage is called, any call before will get ignored
    ///
    /// \param[in] outputType Output type for the simulation flags
    /// \param[in] flags Flags to set
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    void(CARB_ABI* setSimulationOutputFlags)(AttachHandle attachHandle, uint32_t outputType, uint32_t flags);


    /// Adds simulation output flags for the attachment, on top of whatever was set before
    ///
    /// /note Simulation flags are reset each attach/detachStage call, it is expected
    /// to set a simulation flag after attachStage is called, any call before will get ignored
    ///
    /// \param[in] outputType Output type for the simulation flags
    /// \param[in] flags Flags to add
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    void(CARB_ABI* addSimulationOutputFlags)(AttachHandle attachHandle, uint32_t outputType, uint32_t flags);


    /// Removes (clears) simulation output flags for the attachment
    ///
    /// /note Simulation flags are reset each attach/detachStage call, it is expected
    /// to set a simulation flag after attachStage is called, any call before will get ignored
    ///
    /// \param[in] outputType Output type for the simulation flags
    /// \param[in] flags Flags to remove
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    void(CARB_ABI* removeSimulationOutputFlags)(AttachHandle attachHandle, uint32_t outputType, uint32_t flags);

    /// Execute physics simulation
    ///
    /// The PhysX simulation will simulate the exact elapsedTime passed. No substepping will happen.
    /// It is the caller's responsibility to provide reasonable elapsedTime.
    /// In general it is recommended to use fixed size time steps with a maximum of 1/60 of a second
    ///
    /// \param[in] elapsedTime Simulation time in seconds.
    /// \param[in] currentTime Current time, might be used for time sampled transformations to apply.
    // Execution calls select exactly this attachment; zero, reserved, and stale
    // handles never select a replacement. Invalid handles perform no work and
    // checkResults/checkResultsScene return false. Submission and fetch return
    // eBusy on forbidden callback reentry or a conflicting operation on this owner.
    // Each owner retains its interval until its final fetch. Peers run independently.
    // Application callbacks must not suspend or migrate tasks; a pre-step callback
    // may apply forces to its own owner, but cannot submit, fetch or detach.
    RuntimeResult(CARB_ABI* simulate)(AttachHandle attach, float elapsedTime, float currentTime);

    /// Fetch simulation results.
    /// Writing out simulation results based on physics settings.
    ///
    /// \note This is a blocking call. The function will wait until the simulation is finished.
    RuntimeResult(CARB_ABI* fetchResults)(AttachHandle attach);

    /// Check if simulation finished.
    ///
    /// return True if simulation finished.
    bool(CARB_ABI* checkResults)(AttachHandle attach);

    /// Flush changes will force physics to process buffered changes
    ///
    /// Changes to physics gets buffered, in some cases flushing changes is required if order is required.
    ///
    /// Example - prim A gets added. Existing prim B has a relationship that gets switched to use A. Currently,
    /// the relationship change gets processed immediately and fails because prim A only gets added at the
    /// start of the next sim step.
    ///
    /// \param[in] attach Exact live attachment; invalid handles leave every queue unchanged.
    void(CARB_ABI* flushChanges)(AttachHandle attach);

    /// Subscribe to physics simulation contact report events for the exact owner.
    /// Reset preserves subscriptions; detach retires them. Registration is rejected
    /// from callbacks or during this owner's pending simulation. Cancellation is
    /// idempotent and permitted from callbacks; already admitted callbacks may
    /// finish after concurrent removal, so retain userData until dispatch drains.
    ///
    /// \note The contact buffer data are available for one simulation step.
    /// Requires an idle selected attachment; callback, pending, invalid-owner, or invalid-output calls
    /// return zero without changing outputs. Use callback arguments during event delivery.
    ///
    /// \param onEvent The callback function to be called on contact report.
    /// \param userData The userData to be passed back in the callback function.
    /// \return Subscription Id for release
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    SubscriptionId(CARB_ABI* subscribePhysicsContactReportEvents)(AttachHandle attachHandle, OnContactReportEventFn onEvent, void* userData);

    /// Unsubscribes to contact report events.
    ///
    /// subscriptionId SubscriptionId obtained via @ref subscribePhysicsContactReportEvents.
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    void(CARB_ABI* unsubscribePhysicsContactReportEvents)(AttachHandle attachHandle, SubscriptionId subscriptionId);

    /// Get contact report data for current simulation step directly.
    ///
    /// \note The contact buffer data are available for one simulation step.
    /// Requires an idle selected attachment; callback, pending, invalid-owner, or invalid-output calls
    /// return zero without changing outputs. Use callback arguments during event delivery.
    ///
    /// \param contactEventBuffer Contact event header buffer, contains headers for contacts.
    /// \param contactDataBuffer Contact data, contains contact data for individual headers.
    /// \param numContactData Number of contact data.
    /// \return Number of contact headers in the contact event buffer
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    uint32_t(CARB_ABI* getContactReport)(AttachHandle attachHandle, const ContactEventHeader** contactEventBuffer,
                                         const ContactData** contactDataBuffer,
                                         uint32_t& numContactData);

    /// Get physics simulation timestamp.
    ///
    /// Timestamp increases with every step of this attachment, including direct tensor steps.
    /// It is monotonic for the lifetime of this attachment; an invalid handle returns 0.
    ///
    /// \return Current timestamp
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    uint64_t(CARB_ABI* getSimulationTimestamp)(AttachHandle attachHandle);

    /// Get the number of physics steps performed by the selected attachment.
    ///
    /// The step count resets to 0 when a new simulation starts.
    ///
    /// \return Number of steps since the attachment last reset, or 0 for an invalid handle.
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    uint64_t(CARB_ABI* getSimulationStepCount)(AttachHandle attachHandle);

    /// Execute the physics simulation on a specific scene.
    ///
    /// The PhysX simulation in the scene will simulate the exact elapsedTime passed. No substepping will happen.
    /// It is the caller's responsibility to provide a reasonable elapsedTime.
    /// In general it is recommended to use fixed size time steps with a maximum of 1/60 of a second.
    /// If scenePath is 0, it behaves like IPhysxSimulation::simulate
    ///
    /// \param[in] scenePath   The scene, as an `omni::physics::parse::ObjectKey::handle` value (e.g. from
    ///            @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29, ADR-0018:
    ///            breaking change). A handle is only valid against the Source instance that minted it.
    /// \param[in] elapsedTime Simulation time in seconds.
    /// \param[in] currentTime Current time, might be used for time sampled transformations to apply.
    RuntimeResult(CARB_ABI* simulateScene)(AttachHandle attach, uint64_t scenePath, float elapsedTime, float currentTime);

    /// Fetch simulation scene results and writes out simulation results based on physics settings for
    /// a specific scene. Disabling a scene has no effect on this function.
    /// If scenePath is 0, it behaves like IPhysxSimulation::fetchResults
    ///
    /// \note This is a blocking call. The function will wait until the simulation scene is finished.
    ///
    /// \param[in] scenePath   The scene, as an `omni::physics::parse::ObjectKey::handle` value (e.g. from
    ///            @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29, ADR-0018:
    ///            breaking change). A handle is only valid against the Source instance that minted it.
    RuntimeResult(CARB_ABI* fetchResultsScene)(AttachHandle attach, uint64_t scenePath);

    /// Check if a simulation scene is finished. Disabling a scene has no effect on this function.
    /// If scenePath is 0, it behaves like IPhysxSimulation::checkResults
    ///
    /// return True if the simulation scene is finished.
    ///
    /// \param[in] scenePath   The scene, as an `omni::physics::parse::ObjectKey::handle` value (e.g. from
    ///            @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29, ADR-0018:
    ///            breaking change). A handle is only valid against the Source instance that minted it.
    bool(CARB_ABI* checkResultsScene)(AttachHandle attach, uint64_t scenePath);

    /// Applies a force (or impulse) defined in the global coordinate frame, acting at a particular
    /// point in global coordinates, to the actor.
    /// \param[in] attachHandle Attach to apply to, from @ref IPhysxSimulation::attachOvstage(),
    ///                         requiring an exact live attachment (no active-attachment sentinel).
    /// \param[in] path		  The body, as an `omni::physics::parse::ObjectKey::handle` value (e.g. from
    ///            @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29, ADR-0018:
    ///            breaking change). A handle is only valid against the Source instance that minted it.
    /// \param[in] force      Force / impulse to add, defined in the global frame.
    /// \param[in] pos        Position in the global frame to add the force at.
    /// \param[in] mode       The mode to use when applying the force/impulse
    void(CARB_ABI* addForceAtPos)(AttachHandle attachHandle,
                                  uint64_t path,
                                  const carb::Float3& force,
                                  const carb::Float3& pos,
                                  ForceModeType::Enum mode);

    /// Applies a torque (or impulse) at the center of mass
    /// \param[in] attachHandle Attach to apply to, from @ref IPhysxSimulation::attachOvstage(),
    ///                         requiring an exact live attachment (no active-attachment sentinel).
    /// \param[in] path		  The body, as an `omni::physics::parse::ObjectKey::handle` value (e.g. from
    ///            @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29, ADR-0018:
    ///            breaking change). A handle is only valid against the Source instance that minted it.
    /// \param[in] force      Torque to add to the body center of mass
    void(CARB_ABI* addTorque)(AttachHandle attachHandle, uint64_t path, const carb::Float3& torque);

    /// Wakes up body on given path
    /// \param[in] attachHandle Attach holding the body, from @ref IPhysxSimulation::attachOvstage(),
    ///                         requiring an exact live attachment (no active-attachment sentinel).
    /// \param[in] path		  The body, as an `omni::physics::parse::ObjectKey::handle` value (e.g. from
    ///            @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29, ADR-0018:
    ///            breaking change). A handle is only valid against the Source instance that minted it.
    void(CARB_ABI* wakeUp)(AttachHandle attachHandle, uint64_t path);

    /// Puts to sleep body on given path
    /// \param[in] attachHandle Attach holding the body, from @ref IPhysxSimulation::attachOvstage(),
    ///                         requiring an exact live attachment (no active-attachment sentinel).
    /// \param[in] path		  The body, as an `omni::physics::parse::ObjectKey::handle` value (e.g. from
    ///            @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29, ADR-0018:
    ///            breaking change). A handle is only valid against the Source instance that minted it.
    void(CARB_ABI* putToSleep)(AttachHandle attachHandle, uint64_t path);

    /// Checks whether a body sleeps
    /// \param[in] attachHandle Attach holding the body, from @ref IPhysxSimulation::attachOvstage(),
    ///                         requiring an exact live attachment (no active-attachment sentinel).
    /// \param[in] path		  The body, as an `omni::physics::parse::ObjectKey::handle` value (e.g. from
    ///            @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29, ADR-0018:
    ///            breaking change). A handle is only valid against the Source instance that minted it.
    /// \return True if body is asleep
    bool(CARB_ABI* isSleeping)(AttachHandle attachHandle, uint64_t path);

    /// Subscribe to physics simulation trigger report events.
    ///
    /// \note A live exact attachment is required. Zero, stale and active-sentinel
    /// handles are rejected. Subscriptions survive reset and retire on detach.
    /// Removal is allowed inside a callback; already admitted callbacks may finish.
    /// New registration is rejected from callbacks or during this owner's pending step.
    ///
    /// \param attachHandle The attach containing the prim with trigger API, from @ref
    /// IPhysxSimulation::attachOvstage(), requiring an exact live attachment (no active-attachment sentinel). Reported
    /// back as TriggerEventData::attachHandle.
    /// \param path The prim containing the trigger API, as an `omni::physics::parse::ObjectKey::handle`
    /// value (e.g. from @ref IPhysx::resolveObjectKey(), or from a prior TriggerEventData's own ObjectKey
    /// fields) -- NOT a legacy SdfPath-bit encoding (2026-08-29, ADR-0018: breaking change, see
    /// TriggerEventData's already-ObjectKey-typed fields). IF it's set to 0 it will report triggers from
    /// all prims. A handle is only valid against the Source instance that minted it: caching one across a
    /// detach/reattach and resubscribing afterwards silently stops matching rather than erroring.
    /// \param onEvent The callback function to be called on trigger report.
    /// \param userData The userData to be passed back in the callback function.
    /// \return Subscription Id to stop receiving notifications (to be used with @ref
    /// IPhysxSimulation::unsubscribePhysicsTriggerReportEvents), or kInvalidSubscriptionId if
    /// attachment identity, callback or execution admission is invalid.
    SubscriptionId(CARB_ABI* subscribePhysicsTriggerReportEvents)(AttachHandle attachHandle,
                                                                  uint64_t path,
                                                                  OnTriggerEventReportEventFn onEvent,
                                                                  void* userData);

    /// Unsubscribes to trigger report events.
    ///
    /// subscriptionId SubscriptionId obtained via @ref IPhysxSimulation::subscribePhysicsTriggerReportEvents.
    void(CARB_ABI* unsubscribePhysicsTriggerReportEvents)(SubscriptionId subscriptionId);

    /// Applies a force (or impulse) defined in the global coordinate frame, acting at a particular
    /// point in global coordinates, to the point instancer body.
    /// \param[in] attachHandle         Attach to apply to, from @ref IPhysxSimulation::attachOvstage(),
    ///                                 requiring an exact live attachment (no active-attachment sentinel).
    /// \param[in] pointInstancerPath   The point instancer, as an `omni::physics::parse::ObjectKey::handle` value
    ///            (e.g. from @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29,
    ///            ADR-0018: breaking change). A handle is only valid against the Source instance that minted it.
    /// \param[in] force                Force / impulse to add, defined in the global frame.
    /// \param[in] pos                  Position in the global frame to add the force at.
    /// \param[in] mode                 The mode to use when applying the force/impulse
    /// \param[in] protoIndex           If protoIndex is 0xffffffff, force will be applied to all instances,
    ///                                 otherwise it will only be applied to the instance at this index.
    void(CARB_ABI* addForceAtPosInstanced)(AttachHandle attachHandle,
                                           uint64_t pointInstancerPath,
                                           const carb::Float3& force,
                                           const carb::Float3& pos,
                                           ForceModeType::Enum mode,
                                           uint32_t protoIndex);

    /// Applies a torque (or impulse) to the point instancer at the center of mass
    /// \param[in] attachHandle         Attach to apply to, from @ref IPhysxSimulation::attachOvstage(),
    ///                                 requiring an exact live attachment (no active-attachment sentinel).
    /// \param[in] pointInstancerPath   The point instancer, as an `omni::physics::parse::ObjectKey::handle` value
    ///            (e.g. from @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29,
    ///            ADR-0018: breaking change). A handle is only valid against the Source instance that minted it.
    /// \param[in] force                Torque to add to the body center of mass
    /// \param[in] protoIndex           If protoIndex is 0xffffffff, torque will be applied to all instances,
    ///                                 otherwise it will only be applied to the instance at this index.
    void(CARB_ABI* addTorqueInstanced)(AttachHandle attachHandle,
                                       uint64_t pointInstancerPath,
                                       const carb::Float3& torque,
                                       uint32_t protoIndex);

    /// Wakes up point instancer body on given path
    /// \param[in] attachHandle         Attach holding the point instancer, from @ref
    ///                                 IPhysxSimulation::attachOvstage(). Reserved selectors are invalid.
    /// \param[in] pointInstancerPath   The point instancer, as an `omni::physics::parse::ObjectKey::handle` value
    ///            (e.g. from @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29,
    ///            ADR-0018: breaking change). A handle is only valid against the Source instance that minted it.
    /// \param[in] protoIndex           If protoIndex is 0xffffffff, all instances will be awakened
    ///                                 otherwise it will only be applied to the instance at this index.
    void(CARB_ABI* wakeUpInstanced)(AttachHandle attachHandle, uint64_t pointInstancerPath, uint32_t protoIndex);

    /// Puts to sleep point instancer body on given path
    /// \param[in] attachHandle         Attach holding the point instancer, from @ref
    ///                                 IPhysxSimulation::attachOvstage(). Reserved selectors are invalid.
    /// \param[in] pointInstancerPath   The point instancer, as an `omni::physics::parse::ObjectKey::handle` value
    ///            (e.g. from @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29,
    ///            ADR-0018: breaking change). A handle is only valid against the Source instance that minted it.
    /// \param[in] protoIndex           If is 0xffffffff, all instances will be put to sleep
    ///                                 otherwise it will only be applied to the instance at this index.
    void(CARB_ABI* putToSleepInstanced)(AttachHandle attachHandle, uint64_t pointInstancerPath, uint32_t protoIndex);

    /// Checks whether a point instancer body sleeps
    /// \param[in] attachHandle         Attach holding the point instancer, from @ref
    ///                                 IPhysxSimulation::attachOvstage(). Reserved selectors are invalid.
    /// \param[in] pointInstancerPath   The point instancer, as an `omni::physics::parse::ObjectKey::handle` value
    ///            (e.g. from @ref IPhysx::resolveObjectKey()) -- NOT a legacy SdfPath-bit encoding (2026-08-29,
    ///            ADR-0018: breaking change). A handle is only valid against the Source instance that minted it.
    /// \param[in] protoIndex           Checks the instance at this index.
    /// \return True if body is asleep
    bool(CARB_ABI* isSleepingInstanced)(AttachHandle attachHandle, uint64_t pointInstancerPath, uint32_t protoIndex);

    /// Return the selected attachment's backing USD stage id, or zero for a
    /// stageless or invalid attachment. Attachment identity is the handle returned
    /// by attachStage/attachOvstage, independent of this developer metadata.
    long(CARB_ABI* getAttachedStage)(AttachHandle attach);

    /// Subscribe to physics simulation contact report events including friction anchors.
    ///
    /// \note The contact buffer data are available for one simulation step.
    /// Requires an idle selected attachment; callback, pending, invalid-owner, or invalid-output calls
    /// return zero without changing outputs. Use callback arguments during event delivery.
    ///
    /// \param onEvent The callback function to be called on contact report.
    /// \param userData The userData to be passed back in the callback function.
    /// \return Subscription Id for release
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    SubscriptionId(CARB_ABI* subscribePhysicsFullContactReportEvents)(AttachHandle attachHandle, OnFullContactReportEventFn onEvent, void* userData);

    /// Unsubscribes to contact report events.
    ///
    /// subscriptionId SubscriptionId obtained via @ref subscribePhysicsContactReportEvents.
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    void(CARB_ABI* unsubscribePhysicsFullContactReportEvents)(AttachHandle attachHandle, SubscriptionId subscriptionId);

    /// Get contact report data for current simulation step directly including friction anchors.
    ///
    /// \note The contact buffer data are available for one simulation step.
    /// Requires an idle selected attachment; callback, pending, invalid-owner, or invalid-output calls
    /// return zero without changing outputs. Use callback arguments during event delivery.
    ///
    /// \param contactEventBuffer Contact event header buffer, contains headers for contacts.
    /// \param contactDataBuffer Contact data, contains contact data for individual headers.
    /// \param numContactData Number of contact data.
    /// \param frictionAnchorDataBuffer Friction anchor data, contains friction anchor data for individual headers.
    /// \param numFrictionAnchorData Number of friction anchor data.
    /// \return Number of contact headers in the contact event buffer
    /// \param[in] attachHandle Exact live attachment handle; active-attachment sentinels are not accepted.
    uint32_t(CARB_ABI* getFullContactReport)(AttachHandle attachHandle, const ContactEventHeader** contactEventBuffer,
                                             const ContactData** contactDataBuffer,
                                             uint32_t& numContactData,
                                             const FrictionAnchor** frictionAnchorDataBuffer,
                                             uint32_t& numFrictionAnchorData);

    /// Attach a consumer-provided ovstage source instead of a USD stage.
    /// The runtime copies the OvstageAttach descriptor and owns its parse/scan
    /// backends. The caller keeps the referenced ovstage instance, dictionary,
    /// and sealed read ordinal alive for the attachment's lifetime.
    /// Initial parsing reads the supplied sealed ordinal.
    /// Returns the new nonzero attachment handle on success, or kNoAttach on
    /// failure. The candidate is not publicly resolvable until loading succeeds.
    AttachHandle(CARB_ABI* attachOvstage)(const void* ovstageAttachPayload, uint64_t readOrdinal,
                                       const PhysxAttachOptions& options);

    /// Pull and apply ovstage change deltas for an explicit, producer-supplied
    /// ordinal range [fromOrdinal, toOrdinal] (ADR-0003 M3). The caller is the
    /// agent that advanced the ovstage ordinals, so it owns the range; this is
    /// the ovstage analogue of the USD change-notice drain. A range read returns
    /// only the attributes that changed in the interval, which are applied to the
    /// running simulation. Ordinals through the latest successfully consumed
    /// ordinal are skipped: a fully consumed range succeeds as a no-op, while an
    /// overlapping range drains only its unread suffix. The attach read ordinal
    /// starts consumed. Only the selected attachment's feed and queues are consumed.
    /// Both endpoints must fit signed int64 and fromOrdinal must not exceed toOrdinal.
    /// Invalid ranges fail before consuming any changes; correcting the range remains possible.
    /// \param[in] attach Exact live attachment; zero, active and stale handles fail.
    /// \return True if the range was drained (false if no ovstage feed or the
    ///         range could not be served → caller should re-attach).
    bool(CARB_ABI* updateFromOvStage)(AttachHandle attach, uint64_t fromOrdinal, uint64_t toOrdinal);

    /// Clone the environment subtree at \p sourcePath into \p numTargets copies via the PhysX SDK
    /// replicator (binary serialization) -- the path that forms real articulations. Source-agnostic:
    /// \p sourcePath and \p targetPaths are path strings, so no USD type crosses the ABI (the runtime
    /// resolves them against the attached source). Each copy is created at the caller-supplied
    /// \p targetPaths[i] (so callers control naming, e.g. `/World/envs/env*` for the tensor-binding
    /// pattern) -- there is no USD authoring; the clones exist as runtime physics only.
    ///
    /// Placement: \p anchorTransforms is a per-clone pose array, `[numTargets * 7]` floats (px,py,pz,
    /// qx,qy,qz,qw -- position + imaginary-first quaternion). `anchorTransforms[i]` is the absolute
    /// world pose of the exact target subtree root at `targetPaths[i]`, not that path's parent.
    /// Descendants keep their poses relative to the source subtree root (targetObjectWorld =
    /// `anchorTransforms[i] * inverse(sourceRootWorld) * sourceObjectWorld`). Pass null to co-locate
    /// every copy on the source pose.
    ///
    /// env-ids: \p useEnvIds is an optional pass-through to the replicator's env-id
    /// cross-environment collision filtering (engages only under GPU dynamics + GPU broadphase).
    /// \p envIds optionally supplies the LOGICAL environment id per target (`[numTargets]`): copy i
    /// receives runtime env id `envIds[i] + 1` (0 stays the source's), so the same caller id yields
    /// the same runtime id in every call -- required when one logical environment is assembled from
    /// several clone calls (e.g. a ClonePlan cloning one source row at a time), where positional
    /// numbering would put same-environment objects on different ids and silently stop their
    /// contacts. Pass null for positional numbering (each batch gets fresh ids past the previous
    /// batches'). Each id must be `< 0x00FFFFFF` (PhysX supports at most 1<<24 environments and
    /// the runtime id is `envIds[i] + 1`); out-of-range ids fail the call rather than silently
    /// losing isolation (0xFFFFFFFE would land on the collide-with-all id, 0xFFFFFFFF would wrap
    /// to the source's id 0).
    ///
    /// Targets must be disjoint, unpopulated paths: a target already carrying parsed physics, or
    /// one that equals / is an ancestor or descendant of an earlier successful clone target on
    /// this attach (runtime clones author no USD prim, so they are tracked per attach), fails the
    /// call -- cloning there would stack duplicate live actors on one path.
    ///
    /// \param[in] attach Exact live attachment whose source, scenes and target records are used.
    /// Zero, active and stale handles fail without creating objects. \return True on success.
    bool(CARB_ABI* cloneEnvironments)(AttachHandle attach, const char* sourcePath, const char* const* targetPaths,
                                      uint32_t numTargets, const float* anchorTransforms,
                                      const uint32_t* envIds, bool useEnvIds);

    /// Start a late OmniPVD recording on the shared runtime.
    /// For FILE transport (0), target is a UTF-8 file or directory path.
    /// Returns eBusy while runtime work is pending or from a runtime callback.
    OmniPvdRecordingResult(CARB_ABI* startOmniPvdRecording)(
        uint32_t transport, const char* target, uint16_t tcpPort, uint32_t tcpTimeoutMs);

    /// Stop and finalize the active OmniPVD recording.
    /// Returns eBusy while runtime work is pending or from a runtime callback.
    OmniPvdRecordingResult(CARB_ABI* stopOmniPvdRecording)();

    /// Query recording or discovery session status. Failure leaves the output untouched.
    /// Returns eBusy while runtime work is pending or from a runtime callback.
    RuntimeResult(CARB_ABI* getOmniPvdRecordingStatus)(bool* recording);

    /// Start with a copied native capture policy. Null preserves unrestricted capture.
    /// Appended to the owner-built table; existing callback offsets are unchanged.
    /// Returns eBusy while runtime work is pending or from a runtime callback.
    OmniPvdRecordingResult(CARB_ABI* startOmniPvdRecordingWithFilter)(
        uint32_t transport, const char* target, uint16_t tcpPort, uint32_t tcpTimeoutMs,
        const ::physx::PxOmniPvdFilterDesc* capture);

    /// Start with a recording owner for receiver request admission.
    /// Appended separately so the local capture callback retains its signature.
    /// Returns eBusy while runtime work is pending or from a runtime callback.
    OmniPvdRecordingResult(CARB_ABI* startOmniPvdRecordingWithFilterOwner)(
        uint32_t transport, const char* target, uint16_t tcpPort, uint32_t tcpTimeoutMs,
        const ::physx::PxOmniPvdFilterDesc* capture, AttachHandle selectionOwner);

    /// Buffer one complete receiver request or a terminal transport error.
    /// The transport poll is bounded and nonblocking; concurrent callers serialize on
    /// the native writer lock. Does not take owner admission.
    bool(CARB_ABI* hasPendingOmniPvdCaptureRequest)(AttachHandle attach);

    /// Apply buffered work after the frontend drains all owners and excludes
    /// dispatch/attachment transitions. Busy preserves the buffered request.
    RuntimeResult(CARB_ABI* processOmniPvdCaptureRequests)(AttachHandle attach);

    /// Open TCP discovery bounded to one live attachment before emitting its catalog.
    /// The session remains active while waiting for a receiver recording selection.
    /// Returns eBusy while runtime work is pending or from a runtime callback.
    OmniPvdRecordingResult(CARB_ABI* startOmniPvdDiscoveryWithFilterOwner)(
        const char* target, uint16_t tcpPort, uint32_t tcpTimeoutMs,
        const ::physx::PxOmniPvdFilterDesc* scope, AttachHandle selectionOwner);
};


} // namespace physx
} // namespace omni
