// SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// @implements REQ-NATIVE-INTERACTION-001
// @covers AC-5 AC-6

// @implements REQ-EVENT-QUEUE-001
// @covers AC-2

// @implements REQ-VEHICLE-CONTROL-001
// @covers AC-2 AC-3

// @implements REQ-READ-VEHICLE-001
// @covers AC-9

// @implements REQ-ATTACH-SERVICES-001
// @covers AC-3

// @implements REQ-ATTACH-LIFETIME-001
// @covers AC-3

// @implements REQ-ATTACH-RESOLVE-001
// @covers AC-4

// @implements REQ-CACHE-ATTACH-001
// @covers AC-3

/**
 * @implements REQ-SIM-MULTISCENE-001
 * @covers AC-1 AC-2
 *
 * @implements REQ-SIM-ACTIVEACTOR-001
 * @covers AC-2 AC-3
 *
 * @implements REQ-SIM-DIAGNOSTICS-001
 * @covers AC-1
 *
 * @implements REQ-SIM-GPU-ERROR-001
 * @covers AC-1
 *
 * @implements REQ-READ-SDF-001
 * @covers AC-7
 */

#include "PhysXSettings.h"
#include "PhysXScene.h"
#include "NativeInteractionStep.h"
#include "OvxPhysicsShared.h"
#include "PhysXDefines.h"
#include "Setup.h"
#include "OmniPhysX.h"
#include "ContactReport.h"
#include "Trigger.h"
#include "PhysXTools.h"
#include "usdLoad/LoadUsd.h"
#include "usdLoad/Material.h"
#include "usdLoad/AttachedStage.h"
#include "PhysXSimulationCallbacks.h"
#include "PhysXFoundation.h"

#include "internal/InternalParticle.h"
#include "PhysXDebugVisualization.h"

#include <omni/physx/TriggerEvent.h>

#include <utils/SplinesCurve.h>
#include <utils/Profile.h>

#include <PxPhysicsAPI.h>
#include "gpu/PxPhysicsGpu.h"

#include <carb/profiler/Profile.h>
#include <common/utilities/MemoryMacros.h>
#include <carb/tasking/TaskingTypes.h>
#include <carb/tasking/TaskingUtils.h>

#include <deformables/PhysXDeformablePost.h>

using namespace carb;
using namespace ::physx;
using namespace omni::physx::usdparser;
using namespace omni::physx::internal;
using namespace carb::tasking;

OMNI_LOG_DECLARE_CHANNEL(kSceneMultiGPULogChannel)

namespace omni
{
namespace physx
{

static PxFilterFlags OmniFilterShader(PxFilterObjectAttributes attributes0,
    PxFilterData filterData0,
    PxFilterObjectAttributes attributes1,
    PxFilterData filterData1,
    PxPairFlags& pairFlags,
    const void* constantBlock,
    PxU32 constantBlockSize)
{
    pairFlags = PxPairFlag::eCONTACT_DEFAULT | PxPairFlag::eDETECT_CCD_CONTACT;

    // if (usesCCD())
    //    pairFlags |= PxPairFlag::eDETECT_CCD_CONTACT | PxPairFlag::eNOTIFY_TOUCH_CCD;

    // let triggers through
    if (PxFilterObjectIsTrigger(attributes0) || PxFilterObjectIsTrigger(attributes1))
    {
        pairFlags = PxPairFlag::eTRIGGER_DEFAULT;
        return PxFilterFlags();
    }

    const PhysXScene* scene = *(const PhysXScene**)constantBlock;
    const PhysXSetup& physxSetup = OmniPhysX::getInstance().getPhysXSetup();

    if (filterData0.word2 && filterData1.word2)
    {
        const Pair<uint32_t> groupPair(filterData0.word2, filterData1.word2);
        CollisionGroupsPairsSet::const_iterator it = scene->getAttachedStage().getCollisionGroupFilteredPairs().find(groupPair);
        if (!scene->isInvertedCollisionGroupFilter())
        {
            if (it != scene->getAttachedStage().getCollisionGroupFilteredPairs().end())
                return PxFilterFlag::eKILL;
        }
        else
        {
            if (it == scene->getAttachedStage().getCollisionGroupFilteredPairs().end())
                return PxFilterFlag::eKILL;
        }
    }

    // Contact modify flags stored in word3
    if (filterData0.word3 & CONTACT_MODIFY_SURFACE_VELOCITY || filterData1.word3 & CONTACT_MODIFY_SURFACE_VELOCITY)
    {
        pairFlags = pairFlags | PxPairFlag::eMODIFY_CONTACTS;
    }

    // Contact solve flags stored in word3
    if (filterData0.word3 & CONTACT_SOLVE_DISABLE || filterData1.word3 & CONTACT_SOLVE_DISABLE)
    {
        return PxFilterFlag::eCALLBACK;
    }

    // filtered pairs stored in word1
    if (filterData0.word1 && filterData1.word1)
    {
        const Pair<uint32_t> filterPair(filterData0.word1, filterData1.word1);
        FilteredPairsSet::const_iterator it = scene->getAttachedStage().getFilteredPairs().find(filterPair);
        if (it != scene->getAttachedStage().getFilteredPairs().end())
            return PxFilterFlag::eKILL;
    }

    if (!scene->getContactReport()->empty())
    {
        return PxFilterFlag::eCALLBACK;
    }

    return PxFilterFlag::eDEFAULT;
}

PxFilterFlags OmniFilterCallback::pairFound(PxU32 pairID,
        PxFilterObjectAttributes attributes0, PxFilterData filterData0, const PxActor* a0, const PxShape* s0,
        PxFilterObjectAttributes attributes1, PxFilterData filterData1, const PxActor* a1, const PxShape* s1,
        PxPairFlags& pairFlags)
{
    return pairFound(PxU64(pairID), attributes0, filterData0, a0, s0, attributes1, filterData1, a1, s1, pairFlags);
}

PxFilterFlags OmniFilterCallback::pairFound(PxU64 pairID,
        PxFilterObjectAttributes attributes0, PxFilterData filterData0, const PxActor* a0, const PxShape* s0,
        PxFilterObjectAttributes attributes1, PxFilterData filterData1, const PxActor* a1, const PxShape* s1,
        PxPairFlags& pairFlags)
{
    const PhysXSetup& physxSetup = mOmniPhysX->getPhysXSetup();

    // Check for invalid PxActors
    auto type0 = a0->getConcreteType();
    auto type1 = a1->getConcreteType();
    if (type0 == 0xFFFF || type1 == 0xFFFF)
        return PxFilterFlags();

    // Handle special condition for particle system because it does not have a valid PxShape
    if (a0->getType() == PxActorType::ePBD_PARTICLESYSTEM || a1->getType() == PxActorType::ePBD_PARTICLESYSTEM)
        return PxFilterFlags();

    if (s0->getFlags() & PxShapeFlag::eTRIGGER_SHAPE || s1->getFlags() & PxShapeFlag::eTRIGGER_SHAPE)
        pairFlags = PxPairFlag::eTRIGGER_DEFAULT;

    if (filterData0.word3 & CONTACT_SOLVE_DISABLE || filterData1.word3 & CONTACT_SOLVE_DISABLE)
    {
        pairFlags &= ~PxPairFlag::eSOLVE_CONTACT;
    }

    if (mContactReport->checkPair(a0, a1))
    {
        const bool kinematic0 = PxFilterObjectIsKinematic(attributes0);
        const bool kinematic1 = PxFilterObjectIsKinematic(attributes1);
        const bool static0 = ::physx::PxGetFilterObjectType(attributes0) == ::physx::PxFilterObjectType::eRIGID_STATIC;
        const bool static1 = ::physx::PxGetFilterObjectType(attributes1) == ::physx::PxFilterObjectType::eRIGID_STATIC;

        pairFlags = pairFlags | PxPairFlag::eNOTIFY_TOUCH_LOST
            | PxPairFlag::eNOTIFY_TOUCH_FOUND
            | PxPairFlag::eNOTIFY_TOUCH_PERSISTS
            | PxPairFlag::eNOTIFY_CONTACT_POINTS;

        if ((kinematic0 || static0) && (kinematic1 || static1))
        {
            pairFlags &= ~PxPairFlag::eSOLVE_CONTACT;
            pairFlags |= PxPairFlag::eDETECT_DISCRETE_CONTACT;
        }
        return PxFilterFlags();
    }

    return PxFilterFlags();
}



void OmniContactReportCallback::onConstraintBreak(PxConstraintInfo* constraints, PxU32 count)
{
    for (PxU32 i = 0; i < count; i++)
    {
        PxJoint* joint = reinterpret_cast<PxJoint*>(constraints[i].externalReference);
        if (joint)
        {
            mContactReport->reportJointBreak(joint);
        }
    }

}

void OmniContactReportCallback::onWake(PxActor** actors, PxU32 count)
{
}

void OmniContactReportCallback::onSleep(PxActor** actors, PxU32 count)
{
}

bool OmniContactReportCallback::isFilteredEvent(const ::physx::PxShape* s0, const ::physx::PxShape* s1)
{
    const PhysXSetup& physxSetup = mOmniPhysX->getPhysXSetup();

    const PxFilterData filterData0 = s0->getSimulationFilterData();
    const PxFilterData filterData1 = s1->getSimulationFilterData();

    if (filterData0.word2 && filterData1.word2)
    {
        const Pair<uint32_t> groupPair(filterData0.word2, filterData1.word2);
        CollisionGroupsPairsSet::const_iterator it = mPhysXScene->getAttachedStage().getCollisionGroupFilteredPairs().find(groupPair);
        if (!mPhysXScene->isInvertedCollisionGroupFilter())
        {
            if (it != mPhysXScene->getAttachedStage().getCollisionGroupFilteredPairs().end())
                return true;
        }
        else
        {
            if (it == mPhysXScene->getAttachedStage().getCollisionGroupFilteredPairs().end())
                return true;
        }
    }

    if (filterData0.word1 && filterData1.word1)
    {
        const Pair<uint32_t> filterPair(filterData0.word1, filterData1.word1);
        FilteredPairsSet::const_iterator it = mPhysXScene->getAttachedStage().getFilteredPairs().find(filterPair);
        if (it != mPhysXScene->getAttachedStage().getFilteredPairs().end())
            return true;
    }

    return false;
}

void OmniContactReportCallback::onTrigger(PxTriggerPair* pairs, PxU32 count)
{
    while (count--)
    {
        const PxTriggerPair& current = *pairs++;
        if (current.flags & PxTriggerPairFlag::eREMOVED_SHAPE_TRIGGER)
            continue;
        if (current.flags & PxTriggerPairFlag::eREMOVED_SHAPE_OTHER)
        {
            mOmniPhysX->getTriggerManager()->bufferTriggerEvent(mPhysXScene->getAttachedStage(), current.triggerShape, current.otherShape, TriggerEventType::eTRIGGER_ON_LEAVE);
            continue;
        }
        if (!current.triggerShape || !current.otherShape)
        {
            CARB_ASSERT(!current.triggerShape || !current.otherShape);
            continue;
        }

        if (current.status & PxPairFlag::eNOTIFY_TOUCH_FOUND && !isFilteredEvent(current.triggerShape, current.otherShape))
            mOmniPhysX->getTriggerManager()->bufferTriggerEvent(mPhysXScene->getAttachedStage(), current.triggerShape, current.otherShape, TriggerEventType::eTRIGGER_ON_ENTER,
                uint64_t(current.triggerActor->userData), uint64_t(current.otherActor->userData));
        if (current.status & PxPairFlag::eNOTIFY_TOUCH_LOST && !isFilteredEvent(current.triggerShape, current.otherShape))
            mOmniPhysX->getTriggerManager()->bufferTriggerEvent(mPhysXScene->getAttachedStage(), current.triggerShape, current.otherShape, TriggerEventType::eTRIGGER_ON_LEAVE,
                uint64_t(current.triggerActor->userData), uint64_t(current.otherActor->userData));
    }
}

void OmniContactReportCallback::onAdvance(const PxRigidBody* const* bodyBuffer, const PxTransform* poseBuffer, const PxU32 count)
{
}

static const PxMaterial* resolveContactMaterial(PxShape* shape, PxU32 internalFaceIndex)
{
    // GPU mesh-mesh contact reduction does not preserve triangle provenance, so
    // extractContacts() reports an unknown face index for both shapes. Avoid
    // asking an ordinary triangle mesh to resolve that sentinel: the SDK warns
    // and returns null. A single-material mesh is unambiguous, but selecting a
    // material for a multi-material mesh would be incorrect.
    if (internalFaceIndex == UNKNOWN_FACE_ID &&
        shape->getGeometry().getType() == PxGeometryType::eTRIANGLEMESH)
    {
        if (shape->getNbMaterials() != 1)
            return nullptr;

        PxMaterial* material = nullptr;
        return shape->getMaterials(&material, 1) == 1 ? material : nullptr;
    }

    PxBaseMaterial* baseMaterial = shape->getMaterialFromInternalFaceIndex(internalFaceIndex);
    PX_ASSERT(!baseMaterial || baseMaterial->getConcreteType() == PxConcreteType::eMATERIAL);
    return baseMaterial ? baseMaterial->is<PxMaterial>() : nullptr;
}

void OmniContactReportCallback::onContact(const PxContactPairHeader& pairHeader, const PxContactPair* pairsIn, PxU32 countIn)
{
    if (mPhysXScene->getAttachedStage().getCachedSettings().disableContactProcessing)
        return;

    PxU32 count = countIn;
    const PxContactPair* pairs = pairsIn;
    float forceSum = 0;
    PxU32 contactCountSum = 0;

    while (count--)
    {
        const PxContactPair& current = *pairs++;

        if (current.flags & PxContactPairFlag::eREMOVED_SHAPE_0 || current.flags & PxContactPairFlag::eREMOVED_SHAPE_1)
        {
            mContactReport->reportContactShapeRemoved(pairHeader.actors[0], current.shapes[0], pairHeader.actors[1], current.shapes[1], current.flags);
            continue;
        }

        PxU32 contactCount = current.contactCount;
        contactCountSum += contactCount;

        if (contactCount && current.contactImpulses)
        {
            for (PxU32 j = 0; j < contactCount; j++)
            {
                forceSum += current.contactImpulses[j];
            }
        }
    }
    forceSum /= mStepSize;

    if (pairHeader.flags & PxContactPairHeaderFlag::eREMOVED_ACTOR_0 || pairHeader.flags & PxContactPairHeaderFlag::eREMOVED_ACTOR_1)
        return;

    const bool kinematic0 = (pairHeader.actors[0]->getType() == PxActorType::eRIGID_DYNAMIC) && ((PxRigidDynamic*)pairHeader.actors[0])->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC;
    const bool kinematic1 = (pairHeader.actors[1]->getType() == PxActorType::eRIGID_DYNAMIC) && ((PxRigidDynamic*)pairHeader.actors[1])->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC;

    const bool static0 = pairHeader.actors[0]->getType() == PxActorType::eRIGID_STATIC;
    const bool static1 = pairHeader.actors[1]->getType() == PxActorType::eRIGID_STATIC;

    bool kinematicReport = false;
    if ((kinematic0 || static0) && (kinematic1 || static1))
    {
        kinematicReport = true;
    }

    if (!kinematicReport && contactCountSum > 0)
    {
        if (!mContactReport->checkThreshold(pairHeader.actors[0], pairHeader.actors[1], forceSum))
            return;
    }

    count = countIn;
    pairs = pairsIn;
    while (count--)
    {
        const PxContactPair& current = *pairs++;

        if (current.flags & PxContactPairFlag::eREMOVED_SHAPE_0 || current.flags & PxContactPairFlag::eREMOVED_SHAPE_1)
        {
            continue;
        }

        const PxU32 contactCount = current.contactCount;

        std::vector<PxContactPairFrictionAnchor> frictionAnchors;
        if (current.patchCount && current.contactPatches && current.frictionPatches)
        {
            const PxU32 maxNumAnchors = current.patchCount * PxFrictionPatch::MAX_ANCHOR_COUNT;            
            frictionAnchors.resize(maxNumAnchors);
            const PxU32 actualNumAnchors = current.extractFrictionAnchors(&frictionAnchors[0], maxNumAnchors);
            if (actualNumAnchors)
                frictionAnchors.resize(actualNumAnchors);
            else
                frictionAnchors.clear();
        }

        if (current.events & PxPairFlag::eNOTIFY_TOUCH_FOUND)
            mContactReport->reportContact(pairHeader.actors[0], current.shapes[0], pairHeader.actors[1], current.shapes[1], eContactFound, contactCount, frictionAnchors);
        else if (current.events & PxPairFlag::eNOTIFY_TOUCH_LOST)
            mContactReport->reportContact(pairHeader.actors[0], current.shapes[0], pairHeader.actors[1], current.shapes[1], eContactLost, contactCount, frictionAnchors);
        else if (current.events & PxPairFlag::eNOTIFY_TOUCH_PERSISTS)
            mContactReport->reportContact(pairHeader.actors[0], current.shapes[0], pairHeader.actors[1], current.shapes[1], eContactPersists, contactCount, frictionAnchors);

        if (contactCount && current.contactPatches && current.contactPoints)
        {
            std::vector<PxContactPairPoint> contactPoints;
            contactPoints.resize(contactCount);
            current.extractContacts(&contactPoints[0], contactCount);

            internal::FaceIndexResolve indexResolve0(current.shapes[0]);
            internal::FaceIndexResolve indexResolve1(current.shapes[1]);

            for (PxU32 j = 0; j < contactCount; j++)
            {
                const uint32_t faceIndex0 = indexResolve0.resolveFaceIndex(contactPoints[j].internalFaceIndex0);
                const uint32_t faceIndex1 = indexResolve1.resolveFaceIndex(contactPoints[j].internalFaceIndex1);

                const PxMaterial* material0 =
                    resolveContactMaterial(current.shapes[0], contactPoints[j].internalFaceIndex0);
                const PxMaterial* material1 =
                    resolveContactMaterial(current.shapes[1], contactPoints[j].internalFaceIndex1);

                mContactReport->reportContactPoint(mPhysXScene, contactPoints[j].position, contactPoints[j].normal, contactPoints[j].impulse, contactPoints[j].separation, faceIndex0, faceIndex1, material0, material1);
            }
        }
    }
}

bool getSurfaceVelocities(internal::InternalPhysXDatabase& db,
                          const PxRigidActor& actor,
                          const PxRigidActor& dynamicBody,
                          const PxContactSet& contacts,
                          std::vector<PxVec3>& linearVelocities,
                          PxVec3& angularVelocity,
                          PxTransform& angularVelocityPivot)
{
    const size_t index = size_t(actor.userData);
    if (index < db.getRecords().size() && contacts.size() > 0)
    {
        const internal::InternalActor* intActor = (const internal::InternalActor*)db.getRecords()[index].mInternalPtr;
        if (intActor->mSplinesCurve)
        {
            CARB_PROFILE_ZONE(0, "ContactModify::splineEvaluation");
            ITasking* tasking = carb::getCachedInterface<ITasking>();
            // First transform the point to the spline local space
            const PxTransform splineWorldPose = actor.getGlobalPose() * intActor->mSplineLocalSpace;          
                angularVelocity = PxVec3(0.0f, 0.0f, 0.0f);
            angularVelocityPivot = PxTransform(PxIdentity);

            const internal::InternalActor* intActor = (const internal::InternalActor*)db.getRecords()[index].mInternalPtr;

            auto&& computeFunc = [splineWorldPose, contacts, intActor, &linearVelocities](size_t index)
            {
                const PxVec3 contactPoint = contacts.getPoint(PxU32(index));
                const PxVec3 localPoint = splineWorldPose.transformInv(contactPoint);

                PxVec3 pointOnCurve;
                PxVec3 tangent;
                PxVec3 curvaturePoint;
                const bool retVal =
                    intActor->mSplinesCurve->getClosestPoint(localPoint, pointOnCurve, tangent, curvaturePoint);

                if (retVal)
                {
                    // Check if we have valid curvature (not a straight line)
                    const bool hasCurvature = (curvaturePoint.x != FLT_MAX);

                    float radiusScale = 1.0f;

                    if (hasCurvature)
                    {
                        const PxVec3 worldPointOnCurve = splineWorldPose.transform(pointOnCurve);
                        const PxVec3 worldCurvaturePoint = splineWorldPose.transform(curvaturePoint);


                        const PxVec3 contactNormal = contacts.getNormal(PxU32(index));

                        // Project curvature point onto the plane defined by contact normal and contact point
                        // Plane projection formula: P_projected = P - N * dot(P - Q, N)
                        const PxVec3 curvatureToContact = worldCurvaturePoint - contactPoint;
                        const float distanceToPlane = curvatureToContact.dot(contactNormal);
                        const PxVec3 projectedCurvaturePoint = worldCurvaturePoint - contactNormal *
                        distanceToPlane;

                        // Project world point on curve onto the same plane
                        const PxVec3 curvePointToContact = worldPointOnCurve - contactPoint;
                        const float curvePointDistanceToPlane = curvePointToContact.dot(contactNormal);
                        const PxVec3 projectedWorldPointOnCurve =
                            worldPointOnCurve - contactNormal * curvePointDistanceToPlane;

                        const PxVec3 radiusVector = projectedWorldPointOnCurve - projectedCurvaturePoint;
                        const float radiusMagnitude = radiusVector.magnitude();

                        const PxVec3 contactVector = contactPoint - projectedCurvaturePoint;
                        const float contactRadiusMagnitude = contactVector.magnitude();

                        if (radiusMagnitude > 1e-5)
                        {
                            radiusScale = contactRadiusMagnitude / radiusMagnitude;
                        }
                    }

                    {
                        linearVelocities[index] = splineWorldPose.rotate(tangent);
                        linearVelocities[index].normalize();
                        linearVelocities[index] *= intActor->mSplinesSurfaceVelocityMagnitude * radiusScale;
                    }
                }
                else
                {
                    linearVelocities[index] = PxVec3(0.0f, 0.0f, 0.0f);
                }
            };

            {
                tasking->parallelFor(size_t(0), size_t(contacts.size()), computeFunc);
            }

            if (db.getDebugDrawFlags() & InternalDebugDrawFlags::eDEBUG_DRAW_SPLINES)
            {
                ::physx::PxRenderBuffer& debugRenderBuffer = db.getDebugRenderBuffer();
                for (PxU32 i = 0; i < contacts.size(); ++i)
                {                    
                    debugRenderBuffer.addLine(PxDebugLine(contacts.getPoint(i), contacts.getPoint(i) + linearVelocities[i],
                                                          ::physx::PxDebugColor::eARGB_YELLOW));
                }
            }
        }
        else
        {
            if (intActor->mSurfaceVelocityLocalSpace)
            {
                PxQuat q = actor.getGlobalPose().q;
                angularVelocity = q.rotate(intActor->mSurfaceAngularVelocity);
                const PxVec3 linearVelocity = q.rotate(intActor->mSurfaceVelocity);
                for (PxU32 i = 0; i < contacts.size(); ++i)
                {
                    linearVelocities[i] = linearVelocity;
                }                
            }
            else
            {
                angularVelocity = intActor->mSurfaceAngularVelocity;
                const PxVec3 linearVelocity = intActor->mSurfaceVelocity;
                for (PxU32 i = 0; i < contacts.size(); ++i)
                {
                    linearVelocities[i] = linearVelocity;
                }
            }
            angularVelocityPivot = intActor->mSurfaceAngularVelocityPivot;
        }
        return true;
    }
    else
    {
        return false;
    }
}

void applyTargetVelocity(PxContactSet& contacts, const std::vector<PxVec3>& linearVelocities, const PxVec3& surfaceAngularVelocity, const PxTransform& surfaceAngularVelocityPivot)
{
    for (PxU32 i = 0; i < contacts.size(); ++i)
    {
        const PxVec3 distanceFromPivot = contacts.getPoint(i) - surfaceAngularVelocityPivot.p;
        const PxVec3 pivot = surfaceAngularVelocityPivot.p;
        const PxVec3 radius = contacts.getPoint(i) - pivot;
        const PxVec3 tangentVelocity = surfaceAngularVelocity.cross(radius);
        const PxVec3 compoundVelocity = linearVelocities[i] + tangentVelocity;
        contacts.setTargetVelocity(i, compoundVelocity);
    }
}

void computeContactsSurfaceVelocities(internal::InternalPhysXDatabase& db,
                                      const PxRigidActor& actor,
                                      const PxRigidActor& dynamicBody,
                                      PxContactSet& contacts)
{
    std::vector<PxVec3> linearVelocities;
    linearVelocities.resize(contacts.size());
    PxVec3 surfaceAngularVelocity;  
    PxTransform surfaceAngularVelocityPivot;
    if (getSurfaceVelocities(db, actor, dynamicBody, contacts, linearVelocities, surfaceAngularVelocity, surfaceAngularVelocityPivot))
    {
        applyTargetVelocity(contacts, linearVelocities, surfaceAngularVelocity, surfaceAngularVelocityPivot);
    }
}

void computeContactsSurfaceVelocitiesBoth(internal::InternalPhysXDatabase& db,
                                      const PxRigidActor& actor0,
                                      const PxRigidActor& actor1,
                                      PxContactSet& contacts)
{
    std::vector<PxVec3> linearVelocity0;
    linearVelocity0.resize(contacts.size());
    PxVec3 surfaceAngularVelocity0;
    PxTransform surfaceAngularVelocityPivot0;
    const bool velocity0Valid = getSurfaceVelocities(
        db, actor0, actor1, contacts, linearVelocity0, surfaceAngularVelocity0, surfaceAngularVelocityPivot0);

    std::vector<PxVec3> linearVelocity1;
    linearVelocity1.resize(contacts.size());
    PxVec3 surfaceAngularVelocity1;
    PxTransform surfaceAngularVelocityPivot1;
    const bool velocity1Valid = getSurfaceVelocities(
        db, actor1, actor0, contacts, linearVelocity1, surfaceAngularVelocity1, surfaceAngularVelocityPivot1);
    if (velocity0Valid && velocity1Valid)
    {
        for (PxU32 i = 0; i < contacts.size(); ++i)
        {
            const PxVec3 distanceFromPivot0 = contacts.getPoint(i) - surfaceAngularVelocityPivot0.p;
            const PxVec3 pivot0 = surfaceAngularVelocityPivot0.p;
            const PxVec3 radius0 = contacts.getPoint(i) - pivot0;
            const PxVec3 tangentVelocity0 = surfaceAngularVelocity0.cross(radius0);

            const PxVec3 distanceFromPivot1 = contacts.getPoint(i) - surfaceAngularVelocityPivot1.p;
            const PxVec3 pivot1 = surfaceAngularVelocityPivot1.p;
            const PxVec3 radius1 = contacts.getPoint(i) - pivot1;
            const PxVec3 tangentVelocity1 = surfaceAngularVelocity1.cross(radius1);

            const PxVec3 compoundVelocity = linearVelocity0[i] + linearVelocity1[i] + tangentVelocity0 + tangentVelocity1;
            contacts.setTargetVelocity(i, compoundVelocity);
        }
    }
    else if (velocity0Valid)
    {
        applyTargetVelocity(contacts, linearVelocity0, surfaceAngularVelocity0, surfaceAngularVelocityPivot0);
    }
    else if (velocity1Valid)
    {
        applyTargetVelocity(contacts, linearVelocity1, surfaceAngularVelocity1, surfaceAngularVelocityPivot1);
    }
}


void OmniContactReportCallback::onContactModify(PxContactModifyPair* pairs, PxU32 count)
{
    for (PxU32 i = 0; i < count; i++)
    {
        PxContactModifyPair& pair = pairs[i];
        const bool s0 = (pair.shape[0]->getSimulationFilterData().word3 & CONTACT_MODIFY_SURFACE_VELOCITY) != 0;
        const bool s1 = (pair.shape[1]->getSimulationFilterData().word3 & CONTACT_MODIFY_SURFACE_VELOCITY) != 0;
        if (s0 && s1)
        {
            computeContactsSurfaceVelocitiesBoth(mPhysXScene->getAttachedStage().getInternalPhysXDatabase(), * pair.actor[0], * pair.actor[1], pair.contacts);
        }
        else if (s0)
        {
            computeContactsSurfaceVelocities(mPhysXScene->getAttachedStage().getInternalPhysXDatabase(), * pair.actor[0], * pair.actor[1], pair.contacts);
        }
        else if (s1)
        {
            computeContactsSurfaceVelocities(mPhysXScene->getAttachedStage().getInternalPhysXDatabase(), * pair.actor[1], * pair.actor[0], pair.contacts);
        }
    }
}

class VehicleUpdateTask : public ::physx::PxLightCpuTask
{
public:
    VehicleUpdateTask()
    {
    }

    virtual ~VehicleUpdateTask()
    {
    }

    void init(std::atomic<int32_t>& vehicleProcessingIndex, InternalScene& internalScene,
        const float& stepSize)
    {
        mVehicleProcessingIndex = &vehicleProcessingIndex;
        mInternalScene = &internalScene;
        mStepSize = &stepSize;
    }

    virtual void run()
    {
        CARB_PROFILE_ZONE(0, "PhysXVehicleUpdateTask");

        const uint32_t enabledVehicleCount = mInternalScene->mEnabledVehicleCount;
        CARB_ASSERT(enabledVehicleCount > 0);  // else the task should not run

        uint32_t vehicleIndex = (*mVehicleProcessingIndex)++;
        if (vehicleIndex < enabledVehicleCount)
        {
            OmniPhysX& omniPhysX = OmniPhysX::getInstance();
            PhysXSetup& physxSetup = omniPhysX.getPhysXSetup();
            InternalVehicle** vehicles = mInternalScene->mVehicles.data();
            const InternalVehicleContext& internalContext = mInternalScene->getVehicleContext();
            ::physx::PxVehiclePhysXSimulationContext simContext = internalContext.getContext();

            do
            {
                InternalVehicle* vehicle = vehicles[vehicleIndex];
                PhysXActorVehicleBase* physxVehicle = vehicle->mPhysXVehicle;

                PhysXStepper::customizeVehicleSimulationContext(simContext,
                    *physxVehicle, physxSetup);

                physxVehicle->simulate(*mStepSize, simContext);

                vehicleIndex = (*mVehicleProcessingIndex)++;
            }
            while (vehicleIndex < enabledVehicleCount);
        }
    }

    virtual const char* getName() const
    {
        return "PhysXVehicleUpdate";
    }

private:
    std::atomic<int32_t>* mVehicleProcessingIndex;
    InternalScene* mInternalScene;
    const float* mStepSize;
};

PhysXStepper::PhysXStepper() : mComplete(true), mNbSubsteps(0), mStepSize(0.f), mPhysXScene(nullptr), mUpdateVelocities(true),
    mForceAsync(false), mSendStepping(false), mVehicleUpdateSyncTask(mVehicleSync), mSkipSimulation(false)
{
}

PhysXStepper::~PhysXStepper()
{
    waitForCompletion(false);

    for (size_t i = 0; i < mVehicleUpdateTasks.size(); i++)
    {
        mVehicleUpdateTasks[i]->~VehicleUpdateTask();
        ICE_FREE_BASIC(mVehicleUpdateTasks[i]);
    }
    mVehicleUpdateTasks.clear();
};

void PhysXStepper::customizeVehicleSimulationContext(::physx::PxVehiclePhysXSimulationContext& context,
    const PhysXActorVehicleBase& vehicle, PhysXSetup& physxSetup)
{
    if (vehicle.getRoadGeometryQueryType() == ::physx::PxVehiclePhysXRoadGeometryQueryType::eSWEEP)
    {
        // to ensure the code further below stays valid
        static_assert(::physx::PxVehicleAxes::ePosX == 0, "");
        static_assert(::physx::PxVehicleAxes::eNegX == 1, "");
        static_assert(::physx::PxVehicleAxes::ePosY == 2, "");
        static_assert(::physx::PxVehicleAxes::eNegY == 3, "");
        static_assert(::physx::PxVehicleAxes::ePosZ == 4, "");
        static_assert(::physx::PxVehicleAxes::eNegZ == 5, "");
        static_assert(usdparser::Axis::eX == 0, "");
        static_assert(usdparser::Axis::eY == 1, "");
        static_assert(usdparser::Axis::eZ == 2, "");
        usdparser::Axis axisEnum = static_cast<usdparser::Axis>(context.frame.latAxis >> 1);
        ::physx::PxConvexMesh* wheelMesh = physxSetup.getVehicleWheelCylinderConvexMesh(axisEnum);
        CARB_ASSERT(wheelMesh);

        context.physxUnitCylinderSweepMesh = wheelMesh;
    }
    else
        context.physxUnitCylinderSweepMesh = nullptr;

    context.tireSlipParams = vehicle.getTireSlipParams();

    const ::physx::PxVehicleTireStickyParams& tireStickyParams = vehicle.getTireStickyParams();
    context.tireStickyParams.stickyParams[::physx::PxVehicleTireDirectionModes::eLONGITUDINAL] =
        tireStickyParams.stickyParams[::physx::PxVehicleTireDirectionModes::eLONGITUDINAL];
    context.tireStickyParams.stickyParams[::physx::PxVehicleTireDirectionModes::eLATERAL] =
        tireStickyParams.stickyParams[::physx::PxVehicleTireDirectionModes::eLATERAL];
}

void PhysXStepper::createVehicleUpdateTasks()
{
    if (mVehicleUpdateTasks.size())
        return;
    else
    {
        InternalScene& internalScene = *mPhysXScene->getInternalScene();
        PxScene* pxScene = mPhysXScene->getScene();
        PxTaskManager* taskManager = pxScene->getTaskManager();
        const PxU32 workerCount = taskManager->getCpuDispatcher()->getWorkerCount();
        const PxU32 minTaskCount = PxMax(1u, workerCount);

        for (uint32_t i = 0; i < minTaskCount; i++)
        {
            VehicleUpdateTask* task = ICE_PLACEMENT_NEW(VehicleUpdateTask)();
            if (task)
            {
                task->init(mVehicleProcessingIndex, internalScene, mStepSize);

                mVehicleUpdateTasks.push_back(task);
            }
            else
            {
                CARB_LOG_ERROR("PhysX Vehicle: allocation of vehicle update task failed\n");
                return;
            }
        }
    }
}

void PhysXStepper::launch(int nbSubsteps, float stepSize, PhysXScene* scene, PxTaskManager* taskManager, bool substeppingEnabled, bool forceAsync, bool lastStep)
{
    const OmniPhysX& omniPhysX = OmniPhysX::getInstance();
    mPhysXScene = scene;
    mStepAttach = scene->getAttachedStage().getAttachHandle();
    mNbSubsteps = nbSubsteps;
    mStepSize = stepSize;
    mLastStep = lastStep;
    mSubsteppingEnabled = substeppingEnabled;
    mForceAsync = forceAsync;
    mSendStepping = false;
    mPhysXScene->getContactReportCallback().mStepSize = stepSize;
    mComplete = false;
    mUpdateVelocities = mPhysXScene->getAttachedStage().getCachedSettings().updateVelocitiesToUsd;
    mSceneQueryUpdateMode = scene->getSceneQueryUpdateMode();

    // skip for empty scenes
    mSkipSimulation = !mPhysXScene->getAttachedStage().getCachedSettings().simulateEmptyScene && mPhysXScene->getAttachedStage().getInternalPhysXDatabase().getRecords().size() <= 2;
    const uint32_t wc = taskManager->getCpuDispatcher()->getWorkerCount();
    if (wc > 0)
    {
        omniPhysX.getITasking()->addTask(carb::tasking::Priority::eHigh, {}, [this] { run(); });
    }
    else
    {
        run();
    }
}

void clearVelocities(PxActor& pxActor)
{
    if (pxActor.getType() == PxActorType::eRIGID_DYNAMIC)
    {
        PxRigidDynamic& rbo = (PxRigidDynamic&)pxActor;
        rbo.setLinearVelocity(PxVec3(PxZero));
        rbo.setAngularVelocity(PxVec3(PxZero));
    }
    else if (pxActor.getType() == PxActorType::eARTICULATION_LINK)
    {
        PxArticulationLink& link = (PxArticulationLink&)pxActor;
        PxArticulationJointReducedCoordinate* joint = link.getInboundJoint();
        if (joint)
        {
            for (PxU32 i = 0; i < PxArticulationAxis::eCOUNT; i++)
            {
                if (joint->getMotion((PxArticulationAxis::Enum)i) != PxArticulationMotion::eLOCKED)
                {
                    joint->setJointVelocity((PxArticulationAxis::Enum)i, 0.0f);
                }
            }
        }
    }
}

void PhysXStepper::updateQuasistaticActors(const PxU32 nbActors, PxActor** activeActors)
{
    InternalScene* internalScene = mPhysXScene->getInternalScene();
    const bool hasReleasedActors = internalScene->hasReleasedActiveActors();
    if (internalScene->getSceneDesc().quasistaticActors.empty())
    {
        for (PxU32 i = 0; i < nbActors; i++)
        {
            PxActor* pxActor = activeActors[i];
            if (!pxActor || (hasReleasedActors && internalScene->isReleasedActiveActor(pxActor)))
                continue;
            clearVelocities(*pxActor);
        }
    }
    else
    {
        InternalPhysXDatabase& db = mPhysXScene->getAttachedStage().getInternalPhysXDatabase();
        for (PxU32 i = 0; i < nbActors; i++)
        {
            PxActor* pxActor = activeActors[i];
            if (!pxActor || (hasReleasedActors && internalScene->isReleasedActiveActor(pxActor)))
                continue;

            const size_t recordsIndex = (size_t)pxActor->userData;
            if (recordsIndex >= db.getRecords().size())
                continue;

            const InternalDatabase::Record& record = db.getRecords()[recordsIndex];
            const bool isLink = record.mType == ePTLink;
            const bool isActor = record.mType == ePTActor;
            if (isActor || isLink)
            {
                const auto& qActors = mPhysXScene->getInternalScene()->getSceneDesc().quasistaticActors;
                const auto recKey = record.mKey;
                if (qActors.find(recKey) != qActors.end())
                    clearVelocities(*pxActor);
            }
        }
    }
}

void PhysXStepper::updateQuasistatic()
{
    CARB_PROFILE_ZONE(0, "PhysXUpdateQuasistatic");
    if (mPhysXScene->isReadbackSuppressed() || !mPhysXScene->getInternalScene()->getSceneDesc().enableQuasistatic)
    {
        return;
    }

    PxScene* scene = mPhysXScene->getScene();
    if (scene)
    {
        if (scene->getFlags() & PxSceneFlag::eENABLE_ACTIVE_ACTORS)
        {
            PxU32 nbActors = 0;
            PxActor** activeActors = scene->getActiveActors(nbActors);
            updateQuasistaticActors(nbActors, activeActors);
        }
        else
        {
            std::vector<PxActor*> dynamicActorsVector;
            std::vector<PxArticulationLink*> linksVector;

            // process all dynamic actors
            {
                const PxU32 nbActors = scene->getNbActors(PxActorTypeFlag::eRIGID_DYNAMIC);
                if (nbActors)
                {
                    dynamicActorsVector.resize(nbActors);
                    scene->getActors(PxActorTypeFlag::eRIGID_DYNAMIC, &dynamicActorsVector[0], nbActors);
                    updateQuasistaticActors(nbActors, &dynamicActorsVector[0]);
                }
            }

            // process all articulations
            {
                const PxU32 nbArticulations = scene->getNbArticulations();
                PxArticulationReducedCoordinate* art = nullptr;
                for (PxU32 i = 0; i < nbArticulations; i++)
                {
                    scene->getArticulations(&art, 1, i);
                    const PxU32 numLinks = art->getNbLinks();
                    if (numLinks)
                    {
                        linksVector.resize(numLinks);
                        art->getLinks(&linksVector[0], numLinks);
                        updateQuasistaticActors(numLinks, (PxActor**)(&linksVector[0]));
                    }
                }
            }
        }

    }
}

void PhysXStepper::updateForces()
{
    CARB_PROFILE_ZONE(0, "PhysXForcesUpdate");

    if (mPhysXScene->isReadbackSuppressed() && (mPhysXScene->getScene()->getTimestamp() > 1))
        return;

    const std::vector<InternalForce*>& forces = mPhysXScene->getInternalScene()->mForces;
    for (size_t i = forces.size(); i--;)
    {
        const InternalForce& force = *forces[i];
        if (force.mEnabled)
        {
            PxForceMode::Enum mode = force.mAccelerationMode ? PxForceMode::eACCELERATION : PxForceMode::eFORCE;
            PxRigidBody* rbo = nullptr;
            if (force.mRigidActor)
            {
                const PxActorType::Enum actorType = force.mRigidActor->getType();
                if (actorType == PxActorType::eRIGID_DYNAMIC || actorType == PxActorType::eARTICULATION_LINK)
                {
                    rbo = static_cast<PxRigidBody *>(force.mRigidActor);
                    if (rbo->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC)
                    {
                        rbo = nullptr;
                    }
                }
            }
            if (force.mForceEnabled && rbo)
            {
                PxVec3 appliedForce = force.mWorldFrame ? force.getForce() : (rbo->getGlobalPose().q * force.mLocalRot).rotate(force.getForce());
                if (force.mCoMApplied)
                {
                    rbo->addForce(appliedForce, mode);
                }
                else
                {
                    const PxVec3 p = rbo->getGlobalPose().transform(force.mLocalPos);
                    if (force.mAccelerationMode)
                    {
                        appliedForce = appliedForce * rbo->getMass();
                    }
                    PxRigidBodyExt::addForceAtPos(*rbo, appliedForce, p, PxForceMode::eFORCE);
                }
            }
            if (force.mTorqueEnabled && rbo)
            {
                const PxVec3 appliedTorque = force.mWorldFrame ? force.getTorque() : (rbo->getGlobalPose().q * force.mLocalRot).rotate(force.getTorque());
                rbo->addTorque(appliedTorque, mode);
            }
        }
    }
}

void PhysXStepper::updateVehicles()
{
    CARB_PROFILE_ZONE(0, "PhysXVehicleSimUpdate");

    InternalScene& internalScene = *mPhysXScene->getInternalScene();

    const uint32_t enabledVehicleCount = internalScene.mEnabledVehicleCount;
    if (enabledVehicleCount > 0)
    {
        OmniPhysX& omniPhysX = OmniPhysX::getInstance();
        PhysXSetup& physxSetup = omniPhysX.getPhysXSetup();
        InternalVehicle** vehicles = internalScene.mVehicles.data();
        InternalVehicleContext& internalContext = internalScene.getVehicleContext();
        ::physx::PxVehiclePhysXSimulationContext& simContext = internalContext.getContext();
        PxScene* pxScene = mPhysXScene->getScene();
        simContext.gravity = pxScene->getGravity();  // in case gravity is modified during simulation

        // creating a copy that can get modified per vehicle instance
        ::physx::PxVehiclePhysXSimulationContext simContextMod = simContext;

        {
            CARB_PROFILE_ZONE(0, "PhysXVehicleSimBeginUpdate");

            // run initial component in serial as PhysX does not support parallel writes to parameters

            for (uint32_t i = 0; i < enabledVehicleCount; i++)
            {
                PhysXActorVehicleBase* physxVehicle = vehicles[i]->mPhysXVehicle;

                PhysXStepper::customizeVehicleSimulationContext(simContextMod,
                    *physxVehicle, physxSetup);

                physxVehicle->simulateBegin(mStepSize, simContextMod);
            }
        }

        mVehicleProcessingIndex = 0;

        createVehicleUpdateTasks();

        const uint32_t maxTaskCount = static_cast<uint32_t>(mVehicleUpdateTasks.size());

        if (maxTaskCount > 1)
        {
            // for workerCount=1, this update call is already running on the worker and thus no need
            // to schedule the tasks

            PxTaskManager* taskManager = pxScene->getTaskManager();

            constexpr uint32_t minVehicleCountToLaunchTask = 4;
            const uint32_t tasksToRun = PxMin(maxTaskCount, (enabledVehicleCount / minVehicleCountToLaunchTask) + 1);

            // supporting both ITasking and PhysX dispatcher for now as Ales encountered cases
            // where ITasking was slow

            if (!mPhysXScene->getAttachedStage().getSharedSettings().usePhysxDispatcher)
            {
                carb::tasking::ITasking* iTasking = omniPhysX.getITasking();
                iTasking->applyRangeBatch(tasksToRun, 1, [&](size_t begin, size_t end) {
                    for (; begin != end; ++begin)
                        mVehicleUpdateTasks[begin]->run();
                });
            }
            else
            {
                mVehicleSync.reset();

                mVehicleUpdateSyncTask.setContinuation(*taskManager, NULL);

                for (uint32_t i = 1; i < tasksToRun; i++)
                {
                    mVehicleUpdateTasks[i]->setContinuation(&mVehicleUpdateSyncTask);
                    mVehicleUpdateTasks[i]->removeReference();
                }
                mVehicleUpdateSyncTask.removeReference();

                // this update call is already running on a worker, so instead of just waiting
                // for all the tasks to finish, process a task directly.
                mVehicleUpdateTasks[0]->run();

                mVehicleSync.wait();
            }
        }
        else if (maxTaskCount > 0)
        {
            mVehicleUpdateTasks[0]->run();
        }

        {
            CARB_PROFILE_ZONE(0, "PhysXVehicleSimEndUpdate");

            // run final component in serial as PhysX does not support parallel writes to parameters

            for (uint32_t i = 0; i < enabledVehicleCount; i++)
            {
                PhysXActorVehicleBase* physxVehicle = vehicles[i]->mPhysXVehicle;

                PhysXStepper::customizeVehicleSimulationContext(simContextMod,
                    *physxVehicle, physxSetup);

                physxVehicle->simulateEnd(mStepSize, simContextMod);
                // @implements REQ-VEHICLE-CONTROL-001
                // @covers AC-2 AC-3
                vehicles[i]->mGroundQueryRecordEpoch =
                    mPhysXScene->getAttachedStage().getInternalPhysXDatabase().recordEpoch();
            }
        }
    }
}

void PhysXStepper::updateParticles(int step, int numSteps)
{
    CARB_PROFILE_ZONE(0, "PhysXParticlesSimUpdate");
    InternalScene& internalScene = *mPhysXScene->getInternalScene();

    bool isLastSubstep = step == numSteps - 1;
    if (!isLastSubstep)
    {
        return;
    }

    // set flag to DMA back particle positions for rendering
    for (InternalPbdParticleSystem* internalPS : internalScene.mParticleSystems)
    {
        if (!internalPS->mEnabled)
            continue;

        internalPS->mParticleDataAvailable = true;
        internalPS->mAsyncSim = (mForceAsync || mPhysXScene->getUpdateType() == eAsynchronous);
    }
}

void PhysXStepper::updateDeformables(int step, int numSteps)
{
    CARB_PROFILE_ZONE(0, "PhysXDeformableSimUpdate");
    bool isLastSubstep = step == numSteps - 1;
    if (!isLastSubstep)
        return;

    const bool updateUSD = mPhysXScene->getAttachedStage().getCachedSettings().updateToUsd;
    if (!updateUSD)
        return; // AD is this the right thing to do? we might want the DtoH copy even if we don't write to USD..?

    SimulationCallbacks* cb = &mPhysXScene->getAttachedStage().getSimulationCallbacks();
    const bool skipWriteTransforms = cb->checkGlobalSimulationFlags(GlobalSimulationFlag::eTRANSFORMATION | GlobalSimulationFlag::eSKIP_WRITE);
    if (skipWriteTransforms)
        return;

    PxCudaContextManager* cudaContextManager = mPhysXScene->getScene()->getCudaContextManager();
    if (!cudaContextManager)
        return;

    PxScopedCudaLock _lock(*cudaContextManager);
    PxCudaContext* cudaCtx = cudaContextManager->getCudaContext();

    InternalScene& internalScene = *mPhysXScene->getInternalScene();
    CUstream copyStream = internalScene.getDeformableCopyStream();

    const bool updateVelocitiesToUsd = mPhysXScene->getAttachedStage().getCachedSettings().updateVelocitiesToUsd;

    for (size_t i = 0; i < internalScene.mVolumeDeformableBodies.size(); ++i)
    {
        InternalVolumeDeformableBody* deformableBody = internalScene.mVolumeDeformableBodies[i];

        PxDeformableVolume* deformableVolume = deformableBody->mDeformableVolume;

        if (deformableVolume && !deformableVolume->isSleeping())
        {
            cudaCtx->memcpyDtoHAsync(deformableBody->mSimMeshPositionInvMassH,
                reinterpret_cast<CUdeviceptr>(deformableVolume->getSimPositionInvMassBufferD()),
                deformableBody->mNumSimMeshVertices * sizeof(PxVec4), copyStream);

            cudaCtx->memcpyDtoHAsync(deformableBody->mCollMeshPositionInvMassH,
                                     reinterpret_cast<CUdeviceptr>(deformableVolume->getPositionInvMassBufferD()),
                                     deformableBody->mNumCollMeshVertices * sizeof(PxVec4), copyStream);

            if (updateVelocitiesToUsd)
            {
                cudaCtx->memcpyDtoHAsync(deformableBody->mSimMeshVelocityH,
                                         reinterpret_cast<CUdeviceptr>(deformableVolume->getSimVelocityBufferD()),
                                         deformableBody->mNumSimMeshVertices * sizeof(PxVec4), copyStream);
            }

            if (internalScene.mVolumeDeformablePostSolveCallback)
            {
                internalScene.mVolumeDeformablePostSolveCallback->copySkinnedVerticesDtoHAsync(deformableVolume, deformableBody->mAllSkinnedVerticesH);
            }
        }
    }

    for (size_t i = 0; i < internalScene.mSurfaceDeformableBodies.size(); ++i)
    {
        InternalSurfaceDeformableBody* deformableBody = internalScene.mSurfaceDeformableBodies[i];
        PxDeformableSurface* deformableSurface = deformableBody->mDeformableSurface;
        if (deformableSurface && !deformableSurface->isSleeping())
        {
            cudaCtx->memcpyDtoHAsync(deformableBody->mSimMeshPositionInvMassH,
                reinterpret_cast<CUdeviceptr>(deformableSurface->getPositionInvMassBufferD()),
                deformableBody->mNumSimMeshVertices * sizeof(PxVec4), copyStream);

            if (updateVelocitiesToUsd)
            {
                cudaCtx->memcpyDtoHAsync(deformableBody->mSimMeshVelocityH,
                    reinterpret_cast<CUdeviceptr>(deformableSurface->getVelocityBufferD()),
                    deformableBody->mNumSimMeshVertices * sizeof(PxVec4), copyStream);
            }

            if (internalScene.mSurfaceDeformablePostSolveCallback)
            {
                internalScene.mSurfaceDeformablePostSolveCallback->copySkinnedVerticesDtoHAsync(deformableSurface, deformableBody->mAllSkinnedVerticesH);
            }
        }
    }

    // Todo AD record event?
}

void PhysXStepper::run()
{
    // AD if this is starting to become an issue, consider adding a "deformables dirty" flag that only syncs
    // this stream if we know we actually wrote something to it.
    PxCudaContextManager* cudaContextManager = mPhysXScene->getScene()->getCudaContextManager();
    if (cudaContextManager)
    {
        PxScopedCudaLock _lock(*cudaContextManager);
        mPhysXScene->getInternalScene()->syncDeformableCopyStream(cudaContextManager);
    }

    OmniPhysX& omniPhysX = OmniPhysX::getInstance();

    for (int i = 0; i < mNbSubsteps; ++i)
    {
        if (mSubsteppingEnabled)
        {
            bool updateSceneQueries = true;
            if (mNbSubsteps > 1 && i != mNbSubsteps - 1)
            {
                updateSceneQueries = false;
            }
            else if (!mLastStep)
            {
                updateSceneQueries = false;
            }

            if (updateSceneQueries)
            {
                mPhysXScene->getScene()->setSceneQueryUpdateMode(mSceneQueryUpdateMode);
            }
            else
            {
                mPhysXScene->getScene()->setSceneQueryUpdateMode(::physx::PxSceneQueryUpdateMode::eBUILD_DISABLED_COMMIT_DISABLED);
            }
        }

        updateForces();
        updateVehicles();
        updateParticles(i, mNbSubsteps);
        mPhysXScene->getContactReport()->clearBatchedData();

        omniPhysX.fireStatusEventSubscriptions(mStepAttach, eSimulationStarting);
        {
            CARB_PROFILE_ZONE(0, "PhysX simulate");
            // artificially skip simulation if there is nothing to simulate
            if (!mSkipSimulation)
            {
                if (mPhysXScene->getUpdateType() == eAsynchronous)
                {
                    CARB_PROFILE_ZONE(0, "pre-step update subscription update");
                    omniPhysX.fireOnStepEventSubscriptions(mStepAttach, mStepSize, true);
                }

                // Managed force grabs execute for this scene's actual substep,
                // after input callbacks and before simulation; no idle-frame pump.
                native::stepForceDrags(mPhysXScene->getAttachedStage(),*mPhysXScene->getScene(),mStepSize);

                // The next simulation replaces the preceding active-actor
                // array, so its release tombstones are no longer needed.
                mPhysXScene->getInternalScene()->clearReleasedActiveActors();
                mPhysXScene->noteSimulateLaunch();
                PxScene* scene = mPhysXScene->getScene();
                carb::tasking::ITasking* tasking = omniPhysX.getITasking();
                carb::tasking::TaskContext taskContext = carb::tasking::kInvalidTaskContext;
                if (tasking)
                {
                    taskContext = tasking->getTaskContext();
                }

                if (taskContext == carb::tasking::kInvalidTaskContext)
                {
                    scene->simulate(mStepSize);
                    scene->fetchResults(true);
                }
                else
                {
                    mSimulationCompletionTask.initialize(tasking, taskContext);
                    mSimulationCompletionTask.setContinuation(*scene->getTaskManager(), nullptr);
                    scene->simulate(mStepSize, &mSimulationCompletionTask);
                    mSimulationCompletionTask.removeReference();
                    const bool taskResumed = tasking->suspendTask();
                    CARB_ASSERT(taskResumed);
                    CARB_UNUSED(taskResumed);
                    const bool resultsFetched = scene->fetchResults(false);
                    // Let the waiting caller report a fatal GPU error after this worker completes.
                    CARB_ASSERT(resultsFetched ||
                                (((scene->getFlags() & PxSceneFlag::eENABLE_GPU_DYNAMICS) ||
                                  scene->getBroadPhaseType() == PxBroadPhaseType::eGPU) &&
                                 cudaContextManager && cudaContextManager->getCudaContext()->getLastError() != 0));
                    CARB_UNUSED(resultsFetched);
                }
            }
            // A.B. This might not be actually correct, we might need this per scene in the end
            mPhysXScene->getAttachedStage().recordSimulationStep();
            OmniPhysX::getInstance().getPhysXSetup().notePvdSimulation();
        }
        updateQuasistatic();
        omniPhysX.getPhysXSetup().reportCudaContextError(mPhysXScene->getAttachedStage(), mPhysXScene->getScene()->getCudaContextManager());
        omniPhysX.fireStatusEventSubscriptions(mStepAttach, eSimulationEnded);

        // requests the DMA to CPU if lastSubStep, UpdateToUsd + no skipWriteTransforms.
        updateDeformables(i, mNbSubsteps);

        mPhysXScene->getContactReport()->flushContactReports();

        if (mForceAsync || mPhysXScene->getUpdateType() == eAsynchronous)
        {
            if (mLastStep)
            {
                mPhysXScene->getScene()->fetchResultsParticleSystem();

                // Only sync here for async, otherwise this is done in updateDeformableTransforms.
                if (cudaContextManager)
                {
                    PxScopedCudaLock _lock(*cudaContextManager);
                    mPhysXScene->getInternalScene()->syncDeformableCopyStream(cudaContextManager);
                }
            }

            if (!mForceAsync)
            {
                {
                    CARB_PROFILE_ZONE(0, "post-step update subscription update");
                    omniPhysX.fireOnStepEventSubscriptions(mStepAttach, mStepSize, false);
                }
            }
            else
            {
                mSendStepping = true;
            }
        }
    }

    // stop buffering USD changes and process them
    mPhysXScene->getAttachedStage().setAsyncUSDUpdate(false);
    processChangeMap(mPhysXScene->getAttachedStage());

    {
        std::lock_guard<carb::tasking::MutexWrapper> completeLock(mCompleteLock);        
        mCompleteCV.notify_all();
        mComplete = true;
    }
}

void PhysXStepper::waitForCompletion(bool sendPostEvents)
{
    {
        // Lock only the mComplete rendezvous. Post-step event subscribers below
        // (notably eSimulationComplete) can re-enter via the public visualization
        // and query APIs, which call waitForSimulationCompletion(false) on the
        // same scene — holding this non-recursive mutex across the event firing
        // would trip carb::tasking::Mutex's "Recursion not allowed" assertion.
        std::unique_lock<carb::tasking::MutexWrapper> uniqueLock(mCompleteLock);
        while (!mComplete)
        {
            mCompleteCV.wait(mCompleteLock);
        }
    }
    const OmniPhysX& omniPhysX = OmniPhysX::getInstance();
    if (sendPostEvents)
    {
        // A.B. this code should not run in parallel
        // send the events from the waiting thread to avoid deadlocking in python that is waiting for results.
        // A prior wait(false) releases mPhysXScene but leaves this post-step
        // notification pending; dispatch through the captured owner identity.
        if (mSendStepping)
        {
            {
                CARB_PROFILE_ZONE(0, "post-step update subscription update");
                OmniPhysX::getInstance().fireOnStepEventSubscriptions(mStepAttach, mStepSize, false);
            }
            mSendStepping = false;
        }
        if (mPhysXScene)
        {
            CARB_PROFILE_ZONE(0, "FireTriggerEvents");
            OmniPhysX::getInstance().getTriggerManager()->fireTriggerEvents(mPhysXScene->getAttachedStage());
        }
        {
            CARB_PROFILE_ZONE(0, "SimulationEventStreamPump");
            omniPhysX.getSimulationEventStreamV2()->pump();
        }
        if (mPhysXScene && mPhysXScene->getContactReport())
        {
            CARB_PROFILE_ZONE(0, "FlushBatchedContactReport");
            mPhysXScene->getContactReport()->flushBatchedContactReports();
        }
        {
            CARB_PROFILE_ZONE(0, "ErrorEventStreamPump");
            omniPhysX.getErrorEventStream()->pump();
        }
        // during asynchronous operation of the simulation, methods that want to safely read or write data
        // to the simulation can safely do so during an eSimulationComplete event.
        // For synchronous simulation this has to be called outside of this scope
        if (mPhysXScene && (mForceAsync || mPhysXScene->getUpdateType() == eAsynchronous))
        {
            CARB_PROFILE_ZONE(0, "SimulationComplete");
            omniPhysX.fireStatusEventSubscriptions(mStepAttach, eSimulationComplete);
        }
    }
    else
    {
        {
            CARB_PROFILE_ZONE(0, "SimulationEventStreamPump");
            omniPhysX.getSimulationEventStreamV2()->pump();
        }
        {
            CARB_PROFILE_ZONE(0, "ErrorEventStreamPump");
            omniPhysX.getErrorEventStream()->pump();
        }
    }

    mPhysXScene = nullptr;
}

void PhysXScene::launch(bool forceAsync)
{
    mPhysXStepper.launch(mCurrentStep, mCurrentTimeStep, this, getScene()->getTaskManager(), mSubsteppingEnabled, forceAsync, true);
    mCurrentStep = 0;
}

void PhysXScene::step()
{
    mPhysXStepper.launch(1, mCurrentTimeStep, this, getScene()->getTaskManager(), mSubsteppingEnabled, false, mCurrentStep == 1 ? true : false);
}

#if USE_PHYSX_GPU
static uint32_t roundUpToNextPowerOfTwo(uint32_t value)
{
    PxU32 pow2 = 1;
    while (pow2 < value)
        pow2 = pow2 << 1;
    return pow2;
}
#endif

bool attachmentMayUseGpu(const usdparser::AttachedStage& attachedStage)
{
#if USE_PHYSX_GPU
    const int gpuPipelineOverride = attachedStage.getCachedSettings().gpuPipelineOverride;
    const auto& foundation = omni::physx::foundation::getInterface();
    return (gpuPipelineOverride > 0 || gpuPipelineOverride == -1) &&
           !(foundation.isCpuMode && foundation.isCpuMode()) && OmniPhysX::getInstance().isCudaLibPresent();
#else
    return false;
#endif
}

bool sceneRequestsGpu(const usdparser::AttachedStage& attachedStage, const PhysxSceneDesc& desc)
{
    const int gpuPipelineOverride = attachedStage.getCachedSettings().gpuPipelineOverride;
    return attachmentMayUseGpu(attachedStage) &&
           (gpuPipelineOverride > 0 || desc.enableGPUDynamics || desc.broadphaseType == eGPU);
}

static PxScene* createPhysicsScene(usdparser::AttachedStage& attachedStage, PhysXSetup& physxSetup, double metersPerUnit, const PhysxSceneDesc& physxSceneDesc,
    OmniFilterCallback* filterCallback, OmniContactReportCallback* reportCallback)
{
    OmniPhysX& omniPhysX = OmniPhysX::getInstance();
    carb::settings::ISettings* iSettings = omniPhysX.getISettings();
    ::physx::PxTolerancesScale tolerances = physxSetup.getDefaultTolerances(metersPerUnit);

    PxSceneDesc sceneDesc(tolerances);

    sceneDesc.flags |= PxSceneFlag::eENABLE_ACTIVE_ACTORS;
    sceneDesc.flags |= PxSceneFlag::eENABLE_BODY_ACCELERATIONS;

    if (physxSceneDesc.enableCCD)
        sceneDesc.flags |= PxSceneFlag::eENABLE_CCD;
    else
        sceneDesc.flags &= ~PxSceneFlag::eENABLE_CCD;

#if ENABLE_STABILIZATION_AND_CCD
    sceneDesc.flags |= PxSceneFlag::eENABLE_STABILIZATION | PxSceneFlag::eENABLE_CCD;
#endif

#if USE_PHYSX_GPU
    carb::settings::ISettings* settings = carb::getCachedInterface<carb::settings::ISettings>();
    const bool suppressReadback = attachedStage.getCachedSettings().suppressReadback;
    sceneDesc.cudaContextManager = sceneRequestsGpu(attachedStage, physxSceneDesc) ?
                                       physxSetup.acquireAttachmentCudaContext(attachedStage) :
                                       nullptr;

    if (attachedStage.getCachedSettings().gpuPipelineOverride == -1)
    {
        if (physxSceneDesc.enableGPUDynamics)
            sceneDesc.flags |= PxSceneFlag::eENABLE_GPU_DYNAMICS;
    }
    else if (attachedStage.getCachedSettings().gpuPipelineOverride > 0)
    {
        sceneDesc.flags |= PxSceneFlag::eENABLE_GPU_DYNAMICS;
    }

    // CPU-only mode (or no CUDA context manager): never enable GPU dynamics/DirectGPU even if USD requests it.
    // This prevents inconsistent configurations (GPU flags without a valid PxCudaContextManager).
    if (!sceneDesc.cudaContextManager)
    {
        if (sceneDesc.flags.isSet(PxSceneFlag::eENABLE_GPU_DYNAMICS) || sceneDesc.flags.isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API))
        {
            // Only warn when GPU was genuinely unavailable despite being wanted.
            // When CPU mode was explicitly requested (e.g. OVPHYSX_DISABLE_GPU, device=-2),
            // the user already knows GPU is off — a warning would just be noise.
            const omni::physx::IPhysxFoundation& physxFoundation = omni::physx::foundation::getInterface();
            const bool explicitCpuMode = physxFoundation.isCpuMode && physxFoundation.isCpuMode();
            if (!explicitCpuMode)
            {
                CARB_LOG_WARN("No CUDA context manager available; forcing CPU simulation (GPU dynamics/DirectGPU disabled for this scene).");
            }
        }
        sceneDesc.flags &= ~PxSceneFlag::eENABLE_GPU_DYNAMICS;
        sceneDesc.flags &= ~PxSceneFlag::eENABLE_DIRECT_GPU_API;
    }

    if(physxSceneDesc.solveArticulationContactLast)
    {
        sceneDesc.flags |= PxSceneFlag::eSOLVE_ARTICULATION_CONTACT_LAST;
    }
    else
    {
        sceneDesc.flags &= ~PxSceneFlag::eSOLVE_ARTICULATION_CONTACT_LAST;
    }

    if (physxSceneDesc.disableSleeping)
        sceneDesc.flags |= PxSceneFlag::eDISABLE_SLEEPING;

    // suppress readback
    if (sceneDesc.flags.isSet(PxSceneFlag::eENABLE_GPU_DYNAMICS) && suppressReadback)
    {
        sceneDesc.flags |= PxSceneFlag::eENABLE_DIRECT_GPU_API;
        sceneDesc.flags |= PxSceneFlag::eDISABLE_SLEEPING; // Raise the disable sleeping flag to not raise a warning

        // Disable active actors feature if suppress readback is enabled
        sceneDesc.flags &= ~PxSceneFlag::eENABLE_ACTIVE_ACTORS;

        if (sceneDesc.flags & PxSceneFlag::eENABLE_CCD)
        {
            CARB_LOG_WARN("Physics suppress readback and physicsScene enabled CCD does not work together, CCD will be disabled.");
            sceneDesc.flags &= ~PxSceneFlag::eENABLE_CCD;
        }
    }

    sceneDesc.gpuDynamicsConfig.tempBufferCapacity = physxSceneDesc.gpuTempBufferCapacity;
    sceneDesc.gpuDynamicsConfig.maxRigidContactCount = physxSceneDesc.gpuMaxRigidContactCount;
    sceneDesc.gpuDynamicsConfig.maxRigidPatchCount = physxSceneDesc.gpuMaxRigidPatchCount;
    sceneDesc.gpuDynamicsConfig.heapCapacity = roundUpToNextPowerOfTwo(physxSceneDesc.gpuHeapCapacity);
    sceneDesc.gpuDynamicsConfig.foundLostPairsCapacity = physxSceneDesc.gpuFoundLostPairsCapacity;
    sceneDesc.gpuDynamicsConfig.foundLostAggregatePairsCapacity = physxSceneDesc.gpuFoundLostAggregatePairsCapacity;
    sceneDesc.gpuDynamicsConfig.totalAggregatePairsCapacity = physxSceneDesc.gpuTotalAggregatePairsCapacity;
    sceneDesc.gpuDynamicsConfig.maxDeformableVolumeContacts = physxSceneDesc.gpuMaxDeformableVolumeContacts;
    sceneDesc.gpuDynamicsConfig.maxDeformableSurfaceContacts = physxSceneDesc.gpuMaxDeformableSurfaceContacts;
    sceneDesc.gpuDynamicsConfig.maxParticleContacts = physxSceneDesc.gpuMaxParticleContacts;
    sceneDesc.gpuDynamicsConfig.collisionStackSize = physxSceneDesc.gpuCollisionStackSize;
    sceneDesc.gpuMaxNumPartitions = physxSceneDesc.gpuMaxNumPartitions;
#endif

    sceneDesc.bounceThresholdVelocity = physxSceneDesc.bounceThreshold;
    sceneDesc.frictionOffsetThreshold = physxSceneDesc.frictionOffsetThreshold;
    sceneDesc.frictionCorrelationDistance = physxSceneDesc.frictionCorrelationDistance;
    sceneDesc.maxBiasCoefficient = physxSceneDesc.maxBiasCoefficient;
    if (physxSceneDesc.enableEnhancedDeterminism)
        sceneDesc.flags |= PxSceneFlag::eENABLE_ENHANCED_DETERMINISM;
    else
        sceneDesc.flags &= ~PxSceneFlag::eENABLE_ENHANCED_DETERMINISM;
    if (physxSceneDesc.enableExternalForcesEveryIteration)
        sceneDesc.flags |= PxSceneFlag::eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS;
    else
        sceneDesc.flags &= ~PxSceneFlag::eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS;
    if (physxSceneDesc.enableStabilization)
        sceneDesc.flags |= PxSceneFlag::eENABLE_STABILIZATION;
    else
        sceneDesc.flags &= ~PxSceneFlag::eENABLE_STABILIZATION;
    if (physxSceneDesc.collisionSystem == ePCM)
        sceneDesc.flags |= PxSceneFlag::eENABLE_PCM;
    else
        sceneDesc.flags &= ~PxSceneFlag::eENABLE_PCM;

    if (attachedStage.getCachedSettings().solverTypeOverride == -1)
    {
        if (physxSceneDesc.solverType == eTGS)
            sceneDesc.solverType = PxSolverType::eTGS;
        else
            sceneDesc.solverType = PxSolverType::ePGS;
    }
    else
    {
        if (attachedStage.getCachedSettings().solverTypeOverride > 0)
            sceneDesc.solverType = PxSolverType::eTGS;
        else
            sceneDesc.solverType = PxSolverType::ePGS;
    }

    if (attachedStage.getCachedSettings().gpuPipelineOverride == -1)
    {
        if (physxSceneDesc.broadphaseType == eMBP)
            sceneDesc.broadPhaseType = PxBroadPhaseType::ePABP;
        else if (physxSceneDesc.broadphaseType == eGPU)
#if USE_PHYSX_GPU
            sceneDesc.broadPhaseType = PxBroadPhaseType::eGPU;
#else
            sceneDesc.broadPhaseType = PxBroadPhaseType::ePABP;
#endif
        else if (physxSceneDesc.broadphaseType == eSAP)
            sceneDesc.broadPhaseType = PxBroadPhaseType::eSAP;
    }
    else if (attachedStage.getCachedSettings().gpuPipelineOverride > 0)
    {
        sceneDesc.broadPhaseType = PxBroadPhaseType::eGPU;
    }

    // Without a CUDA context manager, GPU broadphase cannot run — fall back.
    if (!sceneDesc.cudaContextManager && sceneDesc.broadPhaseType == PxBroadPhaseType::eGPU)
    {
        CARB_LOG_WARN_ONCE(
            OMNI_LOG_DEFAULT_CHANNEL,
            "GPU broadphase requires a CUDA context manager; falling back to ePABP.");
        sceneDesc.broadPhaseType = PxBroadPhaseType::ePABP;
    }

    if (physxSceneDesc.reportKineKine)
    {
        sceneDesc.kineKineFilteringMode = PxPairFilteringMode::eKEEP;
    }
    if (physxSceneDesc.reportKineStatic)
    {
        sceneDesc.staticKineFilteringMode = PxPairFilteringMode::eKEEP;
    }

    if (!physxSceneDesc.supportSceneQueries)
    {
        sceneDesc.sceneQueryUpdateMode = PxSceneQueryUpdateMode::eBUILD_DISABLED_COMMIT_DISABLED;
    }

    const int envIdInBoundsBitCount = physxSceneDesc.envIdInBoundsBitCount;
	PxGpuBroadPhaseDesc gpuBPDesc;
	if(envIdInBoundsBitCount>=0 && sceneDesc.broadPhaseType == PxBroadPhaseType::eGPU)
	{
        // For simplicity we use the same number of bits everywhere for now.
		gpuBPDesc.gpuBroadPhaseNbBitsShiftX	= envIdInBoundsBitCount;
		gpuBPDesc.gpuBroadPhaseNbBitsShiftY	= envIdInBoundsBitCount;
		gpuBPDesc.gpuBroadPhaseNbBitsShiftZ	= envIdInBoundsBitCount;
		gpuBPDesc.gpuBroadPhaseNbBitsEnvIDX	= envIdInBoundsBitCount;
		gpuBPDesc.gpuBroadPhaseNbBitsEnvIDY	= envIdInBoundsBitCount;
		gpuBPDesc.gpuBroadPhaseNbBitsEnvIDZ	= envIdInBoundsBitCount;
			
		sceneDesc.gpuBroadPhaseDesc = &gpuBPDesc;
	}

    sceneDesc.cpuDispatcher = attachedStage.cpuDispatcher.get();
    // sceneDesc.filterShader = PxDefaultSimulationFilterShader;
    sceneDesc.filterShader = OmniFilterShader;
    sceneDesc.filterCallback = filterCallback;
    sceneDesc.simulationEventCallback = reportCallback;
    sceneDesc.contactModifyCallback = reportCallback;

    if (!sceneDesc.isValid())
    {
        // A.B. this is an edge case we should guard for the paramters in the parsing
        CARB_LOG_ERROR("PhysicsScene does have invalid parameters, falling back to default parameters.");
        sceneDesc = PxSceneDesc(tolerances);
        sceneDesc.cpuDispatcher = attachedStage.cpuDispatcher.get();
        sceneDesc.filterShader = OmniFilterShader;
        sceneDesc.filterCallback = filterCallback;
    }

    PxScene* physxScene = physxSetup.getPhysics()->createScene(sceneDesc);

    if (!physxScene)
    {
#if USE_PHYSX_GPU
        if (sceneDesc.cudaContextManager && sceneDesc.cudaContextManager->getCudaContext()->isInAbortMode())
        {
            CARB_LOG_WARN("Not enough GPU memory available to create a PhysicsScene, falling back to CPU simulation.");
            sceneDesc.flags.clear(PxSceneFlag::eENABLE_GPU_DYNAMICS);
            sceneDesc.flags.clear(PxSceneFlag::eENABLE_DIRECT_GPU_API);
            sceneDesc.broadPhaseType = PxBroadPhaseType::ePABP;

            // AD: we don't reset the cudaContextManager skip state here - CPU sim does not need it and it will be
            // cleared on the next reset. After all, we're most likely still in a state where we cannot allocate memory.
            physxScene = physxSetup.getPhysics()->createScene(sceneDesc);
            CARB_ASSERT(physxScene);

            physxSetup.resetPhysXErrorCounter();
        }
#endif

        // AD: check again, maybe the fallback worked.
        if (!physxScene)
        {
            CARB_LOG_ERROR("unable to create a PhysicsScene.");
            return nullptr;
        }
    }

    if (physxSetup.getPvd() && physxScene)
    {
        PxPvdSceneClient* pvdClient = physxScene->getScenePvdClient();
        if (pvdClient)
        {
            pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONSTRAINTS, true);
            pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONTACTS, true);
            pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_SCENEQUERIES, true);
        }
    }

    if (attachedStage.isDebugVisualizationEnabled())
    {
        const float gizmoScale = attachedStage.getCachedSettings().viewportGizmoScale;
        physxScene->setVisualizationParameter(
            PxVisualizationParameter::eSCALE, gizmoScale * attachedStage.getVisualizationScale());
        const uint64_t visMask = attachedStage.getVisualizationBitMask();
        for (uint64_t i = 0; i < uint64_t(ePhysXNumValues); i++)
        {
            if (visMask & (1ull << i))
            {
                physxScene->setVisualizationParameter(PxVisualizationParameter::Enum(i),
                    attachedStage.getDebugVisualizationCache().mParamValues[i]);
            }
        }
    }
    return physxScene;
}

PhysXScene::PhysXScene(usdparser::AttachedStage& attachedStage)
    : mAttachedStage(attachedStage), mScene(nullptr), mControllerManager(nullptr), mInternalScene(nullptr), mTimeStepsPerSeconds(60),
      mSceneUpdateType(usdparser::eSynchronous), mMaterial(nullptr),
      mVolumeDeformableMaterial(nullptr), mSurfaceDeformableMaterial(nullptr),
      mPBDMaterial(nullptr), mSceneQueryUpdateMode(PxSceneQueryUpdateMode::eBUILD_ENABLED_COMMIT_ENABLED), mRemaining(0.0f),
      mSubsteppingEnabled(false), mCurrentStep(0), mCurrentTimeStep(1.0f/60.0f), mNewScene(true), mContactReport(nullptr)
{
}

void PhysXScene::noteSimulateLaunch()
{
    mRecordVersionAtLastSimulate.store(mAttachedStage.recordVersion.load(std::memory_order_relaxed),
                                       std::memory_order_relaxed);
}

PhysXScene::~PhysXScene()
{
    ovx::ovxRetireSceneCaches(mScene, mAttachedStage.getAttachHandle());
    // The owning destructor releases scene resources once and frees member storage.
    SAFE_DELETE_SINGLE(mInternalScene);

    SAFE_RELEASE(mMaterial)
    mMaterialPath = omni::physics::parse::ObjectKey();
    SAFE_RELEASE(mVolumeDeformableMaterial);
    mVolumeDeformableMaterialPath = omni::physics::parse::ObjectKey();
    SAFE_RELEASE(mSurfaceDeformableMaterial);
    mSurfaceDeformableMaterialPath = omni::physics::parse::ObjectKey();
    SAFE_RELEASE(mPBDMaterial);
    mPBDMaterialPath = omni::physics::parse::ObjectKey();

    SAFE_RELEASE(mControllerManager);
    SAFE_RELEASE(mScene);

    // Owned via new in createPhysXScene(); ~ContactReport() destroys batched vectors.
    SAFE_DELETE_SINGLE(mContactReport);
}

void PhysXScene::updateMirroredBodies()
{
    for (const InternalActor* actor : mInternalScene->mMirorredActors)
    {
        const PxTransform actorPose = actor->mActor->getGlobalPose();
        for (const MirrorActor& mirror : actor->mMirrors)
        {
            PxRigidDynamic* rboDyn = mirror.actor->is<PxRigidDynamic>();
            if (rboDyn)
                rboDyn->setKinematicTarget(actorPose);
        }
    }
}

void PhysXScene::computeSubstepping(float elapsedSecs, float fixedTimeStep, float timestepsPerSecond)
{
    uint32_t steps = (uint32_t)((elapsedSecs + mRemaining) * (1.f / fixedTimeStep));

    const uint32_t minFrameRate = getAttachedStage().getCachedSettings().minFrameRate;
    if (minFrameRate)
    {
        const uint32_t floorSteps = (uint32_t)timestepsPerSecond / minFrameRate;
        const uint32_t maxIters = floorSteps > 0 ? floorSteps : 1;

        if (steps > maxIters)
            steps = maxIters;

        mRemaining = fminf((elapsedSecs + mRemaining) - (fixedTimeStep * steps), (maxIters)*fixedTimeStep);
    }
    else
    {
        mRemaining = (elapsedSecs + mRemaining) - (fixedTimeStep * steps);
    }

    mCurrentStep = steps;
    if (steps > 1)
    {
        mSubsteppingEnabled = true;
    }
    else
    {
        mSubsteppingEnabled = false;
    }
    mCurrentTimeStep = fixedTimeStep;

    mNewScene = false;
}


PhysXScene* PhysXScene::createPhysXScene(usdparser::AttachedStage& attachedStage, size_t sceneId, PhysXSetup& physxSetup, double metersPerUnit, double kilogramsPerUnit,
    const usdparser::PhysxSceneDesc& sceneDesc)
{
    const internal::InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    if (sceneId >= db.getRecords().size())
        return nullptr;

    if (db.getRecords()[sceneId].mType != ePTScene)
        return nullptr;

    PhysXScene* scene = new PhysXScene(attachedStage);

    scene->mContactReport = new ContactReport(attachedStage);
    scene->mSceneSdfPath = db.getRecords()[sceneId].mKey;
    scene->mSupportSceneQuery = sceneDesc.supportSceneQueries;

    // setup callbacks
    scene->mFilterCallback.mInvertedCollisionFilter = sceneDesc.invertedFiltering;
    scene->mFilterCallback.mOmniPhysX = &OmniPhysX::getInstance();
    scene->mFilterCallback.mContactReport = scene->mContactReport;

    scene->mContactReportCallback.mOmniPhysX = &OmniPhysX::getInstance();
    scene->mContactReportCallback.mPhysXScene = scene;
    scene->mContactReportCallback.mContactReport = scene->mContactReport;

    PxScene* physXScene = createPhysicsScene(attachedStage, physxSetup, metersPerUnit, sceneDesc, &scene->mFilterCallback, &scene->mContactReportCallback);

    if (!physXScene)
    {
        SAFE_DELETE_SINGLE(scene->mContactReport);
        SAFE_DELETE_SINGLE(scene);
        return nullptr;
    }
    physXScene->setFilterShaderData((const void*)(&scene), sizeof(const void*));
    scene->mScene = physXScene;
    internal::InternalScene* internalScene = ICE_NEW(internal::InternalScene)(attachedStage, sceneDesc, physXScene);
    scene->mInternalScene = internalScene;

    scene->mSceneQueryUpdateMode = physXScene->getSceneQueryUpdateMode();

    scene->mControllerManager = PxCreateControllerManager(*physXScene);
    const float mpu = float(metersPerUnit);
    const float kpu = float(kilogramsPerUnit);

    // default scene material
    {
        scene->mMaterial = physxSetup.getPhysics()->createMaterial(sceneDesc.defaultMaterialDesc.staticFriction, sceneDesc.defaultMaterialDesc.dynamicFriction,
            sceneDesc.defaultMaterialDesc.restitution);

        if (!scene->mMaterial)
        {
            // ObjectKey-native diagnostic text (ADR-0019): textFor() is the pxr-free sibling of
            // pathFor(key).GetText() for exactly this "%s log formatting" use case.
            CARB_LOG_ERROR("Failed to create default material: %s\n",
                attachedStage.textFor(sceneDesc.defaultMaterialDesc.materialKey));
            scene->mMaterial = physxSetup.getPhysics()->createMaterial(0.5f, 0.5f, 0.5f);
        }

        if (scene->mMaterial)
        {
            scene->mMaterial->setFrictionCombineMode(
                (PxCombineMode::Enum)sceneDesc.defaultMaterialDesc.frictionCombineMode);
            scene->mMaterial->setRestitutionCombineMode(
                (PxCombineMode::Enum)sceneDesc.defaultMaterialDesc.restitutionCombineMode);
            scene->mMaterial->setDampingCombineMode((PxCombineMode::Enum)sceneDesc.defaultMaterialDesc.dampingCombineMode);
        }
        scene->mMaterialPath = sceneDesc.defaultMaterialDesc.materialKey;
    }

#if USE_PHYSX_GPU
    {
        // no conversion here, we expect the descriptor's parameter to be in the correct units
        const PhysxDeformableMaterialDesc& defaultMat = sceneDesc.defaultDeformableMaterialDesc;
        scene->mVolumeDeformableMaterial = physxSetup.getPhysics()->createDeformableVolumeMaterial(
            defaultMat.youngsModulus, defaultMat.poissonsRatio, defaultMat.dynamicFriction, defaultMat.elasticityDamping);

        scene->mVolumeDeformableMaterialPath = defaultMat.materialKey;
    }
    {
        // no conversion here, we expect the descriptor's parameter to be in the correct units
        const PhysxSurfaceDeformableMaterialDesc& defaultMat = sceneDesc.defaultSurfaceDeformableMaterialDesc;
        scene->mSurfaceDeformableMaterial = physxSetup.getPhysics()->createDeformableSurfaceMaterial(
            defaultMat.youngsModulus, defaultMat.poissonsRatio, defaultMat.dynamicFriction, defaultMat.surfaceThickness,
            defaultMat.surfaceBendStiffness, defaultMat.elasticityDamping, defaultMat.bendDamping);

        scene->mSurfaceDeformableMaterialPath = defaultMat.materialKey;
    }
    {
        scene->mPBDMaterial = physxSetup.getPhysics()->createPBDMaterial(sceneDesc.defaultPBDMaterialDesc.friction,
            sceneDesc.defaultPBDMaterialDesc.damping, sceneDesc.defaultPBDMaterialDesc.adhesion, sceneDesc.defaultPBDMaterialDesc.viscosity,
            sceneDesc.defaultPBDMaterialDesc.vorticityConfinement, sceneDesc.defaultPBDMaterialDesc.surfaceTension,
            sceneDesc.defaultPBDMaterialDesc.cohesion, 0.0f,
            0.0f, sceneDesc.defaultPBDMaterialDesc.cflCoefficient, sceneDesc.defaultPBDMaterialDesc.gravityScale);

        if (scene->mPBDMaterial)
        {
            scene->mPBDMaterial->setParticleFrictionScale(sceneDesc.defaultPBDMaterialDesc.particleFrictionScale);
            scene->mPBDMaterial->setParticleAdhesionScale(sceneDesc.defaultPBDMaterialDesc.particleAdhesionScale);
            scene->mPBDMaterial->setAdhesionRadiusScale(sceneDesc.defaultPBDMaterialDesc.adhesionOffsetScale);
        }

        scene->mPBDMaterialPath = sceneDesc.defaultPBDMaterialDesc.materialKey;
    }
#endif // USE_PHYSX_GPU

    scene->mTimeStepsPerSeconds = sceneDesc.timeStepsPerSecond;
    scene->mSceneUpdateType = sceneDesc.sceneUpdateType;
    scene->mInvertedCollisionGroupFilter = sceneDesc.invertedFiltering;
    return scene;
}

void PhysXScene::resetDefaultMaterial()
{
    usdparser::PhysxMaterialDesc defaultMaterialDesc;
    usdparser::setToDefault(defaultMaterialDesc);
    SAFE_RELEASE(mMaterial);
    mMaterial = OmniPhysX::getInstance().getPhysXSetup().getPhysics()->createMaterial(
        defaultMaterialDesc.staticFriction, defaultMaterialDesc.dynamicFriction,
        defaultMaterialDesc.restitution);
    mMaterialPath = omni::physics::parse::ObjectKey();
}

bool isRigidBodyDynamic(const omni::physx::usdparser::AttachedStage& attachedStage, omni::physx::usdparser::ObjectId id)
{
    PhysXType internalType = ePTRemoved;
    const internal::InternalDatabase::Record* objectRecord = attachedStage.getInternalPhysXDatabase().getFullRecord(internalType, id);
    if (!objectRecord)
        return false;

    if (internalType == ePTLink)
    {
        return true;
    }
    else if (internalType == ePTActor)
    {
        PxRigidActor* actor = (PxRigidActor*)objectRecord->mPtr;
        if (actor && actor->is<PxRigidDynamic>() && !(actor->is<PxRigidDynamic>()->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC))
            return true;
    }
    return false;
}

} // namespace physx
} // namespace omni
