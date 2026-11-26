// SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/**
 * @implements REQ-PARSE-CORE-003
 * @covers AC-2
 *
 * @implements REQ-PARSE-JOINT-006
 * @covers AC-1 AC-2 AC-3 AC-4 AC-6
 *
 * @implements REQ-SIM-ARTJOINTDRIVE-002
 * @covers AC-5
 *
 * @implements REQ-LOAD-JOINTLIMIT-001
 * @covers AC-5 AC-6 AC-7 AC-8 AC-9 AC-10
 */

// The gear/rack-joint hinge relationship reads below route through
// PhysXTools.h's ObjectKey/TokenId-keyed hasRelationship() / getRelationshipValue()
// / getJointAndLocalPose() siblings (ADR-0018/ADR-0019), so this file no longer
// needs SdfPath/TfToken directly. setArticulationDrivePositionTarget's diagnostic-
// logging jointKey argument (InternalScene.h) is now ObjectKey-typed and
// unconditional too, resolved to text via AttachedStage::textFor at the log site.
#include "PhysXPropertiesUpdate.h"
#include <omni/physics/parse/KnownTokens.h>
#include <PhysXTools.h>
#include <Setup.h>
#include <OmniPhysX.h>

#include <PhysXCustomJoint.h>
#include <JointLimitConversion.h>
#include <PhysXUSDProperties.h>

#include <usdLoad/AttachedStage.h>
#include <usdInterface/UsdInterface.h>

#include <carb/logging/Log.h>

#include <common/foundation/MatrixTools.h>

#include <PxPhysicsAPI.h>

OMNI_LOG_DECLARE_CHANNEL(kRoboticsLogChannel)

using namespace ::physx;
using namespace carb;
using namespace omni::physx;
using namespace omni::physx::usdparser;
using namespace omni::physx::internal;

// Resolves a dispatch-time TokenId back to its attribute-name string, for the
// substring/exact-match property dispatch a handful of these update* bodies
// still do on the raw name (D6 axis suffixes, limit field names, ...). Empty
// when the stage has no attached source.
static std::string tokenName(const AttachedStage& attachedStage, omni::physics::parse::TokenId property)
{
    const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
    return source ? std::string(source->tokenToString(property)) : std::string();
}

// Source-routed equivalent of
//   prim.IsA<UsdPhysicsJoint>() && prim.HasAPI(schemaName, instance)
// for the multi-apply joint-axis / drive-envelope APIs. `schemaName` is the
// registered applied-schema base name; the PhysxSchemaTokens schema-identifier
// tokens already carry that exact value, so they pass to forEachMultiApplyInstance
// unchanged (no schema-type-name normalisation needed).
//
// The plain typed-prim isA("PhysicsJoint") check uses KnownTokens'
// prim-type-name vocabulary (ADR-0018); tok.physicsJointType interns to
// "PhysicsJoint", the same schema-identifier string
// UsdSchemaRegistry::GetSchemaTypeName(TfType::Find<UsdPhysicsJoint>())
// used to produce.
static bool jointHasApiInstance(const AttachedStage& attachedStage,
                                omni::physics::parse::ObjectKey key,
                                omni::physics::parse::TokenId schemaName,
                                omni::physics::parse::TokenId instance)
{
    const omni::physics::parse::IPhysicsSource* src = attachedStage.getSource();
    if (!src)
        return false;
    omni::physics::parse::KnownTokens tok;
    tok.intern(*src);
    if (!src->isA(key, tok.physicsJointType))
        return false;
    const std::string appliedSchema =
        std::string(src->tokenToString(schemaName)) + ":" + std::string(src->tokenToString(instance));
    return src->hasSchema(key, src->internToken(appliedSchema));
}


////////////////////////////////////////////////////////////////////////////////////////////////////////
// joint

void wakeJointActors(PxJoint& joint)
{
    PxRigidActor* actor0 = nullptr;
    PxRigidActor* actor1 = nullptr;
    joint.getActors(actor0, actor1);
    if (actor0 && actor0->getType() == PxConcreteType::eRIGID_DYNAMIC)
    {
        ((PxRigidDynamic*)actor0)->wakeUp();
    }
    if (actor1 && actor1->getType() == PxConcreteType::eRIGID_DYNAMIC)
    {
        ((PxRigidDynamic*)actor1)->wakeUp();
    }        
}

void updateJointDriveLinearTarget(PxD6Joint* d6Joint, const PhysxJointDrive& jointDrive, uint32_t axisIndex, bool position)
{
    if (!position)
    {
        const PxVec3 angVel(0.0f, 0.0f, 0.0f);
        PxVec3 driveVel(0.0f, 0.0f, 0.0f);
        driveVel[axisIndex] = jointDrive.targetVelocity;
        d6Joint->setDriveVelocity(driveVel, angVel);
    }
    else
    {
        PxVec3 drivePos(0.0f, 0.0f, 0.0f);
        drivePos[axisIndex] = jointDrive.targetPosition;
        d6Joint->setDrivePosition(PxTransform(drivePos));
    }
}

void updateJointDriveAngularTarget(PxD6Joint* d6Joint, const PhysxJointDrive& jointDrive, uint32_t axisIndex, bool position)
{
    if (!position)
    {
        PxVec3 angVel(0.0f, 0.0f, 0.0f);
        const PxVec3 driveVel(0.0f, 0.0f, 0.0f);
        angVel[axisIndex] = jointDrive.targetVelocity;
        d6Joint->setDriveVelocity(driveVel, angVel);
    }
    else
    {
        const PxVec3 drivePos(0.0f, 0.0f, 0.0f);
        PxVec3 rotAxis(0.0f, 0.0f, 0.0f);
        rotAxis[axisIndex] = 1.0f;
        PxQuat rot(jointDrive.targetPosition, rotAxis);
        d6Joint->setDrivePosition(PxTransform(drivePos, rot));
    }
}

void updateArticulationJointDrive(const omni::physx::usdparser::PhysxJointDrive& drive, PxArticulationJointReducedCoordinate* joint, ::physx::PxArticulationAxis::Enum axis)
{
    PxArticulationReducedCoordinate& articulation = joint->getChildArticulationLink().getArticulation();
    if (articulation.getScene())
        articulation.wakeUp();
    joint->setDriveParams(axis, toPhysX(drive));
}

void updateJointDriveTarget(bool updatePos, PxD6Joint* d6Joint, const PhysxJointDrive* jointDrives)
{
    if (updatePos)
    {
        const PxVec3 posDrive(jointDrives[0].targetPosition, jointDrives[1].targetPosition, jointDrives[2].targetPosition);
        const PxQuat qx(jointDrives[3].targetPosition, PxVec3(1.0f, 0.0f, 0.0f));
        const PxQuat qy(jointDrives[4].targetPosition, PxVec3(0.0f, 1.0f, 0.0f));
        const PxQuat qz(jointDrives[5].targetPosition, PxVec3(0.0f, 0.0f, 1.0f));
        const PxQuat rot = qz * qy * qx;

        d6Joint->setDrivePosition(PxTransform(posDrive, rot));
    }
    else
    {
        const PxVec3 linVelDrive(jointDrives[0].targetVelocity, jointDrives[1].targetVelocity, jointDrives[2].targetVelocity);
        const PxVec3 angVelDrive(jointDrives[3].targetVelocity, jointDrives[4].targetVelocity, jointDrives[5].targetVelocity);
        d6Joint->setDriveVelocity(linVelDrive, angVelDrive);
    }
}

bool getD6ArticulationAxisFromLimit(const std::string& nameString, PxArticulationAxis::Enum& axis)
{
    // limit properties will have names like limit:rotY:physics:high
    if (nameString.find("limit:rotX") != std::string::npos)
    {
        axis = PxArticulationAxis::eTWIST;
        return true;
    }
    else if (nameString.find("limit:rotY") != std::string::npos)
    {
        axis = PxArticulationAxis::eSWING1;
        return true;
    }
    else if (nameString.find("limit:rotZ") != std::string::npos)
    {
        axis = PxArticulationAxis::eSWING2;
        return true;
    }
    return false;
}

bool getD6ArticulationAxisFromDrive(const std::string& nameString, PxArticulationAxis::Enum& axis)
{
    // drive properties will have names like drive:rotY:physics:targetPosition
    if (nameString.find("drive:rotX") != std::string::npos)
    {
        axis = PxArticulationAxis::eTWIST;
        return true;
    }
    else if (nameString.find("drive:rotY") != std::string::npos)
    {
        axis = PxArticulationAxis::eSWING1;
        return true;
    }
    else if (nameString.find("drive:rotZ") != std::string::npos)
    {
        axis = PxArticulationAxis::eSWING2;
        return true;
    }
    return false;
}

bool mapAxisToToken(const AttachedStage&, const omni::physics::parse::KnownTokens& tok, PxArticulationAxis::Enum& axis, omni::physics::parse::TokenId& token)
{
    if (axis == PxArticulationAxis::eTWIST) {
        token = tok.rotX;
        return true;
    } else if (axis == PxArticulationAxis::eSWING1) {
        token = tok.rotY;
        return true;
    } else if (axis == PxArticulationAxis::eSWING2) {
        token = tok.rotZ;
        return true;
    }
        return false;
}

bool getD6ArticulationAxisFromEnvelope(const std::string& nameString, PxArticulationAxis::Enum& axis)
{
    if (nameString.find("physxDrivePerformanceEnvelope:rotX") != std::string::npos)
    {
        axis = PxArticulationAxis::eTWIST;
        return true;
    }
    else if (nameString.find("physxDrivePerformanceEnvelope:rotY") != std::string::npos)
    {
        axis = PxArticulationAxis::eSWING1;
        return true;
    }
    else if (nameString.find("physxDrivePerformanceEnvelope:rotZ") != std::string::npos)
    {
        axis = PxArticulationAxis::eSWING2;
        return true;
    }
    return false;
}

bool getD6ArticulationAxisFromProperties(const std::string& nameString, PxArticulationAxis::Enum& axis)
{
    if (nameString.find("physxJointAxis:rotX") != std::string::npos)
    {
        axis = PxArticulationAxis::eTWIST;
        return true;
    }
    else if (nameString.find("physxJointAxis:rotY") != std::string::npos)
    {
        axis = PxArticulationAxis::eSWING1;
        return true;
    }
    else if (nameString.find("physxJointAxis:rotZ") != std::string::npos)
    {
        axis = PxArticulationAxis::eSWING2;
        return true;
    }
    return false;
}
bool getD6ArticulationAxisFromJointState(const std::string& nameString, PxArticulationAxis::Enum& axis)
{
    // state properties will have names like state:rotY:physics:position
    if (nameString.find("state:rotX") != std::string::npos)
    {
        axis = PxArticulationAxis::eTWIST;
        return true;
    }
    else if (nameString.find("state:rotY") != std::string::npos)
    {
        axis = PxArticulationAxis::eSWING1;
        return true;
    }
    else if (nameString.find("state:rotZ") != std::string::npos)
    {
        axis = PxArticulationAxis::eSWING2;
        return true;
    }
    return false;
}


void getAxisAndDrive(const std::string& nameString, int& index, PxD6Drive::Enum& drive)
{
    if (nameString.find("drive:transY") != std::string::npos)
    {
        index = 1;
        drive = PxD6Drive::eY;
    }
    else if (nameString.find("drive:transZ") != std::string::npos)
    {
        index = 2;
        drive = PxD6Drive::eZ;
    }
    else if (nameString.find("drive:rotX") != std::string::npos)
    {
        index = 3;
        drive = PxD6Drive::eTWIST;
    }
    else if (nameString.find("drive:rotY") != std::string::npos)
    {
        index = 4;
        drive = PxD6Drive::eSWING1;
    }
    else if (nameString.find("drive:rotZ") != std::string::npos)
    {
        index = 5;
        drive = PxD6Drive::eSWING2;
    }
}

bool updateDriveTargetInternal(const AttachedStage& attachedStage, ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode, bool position)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            PxArticulationReducedCoordinate& articulation = joint->getChildArticulationLink().getArticulation();
            if (articulation.getScene())
                articulation.wakeUp();

            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                data = degToRad(data);
                if (position)
                {
                    intJoint->setArticulationDrivePositionTarget(joint, ::physx::PxArticulationAxis::eTWIST, data, &attachedStage, objectRecord->mKey);
                }
                else
                {
                    intJoint->setArticulationDriveVelocityTarget(joint, ::physx::PxArticulationAxis::eTWIST, data);
                }
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                if (position)
                {
                    intJoint->setArticulationDrivePositionTarget(joint, ::physx::PxArticulationAxis::eX, data);
                }
                else
                {
                    intJoint->setArticulationDriveVelocityTarget(joint, ::physx::PxArticulationAxis::eX, data);
                }
            }
            break;
            case PxArticulationJointType::eFIX:
            case PxArticulationJointType::eSPHERICAL:
            {
                if (intJoint->mJointType == usdparser::eJointD6)
                {
                    PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                    const bool validAxis = getD6ArticulationAxisFromDrive(tokenName(attachedStage, property), axis);
                    if (validAxis)
                    {
                        data = degToRad(data);
                        if (position)
                        {
                            intJoint->setArticulationDrivePositionTarget(joint, axis, data);
                        }
                        else
                        {
                            intJoint->setArticulationDriveVelocityTarget(joint, axis, data);
                        }
                    }
                }
            }
            break;
            case PxArticulationJointType::eUNDEFINED:
                break;
            }
        }
    }
    else if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint)
        {
            switch (intJoint->mJointType)
            {
            case eJointRevolute:
            {
                if (position)
                {
                    intJoint->mJointDrive.targetPosition = degToRad(data);
                }
                else
                {
                    // preist: Switch the sign to be consistent with articulations and position drive behavior. Remove when changed in the SDK
                    // OM-42441
                    intJoint->mJointDrive.targetVelocity = -degToRad(data);
                }

                PxD6Joint* d6Joint = (PxD6Joint*)joint;
                updateJointDriveAngularTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, position);
            }
            break;
            case eJointPrismatic:
            {
                if (position)
                    intJoint->mJointDrive.targetPosition = data;
                else
                    intJoint->mJointDrive.targetVelocity = data;

                PxD6Joint* d6Joint = (PxD6Joint*)joint;
                updateJointDriveLinearTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, position);
            }
            break;
            case eJointD6:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;
                const std::string nameString = tokenName(attachedStage, property);
                bool updatePos = false;
                int index = 0;
                PxD6Drive::Enum drive = PxD6Drive::eX;
                getAxisAndDrive(nameString, index, drive);
                if (index > 2)
                    data = degToRad(data);
                if (position)
                {
                    updatePos = true;
                    intJoint->mJointDrives[index].targetPosition = data;
                }
                else
                {
                    // preist: Switch the sign to be consistent with articulations and position drive behavior. Remove when changed in the SDK
                    // OM-42441
                    intJoint->mJointDrives[index].targetVelocity = -data;
                }
                updateJointDriveTarget(updatePos, d6Joint, &intJoint->mJointDrives[0]);
            }
            break;
            default:
                break;
            }
        }
    }

    return true;
}

bool omni::physx::updateDriveTargetPosition(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);
    return updateDriveTargetInternal(attachedStage, objectId, property, timeCode, true);
}

bool omni::physx::updateDriveTargetVelocity(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);
    return updateDriveTargetInternal(attachedStage, objectId, property, timeCode, false);
}

bool omni::physx::updateDriveMaxForce(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                intJoint->mJointDrive.forceLimit = isfinite(data) ? data : FLT_MAX;
                updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eTWIST);
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                intJoint->mJointDrive.forceLimit = isfinite(data) ? data : FLT_MAX;
                updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eX);
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                if (intJoint->mJointType == usdparser::eJointD6)
                {
                    PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                    const bool validAxis = getD6ArticulationAxisFromDrive(tokenName(attachedStage, property), axis);
                    if (validAxis)
                    {
                        intJoint->mJointDrives[axis].forceLimit = isfinite(data) ? data : FLT_MAX;
                        updateArticulationJointDrive(intJoint->mJointDrives[axis], joint, axis);
                    }
                }
            }
            }
        }
    }
    else if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        intJoint->mJointDrive.forceLimit = isfinite(data) ? data : FLT_MAX;
        if (joint)
        {
            switch (intJoint->mJointType)
            {
            case eJointRevolute:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;

                PxD6JointDrive drive(intJoint->mJointDrive.stiffness, intJoint->mJointDrive.damping,
                    intJoint->mJointDrive.forceLimit, intJoint->mJointDrive.acceleration);
                d6Joint->setDrive(intJoint->mD6JointDrive, drive);
                updateJointDriveAngularTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, true);
                updateJointDriveAngularTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, false);
            }
            break;
            case eJointPrismatic:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;

                PxD6JointDrive drive(intJoint->mJointDrive.stiffness, intJoint->mJointDrive.damping,
                    intJoint->mJointDrive.forceLimit, intJoint->mJointDrive.acceleration);
                d6Joint->setDrive(intJoint->mD6JointDrive, drive);
                updateJointDriveLinearTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, true);
                updateJointDriveLinearTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, false);
            }
            break;
            case eJointD6:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;
                const std::string nameString = tokenName(attachedStage, property);
                int index = 0;
                PxD6Drive::Enum drive = PxD6Drive::eX;
                getAxisAndDrive(nameString, index, drive);
                intJoint->mJointDrives[index].forceLimit = data;
                PxD6JointDrive jointDrive(intJoint->mJointDrives[index].stiffness, intJoint->mJointDrives[index].damping,
                    intJoint->mJointDrives[index].forceLimit,
                    intJoint->mJointDrives[index].acceleration);
                d6Joint->setDrive(drive, jointDrive);
                updateJointDriveTarget(true, d6Joint, &intJoint->mJointDrives[0]);
                updateJointDriveTarget(false, d6Joint, &intJoint->mJointDrives[0]);
            }
            break;
            default:
                break;
            }
        }
    }

    return true;
}

bool omni::physx::updateDriveMaxActuatorVelocity(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
        omni::physics::parse::KnownTokens tok;
        if (source)
            tok.intern(*source);

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxDrivePerformanceEnvelopeAPI, tok.angular))
                {
                    intJoint->mJointDrive.maxActuatorVelocity = toPhysXMaxActuatorVelocity(data, true);
                    updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eTWIST);
                }
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxDrivePerformanceEnvelopeAPI, tok.linear))
                {       
                    intJoint->mJointDrive.maxActuatorVelocity = toPhysXMaxActuatorVelocity(data, false);
                    updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eX);
                }
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                if (intJoint->mJointType == usdparser::eJointD6)
                {
                    PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                    const bool validAxis = getD6ArticulationAxisFromEnvelope(tokenName(attachedStage, property), axis);
                    omni::physics::parse::TokenId token = tok.rotX;
                    if (validAxis)
                    {
                        mapAxisToToken(attachedStage, tok, axis, token);
                        if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxDrivePerformanceEnvelopeAPI, token))
                        {
                            intJoint->mJointDrives[axis].maxActuatorVelocity = toPhysXMaxActuatorVelocity(data, true);
                            updateArticulationJointDrive(intJoint->mJointDrives[axis], joint, axis);
                        }
                    }
                }
            }
            }
        }
    }
    return true;
}

bool omni::physx::updateDriveVelocityDependentResistance(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
        omni::physics::parse::KnownTokens tok;
        if (source)
            tok.intern(*source);

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxDrivePerformanceEnvelopeAPI, tok.angular))
                {
                    intJoint->mJointDrive.velocityDependentResistance = toPhysXVelocityDependentResistance(data, true);
                    updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eTWIST);
                }
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxDrivePerformanceEnvelopeAPI, tok.linear))
                {       
                    intJoint->mJointDrive.velocityDependentResistance = toPhysXVelocityDependentResistance(data, false);
                    updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eX);
                }
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                if (intJoint->mJointType == usdparser::eJointD6)
                {
                    PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                    const bool validAxis = getD6ArticulationAxisFromEnvelope(tokenName(attachedStage, property), axis);
                    omni::physics::parse::TokenId token = tok.rotX;
                    if (validAxis)
                    {
                        mapAxisToToken(attachedStage, tok, axis, token);
                        if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxDrivePerformanceEnvelopeAPI, token))
                        {
                            intJoint->mJointDrives[axis].velocityDependentResistance = toPhysXVelocityDependentResistance(data, true);
                            updateArticulationJointDrive(intJoint->mJointDrives[axis], joint, axis);
                        }
                    }
                }
            }
            }
        }
    }
    return true;
}

bool omni::physx::updateDriveSpeedEffortGradient(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
        omni::physics::parse::KnownTokens tok;
        if (source)
            tok.intern(*source);

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxDrivePerformanceEnvelopeAPI, tok.angular))
                {
                    intJoint->mJointDrive.speedEffortGradient = toPhysXSpeedEffortGradient(data, true);
                    updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eTWIST);
                }
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxDrivePerformanceEnvelopeAPI, tok.linear))
                {       
                    intJoint->mJointDrive.speedEffortGradient = toPhysXSpeedEffortGradient(data, false);
                    updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eX);
                }
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                if (intJoint->mJointType == usdparser::eJointD6)
                {
                    PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                    const bool validAxis = getD6ArticulationAxisFromEnvelope(tokenName(attachedStage, property), axis);
                    omni::physics::parse::TokenId token = tok.rotX;
                    if (validAxis)
                    {
                        mapAxisToToken(attachedStage, tok, axis, token);
                        if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxDrivePerformanceEnvelopeAPI, token))
                        {
                            intJoint->mJointDrives[axis].speedEffortGradient = toPhysXSpeedEffortGradient(data, true);
                            updateArticulationJointDrive(intJoint->mJointDrives[axis], joint, axis);
                        }
                    }
                }
            }
            }
        }
    }
    return true;
}

bool omni::physx::updateDriveDamping(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                // for rot dof stiffness and damping are in 1/deg in usd,
                //  so converting via radToDeg will convert correctly, i.e. 1 / (pi / 180) = 180 / pi
                intJoint->mJointDrive.damping = isfinite(data) ? radToDeg(data) : FLT_MAX;
                updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eTWIST);
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                intJoint->mJointDrive.damping = isfinite(data) ? data : FLT_MAX;
                updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eX);
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                if (intJoint->mJointType == usdparser::eJointD6)
                {
                    PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                    const bool validAxis = getD6ArticulationAxisFromDrive(tokenName(attachedStage, property), axis);
                    if (validAxis)
                    {
                        // for rot dof stiffness and damping are in 1/deg in usd,
                        //  so converting via radToDeg will convert correctly, i.e. 1 / (pi / 180) = 180 / pi
                        intJoint->mJointDrives[axis].damping = isfinite(data) ? radToDeg(data) : FLT_MAX;
                        updateArticulationJointDrive(intJoint->mJointDrives[axis], joint, axis);
                    }
                }
            }
            }
        }
    }
    else if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        intJoint->mJointDrive.damping = data;
        if (joint)
        {
            switch (intJoint->mJointType)
            {
            case eJointRevolute:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;
                // for rot dof stiffness and damping are in 1/deg in usd,
                //  so converting via radToDeg will convert correctly, i.e. 1 / (pi / 180) = 180 / pi
                intJoint->mJointDrive.damping = radToDeg(intJoint->mJointDrive.damping);
                PxD6JointDrive drive(intJoint->mJointDrive.stiffness, intJoint->mJointDrive.damping,
                    intJoint->mJointDrive.forceLimit, intJoint->mJointDrive.acceleration);
                d6Joint->setDrive(intJoint->mD6JointDrive, drive);
                updateJointDriveAngularTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, true);
                updateJointDriveAngularTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, false);
            }
            break;
            case eJointPrismatic:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;

                PxD6JointDrive drive(intJoint->mJointDrive.stiffness, intJoint->mJointDrive.damping,
                    intJoint->mJointDrive.forceLimit, intJoint->mJointDrive.acceleration);
                d6Joint->setDrive(intJoint->mD6JointDrive, drive);
                updateJointDriveLinearTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, true);
                updateJointDriveLinearTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, false);
            }
            break;
            case eJointD6:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;
                const std::string nameString = tokenName(attachedStage, property);
                int index = 0;
                PxD6Drive::Enum drive = PxD6Drive::eX;
                getAxisAndDrive(nameString, index, drive);
                // for rot dof (index >= 3) stiffness and damping are in 1/deg in usd,
                //  so converting via radToDeg will convert correctly, i.e. 1 / (pi / 180) = 180 / pi
                intJoint->mJointDrives[index].damping = index < 3 ? data : radToDeg(data);

                PxD6JointDrive jointDrive(intJoint->mJointDrives[index].stiffness, intJoint->mJointDrives[index].damping,
                    intJoint->mJointDrives[index].forceLimit,
                    intJoint->mJointDrives[index].acceleration);
                d6Joint->setDrive(drive, jointDrive);
                updateJointDriveTarget(true, d6Joint, &intJoint->mJointDrives[0]);
                updateJointDriveTarget(false, d6Joint, &intJoint->mJointDrives[0]);
            }
            break;
            default:
                break;
            }
        }
    }
    return true;
}

bool omni::physx::updateDriveStiffness(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                intJoint->mJointDrive.stiffness = isfinite(data) ? radToDeg(data) : FLT_MAX;
                updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eTWIST);
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                intJoint->mJointDrive.stiffness = isfinite(data) ? data : FLT_MAX;
                updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eX);
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                if (intJoint->mJointType == usdparser::eJointD6)
                {
                    PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                    const bool validAxis = getD6ArticulationAxisFromDrive(tokenName(attachedStage, property), axis);
                    if (validAxis)
                    {
                        intJoint->mJointDrives[axis].stiffness = isfinite(data) ? radToDeg(data) : FLT_MAX;
                        updateArticulationJointDrive(intJoint->mJointDrives[axis], joint, axis);
                    }
                }
            }
            }
        }
    }
    else if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        intJoint->mJointDrive.stiffness = data;
        if (joint)
        {
            switch (intJoint->mJointType)
            {
            case eJointRevolute:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;
                intJoint->mJointDrive.stiffness = radToDeg(intJoint->mJointDrive.stiffness);
                PxD6JointDrive drive(intJoint->mJointDrive.stiffness, intJoint->mJointDrive.damping,
                    intJoint->mJointDrive.forceLimit, intJoint->mJointDrive.acceleration);
                d6Joint->setDrive(intJoint->mD6JointDrive, drive);
                updateJointDriveAngularTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, true);
                updateJointDriveAngularTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, false);
            }
            break;
            case eJointPrismatic:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;

                PxD6JointDrive drive(intJoint->mJointDrive.stiffness, intJoint->mJointDrive.damping,
                    intJoint->mJointDrive.forceLimit, intJoint->mJointDrive.acceleration);
                d6Joint->setDrive(intJoint->mD6JointDrive, drive);
                updateJointDriveLinearTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, true);
                updateJointDriveLinearTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, false);
            }
            break;
            case eJointD6:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;
                const std::string nameString = tokenName(attachedStage, property);
                int index = 0;
                PxD6Drive::Enum drive = PxD6Drive::eX;
                getAxisAndDrive(nameString, index, drive);
                // for rot dof (index >= 3) stiffness and damping are in 1/deg in usd,
                //  so converting via radToDeg will convert correctly, i.e. 1 / (pi / 180) = 180 / pi
                intJoint->mJointDrives[index].stiffness = index < 3 ? data : radToDeg(data);
                PxD6JointDrive jointDrive(intJoint->mJointDrives[index].stiffness, intJoint->mJointDrives[index].damping,
                    intJoint->mJointDrives[index].forceLimit,
                    intJoint->mJointDrives[index].acceleration);
                d6Joint->setDrive(drive, jointDrive);
                updateJointDriveTarget(true, d6Joint, &intJoint->mJointDrives[0]);
                updateJointDriveTarget(false, d6Joint, &intJoint->mJointDrives[0]);
            }
            break;
            default:
                break;
            }
        }
    }

    return true;
}

bool omni::physx::updateDriveType(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);

    if (internalType == ePTLinkJoint)
    {
        const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
        if (!source)
            return true;
        omni::physics::parse::TokenId data;
        if (!getValue<omni::physics::parse::TokenId>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        omni::physics::parse::KnownTokens tok;
        tok.intern(*source);

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                intJoint->mJointDrive.acceleration = (data == tok.acceleration) ? true : false;
                updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eTWIST);
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                intJoint->mJointDrive.acceleration = (data == tok.acceleration) ? true : false;
                updateArticulationJointDrive(intJoint->mJointDrive, joint, ::physx::PxArticulationAxis::eX);
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                if (intJoint->mJointType == usdparser::eJointD6)
                {
                    PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                    const bool validAxis = getD6ArticulationAxisFromDrive(tokenName(attachedStage, property), axis);
                    if (validAxis)
                    {
                        intJoint->mJointDrives[axis].acceleration = (data == tok.acceleration) ? true : false;
                        updateArticulationJointDrive(intJoint->mJointDrives[axis], joint, axis);
                    }
                }
            }
            }
        }
    }
    else if (internalType == ePTJoint)
    {
        const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
        if (!source)
            return true;
        omni::physics::parse::TokenId data;
        if (!getValue<omni::physics::parse::TokenId>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        omni::physics::parse::KnownTokens tok;
        tok.intern(*source);

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        intJoint->mJointDrive.acceleration = (data == tok.acceleration) ? true : false;
        if (joint)
        {
            switch (intJoint->mJointType)
            {
            case eJointRevolute:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;

                PxD6JointDrive drive(intJoint->mJointDrive.stiffness, intJoint->mJointDrive.damping,
                    intJoint->mJointDrive.forceLimit, intJoint->mJointDrive.acceleration);
                d6Joint->setDrive(intJoint->mD6JointDrive, drive);
                updateJointDriveAngularTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, true);
                updateJointDriveAngularTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, false);
            }
            break;
            case eJointPrismatic:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;

                PxD6JointDrive drive(intJoint->mJointDrive.stiffness, intJoint->mJointDrive.damping,
                    intJoint->mJointDrive.forceLimit, intJoint->mJointDrive.acceleration);
                d6Joint->setDrive(intJoint->mD6JointDrive, drive);
                updateJointDriveLinearTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, true);
                updateJointDriveLinearTarget(d6Joint, intJoint->mJointDrive, intJoint->mAxisIndex, false);
            }
            break;
            case eJointD6:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;
                const std::string nameString = tokenName(attachedStage, property);
                int index = 0;
                PxD6Drive::Enum drive = PxD6Drive::eX;
                getAxisAndDrive(nameString, index, drive);
                intJoint->mJointDrives[index].acceleration =
                    (data == tok.acceleration) ? true : false;
                PxD6JointDrive jointDrive(intJoint->mJointDrives[index].stiffness, intJoint->mJointDrives[index].damping,
                    intJoint->mJointDrives[index].forceLimit,
                    intJoint->mJointDrives[index].acceleration);
                d6Joint->setDrive(drive, jointDrive);
                updateJointDriveTarget(true, d6Joint, &intJoint->mJointDrives[0]);
                updateJointDriveTarget(false, d6Joint, &intJoint->mJointDrives[0]);
            }
            break;
            default:
                break;
            }
        }
    }

    return true;
}


bool updateJointStateInternal(const AttachedStage& attachedStage, ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode, bool position)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            PxArticulationReducedCoordinate& articulation = joint->getChildArticulationLink().getArticulation();
            if (articulation.getScene())
                articulation.wakeUp();

            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                data = degToRad(data);
                if (position)
                {
                    intJoint->setArticulationJointPosition(joint, ::physx::PxArticulationAxis::eTWIST, data);
                    if (articulation.getScene())
                        articulation.updateKinematic(PxArticulationKinematicFlag::ePOSITION);
                }
                else
                {
                    intJoint->setArticulationJointVelocity(joint, ::physx::PxArticulationAxis::eTWIST, data);
                    if (articulation.getScene())
                        articulation.updateKinematic(PxArticulationKinematicFlag::eVELOCITY);
                }
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                if (position)
                {
                    intJoint->setArticulationJointPosition(joint, ::physx::PxArticulationAxis::eX, data);
                    if (articulation.getScene())
                        articulation.updateKinematic(PxArticulationKinematicFlag::ePOSITION);
                }
                else
                {
                    intJoint->setArticulationJointVelocity(joint, ::physx::PxArticulationAxis::eX, data);
                    if (articulation.getScene())
                        articulation.updateKinematic(PxArticulationKinematicFlag::eVELOCITY);
                }
            }
            break;
            case PxArticulationJointType::eFIX:
            case PxArticulationJointType::eSPHERICAL:
            {
                if (intJoint->mJointType == usdparser::eJointD6)
                {
                    PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                    const bool validAxis = getD6ArticulationAxisFromJointState(tokenName(attachedStage, property), axis);
                    if (validAxis)
                    {
                        data = degToRad(data);
                        if (position)
                        {
                            intJoint->setArticulationJointPosition(joint, axis, data);
                            if (articulation.getScene())
                                articulation.updateKinematic(PxArticulationKinematicFlag::ePOSITION);
                        }
                        else
                        {
                            intJoint->setArticulationJointVelocity(joint, axis, data);
                            if (articulation.getScene())
                                articulation.updateKinematic(PxArticulationKinematicFlag::eVELOCITY);
                        }
                    }
                }
            }
            break;
            case PxArticulationJointType::eUNDEFINED:
                break;
            }
        }
    }

    return true;
}

bool omni::physx::updateJointStatePosition(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);
    return updateJointStateInternal(attachedStage, objectId, property, timeCode, true);
}

bool omni::physx::updateJointStateVelocity(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);
    return updateJointStateInternal(attachedStage, objectId, property, timeCode, false);
}

// Whether a live limit value can be applied to an articulation joint. An open (infinite) bound is
// clamped by updateArticulationJointLimitHigh/Low as on joint creation. The cone angles of a
// spherical joint have no such conversion, so a non-finite one, like a NaN, needs a restart.
static bool isLiveArticulationLimitValue(const PxArticulationJointReducedCoordinate& joint, const InternalJoint& intJoint, const float data)
{
    if (std::isnan(data))
        return false;
    const bool sphericalCone = joint.getJointType() == PxArticulationJointType::eSPHERICAL && intJoint.mJointType != usdparser::eJointD6;
    return isfinite(data) || !sphericalCone;
}

// Whether the limit attribute `name` is one of the joint's own limits. Joint creation reads only
// the limit attributes of the joint's type: "physics:lowerLimit"/"physics:upperLimit" on a revolute
// or prismatic joint, the cone angles on a spherical joint, the min and max distance on a distance
// joint, and "limit:<axis>:physics:low"/"high" on a D6 joint. Every limit attribute registered for
// a live change dispatches by name alone, so one of another joint type on the prim, such as a D6
// "limit:rotX:physics:low" on a revolute joint, reaches the joint's handler too. It is ignored, as
// on creation; it used to land on the joint's own limit (REQ-LOAD-JOINTLIMIT-001 AC-10).
static bool isOwnLimitAttribute(const InternalJoint& intJoint, const std::string& name)
{
    switch (intJoint.mJointType)
    {
    case eJointRevolute:
    case eJointPrismatic:
        return name == "physics:lowerLimit" || name == "physics:upperLimit";
    case eJointSpherical:
        return name == "physics:coneAngle0Limit" || name == "physics:coneAngle1Limit";
    case eJointDistance:
        return name == "physics:minDistance" || name == "physics:maxDistance";
    case eJointD6:
        // "limit:<axis>:physics:low" or "limit:<axis>:physics:high". The handlers are registered for
        // exactly these fourteen names and the six typed-joint names above (ChangeRegister.cpp), and
        // dispatch by the exact token, so the prefix alone tells the two groups apart.
        return name.compare(0, 6, "limit:") == 0;
    default:
        return false;
    }
}

// The live bounds of the low/high limit pair that the attribute `name` belongs to: the revolute and
// prismatic "physics:lowerLimit"/"physics:upperLimit", or a D6 axis "limit:<axis>:physics:low"/
// "high". Null for a limit without such a pair, like a cone angle or a distance, and for a limit
// name of another joint type, such as one left on the prim after it was retyped, so it cannot
// stand in for the other bound of a limit the joint has.
static JointLiveLimitBounds* liveLimitBounds(InternalJoint& intJoint, const std::string& name)
{
    if (intJoint.mJointType == eJointRevolute || intJoint.mJointType == eJointPrismatic)
    {
        if (name == "physics:lowerLimit" || name == "physics:upperLimit")
            return &intJoint.mLiveLimits[0];
        return nullptr;
    }
    if (intJoint.mJointType != eJointD6)
        return nullptr;
    const char* const axes[] = { "transX", "transY", "transZ", "rotX", "rotY", "rotZ" };
    for (size_t i = 0; i < 6; i++)
    {
        const std::string prefix = std::string("limit:") + axes[i] + ":physics:";
        if (name == prefix + "low" || name == prefix + "high")
            return &intJoint.mLiveLimits[i];
    }
    return nullptr;
}

// Records a live low or high change in the limit pair it belongs to and returns the other bound of
// that pair, so the change sets both bounds as joint creation does. The limit then depends only on
// the authored bounds, not on the order in which a low and a high change are processed. The other
// bound is the value last delivered for it, not read back from the source: that read would resolve
// at the source's latest state, past the change being processed, and could fail
// (REQ-LOAD-JOINTLIMIT-001 AC-9). NaN, for a limit without a pair or an other bound not changed
// since the joint was created, tells the caller to keep the current other bound.
template <bool isHighLimit>
static float recordLiveLimitBound(InternalJoint& intJoint, const std::string& name, const float data)
{
    JointLiveLimitBounds* bounds = liveLimitBounds(intJoint, name);
    if (!bounds)
        return std::numeric_limits<float>::quiet_NaN();
    if (isHighLimit)
    {
        bounds->high = data;
        return bounds->low;
    }
    bounds->low = data;
    return bounds->high;
}

// Converts a live limit pair as on joint creation into `lower` and `upper`, which hold the current
// bounds. A NaN bound keeps the current one. A pair whose low ends up above its high is not set:
// creation would lock or skip such an axis, and a live update does not change the axis motion
// (REQ-LOAD-JOINTLIMIT-001 AC-7, AC-9).
template <typename Convert>
static bool convertLiveLimitPair(const float usdLow, const float usdHigh, Convert convert, PxReal& lower, PxReal& upper)
{
    const float newLower = std::isnan(usdLow) ? lower : convert(usdLow);
    const float newUpper = std::isnan(usdHigh) ? upper : convert(usdHigh);
    if (newLower > newUpper)
        return false;
    lower = newLower;
    upper = newUpper;
    return true;
}

static bool updateLinearLimitBounds(PxD6Joint& d6Joint, const PxD6Axis::Enum axis, const float usdLow, const float usdHigh)
{
    PxJointLinearLimitPair limitPair = d6Joint.getLinearLimit(axis);
    if (convertLiveLimitPair(usdLow, usdHigh, toLinearLimitBound, limitPair.lower, limitPair.upper))
        d6Joint.setLinearLimit(axis, limitPair);
    return true;
}

// Live update of a standalone revolute, prismatic or D6 axis limit from its authored low and high
// bounds. Returns false for a limit without a low/high pair, which the caller updates from the
// changed bound alone.
static bool updateJointLimitBounds(const AttachedStage& attachedStage, const InternalDatabase::Record& objectRecord,
                                   const std::string& name, const float usdLow, const float usdHigh)
{
    const auto toTwist = [](const float bound) { return toTwistLimitBound(degToRad(bound)); };
    const auto toPyramidSwing = [](const float bound) { return toPyramidSwingLimitBound(degToRad(bound)); };

    const InternalJoint& intJoint = *(const InternalJoint*)objectRecord.mInternalPtr;
    switch (intJoint.mJointType)
    {
    case eJointRevolute:
    {
        PxD6Joint& revJoint = *(PxD6Joint*)objectRecord.mPtr;
        PxJointAngularLimitPair limitPair = revJoint.getTwistLimit();
        if (convertLiveLimitPair(usdLow, usdHigh, toTwist, limitPair.lower, limitPair.upper))
        {
            checkRevoluteJointLimits(limitPair, attachedStage.textFor(objectRecord.mKey));
            revJoint.setTwistLimit(limitPair);
        }
        return true;
    }
    case eJointPrismatic:
        return updateLinearLimitBounds(*(PxD6Joint*)objectRecord.mPtr, (PxD6Axis::Enum)intJoint.mAxisIndex, usdLow, usdHigh);
    case eJointD6:
    {
        PxD6Joint& d6Joint = *(PxD6Joint*)objectRecord.mPtr;
        if (name.rfind("limit:transX:", 0) == 0)
            return updateLinearLimitBounds(d6Joint, PxD6Axis::eX, usdLow, usdHigh);
        if (name.rfind("limit:transY:", 0) == 0)
            return updateLinearLimitBounds(d6Joint, PxD6Axis::eY, usdLow, usdHigh);
        if (name.rfind("limit:transZ:", 0) == 0)
            return updateLinearLimitBounds(d6Joint, PxD6Axis::eZ, usdLow, usdHigh);
        if (name.rfind("limit:rotX:", 0) == 0)
        {
            PxJointAngularLimitPair limitPair = d6Joint.getTwistLimit();
            if (convertLiveLimitPair(usdLow, usdHigh, toTwist, limitPair.lower, limitPair.upper))
                d6Joint.setTwistLimit(limitPair);
            return true;
        }
        if (name.rfind("limit:rotY:", 0) == 0)
        {
            PxJointLimitPyramid limit = d6Joint.getPyramidSwingLimit();
            if (convertLiveLimitPair(usdLow, usdHigh, toPyramidSwing, limit.yAngleMin, limit.yAngleMax))
                d6Joint.setPyramidSwingLimit(limit);
            return true;
        }
        if (name.rfind("limit:rotZ:", 0) == 0)
        {
            PxJointLimitPyramid limit = d6Joint.getPyramidSwingLimit();
            if (convertLiveLimitPair(usdLow, usdHigh, toPyramidSwing, limit.zAngleMin, limit.zAngleMax))
                d6Joint.setPyramidSwingLimit(limit);
            return true;
        }
        return false;
    }
    default:
        return false;
    }
}

template <bool isHighLimit>
void computeArticulationJointLimitValueAndAxis
(const PxArticulationJointReducedCoordinate& joint, const InternalJoint& intJoint, const float& data, const std::string& propertyString,
 PxArticulationAxis::Enum& axis, float& limitToSet)
{
    axis = PxArticulationAxis::eCOUNT;
    limitToSet = data;
    switch (joint.getJointType())
    {
        case PxArticulationJointType::eREVOLUTE:
        case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            axis = PxArticulationAxis::eTWIST;
            limitToSet = degToRad(data);
            break;
        case PxArticulationJointType::ePRISMATIC:
            axis = PxArticulationAxis::eX;
            limitToSet = data;
            break;
        case PxArticulationJointType::eSPHERICAL:
            if (usdparser::eJointD6 == intJoint.mJointType)
            {
                const bool validAxis = getD6ArticulationAxisFromLimit(propertyString, axis);
                axis = validAxis ? axis : PxArticulationAxis::eCOUNT;
                limitToSet = degToRad(data);
            }
            else 
            {
                 // case USD spherical joint
                 // - limit high is called on ConeAngle1Limit change on PxArticulationAxis::eSWING2
                 // - limit low is called on ConeAngle0Limit change on PxArticulationAxis::eSWING1
                axis = isHighLimit ? PxArticulationAxis::eSWING2 : PxArticulationAxis::eSWING1;
                limitToSet = (data >= 0.0f) ? degToRad(data) : FLT_MAX;
            }
            break;
        case PxArticulationJointType::eFIX:
        case PxArticulationJointType::eUNDEFINED:
            break;
        default:
            break;
    }
}

// Sets both bounds of an articulation axis limit from the authored pair, converted and checked as
// on joint creation, so the limit does not depend on the order in which a low and a high change
// are processed (REQ-LOAD-JOINTLIMIT-001 AC-9). Without a usable other bound (NaN), only the
// changed bound is set against the current limit.
template <bool isHighLimit>
void updateArticulationJointLimitBounds
(const PxArticulationAxis::Enum axis, const float limitToSet, const float otherLimitToSet,
 PxArticulationJointReducedCoordinate* joint, const InternalJoint* intJoint)
{
    if (std::isnan(otherLimitToSet))
    {
        if (isHighLimit)
            intJoint->updateArticulationJointLimitHigh(joint, axis, limitToSet);
        else
            intJoint->updateArticulationJointLimitLow(joint, axis, limitToSet);
    }
    else if (isHighLimit)
        intJoint->setArticulationJointLimits(joint, axis, otherLimitToSet, limitToSet);
    else
        intJoint->setArticulationJointLimits(joint, axis, limitToSet, otherLimitToSet);
}

template <bool isHighLimit>
void updateArticulationJointLimit
(const PxArticulationAxis::Enum axis, const float limitToSet, const float otherLimitToSet,
 PxArticulationJointReducedCoordinate* joint, const InternalJoint* intJoint)
{
    switch (joint->getJointType())
    {
    case PxArticulationJointType::eREVOLUTE:
    case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
    case PxArticulationJointType::ePRISMATIC:
        updateArticulationJointLimitBounds<isHighLimit>(axis, limitToSet, otherLimitToSet, joint, intJoint);
        break;
    case PxArticulationJointType::eSPHERICAL:
    {
        if (intJoint->mJointType == usdparser::eJointD6)
        {
            updateArticulationJointLimitBounds<isHighLimit>(axis, limitToSet, otherLimitToSet, joint, intJoint);
        }
        else  
        {
            // case USD spherical joint
            // - limit high is called on ConeAngle1Limit change on PxArticulationAxis::eSWING2
            // - limit low is called on ConeAngle0Limit change on PxArticulationAxis::eSWING1
            joint->setLimitParams(axis, PxArticulationLimit(-limitToSet, limitToSet));
        }
    }
        break;
    case PxArticulationJointType::eFIX:
    case PxArticulationJointType::eUNDEFINED:
        break;
    default:
        break;
    }
}

template<bool isHighLimit>
bool emitArticulationJointLimitWarnings(const PxArticulationJointReducedCoordinate& joint, const char* jointPrimKey, const PxArticulationAxis::Enum axis)
{
    // Warn if the axis is invalid: unknown axis on a spherical joint, a fixed joint, or an undefined joint type.
    if(PxArticulationAxis::eCOUNT == axis)
    {
        const char jointTypeNames[3][16] = {"spherical", "fixed", "undefined"};
        const PxArticulationJointType::Enum jointType = joint.getJointType();
        PxU32 jointTypeNameId = 2;
        if(jointType == PxArticulationJointType::eSPHERICAL)
            jointTypeNameId = 0;
        else if(jointType == PxArticulationJointType::eFIX)
            jointTypeNameId = 1;
        const char* jointTypeName = jointTypeNames[jointTypeNameId];

        const char highOrLow[2][16] = {"high", "low"};

        OMNI_LOG_WARN(
            "Cannot update articulation joint %s limit on %s joint due to illegal joint axis: %s",
            isHighLimit ? highOrLow[0] : highOrLow[1], jointTypeName, jointPrimKey);
        return true;
    }

    // Warn if the joint was not originally configured as limited; runtime changes to the joint
    // motion type (free, limited, locked) are not supported.
    const PxArticulationMotion::Enum motion = joint.getMotion(axis);
    if(PxArticulationMotion::eLIMITED != motion)
    {
        if(isHighLimit)
        {
            OMNI_LOG_WARN(
                "Cannot update articulation joint high limit because the joint was not initially configured with limits: (%s)",
                 jointPrimKey);
        }
        else
        {
            OMNI_LOG_WARN(
                "Cannot update articulation joint low limit because the joint was not initially configured with limits: (%s)",
                 jointPrimKey);
        }
        return true;
    }

    return false;
}

bool omni::physx::updateLimitHigh(AttachedStage& attachedStage, ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            // A limit attribute of another joint type on the prim is ignored, as on creation.
            const std::string name = tokenName(attachedStage, property);
            if (!isOwnLimitAttribute(*intJoint, name))
                return true;

            if (!isLiveArticulationLimitValue(*joint, *intJoint, data))
            {
                OMNI_LOG_WARN(
                    kRoboticsLogChannel,
                    "Cannot change high limit to %2.f on %s during simulation. This change requires a simulation restart.",
                    data, attachedStage.textFor(objectRecord->mKey));
                return true;
            }

            // Work out which axis is addressed by the limit change and convert to radians as required.
            PxArticulationAxis::Enum axis = PxArticulationAxis::eCOUNT;
            float limitToSet = data;
            computeArticulationJointLimitValueAndAxis<true>(*joint, *intJoint, data, name, axis, limitToSet);

            // Skip the update if a warning was emitted.
            if(emitArticulationJointLimitWarnings<true>(*joint, attachedStage.textFor(objectRecord->mKey), axis))
                return true;

            // The low bound of the pair, converted like the changed one, so both are set together.
            const float otherData = recordLiveLimitBound<true>(*intJoint, name, data);
            PxArticulationAxis::Enum otherAxis = axis;
            float otherLimitToSet = otherData;
            computeArticulationJointLimitValueAndAxis<true>(*joint, *intJoint, otherData, name, otherAxis, otherLimitToSet);

            PxArticulationReducedCoordinate& articulation = joint->getChildArticulationLink().getArticulation();
            if (articulation.getScene())
                articulation.wakeUp();

            updateArticulationJointLimit<true>(axis, limitToSet, otherLimitToSet, joint, intJoint);
        }
    }
    else if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        // Revolute, prismatic and D6 axis bounds below are converted like on joint creation, so an
        // open (infinite) bound is clamped rather than ignored. The axis motion is left as it is;
        // see REQ-LOAD-JOINTLIMIT-001 AC-7 for how that differs from a reload.
        if (std::isnan(data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint)
        {
            // A limit attribute of another joint type on the prim is ignored, as on creation.
            const std::string nameString = tokenName(attachedStage, property);
            if (!isOwnLimitAttribute(*intJoint, nameString))
                return true;

            // Revolute, prismatic and D6 axis limits are set from both bounds of the pair.
            const float otherData = recordLiveLimitBound<true>(*intJoint, nameString, data);
            if (updateJointLimitBounds(attachedStage, *objectRecord, nameString, otherData, data))
                return true;

            switch (intJoint->mJointType)
            {
            case eJointSpherical:
            {
                if (!isfinite(data))
                    break;
                PxD6Joint* d6j = (PxD6Joint*)joint;
                PxJointLimitCone coneLimit = d6j->getSwingLimit();
                data = degToRad(data);
                coneLimit.zAngle = data;
                d6j->setSwingLimit(coneLimit);
            }
            break;
            case eJointDistance:
            {
                if (!isfinite(data))
                    break;
                PxDistanceJoint* distanceJoint = (PxDistanceJoint*)joint;
                if (data >= 0.0f)
                {
                    distanceJoint->setDistanceJointFlag(PxDistanceJointFlag::eMAX_DISTANCE_ENABLED, true);
                    distanceJoint->setMaxDistance(data);
                }
                else
                {
                    distanceJoint->setDistanceJointFlag(PxDistanceJointFlag::eMAX_DISTANCE_ENABLED, false);
                }
            }
            break;
            case eJointD6:
            {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;
                if (nameString == "limit:distance:physics:high" && isfinite(data))
                {
                    PxJointLinearLimit limit = d6Joint->getDistanceLimit();
                    limit.value = data;
                    d6Joint->setDistanceLimit(limit);
                }
            }
            break;
            default:
                break;
            }
        }
    }
    return true;
}

bool omni::physx::updateLimitLow(AttachedStage& attachedStage, ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    attachedStage.getPhysXPhysicsInterface()->finishSetup(attachedStage);

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            // A limit attribute of another joint type on the prim is ignored, as on creation.
            const std::string name = tokenName(attachedStage, property);
            if (!isOwnLimitAttribute(*intJoint, name))
                return true;

            if (!isLiveArticulationLimitValue(*joint, *intJoint, data))
            {
                OMNI_LOG_WARN(
                    kRoboticsLogChannel,
                    "Cannot change low limit to %2.f on %s during simulation. This change requires a simulation restart.",
                    data, attachedStage.textFor(objectRecord->mKey));
                return true;
            }

            // Work out which axis is addressed by the limit change and convert to radians as required.
            PxArticulationAxis::Enum axis;
            float limitToSet = data;
            computeArticulationJointLimitValueAndAxis<false>(*joint, *intJoint, data, name, axis, limitToSet);

            // Skip the update if a warning was emitted.
            if(emitArticulationJointLimitWarnings<false>(*joint, attachedStage.textFor(objectRecord->mKey), axis))
                return true;

            // The high bound of the pair, converted like the changed one, so both are set together.
            const float otherData = recordLiveLimitBound<false>(*intJoint, name, data);
            PxArticulationAxis::Enum otherAxis = axis;
            float otherLimitToSet = otherData;
            computeArticulationJointLimitValueAndAxis<false>(*joint, *intJoint, otherData, name, otherAxis, otherLimitToSet);

            PxArticulationReducedCoordinate& articulation = joint->getChildArticulationLink().getArticulation();
            if (articulation.getScene())
                articulation.wakeUp();

            updateArticulationJointLimit<false>(axis, limitToSet, otherLimitToSet, joint, intJoint);
        }
    }
    else if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        // Revolute, prismatic and D6 axis bounds below are converted like on joint creation, so an
        // open (infinite) bound is clamped rather than ignored. The axis motion is left as it is;
        // see REQ-LOAD-JOINTLIMIT-001 AC-7 for how that differs from a reload.
        if (std::isnan(data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint)
        {
            // A limit attribute of another joint type on the prim is ignored, as on creation.
            const std::string nameString = tokenName(attachedStage, property);
            if (!isOwnLimitAttribute(*intJoint, nameString))
                return true;

            // Revolute, prismatic and D6 axis limits are set from both bounds of the pair.
            const float otherData = recordLiveLimitBound<false>(*intJoint, nameString, data);
            if (updateJointLimitBounds(attachedStage, *objectRecord, nameString, data, otherData))
                return true;

            switch (intJoint->mJointType)
            {
            case eJointSpherical:
            {
                if (!isfinite(data))
                    break;
                PxD6Joint* d6j = (PxD6Joint*)joint;
                PxJointLimitCone coneLimit = d6j->getSwingLimit();
                data = degToRad(data);
                coneLimit.yAngle = data;
                d6j->setSwingLimit(coneLimit);
            }
            break;
            case eJointDistance:
            {
                if (!isfinite(data))
                    break;
                PxDistanceJoint* distanceJoint = (PxDistanceJoint*)joint;
                if (data >= 0.0f)
                {
                    distanceJoint->setDistanceJointFlag(PxDistanceJointFlag::eMIN_DISTANCE_ENABLED, true);
                    distanceJoint->setMinDistance(data);
                }
                else
                {
                    distanceJoint->setDistanceJointFlag(PxDistanceJointFlag::eMIN_DISTANCE_ENABLED, false);
                }
            }
            break;
            default:
                break;
            }
        }
    }

    return true;
}

bool omni::physx::updateEnableCollision(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        bool data;
        if (!getValue<bool>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        if (joint)
            joint->setConstraintFlag(PxConstraintFlag::eCOLLISION_ENABLED, data);
    }
    else if (internalType == ePTCustomJoint)
    {
        bool data;
        if (!getValue<bool>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        CustomPhysXJoint* joint = (CustomPhysXJoint*)objectRecord->mPtr;
        if (joint)
            joint->getConstraint()->setFlag(PxConstraintFlag::eCOLLISION_ENABLED, data);
    }

    return true;
}

bool omni::physx::updateBreakForce(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        if (joint)
        {
            float breakForce;
            float breakTorque;
            joint->getBreakForce(breakForce, breakTorque);
            breakForce = isfinite(data) ? data : FLT_MAX;
            joint->setBreakForce(breakForce, breakTorque);
        }
    }
    else if (internalType == ePTCustomJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        CustomPhysXJoint* joint = (CustomPhysXJoint*)objectRecord->mPtr;
        if (joint)
        {
            float breakForce;
            float breakTorque;
            joint->getConstraint()->getBreakForce(breakForce, breakTorque);
            breakForce = isfinite(data) ? data : FLT_MAX;
            joint->getConstraint()->setBreakForce(breakForce, breakTorque);
        }
    }

    return true;
}

bool omni::physx::updateBreakTorque(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        if (joint)
        {
            float breakForce;
            float breakTorque;
            joint->getBreakForce(breakForce, breakTorque);
            breakTorque = isfinite(data) ? data : FLT_MAX;
            joint->setBreakForce(breakForce, breakTorque);
        }
    }
    else if (internalType == ePTCustomJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        CustomPhysXJoint* joint = (CustomPhysXJoint*)objectRecord->mPtr;
        if (joint)
        {
            float breakForce;
            float breakTorque;
            joint->getConstraint()->getBreakForce(breakForce, breakTorque);
            breakTorque = isfinite(data) ? data : FLT_MAX;
            joint->getConstraint()->setBreakForce(breakForce, breakTorque);
        }
    }

    return true;
}

void wakeUpJointRigidsOrArticulations(PxRigidActor* actor0, PxRigidActor* actor1)
{
    if (actor0)
    {
        if(PxRigidDynamic* rigidLink = actor0->is<PxRigidDynamic>())
        {
            rigidLink->wakeUp();
        }
        else if(PxArticulationLink* articulationLink = actor0->is<PxArticulationLink>())
        {
            PxArticulationReducedCoordinate& articulation = articulationLink->getArticulation();
            if(articulation.getScene())
            {
                articulation.wakeUp();
            }
        }
    }
    if (actor1)
    {
        if(PxRigidDynamic* rigidLink = actor1->is<PxRigidDynamic>())
        {
            rigidLink->wakeUp();
        }
        else if(PxArticulationLink* articulationLink = actor1->is<PxArticulationLink>())
        {
            PxArticulationReducedCoordinate& articulation = articulationLink->getArticulation();
            if(articulation.getScene())
            {
                articulation.wakeUp();
            }
        }
    }
}

bool updateLocalPosInternal(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode, bool pose0)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        carb::Float3 data;
        if (!getValue<carb::Float3>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        if (joint)
        {
            const PxJointActorIndex::Enum actorIndex = pose0 ? PxJointActorIndex::eACTOR0 : PxJointActorIndex::eACTOR1;
            PxTransform localPose = joint->getLocalPose(actorIndex);
            PxRigidActor* actor0 = nullptr;
            PxRigidActor* actor1 = nullptr;
            joint->getActors(actor0, actor1);
            ObjectId actorObjectID = kInvalidObjectId;
            if(pose0)
            {
                if(actor0)
                {
                    actorObjectID = (ObjectId)actor0->userData;
                }
            }
            else
            {
                if(actor1)
                {
                    actorObjectID = (ObjectId)actor1->userData;
                }
            }
            localPose.p = toPhysX(data);
            if(actorObjectID != kInvalidObjectId)
            {
                const InternalDatabase::Record& actorRecord = db.getRecords()[actorObjectID];
                const PxVec3 scale =
                    omni::physx::getScale(getWorldTransform(attachedStage, actorRecord.mKey, timeCode));
                localPose.p = localPose.p.multiply(scale);
            }
            joint->setLocalPose(actorIndex, localPose);
            wakeUpJointRigidsOrArticulations(actor0, actor1);
        }
    }
    else if(internalType == ePTLinkJoint)
    {
        // OM-42711
        CARB_LOG_WARN_ONCE("Updating joint local poses in articulations is not supported after simulation start (Joint %s)", attachedStage.textFor(objectRecord->mKey));
    }

    return true;
}

bool omni::physx::updateLocalPos0(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    return updateLocalPosInternal(attachedStage, objectId, property, timeCode, true);
}

bool omni::physx::updateLocalPos1(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    return updateLocalPosInternal(attachedStage, objectId, property, timeCode, false);
}

bool updateLocalRotInternal(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode, bool pose0)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        carb::Float4 data;
        if (!getValue<carb::Float4>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            const PxJointActorIndex::Enum actorIndex = pose0 ? PxJointActorIndex::eACTOR0 : PxJointActorIndex::eACTOR1;
            PxTransform localPose = joint->getLocalPose(actorIndex);
            localPose.q = toPhysXQuat(data);
            intJoint->fixupLocalPose(localPose);
            joint->setLocalPose(actorIndex, localPose);
            PxRigidActor* actor0 = nullptr;
            PxRigidActor* actor1 = nullptr;
            joint->getActors(actor0, actor1);
            wakeUpJointRigidsOrArticulations(actor0, actor1);
        }
    }
    else if (internalType == ePTLinkJoint)
    {
        CARB_LOG_WARN_ONCE("Updating joint local poses in articulations is not supported after simulation start (Joint %s)", attachedStage.textFor(objectRecord->mKey));
        /* TODO PREIST: OM-42711
        GfQuatf data;
        if (!getValue<GfQuatf>(objectRecord->mPrim, property, timeCode, data))
            return true;

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            // pose0 && mLocalPose0IsParentPose -> update Parent
            // !pose0 && mLocalPose0IsParentPose -> update Child
            // pose0 && !mLocalPose0IsParentPose -> update Child
            // !pose0 && !mLocalPose0IsParentPose -> update Parent
            // -> XOR
            const bool updateChild = pose0 ^ intJoint->mLocalPose0IsParentPose;
            PxTransform localPose = updateChild ? joint->getChildPose() : joint->getParentPose();
            localPose.q = toPhysX(data);
            intJoint->fixupLocalPose(localPose);
            if (updateChild)
            {
                joint->setChildPose(localPose);
            }
            else
            {
                joint->setParentPose(localPose);
            }
        }
        */
    }

    return true;
}

bool omni::physx::updateLocalRot0(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    return updateLocalRotInternal(attachedStage, objectId, property, timeCode, true);
}

bool omni::physx::updateLocalRot1(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    return updateLocalRotInternal(attachedStage, objectId, property, timeCode, false);
}

bool omni::physx::updateGearRatio(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        const InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;

        if (intJoint->mJointType == eJointGear)
        {
            PxGearJoint* gearJoint = (PxGearJoint*)joint;
            if (gearJoint)
                gearJoint->setGearRatio(data);
        }
    }

    return true;
}

bool updateGearHinge(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode, bool hinge0)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        const InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;

        if (intJoint->mJointType == eJointGear)
        {
            PxGearJoint* gearJoint = (PxGearJoint*)joint;
            if (gearJoint)
            {
                PxTransform localPose(PxIdentity);
                PxRigidActor* actor0 = nullptr;
                PxRigidActor* actor1 = nullptr;
                gearJoint->getActors(actor0, actor1);
                PxBase* hinge = nullptr;
                if (hasRelationship(attachedStage, objectRecord->mKey, property))
                {
                    const PxBase* h0 = nullptr;
                    const PxBase* h1 = nullptr;
                    gearJoint->getHinges(h0, h1);

                    std::vector<omni::physics::parse::ObjectKey> hinges;
                    getRelationshipValue(attachedStage, objectRecord->mKey, property, hinges);

                    if (hinge0)
                    {
                        if (hinges.empty())
                        {
                            gearJoint->setHinges(nullptr, h1);
                        }
                        else
                        {
                            if (!getJointAndLocalPose(attachedStage, hinges[0], actor0, hinge, localPose))
                            {
                                CARB_LOG_ERROR(
                                    "Invalid configuration for gear joint(%s) - neither parent nor child link of hinge 0 (%s) refer to body 0.",
                                    attachedStage.textFor(objectRecord->mKey), attachedStage.textFor(hinges[0]));
                                return true;
                            }
                            gearJoint->setHinges(hinge, h1);
                            gearJoint->setLocalPose(::physx::PxJointActorIndex::eACTOR0, localPose);
                        }
                    }
                    else
                    {
                        if (hinges.empty())
                        {
                            gearJoint->setHinges(h0, nullptr);
                        }
                        else
                        {
                            if (!getJointAndLocalPose(attachedStage, hinges[0], actor1, hinge, localPose))
                            {
                                CARB_LOG_ERROR(
                                    "Invalid configuration for gear joint(%s) - neither parent nor child link of hinge 0 (%s) refer to body 0.",
                                    attachedStage.textFor(objectRecord->mKey), attachedStage.textFor(hinges[0]));
                                return true;
                            }
                            gearJoint->setHinges(h0, hinge);
                            gearJoint->setLocalPose(::physx::PxJointActorIndex::eACTOR1, localPose);
                        }
                    }
                }
            }                
        }
    }

    return true;
}

bool omni::physx::updateGearHinge0(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    return updateGearHinge(attachedStage, objectId, property, timeCode, true);
}

bool omni::physx::updateGearHinge1(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
return updateGearHinge(attachedStage, objectId, property, timeCode, false);
}

bool updateRackHingePrismatic(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode, bool hingeJointUpdate)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        const InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;

        if (intJoint->mJointType == eJointRackAndPinion)
        {
            PxRackAndPinionJoint* rackJoint = (PxRackAndPinionJoint*)joint;
            if (rackJoint)
            {
                PxTransform localPose(PxIdentity);
                PxRigidActor* actor0 = nullptr;
                PxRigidActor* actor1 = nullptr;
                rackJoint->getActors(actor0, actor1);
                PxBase* hinge = nullptr;
                if (hasRelationship(attachedStage, objectRecord->mKey, property))
                {
                    const PxBase* j0 = nullptr;
                    const PxBase* j1 = nullptr;
                    rackJoint->getJoints(j0, j1);

                    std::vector<omni::physics::parse::ObjectKey> hinges;
                    getRelationshipValue(attachedStage, objectRecord->mKey, property, hinges);
                    if (hingeJointUpdate)
                    {
                        if (hinges.empty())
                        {
                            rackJoint->setJoints(nullptr, j1);
                        }
                        else
                        {
                            if (!getJointAndLocalPose(attachedStage, hinges[0], actor0, hinge, localPose))
                            {
                                CARB_LOG_ERROR(
                                    "Invalid configuration for gear joint(%s) - neither parent nor child link of hinge 0 (%s) refer to body 0.",
                                    attachedStage.textFor(objectRecord->mKey), attachedStage.textFor(hinges[0]));
                                return true;
                            }
                            rackJoint->setJoints(hinge, j1);
                            rackJoint->setLocalPose(::physx::PxJointActorIndex::eACTOR0, localPose);
                        }
                    }
                    else
                    {
                        if (hinges.empty())
                        {
                            rackJoint->setJoints(j0, nullptr);
                        }
                        else
                        {
                            if (!getJointAndLocalPose(attachedStage, hinges[0], actor1, hinge, localPose))
                            {
                                CARB_LOG_ERROR(
                                    "Invalid configuration for gear joint(%s) - neither parent nor child link of hinge 0 (%s) refer to body 0.",
                                    attachedStage.textFor(objectRecord->mKey), attachedStage.textFor(hinges[0]));
                                return true;
                            }
                            rackJoint->setJoints(j0, hinge);
                            rackJoint->setLocalPose(::physx::PxJointActorIndex::eACTOR1, localPose);
                        }
                    }
                }
            }                
        }
    }

    return true;
}

bool omni::physx::updateRackHinge(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    return updateRackHingePrismatic(attachedStage, objectId, property, timeCode, true);
}

bool omni::physx::updateRackPrismatic(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
return updateRackHingePrismatic(attachedStage, objectId, property, timeCode, false);
}


bool omni::physx::updateRackPinionRatio(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
                                  omni::physics::parse::TokenId property,
                                  omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;        
        const InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;

        if (intJoint->mJointType == eJointRackAndPinion)
        {
            PxRackAndPinionJoint* rpJoint = (PxRackAndPinionJoint*)joint;
            // USD ratio is deg / distance - PhysX is rad / distance
            rpJoint->setRatio(omni::physx::degToRad(data));
        }
    }

    return true;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
// articulation
bool omni::physx::updateArticulationFixBase(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
    omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTArticulation)
    {
        bool data;
        if (!getValue<bool>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationReducedCoordinate* articulation = (PxArticulationReducedCoordinate*)objectRecord->mPtr;
        if (articulation)
        {
            articulation->setArticulationFlag(PxArticulationFlag::eFIX_BASE, data);
        }
    }

    return true;
}

bool omni::physx::updateArticulationSolverPositionIterationCount(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
    omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTArticulation)
    {
        int data;
        if (!getValue<int>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationReducedCoordinate* articulation = (PxArticulationReducedCoordinate*)objectRecord->mPtr;
        InternalArticulation* intArt = (InternalArticulation*)objectRecord->mInternalPtr;
        if (articulation && intArt)
        {
            PxU32 posIt, velIt;
            articulation->getSolverIterationCounts(posIt, velIt);
            const InternalScene* intScene = intArt->mPhysxScene->getInternalScene();
            data = intScene->clampPosIterationCount(data);
            articulation->setSolverIterationCounts(data, velIt);
        }
    }

    return true;
}

bool omni::physx::updateArticulationSolverVelocityIterationCount(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
    omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTArticulation)
    {
        int data;
        if (!getValue<int>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationReducedCoordinate* articulation = (PxArticulationReducedCoordinate*)objectRecord->mPtr;
        InternalArticulation* intArt = (InternalArticulation*)objectRecord->mInternalPtr;
        if (articulation && intArt)
        {
            PxU32 posIt, velIt;
            articulation->getSolverIterationCounts(posIt, velIt);
            const InternalScene* intScene = intArt->mPhysxScene->getInternalScene();
            data = intScene->clampVelIterationCount(data);
            articulation->setSolverIterationCounts(posIt, data);
        }
    }

    return true;
}

bool omni::physx::updateArticulationSleepThreshold(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
    omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTArticulation)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationReducedCoordinate* articulation = (PxArticulationReducedCoordinate*)objectRecord->mPtr;
        if (articulation)
        {
            articulation->setSleepThreshold(data);
        }
    }

    return true;
}

bool omni::physx::updateArticulationStabilizationThreshold(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
    omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTArticulation)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxArticulationReducedCoordinate* articulation = (PxArticulationReducedCoordinate*)objectRecord->mPtr;
        if (articulation)
        {
            articulation->setStabilizationThreshold(data);
        }
    }

    return true;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
// articulation link
bool omni::physx::updateArticulationMaxJointVelocity(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
    omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
        omni::physics::parse::KnownTokens tok;
        if (source)
            tok.intern(*source);

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        if (joint)
        {
            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, tok.angular))
                {
                    data =  isfinite(data) ? degToRad(data) : FLT_MAX;
                    joint->setMaxJointVelocity(PxArticulationAxis::eTWIST, data);
                }
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, tok.linear))
                {
                    data = isfinite(data) ? data : FLT_MAX;
                    joint->setMaxJointVelocity(PxArticulationAxis::eX, data);
                }
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                const bool validAxis = getD6ArticulationAxisFromProperties(tokenName(attachedStage, property), axis);
                omni::physics::parse::TokenId token = tok.rotX;
                if (validAxis)
                {
                    mapAxisToToken(attachedStage, tok, axis, token);
                    if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, token))
                    {
                        data = isfinite(data) ? degToRad(data) : FLT_MAX;
                        joint->setMaxJointVelocity(axis, data);
                    }
                }
            }
            case PxArticulationJointType::eFIX:
            case PxArticulationJointType::eUNDEFINED:
                break;
            }
        }
    }
    return true;
}

namespace
{
// The articulation joint behind a NewtonJointAPI edit, with the edited value clamped to the range parse
// time applies to Newton values, [0, FLT_MAX].
struct NewtonJointEdit
{
    const omni::physics::parse::IPhysicsSource* src = nullptr;
    omni::physics::parse::ObjectKey key;
    const omni::physics::parse::KnownTokens* tok = nullptr;
    PxArticulationJointReducedCoordinate* joint = nullptr;
    float value = 0.0f;
};

bool beginNewtonJointEdit(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
    omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode, NewtonJointEdit& edit)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();
    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord || internalType != ePTLinkJoint || !objectRecord->mPtr)
        return false;
    edit.src = attachedStage.getSource();
    edit.key = objectRecord->mKey;
    if (!edit.src || !edit.src->exists(edit.key))
        return false;
    if (!getValue<float>(attachedStage, edit.key, property, timeCode, edit.value))
        return false;
    if (!(edit.value >= 0.0f))
        edit.value = 0.0f;
    if (edit.value > FLT_MAX)
        edit.value = FLT_MAX;
    edit.tok = &attachedStage.getKnownTokens();
    edit.joint = static_cast<PxArticulationJointReducedCoordinate*>(objectRecord->mPtr);
    return true;
}

// A PhysxJointAxisAPI attribute of one axis instance, such as physxJointAxis:rotX:armature.
omni::physics::parse::TokenId perAxisAttribute(const NewtonJointEdit& edit, omni::physics::parse::TokenId instance, const char* name)
{
    return edit.src->internToken("physxJointAxis:" + std::string(edit.src->tokenToString(instance)) + ":" + name);
}

float perAxisValue(AttachedStage& attachedStage, const NewtonJointEdit& edit, omni::physics::parse::TokenId instance, const char* name,
                   float fallback = 0.0f)
{
    float value = fallback;
    getValue<float>(attachedStage, edit.key, perAxisAttribute(edit, instance, name), omni::physics::parse::ReadTime::defaultTime(), value);
    return value;
}

// NewtonJointAPI values apply to every axis of the joint, but an axis whose PhysxJointAxisAPI has an opinion
// on the same quantity keeps it, decided by the hasAxis*Opinion checks the parser uses. Calls apply(axis, rotational) for the remaining axes,
// waking the articulation before the first one; hasOpinion(instance) decides for one applied PhysxJointAxisAPI instance.
template <typename HasOpinion, typename Apply>
void applyToAxesWithoutOpinion(AttachedStage& attachedStage, const NewtonJointEdit& edit, HasOpinion hasOpinion, Apply apply)
{
    auto withoutOpinion = [&](omni::physics::parse::TokenId instance) {
        return !jointHasApiInstance(attachedStage, edit.key, edit.tok->physxJointAxisAPI, instance) || !hasOpinion(instance);
    };
    bool woken = false;
    auto wakeAndApply = [&](PxArticulationAxis::Enum axis, bool rotational) {
        if (!woken)
        {
            PxArticulationReducedCoordinate& articulation = edit.joint->getChildArticulationLink().getArticulation();
            if (articulation.getScene())
                articulation.wakeUp();
            woken = true;
        }
        apply(axis, rotational);
    };
    switch (edit.joint->getJointType())
    {
        case PxArticulationJointType::eREVOLUTE:
        case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            if (withoutOpinion(edit.tok->angular))
                wakeAndApply(PxArticulationAxis::eTWIST, true);
            break;
        case PxArticulationJointType::ePRISMATIC:
            if (withoutOpinion(edit.tok->linear))
                wakeAndApply(PxArticulationAxis::eX, false);
            break;
        case PxArticulationJointType::eSPHERICAL:
            for (PxArticulationAxis::Enum axis : { PxArticulationAxis::eTWIST, PxArticulationAxis::eSWING1, PxArticulationAxis::eSWING2 })
            {
                omni::physics::parse::TokenId token;
                if (mapAxisToToken(attachedStage, *edit.tok, axis, token) && withoutOpinion(token))
                    wakeAndApply(axis, true);
            }
            break;
        default:
            break;
    }
}
} // namespace

// newton:velocityLimit, deg/s on angular axes.
bool omni::physx::updateNewtonJointVelocityLimit(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
    omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    NewtonJointEdit edit;
    if (!beginNewtonJointEdit(attachedStage, objectId, property, timeCode, edit))
        return true;
    // Match attachment: Newton wins when finite; otherwise use the legacy fallback.
    if (!omni::physics::parse::hasAxisVelocityLimitOpinion(edit.value))
    {
        float legacyVelocity = FLT_MAX;
        getValue<float>(attachedStage, edit.key, edit.tok->physxJointMaxJointVelocity,
                        omni::physics::parse::ReadTime::defaultTime(), legacyVelocity);
        if (omni::physics::parse::hasAxisVelocityLimitOpinion(legacyVelocity))
            edit.value = PxMax(0.0f, legacyVelocity);
    }
    applyToAxesWithoutOpinion(attachedStage, edit,
        [&](omni::physics::parse::TokenId instance) {
            return omni::physics::parse::hasAxisVelocityLimitOpinion(perAxisValue(attachedStage, edit, instance, "maxJointVelocity", FLT_MAX));
        },
        [&](PxArticulationAxis::Enum axis, bool rotational) {
            edit.joint->setMaxJointVelocity(axis, rotational && edit.value < FLT_MAX ? degToRad(edit.value) : edit.value);
        });
    return true;
}

bool omni::physx::updateNewtonJointArmature(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
    omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    NewtonJointEdit edit;
    if (!beginNewtonJointEdit(attachedStage, objectId, property, timeCode, edit))
        return true;
    applyToAxesWithoutOpinion(attachedStage, edit,
        [&](omni::physics::parse::TokenId instance) {
            return omni::physics::parse::hasAxisArmatureOpinion(perAxisValue(attachedStage, edit, instance, "armature"));
        },
        [&](PxArticulationAxis::Enum axis, bool) { edit.joint->setArmature(axis, edit.value); });
    return true;
}

// newton:friction is a Coulomb effort; it sets both the static and the dynamic friction effort.
bool omni::physx::updateNewtonJointFriction(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
    omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    NewtonJointEdit edit;
    if (!beginNewtonJointEdit(attachedStage, objectId, property, timeCode, edit))
        return true;
    applyToAxesWithoutOpinion(attachedStage, edit,
        [&](omni::physics::parse::TokenId instance) {
            return omni::physics::parse::hasAxisFrictionOpinion(perAxisValue(attachedStage, edit, instance, "staticFrictionEffort"),
                                                                perAxisValue(attachedStage, edit, instance, "dynamicFrictionEffort"));
        },
        [&](PxArticulationAxis::Enum axis, bool) {
            PxJointFrictionParams params = edit.joint->getFrictionParams(axis);
            params.staticFrictionEffort = edit.value;
            params.dynamicFrictionEffort = edit.value;
            edit.joint->setFrictionParams(axis, params);
        });
    return true;
}

// newton:damping is the viscous friction coefficient, per degree on angular axes like the per-axis value.
bool omni::physx::updateNewtonJointDamping(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
    omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    NewtonJointEdit edit;
    if (!beginNewtonJointEdit(attachedStage, objectId, property, timeCode, edit))
        return true;
    applyToAxesWithoutOpinion(attachedStage, edit,
        [&](omni::physics::parse::TokenId instance) {
            return omni::physics::parse::hasAxisViscousFrictionOpinion(perAxisValue(attachedStage, edit, instance, "viscousFrictionCoefficient"));
        },
        [&](PxArticulationAxis::Enum axis, bool rotational) {
            PxJointFrictionParams params = edit.joint->getFrictionParams(axis);
            params.viscousFrictionCoefficient = rotational ? radToDeg(edit.value) : edit.value;
            edit.joint->setFrictionParams(axis, params);
        });
    return true;
}

bool omni::physx::updateArticulationArmature(AttachedStage& attachedStage, ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
        omni::physics::parse::KnownTokens tok;
        if (source)
            tok.intern(*source);

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            PxArticulationReducedCoordinate& articulation = joint->getChildArticulationLink().getArticulation();
            if (articulation.getScene())
                articulation.wakeUp();

            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, tok.angular))
                {
                    data = isfinite(data) ? data : FLT_MAX;
                    joint->setArmature(PxArticulationAxis::eTWIST, data);
                }
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, tok.linear))
                {
                    data = isfinite(data) ? data : FLT_MAX;
                    joint->setArmature(PxArticulationAxis::eX, data);
                }
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                const bool validAxis = getD6ArticulationAxisFromProperties(tokenName(attachedStage, property), axis);
                omni::physics::parse::TokenId token = tok.rotX;
                if (validAxis)
                {
                    mapAxisToToken(attachedStage, tok, axis, token);
                    if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, token))
                    {
                        data = isfinite(data) ? data : FLT_MAX;
                        joint->setArmature(axis, data);
                    }
                }
            }
            case PxArticulationJointType::eFIX:
            case PxArticulationJointType::eUNDEFINED:
                break;
            }
        }
    }

    return true;
}

bool omni::physx::updateArticulationStaticFrictionEffort(AttachedStage& attachedStage, ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
        omni::physics::parse::KnownTokens tok;
        if (source)
            tok.intern(*source);

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            PxArticulationReducedCoordinate& articulation = joint->getChildArticulationLink().getArticulation();
            if (articulation.getScene())
                articulation.wakeUp();

            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, tok.angular))
                {
                    PxJointFrictionParams params = joint->getFrictionParams(PxArticulationAxis::eTWIST);
                    params.staticFrictionEffort = isfinite(data) ? data : FLT_MAX;
                    joint->setFrictionParams(PxArticulationAxis::eTWIST, params);
                }
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, tok.linear))
                {
                    PxJointFrictionParams params = joint->getFrictionParams(PxArticulationAxis::eX);
                    params.staticFrictionEffort = isfinite(data) ? data : FLT_MAX;
                    joint->setFrictionParams(PxArticulationAxis::eX, params);
                }
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                const bool validAxis = getD6ArticulationAxisFromProperties(tokenName(attachedStage, property), axis);
                omni::physics::parse::TokenId token = tok.rotX;
                if (validAxis)
                    {
                        mapAxisToToken(attachedStage, tok, axis, token);
                        if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, token))
                        {
                            PxJointFrictionParams params = joint->getFrictionParams(axis);
                            params.staticFrictionEffort = isfinite(data) ? data : FLT_MAX;
                            joint->setFrictionParams(axis, params);
                        }
                    }
                    
            }
            case PxArticulationJointType::eFIX:
            case PxArticulationJointType::eUNDEFINED:
                break;
            }
        }
    }

    return true;
}

bool omni::physx::updateArticulationDynamicFrictionEffort(AttachedStage& attachedStage, ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
        omni::physics::parse::KnownTokens tok;
        if (source)
            tok.intern(*source);

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            PxArticulationReducedCoordinate& articulation = joint->getChildArticulationLink().getArticulation();
            if (articulation.getScene())
                articulation.wakeUp();

            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, tok.angular))
                {
                    PxJointFrictionParams params = joint->getFrictionParams(PxArticulationAxis::eTWIST);
                    params.dynamicFrictionEffort = isfinite(data) ? data : FLT_MAX;
                    joint->setFrictionParams(PxArticulationAxis::eTWIST, params);
                }
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, tok.linear))
                {
                    PxJointFrictionParams params = joint->getFrictionParams(PxArticulationAxis::eX);
                    params.dynamicFrictionEffort = isfinite(data) ? data : FLT_MAX;
                    joint->setFrictionParams(PxArticulationAxis::eX, params);
                }
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                const bool validAxis = getD6ArticulationAxisFromProperties(tokenName(attachedStage, property), axis);
                omni::physics::parse::TokenId token = tok.rotX;
                if (validAxis)
                    {
                        mapAxisToToken(attachedStage, tok, axis, token);
                        if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, token))
                        {
                            PxJointFrictionParams params = joint->getFrictionParams(axis);
                            params.dynamicFrictionEffort = isfinite(data) ? data : FLT_MAX;
                            joint->setFrictionParams(axis, params);
                        }
                    }
                    
            }
            case PxArticulationJointType::eFIX:
            case PxArticulationJointType::eUNDEFINED:
                break;
            }
        }
    }

    return true;
}

bool omni::physx::updateArticulationViscousFrictionCoefficient(AttachedStage& attachedStage, ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTLinkJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
        omni::physics::parse::KnownTokens tok;
        if (source)
            tok.intern(*source);

        PxArticulationJointReducedCoordinate* joint = (PxArticulationJointReducedCoordinate*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint && intJoint)
        {
            PxArticulationReducedCoordinate& articulation = joint->getChildArticulationLink().getArticulation();
            if (articulation.getScene())
                articulation.wakeUp();

            switch (joint->getJointType())
            {
            case PxArticulationJointType::eREVOLUTE:
            case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, tok.angular))
                {
                    PxJointFrictionParams params = joint->getFrictionParams(PxArticulationAxis::eTWIST);
                    params.viscousFrictionCoefficient = isfinite(data) ? radToDeg(data) : FLT_MAX; // torque * second / degrees
                    joint->setFrictionParams(PxArticulationAxis::eTWIST, params);
                }
            }
            break;
            case PxArticulationJointType::ePRISMATIC:
            {
                if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, tok.linear))
                {
                    PxJointFrictionParams params = joint->getFrictionParams(PxArticulationAxis::eX);
                    params.viscousFrictionCoefficient = isfinite(data) ? data : FLT_MAX;;
                    joint->setFrictionParams(PxArticulationAxis::eX, params);
                }
            }
            break;
            case PxArticulationJointType::eSPHERICAL:
            {
                PxArticulationAxis::Enum axis = PxArticulationAxis::eTWIST;
                const bool validAxis = getD6ArticulationAxisFromProperties(tokenName(attachedStage, property), axis);
                omni::physics::parse::TokenId token = tok.rotX;
                if (validAxis)
                    {
                        mapAxisToToken(attachedStage, tok, axis, token);
                        if (jointHasApiInstance(attachedStage, objectRecord->mKey, tok.physxJointAxisAPI, token))
                        {
                            PxJointFrictionParams params = joint->getFrictionParams(axis);
                            params.viscousFrictionCoefficient = isfinite(data) ? radToDeg(data) : FLT_MAX; // torque * second / degrees
                            joint->setFrictionParams(axis, params);
                        }
                    }
                    
            }
            case PxArticulationJointType::eFIX:
            case PxArticulationJointType::eUNDEFINED:
                break;
            }
        }
    }

    return true;
}


bool updateLimitField(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId,
                      omni::physics::parse::TokenId property,
                      omni::physics::parse::ReadTime timeCode,
                      PxReal PxJointAngularLimitPair::*angularField,
                      PxReal PxJointLinearLimitPair::*linearField,
                      PxReal PxJointLimitCone::*coneField,
                      PxReal PxJointLimitPyramid::*pyramidField,
                      void (PxDistanceJoint::*distanceFunc)(PxReal),
                      const char* const d6Tokens[6])
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        InternalJoint* intJoint = (InternalJoint*)objectRecord->mInternalPtr;
        if (joint)
        {
            switch (intJoint->mJointType)
            {
            case eJointRevolute: {
                PxD6Joint* revJoint = (PxD6Joint*)joint;
                PxJointAngularLimitPair limitPair = revJoint->getTwistLimit();
                limitPair.*angularField = data;
                checkRevoluteJointLimits(limitPair, attachedStage.textFor(objectRecord->mKey));
                revJoint->setTwistLimit(limitPair);
            }
            break;
            case eJointPrismatic: {
                PxD6Joint* prismJoint = (PxD6Joint*)joint;
                PxJointLinearLimitPair limitPair = prismJoint->getLinearLimit((PxD6Axis::Enum)intJoint->mAxisIndex);
                limitPair.*linearField = data;
                prismJoint->setLinearLimit((PxD6Axis::Enum)intJoint->mAxisIndex, limitPair);
            }
            break;
            case eJointSpherical: {
                PxD6Joint* d6j = (PxD6Joint*)joint;
                PxJointLimitCone coneLimit = d6j->getSwingLimit();
                coneLimit.*coneField = data;
                d6j->setSwingLimit(coneLimit);
            }
            break;
            case eJointDistance: {
                PxDistanceJoint* distanceJoint = (PxDistanceJoint*)joint;
                if(distanceFunc)
                {
                    (distanceJoint->*distanceFunc)(data);
                }
            }
            break;
            case eJointD6: {
                PxD6Joint* d6Joint = (PxD6Joint*)joint;
                const omni::physics::parse::IPhysicsSource* source = attachedStage.getSource();
                const std::string nameString = source ? std::string(source->tokenToString(property)) : std::string();
                if (nameString == d6Tokens[0])
                {
                    PxJointLinearLimitPair limitPair = d6Joint->getLinearLimit(PxD6Axis::eX);
                    limitPair.*linearField = data;
                    d6Joint->setLinearLimit(PxD6Axis::eX, limitPair);
                }
                else if (nameString == d6Tokens[1])
                {
                    PxJointLinearLimitPair limitPair = d6Joint->getLinearLimit(PxD6Axis::eY);
                    limitPair.*linearField = data;
                    d6Joint->setLinearLimit(PxD6Axis::eY, limitPair);
                }
                else if (nameString == d6Tokens[2])
                {
                    PxJointLinearLimitPair limitPair = d6Joint->getLinearLimit(PxD6Axis::eZ);
                    limitPair.*linearField = data;
                    d6Joint->setLinearLimit(PxD6Axis::eZ, limitPair);
                }
                else if (nameString == d6Tokens[3])
                {
                    PxJointAngularLimitPair limitPair = d6Joint->getTwistLimit();
                    limitPair.*angularField = data;
                    d6Joint->setTwistLimit(limitPair);
                }
                else if (nameString == d6Tokens[4])
                {
                    PxJointLimitPyramid limitPair = d6Joint->getPyramidSwingLimit();
                    limitPair.*pyramidField = data;
                    d6Joint->setPyramidSwingLimit(limitPair);
                }
                else if (nameString == d6Tokens[5])
                {
                    PxJointLimitPyramid limitPair = d6Joint->getPyramidSwingLimit();
                    limitPair.*pyramidField = data;
                    d6Joint->setPyramidSwingLimit(limitPair);
                }
            }
            break;
            default:
                break;
            }
        }
    }
    return true;
}

bool omni::physx::updateLimitBounceThreshold(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    static const char* const d6Tokens[] =
    {
        "physxLimit:transX:bounceThreshold",
        "physxLimit:transY:bounceThreshold",
        "physxLimit:transZ:bounceThreshold",
        "physxLimit:rotX:bounceThreshold",
        "physxLimit:rotY:bounceThreshold",
        "physxLimit:rotZ:bounceThreshold"
    };
    return updateLimitField(attachedStage, objectId, property, timeCode,
                            &PxJointAngularLimitPair::bounceThreshold,
                            &PxJointLinearLimitPair::bounceThreshold,
                            &PxJointLimitCone::bounceThreshold,
                            &PxJointLimitPyramid::bounceThreshold,
                            nullptr,
                            d6Tokens);
}

bool omni::physx::updateLimitDamping(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    static const char* const d6Tokens[] =
    {
        "physxLimit:transX:damping",
        "physxLimit:transY:damping",
        "physxLimit:transZ:damping",
        "physxLimit:rotX:damping",
        "physxLimit:rotY:damping",
        "physxLimit:rotZ:damping"
    };
    return updateLimitField(attachedStage, objectId, property, timeCode,
                            &PxJointAngularLimitPair::damping,
                            &PxJointLinearLimitPair::damping,
                            &PxJointLimitCone::damping,
                            &PxJointLimitPyramid::damping,
                            &PxDistanceJoint::setDamping,
                            d6Tokens);
}

bool omni::physx::updateLimitRestitution(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    static const char* const d6Tokens[] =
    {
        "physxLimit:transX:restitution",
        "physxLimit:transY:restitution",
        "physxLimit:transZ:restitution",
        "physxLimit:rotX:restitution",
        "physxLimit:rotY:restitution",
        "physxLimit:rotZ:restitution"
    };
    return updateLimitField(attachedStage, objectId, property, timeCode,
                            &PxJointAngularLimitPair::restitution,
                            &PxJointLinearLimitPair::restitution,
                            &PxJointLimitCone::restitution,
                            &PxJointLimitPyramid::restitution,
                            nullptr,
                            d6Tokens);
}

bool omni::physx::updateLimitStiffness(AttachedStage& attachedStage, omni::physx::usdparser::ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    static const char* const d6Tokens[] =
    {
        "physxLimit:transX:stiffness",
        "physxLimit:transY:stiffness",
        "physxLimit:transZ:stiffness",
        "physxLimit:rotX:stiffness",
        "physxLimit:rotY:stiffness",
        "physxLimit:rotZ:stiffness"
    };
    return updateLimitField(attachedStage, objectId, property, timeCode,
                            &PxJointAngularLimitPair::stiffness,
                            &PxJointLinearLimitPair::stiffness,
                            &PxJointLimitCone::stiffness,
                            &PxJointLimitPyramid::stiffness,
                            &PxDistanceJoint::setStiffness,
                            d6Tokens);
}

bool omni::physx::updateDistanceJointSpringDamping(AttachedStage& attachedStage, ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        PxDistanceJoint* dj = joint->is<PxDistanceJoint>();
        if (dj)
        {
            dj->setDamping(data);
            wakeJointActors(*dj);
        }
    }

    return true;
}

bool omni::physx::updateDistanceJointSpringStiffness(AttachedStage& attachedStage, ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        float data;
        if (!getValue<float>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        PxDistanceJoint* dj = joint->is<PxDistanceJoint>();
        if (dj)
        {
            dj->setStiffness(data);
            wakeJointActors(*dj);
        }
    }

    return true;
}

bool omni::physx::updateDistanceJointSpringEnabled(AttachedStage& attachedStage, ObjectId objectId, omni::physics::parse::TokenId property, omni::physics::parse::ReadTime timeCode)
{
    const InternalPhysXDatabase& db = attachedStage.getInternalPhysXDatabase();

    PhysXType internalType = ePTRemoved;
    const InternalDatabase::Record* objectRecord = db.getFullRecord(internalType, objectId);
    if (!objectRecord)
        return true;

    if (internalType == ePTJoint)
    {
        bool data;
        if (!getValue<bool>(attachedStage, objectRecord->mKey, property, timeCode, data))
            return true;

        PxJoint* joint = (PxJoint*)objectRecord->mPtr;
        PxDistanceJoint* dj = joint->is<PxDistanceJoint>();
        if (dj)
        {
            dj->setDistanceJointFlag(PxDistanceJointFlag::eSPRING_ENABLED, data);
            wakeJointActors(*dj);
        }
    }

    return true;
}
