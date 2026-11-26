// SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// @implements REQ-SIM-PROFILER-002
// @covers AC-2

#pragma once

#include <carb/Defines.h>
#include <private/omni/physx/IPhysxTests.h>

#include "Time.h"
#include <OmniPhysX.h>

#include <vector>

// Scoped profiling, for internal OmniPhysX profiling.
//
// Shared sample storage is protected for independent attachment clients.
class ScopedProfile
{
public:
    ScopedProfile(const char* profileZone)
        : mProfileZone(profileZone),
          mStarted(omni::physx::OmniPhysX::getInstance().isOmniPhysXProfilingEnabled())
    {
        if (mStarted)
        {
            mStartTime = Time::getCurrentCounterValue();
        }
    }

    ~ScopedProfile()
    {

        if (mStarted && omni::physx::OmniPhysX::getInstance().isOmniPhysXProfilingEnabled())
        {
            const uint64_t endTime = Time::getCurrentCounterValue();
            const float timeInMs = Time::getCounterFrequency().toTensOfNanos(endTime - mStartTime) / (100.0f * 1000.0f);
            std::lock_guard<carb::tasking::MutexWrapper> lock(omni::physx::OmniPhysX::getInstance().profileMutex);
            omni::physx::OmniPhysX::getInstance().getOmniPhysXProfileStats().push_back({ mProfileZone, timeInMs });
        }
    }

    uint64_t mStartTime;
    const char* mProfileZone;
    const bool mStarted;
};

#define PHYSICS_PROFILE(zoneName) ScopedProfile scopedProfileZone(zoneName)

#define PHYSICS_CROSS_THREAD_PROFILE_START(zoneName)                                                                   \
    if (omni::physx::OmniPhysX::getInstance().isOmniPhysXProfilingEnabled())                                           \
    {                                                                                                                  \
        std::lock_guard<carb::tasking::MutexWrapper> lock(omni::physx::OmniPhysX::getInstance().profileMutex); \
        omni::physx::OmniPhysX::getInstance().getOmniPhysXCrossThreadProfileMap()[zoneName] =                          \
            Time::getCurrentCounterValue();                                                                            \
    }

#define PHYSICS_CROSS_THREAD_PROFILE_END(zoneName)                                                                     \
    if (omni::physx::OmniPhysX::getInstance().isOmniPhysXProfilingEnabled())                                           \
    {                                                                                                                  \
        std::lock_guard<carb::tasking::MutexWrapper> lock(omni::physx::OmniPhysX::getInstance().profileMutex); \
        CrossThreadProfileMap::const_iterator fit =                                                                    \
            omni::physx::OmniPhysX::getInstance().getOmniPhysXCrossThreadProfileMap().find(zoneName);                  \
        if (fit != omni::physx::OmniPhysX::getInstance().getOmniPhysXCrossThreadProfileMap().end())                    \
        {                                                                                                              \
            const uint64_t endTime = Time::getCurrentCounterValue();                                                   \
            const float timeInMs =                                                                                     \
                Time::getCounterFrequency().toTensOfNanos(endTime - fit->second) / (100.0f * 1000.0f);                 \
            omni::physx::OmniPhysX::getInstance().getOmniPhysXProfileStats().push_back({ zoneName, timeInMs });        \
        }                                                                                                              \
    }

class ScopedPrintfProfile
{
public:
    ScopedPrintfProfile(const char* profileZone)
        : mProfileZone(profileZone),
          mStarted(omni::physx::OmniPhysX::getInstance().isOmniPhysXProfilingEnabled())
    {
        if (mStarted)
        {
            mStartTime = Time::getCurrentCounterValue();
        }
    }

    ~ScopedPrintfProfile()
    {

        if (mStarted && omni::physx::OmniPhysX::getInstance().isOmniPhysXProfilingEnabled())
        {
            const uint64_t endTime = Time::getCurrentCounterValue();
            const float timeInMs = Time::getCounterFrequency().toTensOfNanos(endTime - mStartTime) / (100.0f * 1000.0f);
            printf("Profile zone %s: %f\n", mProfileZone, timeInMs);
        }
    }

    uint64_t mStartTime;
    const char* mProfileZone;
    const bool mStarted;
};

#define PHYSICS_PRINTF_PROFILE(zoneName) ScopedPrintfProfile scopedPrintfProfileZone(zoneName)
