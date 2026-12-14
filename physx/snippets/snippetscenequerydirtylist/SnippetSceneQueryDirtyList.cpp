// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2008-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// ****************************************************************************
// This snippet is a regression test for the scene-query dirty list.
//
// A shape whose transform changed is kept in a dirty list until the next
// scene-query flush. Removing such a shape used to search that list, which
// made deleting many moved shapes before a query quadratic. The fix leaves the
// list untouched and lets the flush skip stale entries.
//
// The checks below are black-box: they move shapes, delete some of them before
// the flush, reuse pruner handles, and then verify with raycasts that live
// shapes are at their new poses and removed shapes are gone. The snippet exits
// with a non-zero code if any check fails.
//
// Build the SnippetSceneQueryDirtyList target from the generated projects and
// run the binary. Exit code 0 means every check passed.
// ****************************************************************************

#include "PxPhysicsAPI.h"
#include <stdio.h>

using namespace physx;

static PxDefaultAllocator		gAllocator;
static PxDefaultErrorCallback	gErrorCallback;
static PxFoundation*			gFoundation = NULL;
static PxPhysics*				gPhysics = NULL;
static PxDefaultCpuDispatcher*	gDispatcher = NULL;
static PxScene*					gScene = NULL;
static PxMaterial*				gMaterial = NULL;
static PxShape*					gShape = NULL;

static PxU32 gNbErrors = 0;
static PxU32 gNbChecks = 0;

static void check(bool condition, const char* message)
{
	gNbChecks++;
	PX_ASSERT(condition);
	if(!condition)
	{
		printf("FAILED: %s\n", message);
		gNbErrors++;
	}
}

static bool hitAt(PxReal x, PxReal y)
{
	PxRaycastBuffer buffer;
	const bool hit = gScene->raycast(PxVec3(x, y, 10.0f), PxVec3(0.0f, 0.0f, -1.0f), 1000.0f, buffer);
	return hit && buffer.hasBlock;
}

static PxRigidStatic* createStatic(PxReal x, PxReal y)
{
	PxRigidStatic* actor = gPhysics->createRigidStatic(PxTransform(PxVec3(x, y, 0.0f)));
	actor->attachShape(*gShape);
	gScene->addActor(*actor);
	return actor;
}

static void testMove()
{
	PxRigidStatic* actor = createStatic(0.0f, 0.0f);
	actor->setGlobalPose(PxTransform(PxVec3(10.0f, 0.0f, 0.0f)));

	check(hitAt(10.0f, 0.0f), "moved shape is at the new pose");
	check(!hitAt(0.0f, 0.0f), "moved shape left the old pose");

	gScene->removeActor(*actor);
	PX_RELEASE(actor);
}

static void testMoveThenRemove()
{
	PxRigidStatic* actor = createStatic(20.0f, 0.0f);
	actor->setGlobalPose(PxTransform(PxVec3(21.0f, 0.0f, 0.0f)));
	gScene->removeActor(*actor);
	PX_RELEASE(actor);

	check(!hitAt(21.0f, 0.0f), "moved-then-removed shape is gone (new pose)");
	check(!hitAt(20.0f, 0.0f), "moved-then-removed shape is gone (old pose)");
}

static void testHandleReuse()
{
	PxRigidStatic* first = createStatic(30.0f, 0.0f);
	first->setGlobalPose(PxTransform(PxVec3(31.0f, 0.0f, 0.0f)));
	gScene->removeActor(*first);
	PX_RELEASE(first);

	PxRigidStatic* second = createStatic(40.0f, 0.0f);
	second->setGlobalPose(PxTransform(PxVec3(41.0f, 0.0f, 0.0f)));

	check(hitAt(41.0f, 0.0f), "reused handle: new shape is at its pose");
	check(!hitAt(31.0f, 0.0f), "reused handle: removed shape is still gone");

	gScene->removeActor(*second);
	PX_RELEASE(second);
}

static void testBulkRemove()
{
	const PxU32 nbActors = 1024;
	PxRigidStatic* actors[nbActors];

	for(PxU32 i=0; i<nbActors; i++)
	{
		actors[i] = createStatic(100.0f, PxReal(i)*2.0f);
		actors[i]->setGlobalPose(PxTransform(PxVec3(101.0f, PxReal(i)*2.0f, 0.0f)));
	}

	for(PxU32 i=0; i<nbActors; i+=2)
	{
		gScene->removeActor(*actors[i]);
		PX_RELEASE(actors[i]);
	}

	for(PxU32 i=0; i<nbActors; i++)
	{
		const bool expected = (i & 1) != 0;
		check(hitAt(101.0f, PxReal(i)*2.0f) == expected, "bulk remove: live shapes moved, removed shapes gone");
	}

	for(PxU32 i=1; i<nbActors; i+=2)
	{
		gScene->removeActor(*actors[i]);
		PX_RELEASE(actors[i]);
	}
}

static void testDynamicRounds()
{
	const PxU32 nbActors = 128;
	PxRigidDynamic* actors[nbActors];

	for(PxU32 i=0; i<nbActors; i++)
	{
		actors[i] = gPhysics->createRigidDynamic(PxTransform(PxVec3(PxReal(i), 200.0f, 0.0f)));
		actors[i]->attachShape(*gShape);
		gScene->addActor(*actors[i]);
	}

	for(PxU32 round=0; round<4; round++)
	{
		for(PxU32 i=0; i<nbActors; i++)
			if(actors[i])
				actors[i]->setGlobalPose(PxTransform(PxVec3(PxReal(i) + 10.0f*PxReal(round), 200.0f, 0.0f)));

		for(PxU32 i=1; i<nbActors; i+=3)
		{
			if(!actors[i])
				continue;
			gScene->removeActor(*actors[i]);
			PX_RELEASE(actors[i]);
			actors[i] = NULL;
		}

		for(PxU32 i=0; i<nbActors; i++)
		{
			if(!actors[i])
				continue;
			check(hitAt(PxReal(i) + 10.0f*PxReal(round), 200.0f), "dynamic round: moved shape is queryable");
		}
	}

	for(PxU32 i=0; i<nbActors; i++)
	{
		if(actors[i])
		{
			gScene->removeActor(*actors[i]);
			PX_RELEASE(actors[i]);
		}
	}
}

void initPhysics()
{
	gFoundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrorCallback);
	gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *gFoundation, PxTolerancesScale(), false, NULL);

	PxSceneDesc sceneDesc(gPhysics->getTolerancesScale());
	sceneDesc.gravity = PxVec3(0.0f, -9.81f, 0.0f);
	gDispatcher = PxDefaultCpuDispatcherCreate(1);
	sceneDesc.cpuDispatcher = gDispatcher;
	sceneDesc.filterShader = PxDefaultSimulationFilterShader;
	gScene = gPhysics->createScene(sceneDesc);

	gMaterial = gPhysics->createMaterial(0.5f, 0.5f, 0.5f);
	gShape = gPhysics->createShape(PxBoxGeometry(0.25f, 0.25f, 0.25f), *gMaterial);
}

void cleanupPhysics()
{
	PX_RELEASE(gScene);
	PX_RELEASE(gShape);
	PX_RELEASE(gMaterial);
	PX_RELEASE(gDispatcher);
	PX_RELEASE(gPhysics);
	PX_RELEASE(gFoundation);
}

int snippetMain(int, const char*const*)
{
	initPhysics();

	testMove();
	testMoveThenRemove();
	testHandleReuse();
	testBulkRemove();
	testDynamicRounds();

	cleanupPhysics();

	if(gNbErrors)
		printf("SnippetSceneQueryDirtyList: %u checks, %u failure(s).\n", gNbChecks, gNbErrors);
	else
		printf("SnippetSceneQueryDirtyList: %u checks passed.\n", gNbChecks);

	return gNbErrors ? 1 : 0;
}
