// Tal/Physics/BodyManager.h — §11.1: BodyID = Index + Generation, dichtes Array, Freelist
#pragma once
#include "Body.h"
#include "../Core/Memory.h"
#include <vector>
#include <mutex>

namespace Talos {

class BodyManager
{
public:
	void Init(uint inMaxBodies);
	~BodyManager();

	Body *AllocateBody(const BodyCreationSettings &inSettings);
	void  FreeBody(Body *inBody);
	bool  AddBody(Body *inBody);
	void  RemoveBody(const BodyID &inBodyID);
	void  DestroyBody(const BodyID &inBodyID);

	Body *TryGetBody(const BodyID &inBodyID)
	{
		uint32 idx = inBodyID.GetIndex();
		if (idx >= mBodies.size() || mBodies[idx] == nullptr) return nullptr;
		Body *b = mBodies[idx];
		return b->GetID() == inBodyID ? b : nullptr;
	}
	const Body *TryGetBody(const BodyID &inBodyID) const { return const_cast<BodyManager *>(this)->TryGetBody(inBodyID); }
	Body &GetBody(const BodyID &inBodyID) { return *mBodies[inBodyID.GetIndex()]; }
	const Body &GetBody(const BodyID &inBodyID) const { return *mBodies[inBodyID.GetIndex()]; }

	uint  GetNumBodies() const { return mNumBodies; }
	uint  GetNumActiveBodies() const { return (uint)mActiveBodies.size(); }
	const std::vector<BodyID> &GetActiveBodies() const { return mActiveBodies; }
	// Alle IDs in aufsteigender Reihenfolge (Determinismus, Regel D1)
	void  GetBodyIDs(std::vector<BodyID> &outIDs) const;
	const std::vector<Body *> &GetBodiesUnsafe() const { return mBodies; }

	void  ActivateBody(Body *inBody);
	void  DeactivateBody(Body *inBody);
	void  ActivateBodies(const BodyID *inIDs, uint inNumber);

	// §5.5: ID-Allokator-Zustand gehoert in den Snapshot
	void  SaveIDState(std::vector<uint32> &outState) const;
	void  RestoreIDState(const std::vector<uint32> &inState);

	// Aktivierungs-Listener §11.3
	class BodyActivationListener
	{
	public:
		virtual ~BodyActivationListener() = default;
		virtual void OnBodyActivated(const BodyID &inBodyID, uint64 inUserData) {}
		virtual void OnBodyDeactivated(const BodyID &inBodyID, uint64 inUserData) {}
	};
	void SetBodyActivationListener(BodyActivationListener *inListener) { mActivationListener = inListener; }

private:
	std::vector<Body *>  mBodies;
	std::vector<uint32>  mBodyIDFreeList;      // Indizes, deterministisch (LIFO)
	std::vector<uint8>   mSequenceNumbers;
	std::vector<BodyID>  mActiveBodies;
	uint                 mNumBodies = 0;
	uint                 mMaxBodies = 0;
	BodyActivationListener *mActivationListener = nullptr;
	std::vector<MotionProperties *> mMotionPropertiesPool;
};

} // namespace Talos
