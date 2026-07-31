#include "Constraint.h"

namespace Talos {

const char *ConstraintSubTypeName(EConstraintSubType inType)
{
	static const char *names[] = { "Fixed", "Point", "Hinge", "Slider", "Distance", "Cone", "SwingTwist",
		"SixDOF", "Path", "RackAndPinion", "Gear", "Pulley", "Vehicle" };
	uint i = (uint)inType;
	return i < sizeof(names) / sizeof(names[0]) ? names[i] : "?";
}
void Constraint::SaveState(StreamOut &inStream) const
{
	uint8 e = mEnabled ? 1 : 0, b = mBroken ? 1 : 0;
	inStream.Write(e); inStream.Write(b); inStream.Write(mAppliedImpulse);
}
void Constraint::RestoreState(StreamIn &inStream)
{
	mEnabled = inStream.Read<uint8>() != 0;
	mBroken = inStream.Read<uint8>() != 0;
	inStream.Read(mAppliedImpulse);
}

} // namespace Talos
