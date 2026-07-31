// §12.3 Serialisierung: Shape-Graph mit Dedup, Version-Gate pro Feld, Cache nach Regel S1
#include "ShapeSerialization.h"
#include "ConvexShapes.h"
#include "SimpleShapes.h"
#include "ConvexHullShape.h"
#include "CompoundShape.h"
#include "DecoratedShape.h"
#include "MeshShape.h"
#include "HeightFieldShape.h"
#include "../../Core/Hash.h"

namespace Talos {

// ---------------------------------------------------------------- schreiben
static void SaveShapeNode(StreamOut &inStream, const Shape *inShape, ShapeSaveContext &ioCtx);

static void SaveChildRef(StreamOut &inStream, const Shape *inChild, ShapeSaveContext &ioCtx)
{
	SaveShapeNode(inStream, inChild, ioCtx);
}

static void SaveShapeNode(StreamOut &inStream, const Shape *inShape, ShapeSaveContext &ioCtx)
{
	if (inShape == nullptr) { uint8 tag = 0; inStream.Write(tag); return; }

	uint32 id = 0;
	bool is_new = ioCtx.BeginShape(inShape, id);
	uint8 tag = is_new ? 1 : 2;                    // 1 = Definition folgt, 2 = nur Referenz
	inStream.Write(tag);
	inStream.Write(id);
	if (!is_new) return;                           // §12.3 Dedup: geteilte Sub-Shapes nur einmal

	uint8 sub = (uint8)inShape->GetSubType();
	inStream.Write(sub);
	inStream.Write(inShape->GetUserData());
	// --- Version 2: Debug-Farbe (in Version-1-Dateien nicht vorhanden)
	uint32 col = inShape->GetDebugColor().GetUInt32();
	inStream.Write(col);

	switch (inShape->GetSubType())
	{
	case EShapeSubType::Sphere:
	{
		const SphereShape *s = static_cast<const SphereShape *>(inShape);
		inStream.Write(s->GetRadius()); inStream.Write(s->GetDensity());
		break;
	}
	case EShapeSubType::Box:
	{
		const BoxShape *s = static_cast<const BoxShape *>(inShape);
		inStream.Write(s->GetHalfExtent()); inStream.Write(s->GetConvexRadius()); inStream.Write(s->GetDensity());
		break;
	}
	case EShapeSubType::Capsule:
	{
		const CapsuleShape *s = static_cast<const CapsuleShape *>(inShape);
		inStream.Write(s->GetHalfHeightOfCylinder()); inStream.Write(s->GetRadius()); inStream.Write(s->GetDensity());
		break;
	}
	case EShapeSubType::Cylinder:
	{
		const CylinderShape *s = static_cast<const CylinderShape *>(inShape);
		inStream.Write(s->GetHalfHeight()); inStream.Write(s->GetRadius());
		inStream.Write(s->GetConvexRadius()); inStream.Write(s->GetDensity());
		break;
	}
	case EShapeSubType::StaticCompound:
	case EShapeSubType::MutableCompound:
	{
		const CompoundShape *s = static_cast<const CompoundShape *>(inShape);
		uint32 n = s->GetNumSubShapes();
		inStream.Write(n);
		for (uint32 i = 0; i < n; ++i)
		{
			const CompoundShape::SubShape &ss = s->GetSubShape(i);
			inStream.Write(ss.mPosition); inStream.Write(ss.mRotation); inStream.Write(ss.mUserData);
			SaveChildRef(inStream, ss.mShape.GetPtr(), ioCtx);
		}
		break;
	}
	case EShapeSubType::Scaled:
	{
		const ScaledShape *s = static_cast<const ScaledShape *>(inShape);
		inStream.Write(s->GetScale());
		SaveChildRef(inStream, s->GetInnerShape(), ioCtx);
		break;
	}
	case EShapeSubType::RotatedTranslated:
	{
		const RotatedTranslatedShape *s = static_cast<const RotatedTranslatedShape *>(inShape);
		inStream.Write(s->GetPosition()); inStream.Write(s->GetRotation());
		SaveChildRef(inStream, s->GetInnerShape(), ioCtx);
		break;
	}
	case EShapeSubType::OffsetCenterOfMass:
	{
		const OffsetCenterOfMassShape *s = static_cast<const OffsetCenterOfMassShape *>(inShape);
		inStream.Write(s->GetOffset());
		SaveChildRef(inStream, s->GetInnerShape(), ioCtx);
		break;
	}
	// --- Die TEUREN Shapes: hier lohnt sich der Cache wirklich.
	case EShapeSubType::Mesh:
		static_cast<const MeshShape *>(inShape)->SaveCompiledState(inStream);
		break;
	case EShapeSubType::HeightField:
		static_cast<const HeightFieldShape *>(inShape)->SaveCompiledState(inStream);
		break;
	case EShapeSubType::ConvexHull:
		static_cast<const ConvexHullShape *>(inShape)->SaveCompiledState(inStream);
		break;
	default:
		// Plane/Triangle/Empty/TaperedCapsule/TaperedCylinder: Bake ist trivial,
		// die werden aus den Settings neu gebaut (Regel S1).
		break;
	}
}

void SaveShapeWithChildren(StreamOut &inStream, const Shape *inShape)
{
	AssetHeader header;
	header.Write(inStream);
	ShapeSaveContext ctx;
	SaveShapeNode(inStream, inShape, ctx);
	uint32 num = ctx.GetNumUniqueShapes();
	inStream.Write(num);                            // Pruefzahl
}

// ---------------------------------------------------------------- lesen
static const Shape *RestoreShapeNode(StreamIn &inStream, uint32 inVersion, ShapeRestoreContext &ioCtx);

static const Shape *RestoreShapeNode(StreamIn &inStream, uint32 inVersion, ShapeRestoreContext &ioCtx)
{
	uint8 tag = inStream.Read<uint8>();
	if (tag == 0 || inStream.IsFailed()) return nullptr;
	uint32 id = inStream.Read<uint32>();
	if (tag == 2) return ioCtx.Get(id);             // bereits gelesen (Dedup)

	uint8 sub = inStream.Read<uint8>();
	uint64 user_data = inStream.Read<uint64>();
	// --- Version-Gate: mDebugColor gibt es erst ab Format-Version 2.
	Color debug_color = Color::sWhite();
	if (inVersion >= 2) debug_color = Color(inStream.Read<uint32>());

	Ref<Shape> shape;
	switch ((EShapeSubType)sub)
	{
	case EShapeSubType::Sphere:
	{
		float r = inStream.Read<float>(), d = inStream.Read<float>();
		shape = new SphereShape(r, d);
		break;
	}
	case EShapeSubType::Box:
	{
		Vec3 he; inStream.Read(he);
		float cr = inStream.Read<float>(), d = inStream.Read<float>();
		shape = new BoxShape(he, cr, d);
		break;
	}
	case EShapeSubType::Capsule:
	{
		float hh = inStream.Read<float>(), r = inStream.Read<float>(), d = inStream.Read<float>();
		shape = new CapsuleShape(hh, r, d);
		break;
	}
	case EShapeSubType::Cylinder:
	{
		float hh = inStream.Read<float>(), r = inStream.Read<float>();
		float cr = inStream.Read<float>(), d = inStream.Read<float>();
		shape = new CylinderShape(hh, r, cr, d);
		break;
	}
	case EShapeSubType::StaticCompound:
	case EShapeSubType::MutableCompound:
	{
		uint32 n = inStream.Read<uint32>();
		if (inStream.IsFailed() || n > (1u << 20)) return nullptr;
		std::vector<CompoundShape::SubShape> subs(n);
		for (uint32 i = 0; i < n; ++i)
		{
			inStream.Read(subs[i].mPosition); inStream.Read(subs[i].mRotation); inStream.Read(subs[i].mUserData);
			const Shape *child = RestoreShapeNode(inStream, inVersion, ioCtx);
			if (child == nullptr) return nullptr;
			subs[i].mShape = const_cast<Shape *>(child);
		}
		if ((EShapeSubType)sub == EShapeSubType::StaticCompound)
		{
			auto r = StaticCompoundShape::sCreate(subs);
			if (!r.IsValid()) return nullptr;
			shape = r.Get().GetPtr();
		}
		else
		{
			MutableCompoundShape *mc = new MutableCompoundShape();
			for (const CompoundShape::SubShape &ss : subs) mc->AddShape(ss.mPosition, ss.mRotation, ss.mShape.GetPtr(), ss.mUserData);
			shape = mc;
		}
		break;
	}
	case EShapeSubType::Scaled:
	{
		Vec3 sc; inStream.Read(sc);
		const Shape *child = RestoreShapeNode(inStream, inVersion, ioCtx);
		if (child == nullptr) return nullptr;
		shape = new ScaledShape(child, sc);
		break;
	}
	case EShapeSubType::RotatedTranslated:
	{
		Vec3 p; Quat q; inStream.Read(p); inStream.Read(q);
		const Shape *child = RestoreShapeNode(inStream, inVersion, ioCtx);
		if (child == nullptr) return nullptr;
		shape = new RotatedTranslatedShape(p, q, child);
		break;
	}
	case EShapeSubType::OffsetCenterOfMass:
	{
		Vec3 o; inStream.Read(o);
		const Shape *child = RestoreShapeNode(inStream, inVersion, ioCtx);
		if (child == nullptr) return nullptr;
		shape = new OffsetCenterOfMassShape(o, child);
		break;
	}
	case EShapeSubType::Mesh:
	{
		auto r = MeshShape::sRestoreCompiledState(inStream, inVersion);
		if (!r.IsValid()) return nullptr;
		shape = r.Get().GetPtr();
		break;
	}
	case EShapeSubType::HeightField:
	{
		auto r = HeightFieldShape::sRestoreCompiledState(inStream, inVersion);
		if (!r.IsValid()) return nullptr;
		shape = r.Get().GetPtr();
		break;
	}
	case EShapeSubType::ConvexHull:
	{
		auto r = ConvexHullShape::sRestoreCompiledState(inStream, inVersion);
		if (!r.IsValid()) return nullptr;
		shape = r.Get().GetPtr();
		break;
	}
	default:
		return nullptr;                              // Regel S1: neu backen
	}

	if (shape.GetPtr() == nullptr) return nullptr;
	shape->SetUserData(user_data);
	shape->SetDebugColor(debug_color);
	ioCtx.Add(id, shape.GetPtr());
	return shape.GetPtr();
}

Result<ShapeRefC> RestoreShapeWithChildren(StreamIn &inStream)
{
	AssetHeader header;
	if (!header.Read(inStream))
		return Result<ShapeRefC>::Fail(EError::CorruptData, "Shape-Asset: Header passt nicht (Version/Endianness/Real)");
	ShapeRestoreContext ctx;
	const Shape *s = RestoreShapeNode(inStream, header.mVersion, ctx);
	if (s == nullptr || inStream.IsFailed())
		return Result<ShapeRefC>::Fail(EError::CorruptData, "Shape-Asset: konnte nicht gelesen werden");
	uint32 num = inStream.Read<uint32>();
	TAL_UNUSED(num);
	return Result<ShapeRefC>(ShapeRefC(s));
}

// ---------------------------------------------------------------- Regel S1: Cache
void ShapeCache::Store(uint64 inContentHash, const Shape *inShape)
{
	if (inShape != nullptr) mEntries[inContentHash] = ShapeRefC(inShape);
}
const Shape *ShapeCache::Lookup(uint64 inContentHash) const
{
	auto it = mEntries.find(inContentHash);
	if (it == mEntries.end()) { ++mStats.mMisses; return nullptr; }
	++mStats.mHits;
	return it->second.GetPtr();
}
void ShapeCache::SaveBinary(StreamOut &inStream) const
{
	AssetHeader header;
	header.Write(inStream);
	uint32 n = (uint32)mEntries.size();
	inStream.Write(n);
	for (const auto &e : mEntries)
	{
		inStream.Write(e.first);
		ShapeSaveContext ctx;
		SaveShapeNode(inStream, e.second.GetPtr(), ctx);
	}
}
bool ShapeCache::LoadBinary(StreamIn &inStream)
{
	AssetHeader header;
	if (!header.Read(inStream)) { ++mStats.mVersionRejects; return false; }
	uint32 n = inStream.Read<uint32>();
	if (inStream.IsFailed() || n > (1u << 20)) return false;
	for (uint32 i = 0; i < n; ++i)
	{
		uint64 key = inStream.Read<uint64>();
		ShapeRestoreContext ctx;
		const Shape *s = RestoreShapeNode(inStream, header.mVersion, ctx);
		if (s == nullptr) return false;
		mEntries[key] = ShapeRefC(s);
	}
	return !inStream.IsFailed();
}

} // namespace Talos
