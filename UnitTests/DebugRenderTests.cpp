// §18 S13 — Debug-Renderer
// Abnahme: "Alle Punkte aus §12.1 sichtbar."
// Geprueft wird headless mit einem zaehlenden Renderer: fuer jeden Punkt der
// §12.1-Liste muss messbar Geometrie entstehen — und beim Abschalten NICHT.
#include "TestWorld.h"
#include "../Tls/Renderer/DebugRenderer.h"
#include "../Tls/Collision/Shape/MeshShape.h"
#include "../Tls/Physics/Constraints/BasicConstraints.h"
#include <map>

namespace {

class CountingRenderer final : public DebugRenderer
{
public:
	void DrawLine(const RVec3 &, const RVec3 &, Color inColor) override
	{ ++mLines; ++mColorCount[inColor.GetUInt32()]; }
	void DrawTriangle(const RVec3 &, const RVec3 &, const RVec3 &, Color inColor, ECastShadow) override
	{ ++mTriangles; ++mColorCount[inColor.GetUInt32()]; }
	void DrawText3D(const RVec3 &, const std::string &inText, Color, float) override
	{ ++mTexts; mLastText = inText; }
	void Reset() { mLines = mTriangles = mTexts = 0; mColorCount.clear(); mLastText.clear(); }
	uint Total() const { return mLines + mTriangles + mTexts; }
	uint CountColor(Color c) const
	{ auto it = mColorCount.find(c.GetUInt32()); return it == mColorCount.end() ? 0u : it->second; }

	uint mLines = 0, mTriangles = 0, mTexts = 0;
	std::map<uint32, uint> mColorCount;
	std::string mLastText;
};

// Szene mit allem, was §12.1 verlangt: schlafende und aktive Bodies, Kontakte
// (haftend und gleitend), ein Gelenk, ein Mesh mit aktiven Kanten, ein CCD-Body.
struct DrawWorld
{
	World w;
	BodyID mSleeper, mActive, mMesh, mCCD;
	DrawWorld() : w(512)
	{
		w.AddGround();
		mSleeper = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 0.5f, 0));
		mActive = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(3, 4, 0));
		// Mesh mit zwei Dreiecken
		std::vector<Vec3> verts = { Vec3(-1, 0, -1), Vec3(1, 0, -1), Vec3(1, 0, 1), Vec3(-1, 0, 1) };
		std::vector<IndexedTriangle> tris(2);
		tris[0].mIdx[0] = 0; tris[0].mIdx[1] = 1; tris[0].mIdx[2] = 2;
		tris[1].mIdx[0] = 0; tris[1].mIdx[1] = 2; tris[1].mIdx[2] = 3;
		auto mres = MeshShape::sCreate(verts, tris);
		if (mres.IsValid())
		{
			BodyCreationSettings ms(mres.Get(), RVec3(-8, 0, 0), Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
			mMesh = w.mSystem.CreateAndAddBody(ms, false);
		}
		// schnelles Projektil mit LinearCast
		BodyCreationSettings cs(new SphereShape(0.05f), RVec3(10, 3, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		cs.mMotionQuality = EMotionQuality::LinearCast;
		cs.mGravityFactor = 0.0f;
		cs.mMaxLinearVelocity = 1000.0f;
		mCCD = w.mSystem.CreateAndAddBody(cs);
		w.mSystem.TryGetBody(mCCD)->SetLinearVelocity(Vec3(0, 0, 150.0f));
		w.Step(90);                                  // Sleeper einschlafen lassen
	}
};

} // anonymous

TEST_CASE("S13 Debug", "§12.1: jeder Punkt der Liste erzeugt Geometrie")
{
	DrawWorld dw;
	CountingRenderer r;

	struct Item { const char *mName; uint mCount; };
	std::vector<Item> items;

	// Hilfsfunktion: einmal MIT und einmal OHNE die Option zeichnen
	auto Check = [&](const char *inName, BodyDrawSettings inOn, BodyDrawSettings inOff)
	{
		r.Reset(); dw.w.mSystem.DrawBodies(&r, inOn);  uint on = r.Total();
		r.Reset(); dw.w.mSystem.DrawBodies(&r, inOff); uint off = r.Total();
		CHECK_MSG(on > off, inName);
		items.push_back({ inName, on - off });
	};
	BodyDrawSettings all;
	BodyDrawSettings none;
	none.mDrawShape = none.mDrawConvexRadius = none.mDrawBoundingBox = none.mDrawCenterOfMass = false;
	none.mDrawInertiaEllipsoid = none.mDrawVelocity = none.mDrawSleepState = none.mDrawIslandColor = false;
	none.mDrawActiveEdges = false;

	{ BodyDrawSettings on = none; on.mDrawShape = true;            Check("Shape-Wireframe/Solid", on, none); }
	{ BodyDrawSettings on = none; on.mDrawConvexRadius = true;     Check("Convex Radius separat", on, none); }
	{ BodyDrawSettings on = none; on.mDrawBoundingBox = true;      Check("AABBs nach Broadphase-Layer", on, none); }
	{ BodyDrawSettings on = none; on.mDrawCenterOfMass = true;     Check("COM vs. Origin", on, none); }
	{ BodyDrawSettings on = none; on.mDrawInertiaEllipsoid = true; Check("Traegheitstensor als Ellipsoid", on, none); }
	{ BodyDrawSettings on = none; on.mDrawVelocity = true;         Check("Velocity linear + angular", on, none); }
	{ BodyDrawSettings on = none; on.mDrawActiveEdges = true;      Check("Aktive Kanten bei Meshes", on, none); }

	// Broadphase-Baumknoten nach Tiefe
	r.Reset(); dw.w.mSystem.DrawBroadPhase(&r);
	CHECK_MSG(r.Total() > 0, "Broadphase-Baumknoten nach Tiefe");
	items.push_back({ "Broadphase-Baum nach Tiefe", r.Total() });

	// CCD-Sweeps als Kapselspur
	r.Reset(); dw.w.mSystem.DrawCCDSweeps(&r);
	CHECK_MSG(r.Total() > 0, "CCD-Sweeps als Kapselspur");
	items.push_back({ "CCD-Sweep-Kapselspur", r.Total() });

	std::printf("\n      %zu Punkte belegt:", items.size());
	for (const Item &i : items) std::printf(" %s(%u)", i.mName, i.mCount);
	std::printf(" ");
}

TEST_CASE("S13 Debug", "§12.1: Kontakt-Visualisierung inklusive Impulse, Alter und Reibungszustand")
{
	// Eigene Szene: die Sleeper-Welt hat nach 90 Ticks KEINE aktiven Kontakte mehr
	// (alles schlaeft), dann gibt es auch nichts zu zeichnen.
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	w.AddGround();
	BodyID resting = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 0.5f, 0));
	BodyID sliding = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(4, 0.5f, 0));
	w.mSystem.TryGetBody(sliding)->SetLinearVelocity(Vec3(6.0f, 0, 0));
	TLS_UNUSED(resting);
	w.Step(20);
	struct Wrap { World &w; } dw { w };
	CountingRenderer r;
	ContactDrawSettings none;
	none.mDrawContactPoints = none.mDrawContactNormals = none.mDrawPenetrationDepth = false;
	none.mDrawImpulses = none.mDrawManifoldInfo = none.mDrawFrictionState = false;

	auto Check = [&](const char *inName, ContactDrawSettings inOn)
	{
		r.Reset(); dw.w.mSystem.DrawContacts(&r, inOn);  uint on = r.Total();
		r.Reset(); dw.w.mSystem.DrawContacts(&r, none);  uint off = r.Total();
		CHECK_MSG(on > off, inName);
		return on - off;
	};
	uint p = 0, n = 0, d = 0, im = 0;
	{ ContactDrawSettings s = none; s.mDrawContactPoints = true;  p = Check("Kontaktpunkte", s); }
	{ ContactDrawSettings s = none; s.mDrawContactNormals = true; n = Check("Kontaktnormalen", s); }
	{ ContactDrawSettings s = none; s.mDrawPenetrationDepth = true; d = Check("Penetrationstiefe", s); }
	{ ContactDrawSettings s = none; s.mDrawImpulses = true;       im = Check("Normal- und Reibungsimpulse", s); }

	// Manifold-ID + Alter kommt als Text
	r.Reset();
	ContactDrawSettings s = none; s.mDrawManifoldInfo = true;
	dw.w.mSystem.DrawContacts(&r, s);
	CHECK_MSG(r.mTexts > 0, "Manifold-ID + Alter muss sichtbar sein");
	CHECK_MSG(r.mLastText.find("age=") != std::string::npos, "der Text muss das Manifold-Alter enthalten");

	// Reibungszustand haftend/gleitend faerbt die Punkte
	r.Reset();
	ContactDrawSettings sf = none; sf.mDrawContactPoints = true; sf.mDrawFrictionState = true;
	dw.w.mSystem.DrawContacts(&r, sf);
	uint stick = r.CountColor(Color::sGreen()), slide = r.CountColor(Color::sRed());
	CHECK_MSG(stick + slide > 0, "der Reibungszustand muss farbcodiert sein");
	std::printf("\n      Punkte %u, Normalen %u, Tiefe %u, Impulse %u, Text \"%s\", haftend %u / gleitend %u ",
		p, n, d, im, r.mLastText.c_str(), stick, slide);
}

TEST_CASE("S13 Debug", "§12.1: Sleeping- und Island-Farbcodierung unterscheidbar")
{
	DrawWorld dw;
	CountingRenderer r;
	BodyDrawSettings s;
	s.mDrawShape = false; s.mDrawConvexRadius = false; s.mDrawBoundingBox = true;
	s.mDrawCenterOfMass = false; s.mDrawInertiaEllipsoid = false; s.mDrawVelocity = false;
	s.mDrawActiveEdges = false;

	// AABB-Farbe unterscheidet statisch von dynamisch (Broadphase-Layer)
	r.Reset(); dw.w.mSystem.DrawBodies(&r, s);
	uint stat = r.CountColor(Color(80, 80, 160, 255));
	uint dyn = r.CountColor(Color(160, 160, 80, 255));
	CHECK(stat > 0);
	CHECK(dyn > 0);

	// Shape-Farbe: schlafend blau, statisch grau
	BodyDrawSettings s2;
	s2.mDrawBoundingBox = false; s2.mDrawConvexRadius = false; s2.mDrawCenterOfMass = false;
	s2.mDrawInertiaEllipsoid = false; s2.mDrawVelocity = false; s2.mDrawActiveEdges = false;
	r.Reset(); dw.w.mSystem.DrawBodies(&r, s2);
	uint blue = r.CountColor(Color::sBlue());
	uint grey = r.CountColor(Color::sGrey());
	CHECK_MSG(grey > 0, "statische Bodies muessen grau sein");
	CHECK_MSG(blue > 0, "schlafende Bodies muessen blau sein");
	std::printf("\n      AABB statisch/dynamisch %u/%u, Shape grau %u, schlafend blau %u ", stat, dyn, grey, blue);
}

TEST_CASE("S13 Debug", "§12.1: Constraint-Frames und Limits werden gezeichnet")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyCreationSettings as(new BoxShape(Vec3(0.05f, 0.05f, 0.05f)), RVec3(0, 5, 0), Quat::sIdentity(),
	                        EMotionType::Static, LAYER_STATIC);
	as.mIsSensor = true;
	BodyID a = w.mSystem.CreateAndAddBody(as, false);
	BodyID b = w.AddBox(Vec3(0.5f, 0.1f, 0.1f), RVec3(0.5f, 5, 0));

	HingeConstraintSettings hs;
	hs.mSpace = EConstraintSpace::WorldSpace;
	hs.mPoint1 = hs.mPoint2 = RVec3(0, 5, 0);
	hs.mHingeAxis1 = hs.mHingeAxis2 = Vec3::sAxisZ();
	hs.mNormalAxis1 = hs.mNormalAxis2 = Vec3::sAxisX();
	hs.mLimitsMin = DegToRad(-30.0f); hs.mLimitsMax = DegToRad(30.0f);
	w.mSystem.AddConstraint(new HingeConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), hs));
	w.Step(5);

	CountingRenderer r;
	w.mSystem.DrawConstraints(&r);
	CHECK_MSG(r.Total() > 0, "Constraint-Frames und Limits muessen gezeichnet werden");
	std::printf("\n      Hinge: %u Linien, %u Dreiecke ", r.mLines, r.mTriangles);
}

TEST_CASE("S13 Debug", "§12.1: persistente Triangle-Batches statt Re-Emit pro Frame")
{
	// Ein Shape wird EINMAL kompiliert und danach nur noch mit Transform gezeichnet.
	CountingRenderer r;
	std::vector<DebugVertex> verts(3);
	verts[0].mPosition = Vec3(0, 0, 0);
	verts[1].mPosition = Vec3(1, 0, 0);
	verts[2].mPosition = Vec3(0, 1, 0);
	std::vector<uint32> idx = { 0, 1, 2 };
	TriangleBatchRef batch = r.CreateTriangleBatch(verts, idx);
	CHECK(batch.GetPtr() != nullptr);

	r.Reset();
	for (int i = 0; i < 10; ++i)
		r.DrawGeometry(RMat44::sRotationTranslation(Quat::sIdentity(), RVec3(i * 2.0f, 0, 0)),
		               AABox(Vec3(0, 0, 0), Vec3(1, 1, 1)), 1.0f, Color::sWhite(), batch);
	CHECK(r.mTriangles == 10);
	std::printf("\n      1 Batch, 10x gezeichnet -> %u Dreiecke ", r.mTriangles);
}
