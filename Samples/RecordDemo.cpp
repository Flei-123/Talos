// Samples/RecordDemo.cpp — §18 S16: erzeugt eine Aufzeichnung fuer den Viewer.
//
// Simuliert eine kleine, gut erkennbare Szene (Turm, Rampe mit rutschender
// Kiste, Pendelkette, Projektil mit CCD) und schreibt jeden Tick ueber den
// DebugRendererRecorder in einen Stream.
//
//   ./build/RecordDemo out.talrec [ticks]        in eine Datei
//   ./build/RecordDemo --tcp 127.0.0.1 9000 [ticks]   live an einen Viewer
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Physics/Constraints/BasicConstraints.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"
#include "../TalViewer/Recorder.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>

using namespace Talos;

namespace {
enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };
class LayerPairFilter final : public ObjectLayerPairFilter {
public: bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return a == LAYER_MOVING || b == LAYER_MOVING; } };
class BPFilter final : public ObjectVsBroadPhaseLayerFilter {
public: bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override { return a == LAYER_MOVING || b == BroadPhaseLayers::DYNAMIC; } };

void BuildScene(PhysicsSystem &sys)
{
	// Boden
	BodyCreationSettings g(new BoxShape(Vec3(20.0f, 0.5f, 20.0f)), RVec3(0, -0.5f, 0), Quat::sIdentity(),
	                       EMotionType::Static, LAYER_STATIC);
	g.mFriction = 0.7f;
	sys.CreateAndAddBody(g, false);

	// Turm
	for (int i = 0; i < 10; ++i)
	{
		BodyCreationSettings b(new BoxShape(Vec3(0.5f, 0.25f, 0.5f)), RVec3(-4, 0.25f + i * 0.5f, 0),
		                       Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		b.mFriction = 0.6f;
		sys.CreateAndAddBody(b);
	}

	// Rampe mit Kiste
	Quat ramp_rot = Quat::sRotation(Vec3::sAxisZ(), 0.35f);
	BodyCreationSettings ramp(new BoxShape(Vec3(4.0f, 0.25f, 2.0f)), RVec3(6, 2, 0), ramp_rot,
	                          EMotionType::Static, LAYER_STATIC);
	ramp.mFriction = 0.4f;
	sys.CreateAndAddBody(ramp, false);
	BodyCreationSettings crate(new BoxShape(Vec3(0.4f, 0.4f, 0.4f)), RVec3(4.2f, 3.6f, 0), ramp_rot,
	                           EMotionType::Dynamic, LAYER_MOVING);
	crate.mFriction = 0.3f;
	sys.CreateAndAddBody(crate);

	// Pendelkette an einem statischen Anker (Anker als Sensor: sonst kollidiert er)
	BodyCreationSettings anchor(new BoxShape(Vec3(0.1f, 0.1f, 0.1f)), RVec3(0, 8, -4), Quat::sIdentity(),
	                            EMotionType::Static, LAYER_STATIC);
	anchor.mIsSensor = true;
	Body *prev = sys.TryGetBody(sys.CreateAndAddBody(anchor, false));
	for (int i = 0; i < 5; ++i)
	{
		BodyCreationSettings link(new CapsuleShape(0.25f, 0.12f), RVec3(0.6f * (i + 1), 8.0f - 0.1f * i, -4),
		                          Quat::sRotation(Vec3::sAxisZ(), 0.5f * cPi), EMotionType::Dynamic, LAYER_MOVING);
		link.mLinearDamping = 0.02f; link.mAngularDamping = 0.02f;
		Body *cur = sys.TryGetBody(sys.CreateAndAddBody(link));
		PointConstraintSettings ps;
		ps.mSpace = EConstraintSpace::WorldSpace;
		ps.mPoint1 = ps.mPoint2 = RVec3(0.6f * i + 0.3f, 8.0f - 0.1f * i, -4);
		sys.AddConstraint(new PointConstraint(*prev, *cur, ps));
		prev = cur;
	}

	// Projektil mit CCD auf den Turm
	BodyCreationSettings shot(new SphereShape(0.15f), RVec3(8, 3, 0), Quat::sIdentity(),
	                          EMotionType::Dynamic, LAYER_MOVING);
	shot.mMotionQuality = EMotionQuality::LinearCast;
	shot.mLinearVelocity = Vec3(-40.0f, 0.0f, 0.0f);
	shot.mGravityFactor = 0.2f;
	sys.CreateAndAddBody(shot);
}
} // namespace

int main(int argc, char **argv)
{
	const char *path = "session.talrec";
	const char *host = nullptr;
	uint16 port = 0;
	uint ticks = 240;

	if (argc >= 4 && std::strcmp(argv[1], "--tcp") == 0)
	{
		host = argv[2];
		port = (uint16)std::atoi(argv[3]);
		if (argc >= 5) ticks = (uint)std::atoi(argv[4]);
	}
	else
	{
		if (argc >= 2) path = argv[1];
		if (argc >= 3) ticks = (uint)std::atoi(argv[2]);
	}

	LayerPairFilter lf; BPFilter bf;
	PhysicsSystem sys;
	sys.Init(512, &bf, &lf);
	TempAllocatorImpl temp(16 * 1024 * 1024);
	JobSystemSingleThreaded jobs;
	BuildScene(sys);

	StreamOutFile file(host ? "/dev/null" : path);
	TcpSink tcp;
	if (host != nullptr && !tcp.Connect(host, port))
	{
		std::printf("Keine Verbindung zu %s:%u\n", host, (unsigned)port);
		return 2;
	}
	StreamOut &sink = host ? (StreamOut &)tcp : (StreamOut &)file;

	DebugRendererRecorder rec(sink);
	RecordCamera cam;
	cam.mPosition = Vec3(14, 9, 18);
	cam.mTarget = Vec3(0, 3, 0);

	// Was aufgezeichnet wird, entscheidet ueber die Datenrate. DrawAll() ist der
	// Maximalfall (Traegheitsellipsoide, Convex-Radius-Kugeln, Broadphase-Baum)
	// und kostet ein Vielfaches — deshalb ist die schlanke Auswahl der Standard
	// und --all der ausdrueckliche Wunsch. Gemessene Werte stehen in A25.
	const bool draw_all = std::getenv("RECORD_ALL") != nullptr;
	BodyDrawSettings lean;
	lean.mDrawInertiaEllipsoid = false;    // eine Wireframe-Kugel je Koerper und Frame
	lean.mDrawConvexRadius = false;        // noch eine
	lean.mDrawActiveEdges = false;

	for (uint t = 0; t < ticks; ++t)
	{
		sys.Update(1.0f / 60.0f, 1, &temp, &jobs);
		rec.BeginFrame((float)t / 60.0f, cam);
		if (draw_all) sys.DrawAll(&rec);
		else
		{
			sys.DrawBodies(&rec, lean);
			rec.ClearDrawTag();
			sys.DrawConstraints(&rec);
			sys.DrawContacts(&rec);
			rec.ClearDrawTag();
			sys.DrawCCDSweeps(&rec);
		}
		rec.EndFrame();
		if (host != nullptr) tcp.Flush();       // ein Flush pro Frame, nicht pro Befehl
	}
	rec.Finish();
	if (host != nullptr) tcp.Close();

	std::printf("Aufgezeichnet: %u Frames, %u Geometrien (dedupliziert), %.2f MiB -> %s\n",
		rec.GetNumFrames(), rec.GetNumGeometries(), rec.GetBytesWritten() / 1048576.0,
		host ? host : path);
	return 0;
}
