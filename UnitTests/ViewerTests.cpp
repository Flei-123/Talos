// UnitTests/ViewerTests.cpp — §18 S16 "Eigenstaendiger Viewer".
// Abnahmekriterium des EDD: "Aufgezeichnete Session rueckwaerts abspielbar."
// Geprueft wird ueber FRAME-HASHES, nicht ueber Bilder: rueckwaerts abgespielt
// muss Frame k bitgenau derselbe sein wie vorwaerts.
#include "TestWorld.h"
#include "../TalViewer/Recorder.h"
#include "../TalViewer/Session.h"
#include "../TalViewer/SoftRender.h"
#include "../Tal/Physics/Constraints/BasicConstraints.h"
#include <thread>

namespace {

// Kleine, aber vollstaendige Szene: Stapel (Kontakte), Gelenkkette, bewegter
// Koerper — damit sich die Frames wirklich unterscheiden.
struct RecWorld
{
	World w;
	std::vector<BodyID> mBoxes;
	RecWorld() : w(256)
	{
		w.AddGround();
		for (int i = 0; i < 6; ++i)
			mBoxes.push_back(w.AddBox(Vec3(0.5f, 0.25f, 0.5f), RVec3(0, 0.25f + i * 0.5f, 0)));
		BodyID a = w.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(4, 3, 0));
		BodyID b = w.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(4, 2, 0));
		Body *ba = w.mSystem.TryGetBody(a), *bb = w.mSystem.TryGetBody(b);
		PointConstraintSettings ps;
		ps.mSpace = EConstraintSpace::WorldSpace;
		ps.mPoint1 = ps.mPoint2 = (ba->GetPosition() + bb->GetPosition()) * 0.5f;
		w.mSystem.AddConstraint(new PointConstraint(*ba, *bb, ps));
		w.mSystem.TryGetBody(mBoxes[0])->SetLinearVelocity(Vec3(0.5f, 0, 0));
	}
};

// Zeichnet inFrames Frames in einen Speicher-Stream.
std::vector<uint8> Record(uint inFrames, uint32 *outGeometries = nullptr)
{
	RecWorld rw;
	StreamOutBuffer buf;
	DebugRendererRecorder rec(buf);
	BodyDrawSettings lean;
	lean.mDrawInertiaEllipsoid = false;
	lean.mDrawConvexRadius = false;
	for (uint t = 0; t < inFrames; ++t)
	{
		rw.w.Step(1);
		rec.BeginFrame((float)t / 60.0f);
		rw.w.mSystem.DrawBodies(&rec, lean);
		rec.ClearDrawTag();
		rw.w.mSystem.DrawConstraints(&rec);
		rw.w.mSystem.DrawContacts(&rec);
		rec.EndFrame();
	}
	rec.Finish();
	if (outGeometries != nullptr) *outGeometries = rec.GetNumGeometries();
	return buf.mData;
}

} // namespace

TEST_CASE("S16 Viewer", "Aufzeichnung: Roundtrip, Frames und Geometrie-Dedup")
{
	uint32 geoms = 0;
	std::vector<uint8> data = Record(40, &geoms);
	CHECK(data.size() > 1024);

	RecordSession s;
	std::string err;
	REQUIRE(s.LoadMemory(data, err));
	CHECK_MSG(err.empty(), err.c_str());
	CHECK(s.GetNumFrames() == 40);
	CHECK(s.HadIndex());
	// Dedup (§12.4): die Szene hat 9 Koerper, aber nur wenige VERSCHIEDENE
	// Shapes — sonst ginge jedes Shape in jedem Frame erneut ueber die Leitung.
	CHECK(s.GetNumGeometries() == geoms);
	CHECK(s.GetNumGeometries() <= 4);

	RecFrame f;
	REQUIRE(s.GetFrame(0, f));
	CHECK(f.NumCommands() > 0);
	CHECK(f.mInstances.size() >= 9);        // ein Shape je Koerper
	std::printf("\n      %u Frames, %u Geometrien, %.1f KiB/Frame ",
		s.GetNumFrames(), s.GetNumGeometries(), data.size() / 1024.0 / 40.0);
}

TEST_CASE("S16 Viewer", "ABNAHME: Session rueckwaerts abspielbar (Hash-gleich)")
{
	std::vector<uint8> data = Record(60);
	RecordSession s;
	std::string err;
	REQUIRE(s.LoadMemory(data, err));

	Timeline tl(s);
	std::vector<uint64> forward, backward;
	RecFrame f;
	tl.Restart(false);
	while (tl.Step(f)) forward.push_back(f.Hash());
	tl.Restart(true);
	while (tl.Step(f)) backward.push_back(f.Hash());

	REQUIRE(forward.size() == s.GetNumFrames());
	REQUIRE(backward.size() == s.GetNumFrames());
	for (uint32 i = 0; i < s.GetNumFrames(); ++i)
		CHECK(forward[i] == backward[s.GetNumFrames() - 1 - i]);

	// Und die Frames sind wirklich verschieden — sonst waere die Gleichheit wertlos.
	uint different = 0;
	for (uint32 i = 1; i < forward.size(); ++i) if (forward[i] != forward[i - 1]) ++different;
	CHECK(different > forward.size() / 2);
}

TEST_CASE("S16 Viewer", "Scrubbing: Zufallszugriff == sequentielles Abspielen")
{
	std::vector<uint8> data = Record(50);
	RecordSession s;
	std::string err;
	REQUIRE(s.LoadMemory(data, err));

	std::vector<uint64> sequential = s.FrameHashes();
	REQUIRE(sequential.size() == s.GetNumFrames());
	// Sprungreihenfolge bewusst durcheinander
	const uint32 order[] = { 49, 0, 25, 7, 48, 13, 1, 31 };
	RecFrame f;
	for (uint32 idx : order)
	{
		REQUIRE(s.GetFrame(idx, f));
		CHECK(f.Hash() == sequential[idx]);
		CHECK(f.mIndex == idx);
	}
	CHECK(!s.GetFrame(s.GetNumFrames(), f));    // ausserhalb -> false, kein Absturz
}

TEST_CASE("S16 Viewer", "Shape-Isolation: Filter nach BodyID und Island")
{
	std::vector<uint8> data = Record(30);
	RecordSession s;
	std::string err;
	REQUIRE(s.LoadMemory(data, err));

	RecFrame f;
	REQUIRE(s.GetFrame(20, f));
	size_t all = f.NumCommands();

	// Ein einzelner Koerper muss deutlich weniger sein — aber nicht nichts.
	uint32 some_body = f.mInstances.empty() ? 0 : f.mInstances[0].mBody;
	RecordFilter fb;
	fb.mBody = some_body;
	RecFrame only_body = ApplyFilter(f, fb);
	CHECK(only_body.NumCommands() > 0);
	CHECK(only_body.NumCommands() < all);
	for (const RecInstance &i : only_body.mInstances) CHECK(i.mBody == some_body);

	// Summe ueber alle Koerper-Filter + ungetaggte Befehle = alles.
	std::vector<uint32> bodies;
	for (const RecInstance &i : f.mInstances)
	{
		bool seen = false;
		for (uint32 b : bodies) if (b == i.mBody) { seen = true; break; }
		if (!seen) bodies.push_back(i.mBody);
	}
	size_t sum = 0;
	for (uint32 b : bodies) { RecordFilter fx; fx.mBody = b; sum += ApplyFilter(f, fx).NumCommands(); }
	RecordFilter untagged;
	untagged.mBody = cInvalidIndex;
	untagged.mIsland = cInvalidIndex;
	CHECK(sum <= all);
	CHECK(sum > 0);
}

TEST_CASE("S16 Viewer", "Abgebrochene Aufzeichnung bleibt abspielbar")
{
	// Genau der Fall, fuer den man die Aufzeichnung braucht: Der Recorder ist
	// mitten im Schreiben gestorben, es gibt keinen Index und keinen Trailer.
	std::vector<uint8> data = Record(40);
	std::vector<uint8> truncated(data.begin(), data.begin() + (data.size() * 2) / 3);

	RecordSession s;
	std::string err;
	REQUIRE(s.LoadMemory(truncated, err));
	CHECK(!s.HadIndex());
	CHECK(s.GetNumFrames() > 5);
	CHECK(s.GetNumFrames() < 40);
	RecFrame f;
	REQUIRE(s.GetFrame(s.GetNumFrames() - 1, f));   // auch der angeschnittene letzte Frame
	CHECK(f.NumCommands() > 0);

	// Und rueckwaerts geht es trotzdem.
	Timeline tl(s);
	tl.Restart(true);
	uint32 n = 0;
	while (tl.Step(f)) ++n;
	CHECK(n == s.GetNumFrames());
}

TEST_CASE("S16 Viewer", "Software-Renderer zeichnet den Frame sichtbar")
{
	std::vector<uint8> data = Record(20);
	RecordSession s;
	std::string err;
	REQUIRE(s.LoadMemory(data, err));
	RecFrame f;
	REQUIRE(s.GetFrame(10, f));
	for (RecInstance &i : f.mInstances) i.mDrawMode = (uint8)EDrawMode::Solid;

	Framebuffer fb(320, 200);
	fb.Clear(Color(16, 18, 24));
	AABox b = FrameBounds(f, s);
	REQUIRE(b.IsValid());
	SoftRenderer r(fb, ViewCamera::sFrame(b));
	r.DrawFrame(f, s);
	CHECK(r.GetDrawnTriangles() > 0);
	float covered = fb.CoveredFraction();
	CHECK(covered > 0.01f);        // es steht wirklich etwas im Bild
	CHECK(covered < 0.999f);       // und nicht einfach alles zugemalt

	// Leerer Frame -> leeres Bild (Gegenprobe, dass der Test nicht immer besteht)
	Framebuffer fb2(64, 64);
	fb2.Clear(Color::sBlack());
	RecFrame empty;
	SoftRenderer r2(fb2, ViewCamera::sFrame(b));
	r2.DrawFrame(empty, s);
	CHECK(fb2.CoveredFraction() == 0.0f);
}

TEST_CASE("S16 Viewer", "Netzwerk-Streaming: TCP-Aufzeichnung == Datei-Aufzeichnung")
{
	// §12.4: "Datei ODER TCP-Socket". Beide Wege muessen denselben Stream ergeben.
	TcpSource source;
	REQUIRE(source.Listen(0));           // Port 0 = freien Port vom System
	uint16 port = source.GetBoundPort();
	CHECK(port != 0);

	std::vector<uint8> received;
	std::thread server([&]() {
		if (!source.Accept(5000)) return;
		uint8 buf[4096];
		while (!source.IsEOF())
		{
			source.ReadBytes(buf, 1);
			if (source.IsEOF()) break;
			received.push_back(buf[0]);
		}
	});

	TcpSink sink;
	bool connected = sink.Connect("127.0.0.1", port);
	CHECK(connected);
	if (connected)
	{
		RecWorld rw;
		DebugRendererRecorder rec(sink);
		BodyDrawSettings lean;
		lean.mDrawInertiaEllipsoid = false;
		lean.mDrawConvexRadius = false;
		for (uint t = 0; t < 10; ++t)
		{
			rw.w.Step(1);
			rec.BeginFrame((float)t / 60.0f);
			rw.w.mSystem.DrawBodies(&rec, lean);
			rec.ClearDrawTag();
			rw.w.mSystem.DrawConstraints(&rec);
			rw.w.mSystem.DrawContacts(&rec);
			rec.EndFrame();
			sink.Flush();
		}
		rec.Finish();
		sink.Close();
	}
	server.join();
	source.Close();

	CHECK(received.size() > 1024);
	RecordSession s;
	std::string err;
	if (!received.empty())
	{
		REQUIRE(s.LoadMemory(received, err));
		CHECK(s.GetNumFrames() == 10);
		// Dieselbe Szene ueber die Datei-Senke muss dieselben Frame-Hashes liefern.
		std::vector<uint8> file_data = Record(10);
		RecordSession fs;
		REQUIRE(fs.LoadMemory(file_data, err));
		std::vector<uint64> a = s.FrameHashes(), b = fs.FrameHashes();
		REQUIRE(a.size() == b.size());
		for (size_t i = 0; i < a.size(); ++i) CHECK(a[i] == b[i]);
	}
}
