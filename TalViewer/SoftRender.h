// TalViewer/SoftRender.h — §12.4 / S16: Software-Rasterizer des Viewers.
//
// Warum kein OpenGL: der Viewer muss HEADLESS laufen — auf dem Buildserver, im
// CI, per SSH. Ein GL-Kontext ist dort nicht verfuegbar, ein Screenshot aber
// genau das, was man in einem Fehlerbericht braucht. Der Rasterizer ist absichtlich
// klein: Z-Buffer, Lambert-Shading, Linien mit Tiefe, Ausgabe als PPM/PGM.
//
// Alles hier ist reine Darstellung — keine Simulation, keine Determinismus-
// Anforderung (§5.1 gilt fuer den Solver, nicht fuer den Betrachter).
#pragma once
#include "RecordStream.h"
#include "Session.h"
#include <string>
#include <vector>

namespace Talos {

struct ViewCamera
{
	Vec3  mPosition = Vec3(12, 8, 18);
	Vec3  mTarget = Vec3::sZero();
	Vec3  mUp = Vec3::sAxisY();
	float mFovY = 0.9f;
	float mNear = 0.05f, mFar = 5000.0f;

	// Freikamera: Bahn um das Ziel (Winkel in Radiant, Abstand in Metern).
	static ViewCamera sOrbit(const Vec3 &inTarget, float inDistance, float inYaw, float inPitch);
	// Kamera, die eine Box vollstaendig einfaengt.
	static ViewCamera sFrame(const AABox &inBox, float inYaw = 0.6f, float inPitch = 0.45f);
};

class Framebuffer
{
public:
	Framebuffer(uint inWidth, uint inHeight) : mWidth(inWidth), mHeight(inHeight),
		mColor(inWidth * inHeight * 3, 0), mDepth(inWidth * inHeight, 1.0e30f) {}

	void Clear(Color inColor);
	uint GetWidth() const { return mWidth; }
	uint GetHeight() const { return mHeight; }
	const std::vector<uint8> &GetPixels() const { return mColor; }

	bool WritePPM(const char *inPath) const;
	// Grobe ASCII-Vorschau fuers Terminal (der Viewer laeuft ueber SSH).
	std::string ToAscii(uint inCols = 78, uint inRows = 30) const;
	// Anteil der Pixel, die NICHT mehr die Hintergrundfarbe haben — damit ein
	// Test "es wurde wirklich etwas gezeichnet" pruefen kann, ohne Bilder zu
	// vergleichen. (Erste Fassung zaehlte "nicht schwarz" und meldete bei
	// dunkelblauem Hintergrund stur 100 %.)
	float CoveredFraction() const;

	void PutPixel(int inX, int inY, float inDepth, Color inColor);

private:
	uint mWidth, mHeight;
	Color mClearColor = Color::sBlack();
	std::vector<uint8> mColor;
	std::vector<float> mDepth;
};

class SoftRenderer
{
public:
	SoftRenderer(Framebuffer &inTarget, const ViewCamera &inCamera);

	void DrawLine3D(const Vec3 &inFrom, const Vec3 &inTo, Color inColor);
	void DrawTriangle3D(const Vec3 &inV1, const Vec3 &inV2, const Vec3 &inV3, Color inColor, bool inWireframe);
	// Einen ganzen Frame zeichnen (Instanzen ueber die Geometrie-Tabelle der Session).
	void DrawFrame(const RecFrame &inFrame, const RecordSession &inSession);

	uint GetDrawnTriangles() const { return mTriangles; }
	uint GetDrawnLines() const { return mLines; }

private:
	bool Project(const Vec3 &inWorld, Vec3 &outScreen) const;   // x,y = Pixel, z = Tiefe

	Framebuffer &mTarget;
	ViewCamera   mCamera;
	Mat44        mView, mProj, mViewProj;
	Vec3         mLightDir = Vec3(-0.4f, -1.0f, -0.3f);
	uint         mTriangles = 0, mLines = 0;
};

// Weltausdehnung eines Frames — Grundlage fuer "Kamera passend setzen".
AABox FrameBounds(const RecFrame &inFrame, const RecordSession &inSession);

} // namespace Talos
