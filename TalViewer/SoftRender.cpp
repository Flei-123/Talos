// TalViewer/SoftRender.cpp — §12.4 / S16
#include "SoftRender.h"
#include <cstdio>
#include <cstring>
#include <algorithm>

namespace Talos {

// ================================================================ Kamera
ViewCamera ViewCamera::sOrbit(const Vec3 &inTarget, float inDistance, float inYaw, float inPitch)
{
	ViewCamera c;
	c.mTarget = inTarget;
	c.mPosition = inTarget + Vec3(Cos(inPitch) * Sin(inYaw), Sin(inPitch), Cos(inPitch) * Cos(inYaw)) * inDistance;
	return c;
}

ViewCamera ViewCamera::sFrame(const AABox &inBox, float inYaw, float inPitch)
{
	Vec3 center = (inBox.mMin + inBox.mMax) * 0.5f;
	float radius = Max(0.5f, (inBox.mMax - inBox.mMin).Length() * 0.5f);
	// Abstand so, dass die Bounding-Kugel ins vertikale Sichtfeld passt.
	ViewCamera c = sOrbit(center, radius / Tan(0.45f) * 1.15f, inYaw, inPitch);
	c.mFar = Max(1000.0f, radius * 20.0f);
	return c;
}

// ================================================================ Framebuffer
void Framebuffer::Clear(Color inColor)
{
	mClearColor = inColor;
	for (size_t i = 0; i < mColor.size(); i += 3)
	{
		mColor[i] = inColor.r; mColor[i + 1] = inColor.g; mColor[i + 2] = inColor.b;
	}
	std::fill(mDepth.begin(), mDepth.end(), 1.0e30f);
}

void Framebuffer::PutPixel(int inX, int inY, float inDepth, Color inColor)
{
	if (inX < 0 || inY < 0 || (uint)inX >= mWidth || (uint)inY >= mHeight) return;
	size_t idx = (size_t)inY * mWidth + (size_t)inX;
	if (inDepth >= mDepth[idx]) return;
	mDepth[idx] = inDepth;
	mColor[idx * 3 + 0] = inColor.r;
	mColor[idx * 3 + 1] = inColor.g;
	mColor[idx * 3 + 2] = inColor.b;
}

bool Framebuffer::WritePPM(const char *inPath) const
{
	std::FILE *f = std::fopen(inPath, "wb");
	if (f == nullptr) return false;
	std::fprintf(f, "P6\n%u %u\n255\n", mWidth, mHeight);
	size_t written = std::fwrite(mColor.data(), 1, mColor.size(), f);
	std::fclose(f);
	return written == mColor.size();
}

float Framebuffer::CoveredFraction() const
{
	size_t n = 0;
	for (size_t i = 0; i < mColor.size(); i += 3)
		if (mColor[i] != mClearColor.r || mColor[i + 1] != mClearColor.g || mColor[i + 2] != mClearColor.b) ++n;
	return mColor.empty() ? 0.0f : (float)n / (float)(mColor.size() / 3);
}

std::string Framebuffer::ToAscii(uint inCols, uint inRows) const
{
	static const char *kRamp = " .:-=+*#%@";
	std::string out;
	if (mWidth == 0 || mHeight == 0) return out;
	for (uint r = 0; r < inRows; ++r)
	{
		for (uint c = 0; c < inCols; ++c)
		{
			// Kastenfilter ueber den zugehoerigen Bildausschnitt
			uint x0 = c * mWidth / inCols, x1 = Max(x0 + 1, (c + 1) * mWidth / inCols);
			uint y0 = r * mHeight / inRows, y1 = Max(y0 + 1, (r + 1) * mHeight / inRows);
			uint32 sum = 0, count = 0;
			for (uint y = y0; y < y1 && y < mHeight; ++y)
				for (uint x = x0; x < x1 && x < mWidth; ++x)
				{
					size_t i = ((size_t)y * mWidth + x) * 3;
					sum += (uint32)mColor[i] + mColor[i + 1] + mColor[i + 2];
					++count;
				}
			uint lum = count ? sum / (count * 3) : 0;
			out += kRamp[Min<uint>(9, lum * 10 / 256)];
		}
		out += '\n';
	}
	return out;
}

// ================================================================ Renderer
SoftRenderer::SoftRenderer(Framebuffer &inTarget, const ViewCamera &inCamera)
	: mTarget(inTarget), mCamera(inCamera)
{
	// View-Matrix (rechtshaendig, Blick entlang -Z)
	Vec3 z = (mCamera.mPosition - mCamera.mTarget).NormalizedOr(Vec3::sAxisZ());
	Vec3 x = mCamera.mUp.Cross(z).NormalizedOr(Vec3::sAxisX());
	Vec3 y = z.Cross(x);
	mView = Mat44::sIdentity();
	mView.mCol[0] = Vec4(x.x, y.x, z.x, 0.0f);
	mView.mCol[1] = Vec4(x.y, y.y, z.y, 0.0f);
	mView.mCol[2] = Vec4(x.z, y.z, z.z, 0.0f);
	mView.mCol[3] = Vec4(-x.Dot(mCamera.mPosition), -y.Dot(mCamera.mPosition), -z.Dot(mCamera.mPosition), 1.0f);

	float aspect = (float)mTarget.GetWidth() / (float)Max<uint>(1, mTarget.GetHeight());
	float f = 1.0f / Tan(mCamera.mFovY * 0.5f);
	mProj = Mat44::sZero();
	mProj.mCol[0] = Vec4(f / aspect, 0, 0, 0);
	mProj.mCol[1] = Vec4(0, f, 0, 0);
	mProj.mCol[2] = Vec4(0, 0, (mCamera.mFar + mCamera.mNear) / (mCamera.mNear - mCamera.mFar), -1.0f);
	mProj.mCol[3] = Vec4(0, 0, 2.0f * mCamera.mFar * mCamera.mNear / (mCamera.mNear - mCamera.mFar), 0);
	mViewProj = mProj * mView;
	mLightDir = mLightDir.NormalizedOr(Vec3(0, -1, 0));
}

bool SoftRenderer::Project(const Vec3 &inWorld, Vec3 &outScreen) const
{
	Vec4 p(inWorld, 1.0f);
	Vec4 clip(
		mViewProj.mCol[0].x * p.x + mViewProj.mCol[1].x * p.y + mViewProj.mCol[2].x * p.z + mViewProj.mCol[3].x,
		mViewProj.mCol[0].y * p.x + mViewProj.mCol[1].y * p.y + mViewProj.mCol[2].y * p.z + mViewProj.mCol[3].y,
		mViewProj.mCol[0].z * p.x + mViewProj.mCol[1].z * p.y + mViewProj.mCol[2].z * p.z + mViewProj.mCol[3].z,
		mViewProj.mCol[0].w * p.x + mViewProj.mCol[1].w * p.y + mViewProj.mCol[2].w * p.z + mViewProj.mCol[3].w);
	if (clip.w <= 1.0e-6f) return false;                 // hinter der Kamera
	float inv_w = 1.0f / clip.w;
	float ndc_x = clip.x * inv_w, ndc_y = clip.y * inv_w;
	outScreen = Vec3((ndc_x * 0.5f + 0.5f) * (float)mTarget.GetWidth(),
	                 (1.0f - (ndc_y * 0.5f + 0.5f)) * (float)mTarget.GetHeight(),
	                 clip.w);                            // Tiefe = Abstand zur Kamera
	return true;
}

void SoftRenderer::DrawLine3D(const Vec3 &inFrom, const Vec3 &inTo, Color inColor)
{
	Vec3 a, b;
	Vec3 from = inFrom, to = inTo;
	bool oka = Project(from, a), okb = Project(to, b);
	if (!oka && !okb) return;
	if (!oka || !okb)
	{
		// Ein Endpunkt hinter der Kamera: am Near-Plane abschneiden. Ohne das
		// klappt die Linie um und zieht einen Strich quer durchs Bild.
		Vec3 &behind = oka ? to : from;
		const Vec3 &front = oka ? from : to;
		for (uint i = 0; i < 24; ++i)
		{
			Vec3 mid = (behind + front) * 0.5f, tmp;
			if (Project(mid, tmp)) behind = mid; else behind = (mid + behind) * 0.5f;
			// Bisektion: schiebt den Punkt hinter der Kamera an die Sichtgrenze
			if (Project(behind, tmp)) break;
		}
		if (!Project(from, a) || !Project(to, b)) return;
	}
	++mLines;
	int x0 = (int)a.x, y0 = (int)a.y, x1 = (int)b.x, y1 = (int)b.y;
	int dx = Abs(x1 - x0), dy = -Abs(y1 - y0);
	int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
	int err = dx + dy;
	int steps = Max(dx, -dy) + 1;
	int i = 0;
	while (true)
	{
		float t = steps > 1 ? (float)i / (float)(steps - 1) : 0.0f;
		float depth = a.z + (b.z - a.z) * t;
		// Linien minimal nach vorn ziehen, sonst verschwinden Wireframes IN der
		// Flaeche, die sie umranden (klassisches Z-Fighting im Debug-Draw).
		mTarget.PutPixel(x0, y0, depth * 0.999f, inColor);
		if (x0 == x1 && y0 == y1) break;
		int e2 = 2 * err;
		if (e2 >= dy) { err += dy; x0 += sx; }
		if (e2 <= dx) { err += dx; y0 += sy; }
		if (++i > steps + 4) break;
	}
}

void SoftRenderer::DrawTriangle3D(const Vec3 &inV1, const Vec3 &inV2, const Vec3 &inV3, Color inColor, bool inWireframe)
{
	if (inWireframe)
	{
		DrawLine3D(inV1, inV2, inColor);
		DrawLine3D(inV2, inV3, inColor);
		DrawLine3D(inV3, inV1, inColor);
		return;
	}
	Vec3 a, b, c;
	if (!Project(inV1, a) || !Project(inV2, b) || !Project(inV3, c)) return;
	++mTriangles;

	// Lambert-Shading mit fester Lichtrichtung — reicht, um Form und Lage zu erkennen.
	Vec3 n = (inV2 - inV1).Cross(inV3 - inV1).NormalizedOr(Vec3::sAxisY());
	float ndl = Max(0.15f, -n.Dot(mLightDir));
	Color shaded((uint8)Min(255.0f, inColor.r * ndl), (uint8)Min(255.0f, inColor.g * ndl), (uint8)Min(255.0f, inColor.b * ndl));

	int min_x = Max(0, (int)Min(a.x, Min(b.x, c.x)));
	int max_x = Min((int)mTarget.GetWidth() - 1, (int)Max(a.x, Max(b.x, c.x)) + 1);
	int min_y = Max(0, (int)Min(a.y, Min(b.y, c.y)));
	int max_y = Min((int)mTarget.GetHeight() - 1, (int)Max(a.y, Max(b.y, c.y)) + 1);
	if (min_x > max_x || min_y > max_y) return;

	float area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
	if (Abs(area) < 1.0e-6f) return;
	float inv_area = 1.0f / area;

	for (int y = min_y; y <= max_y; ++y)
		for (int x = min_x; x <= max_x; ++x)
		{
			float px = (float)x + 0.5f, py = (float)y + 0.5f;
			float w0 = ((b.x - a.x) * (py - a.y) - (b.y - a.y) * (px - a.x)) * inv_area;
			float w1 = ((px - a.x) * (c.y - a.y) - (py - a.y) * (c.x - a.x)) * inv_area;
			float w2 = 1.0f - w0 - w1;
			if (w0 < 0.0f || w1 < 0.0f || w2 < 0.0f) continue;
			float depth = a.z * w2 + b.z * w1 + c.z * w0;
			mTarget.PutPixel(x, y, depth, shaded);
		}
}

void SoftRenderer::DrawFrame(const RecFrame &inFrame, const RecordSession &inSession)
{
	for (const RecInstance &inst : inFrame.mInstances)
	{
		const RecGeometry *g = inSession.GetGeometry(inst.mGeomID);
		if (g == nullptr) continue;
		const bool wire = inst.mDrawMode == (uint8)EDrawMode::Wireframe;
		for (size_t i = 0; i + 2 < g->mIndices.size(); i += 3)
		{
			uint32 i0 = g->mIndices[i], i1 = g->mIndices[i + 1], i2 = g->mIndices[i + 2];
			if (i0 >= g->mVertices.size() || i1 >= g->mVertices.size() || i2 >= g->mVertices.size()) continue;
			Vec3 v0 = inst.mMatrix * g->mVertices[i0].mPosition;
			Vec3 v1 = inst.mMatrix * g->mVertices[i1].mPosition;
			Vec3 v2 = inst.mMatrix * g->mVertices[i2].mPosition;
			DrawTriangle3D(v0, v1, v2, inst.mColor, wire);
		}
	}
	for (const RecTriangle &t : inFrame.mTriangles) DrawTriangle3D(t.mV1, t.mV2, t.mV3, t.mColor, false);
	for (const RecLine &l : inFrame.mLines) DrawLine3D(l.mFrom, l.mTo, l.mColor);
	// Text wird nicht gerastert (kein Font im Kern) — im Viewer erscheint er in
	// der Textausgabe. Ein Bitmap-Font gehoert nicht in eine Physik-Engine.
}

AABox FrameBounds(const RecFrame &inFrame, const RecordSession &inSession)
{
	AABox box;   // Default-Konstruktor ist bereits "leer" (min > max)
	auto add = [&](const Vec3 &v) { box.Encapsulate(v); };
	for (const RecLine &l : inFrame.mLines) { add(l.mFrom); add(l.mTo); }
	for (const RecTriangle &t : inFrame.mTriangles) { add(t.mV1); add(t.mV2); add(t.mV3); }
	for (const RecText &t : inFrame.mTexts) add(t.mPosition);
	for (const RecInstance &i : inFrame.mInstances)
	{
		const RecGeometry *g = inSession.GetGeometry(i.mGeomID);
		if (g == nullptr) { add(i.mBounds.mMin); add(i.mBounds.mMax); continue; }
		for (const DebugVertex &v : g->mVertices) add(i.mMatrix * v.mPosition);
	}
	return box;
}

} // namespace Talos
