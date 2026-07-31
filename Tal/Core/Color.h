// Tal/Core/Color.h — §12.1
#pragma once
#include "Core.h"

namespace Talos {

struct Color
{
	uint8 r = 255, g = 255, b = 255, a = 255;
	Color() = default;
	Color(uint8 inR, uint8 inG, uint8 inB, uint8 inA = 255) : r(inR), g(inG), b(inB), a(inA) {}
	explicit Color(uint32 inARGB) : r((inARGB >> 16) & 0xff), g((inARGB >> 8) & 0xff), b(inARGB & 0xff), a((inARGB >> 24) & 0xff) {}
	uint32 GetUInt32() const { return ((uint32)a << 24) | ((uint32)r << 16) | ((uint32)g << 8) | b; }

	static Color sRed()     { return Color(255, 0, 0); }
	static Color sGreen()   { return Color(0, 255, 0); }
	static Color sBlue()    { return Color(0, 0, 255); }
	static Color sYellow()  { return Color(255, 255, 0); }
	static Color sCyan()    { return Color(0, 255, 255); }
	static Color sMagenta() { return Color(255, 0, 255); }
	static Color sWhite()   { return Color(255, 255, 255); }
	static Color sGrey()    { return Color(128, 128, 128); }
	static Color sOrange()  { return Color(255, 128, 0); }
	static Color sPurple()  { return Color(128, 0, 255); }
	static Color sBlack()   { return Color(0, 0, 0); }
	// Deterministische Farbe aus einem Index (Island-/Sleep-Farbcodierung, §12.1)
	static Color sGetDistinctColor(uint inIndex)
	{
		static const Color colors[] = {
			Color(255,0,0), Color(0,255,0), Color(0,0,255), Color(255,255,0), Color(255,0,255),
			Color(0,255,255), Color(255,128,0), Color(128,0,255), Color(0,128,255), Color(128,255,0),
			Color(255,0,128), Color(0,255,128) };
		return colors[inIndex % (sizeof(colors) / sizeof(colors[0]))];
	}
};


} // namespace Talos
