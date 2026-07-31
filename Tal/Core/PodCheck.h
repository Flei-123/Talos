// Tal/Core/PodCheck.h — Regel R-POD (siehe Docs/REGELN.md)
//
// "Settings-Structs sind POD: keine Zeiger, keine virtuellen Methoden, keine
//  STL-Container ausser vector<POD>."
//
// Damit reicht fuer den Settings-Pfad derselbe Feld-fuer-Feld-Serializer mit
// Version-Gate, den der Cache-Pfad schon hat — statt eines Reflection-Systems
// (§12.3 veranschlagt dafuer 15 MT). Die Regel ist rueckwirkend teuer, deshalb
// steht sie hier, bevor das erste Settings-Struct existiert.
#pragma once
#include <type_traits>

namespace Talos {

// Ein Settings-Struct muss:
//   - trivial kopierbar sein  -> memcpy-faehig, keine Ref/shared_ptr/string
//   - Standard-Layout haben   -> definierte Feldreihenfolge, kein vtable-Versatz
//   - nicht polymorph sein    -> keine virtuellen Methoden
//   - einen trivialen Destruktor haben -> keine STL-Container ausser vector<POD>
//     (ein vector<POD> gehoert NEBEN das Struct, nicht hinein)
template <typename T>
struct IsPodSettings
{
	static constexpr bool value =
		std::is_trivially_copyable<T>::value &&
		std::is_standard_layout<T>::value &&
		!std::is_polymorphic<T>::value &&
		std::is_trivially_destructible<T>::value;
};

} // namespace Talos

#define TAL_ASSERT_POD_SETTINGS(T)                                                        \
	static_assert(std::is_trivially_copyable<T>::value,                                   \
		#T ": Regel R-POD verletzt — nicht trivial kopierbar (Ref/std::string/eigener Kopierkonstruktor?)"); \
	static_assert(std::is_standard_layout<T>::value,                                      \
		#T ": Regel R-POD verletzt — kein Standard-Layout (gemischte Zugriffsrechte oder Vererbung?)"); \
	static_assert(!std::is_polymorphic<T>::value,                                         \
		#T ": Regel R-POD verletzt — polymorph (virtuelle Methoden?)");                   \
	static_assert(std::is_trivially_destructible<T>::value,                               \
		#T ": Regel R-POD verletzt — nicht trivial zerstoerbar (STL-Container im Struct?)")
