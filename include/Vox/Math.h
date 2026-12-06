#pragma once

#include <cstddef>

#include "glm/fwd.hpp"

namespace Vox::Math
{
	template<typename T>
	T Remap(T val, T old_min, T old_max, T new_min, T new_max)
	{
		return (val - old_min) / (old_max - old_min) * (new_max - new_min) + new_min;
	}

	template<typename T>
	T Lerp(T a, T b, float val)
	{
		return a + val * (b - a);
	}

	template<typename T>
	float InverseLerp(T a, T b, T val)
	{
		return (float)(val - a) / (float)(b - a);
	}

	inline size_t Index3DIn1DArray(int x, int y, int z, int size_cubed)
	{
		return ((size_cubed * size_cubed * z) + (size_cubed * y) + x);
	}

	inline size_t Index3DIn1DArray(int x, int y, int z, int size_x, int size_y)
	{
		return ((size_x * size_y * z) + (size_x * y) + x);
	}
}
