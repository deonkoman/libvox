#pragma once
#include <cstdint>

namespace Vox
{
	using density_t = int8_t;

	struct Voxel
	{
		density_t density = 0;
	};
}