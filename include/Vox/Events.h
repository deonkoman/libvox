#pragma once

#include <functional>
#include "Voxel.h"

namespace Vox
{
	template<typename T>
	class Grid;

	template<typename T>
	class Chunk;

	template<typename T>
	using GridUpdateEvent = std::function<void(Grid<T>* grid)>;

	template<typename T>
	using ChunkUpdateEvent = std::function<void(Chunk<T>* chunk, int chunk_x, int chunk_y, int chunk_z)>;

	template<typename T>
	using ThresholdUpdateEvent = std::function<void(const Grid<T>* grid, int8_t old_threshold, int8_t current_threshold)>;
}
