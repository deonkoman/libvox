#pragma once

#include <algorithm>
#include <cmath>
#include <type_traits>
#include <vector>
#include <cassert>

#include "Vox/Chunk.h"
#include "Vox/Math.h"
#include "Vox/Events.h"
#include "glm/fwd.hpp"

#include <glm/vec3.hpp>

namespace Vox
{
	template<typename T>
	class Grid
	{
		static_assert(std::is_base_of_v<Voxel, T>, "T must derive from Vox::Voxel!");

		std::vector<Chunk<T>> chunk_grid;

		int width = 0;
		int height = 0;
		int depth = 0;

		int chunk_size = 0; // the size of the chunk cubed
		int chunks_x = 0;
		int chunks_y = 0;
		int chunks_z = 0;

		density_t threshold = 0;

		bool has_updated = false;

		GridUpdateEvent<T> grid_update_function;

		void* user_ptr = nullptr;
	public:
		void Init(int init_chunk_size, int init_chunks_x, int init_chunks_y, int init_chunks_z, density_t init_threshold, density_t fill = 0);

		Chunk<T>& GetChunkAtChunkCoordinate(int x, int y, int z);
		Chunk<T>& GetChunkAtVoxelCoordinate(int x, int y, int z);
		
		int GetChunkCount() const;
		int GetChunkCountX() const;
		int GetChunkCountY() const;
		int GetChunkCountZ() const;

		T& GetVoxelAtCoordinate(int x, int y, int z);

		void SetDensityAtCoordinate(density_t density, int x, int y, int z);
		density_t GetDensityAtCoordinate(int x, int y, int z);

		void SetThreshold(density_t new_threshold);
		density_t GetThreshold() const;

		glm::vec3 GetNormalOfVoxel(int x, int y, int z);

		void AddSphere(glm::vec3 center, float radius, int center_density, int outer_density);
		void AddBox(glm::vec3 min, glm::vec3 max, int center_density, int outer_density);

		void SetGridUpdateEvent(GridUpdateEvent<T> func);
		void SetChunkUpdateEvent(ChunkUpdateEvent<T> func);

		void PollEvents();

		void SetUserPointer(void* ptr);
		void* GetUserPointer() const;
	};

	template <typename T>
	void Grid<T>::Init(int init_chunk_size, int init_chunks_x, int init_chunks_y, int init_chunks_z, density_t init_threshold, density_t fill)
	{
		assert(init_chunk_size != 0);

		width = init_chunks_x * init_chunk_size;
		height = init_chunks_y * init_chunk_size;
		depth = init_chunks_z * init_chunk_size;
		chunk_size = init_chunk_size;
		threshold = init_threshold;

		chunks_x = init_chunks_x;
		chunks_y = init_chunks_y;
		chunks_z = init_chunks_z;

		auto max_size = chunks_x * chunks_y * chunks_z;
		chunk_grid.assign(max_size, Chunk<T>(chunk_size, this, fill));

		for (int iz = 0; iz < chunks_z; iz++)
		{
			for (int iy = 0; iy < chunks_y; iy++)
			{
				for (int ix = 0; ix < chunks_x; ix++)
				{
					auto& chunk = chunk_grid.at(Math::Index3DIn1DArray(ix, iy, iz, chunks_x, chunks_y));
					chunk.x_in_owner = ix;
					chunk.y_in_owner = iy;
					chunk.z_in_owner = iz;
				}
			}
		}
	}

	template <typename T>
	Chunk<T>& Grid<T>::GetChunkAtChunkCoordinate(int x, int y, int z)
	{
		return chunk_grid.at(Math::Index3DIn1DArray(x, y, z, chunks_x, chunks_y));
	}

	template <typename T>
	Chunk<T>& Grid<T>::GetChunkAtVoxelCoordinate(int x, int y, int z)
	{
		return GetChunkAtChunkCoordinate(x / chunk_size, y / chunk_size, z / chunk_size);
	}

	template <typename T>
	int Grid<T>::GetChunkCount() const
	{
		return chunk_grid.size();
	}

	template <typename T>
	int Grid<T>::GetChunkCountX() const
	{
		return chunks_x;
	}

	template <typename T>
	int Grid<T>::GetChunkCountY() const
	{
		return chunks_y;
	}

	template <typename T>
	int Grid<T>::GetChunkCountZ() const
	{
		return chunks_z;
	}

	template <typename T>
	T& Grid<T>::GetVoxelAtCoordinate(int x, int y, int z)
	{
		int coord_in_chunk_x = x % chunk_size;
		int coord_in_chunk_y = y % chunk_size;
		int coord_in_chunk_z = z % chunk_size;

		return GetChunkAtVoxelCoordinate(x, y, z).GetVoxelAtCoordinate(coord_in_chunk_x, coord_in_chunk_y, coord_in_chunk_z);
	}

	template <typename T>
	void Grid<T>::SetDensityAtCoordinate(density_t density, int x, int y, int z)
	{
		GetVoxelAtCoordinate(x, y, z).density = density;
		has_updated = true;
	}

	template <typename T>
	density_t Grid<T>::GetDensityAtCoordinate(int x, int y, int z)
	{
		return GetVoxelAtCoordinate(x, y, z).density;
	}

	template <typename T>
	void Grid<T>::SetThreshold(density_t new_threshold)
	{
		threshold = new_threshold;

		for (auto& chunk : chunk_grid)
		{
			chunk.SetThreshold(new_threshold);
		}

		has_updated = true;
	}

	template <typename T>
	density_t Grid<T>::GetThreshold() const
	{
		return threshold;
	}

	template <typename T>
	glm::vec3 Grid<T>::GetNormalOfVoxel(int x, int y, int z)
	{
		int coord_in_chunk_x = x % chunk_size;
		int coord_in_chunk_y = y % chunk_size;
		int coord_in_chunk_z = z % chunk_size;

		return GetChunkAtVoxelCoordinate(x, y, z).GetNormalOfVoxel(coord_in_chunk_x, coord_in_chunk_y, coord_in_chunk_z);
	}

	template <typename T>
	void Grid<T>::AddSphere(glm::vec3 center, float radius, int center_density, int outer_density)
	{
		float radius_scaled = radius;

		int min_x = std::clamp((int)((center.x - radius_scaled) / (float)chunk_size), 0, chunks_x - 1);
		int max_x = std::clamp((int)((center.x + radius_scaled) / (float)chunk_size), 0, chunks_x - 1);
		int min_y = std::clamp((int)((center.y - radius_scaled) / (float)chunk_size), 0, chunks_y - 1);
		int max_y = std::clamp((int)((center.y + radius_scaled) / (float)chunk_size), 0, chunks_y - 1);
		int min_z = std::clamp((int)((center.z - radius_scaled) / (float)chunk_size), 0, chunks_z - 1);
		int max_z = std::clamp((int)((center.z + radius_scaled) / (float)chunk_size), 0, chunks_z - 1);

		for (int iz = min_z; iz <= max_z; iz++)
		{
			for (int iy = min_y; iy <= max_y; iy++)
			{
				for (int ix = min_x; ix <= max_x; ix++)
				{
					int i = Math::Index3DIn1DArray(ix, iy, iz, chunks_x, chunks_y);
					glm::vec3 offset = glm::vec3{ (float)ix, (float)iy, (float)iz };
					offset *= (float)chunk_size;

					chunk_grid.at(i).AddSphere(center - offset, radius, center_density, outer_density);
				}
			}
		}

		has_updated = true;
	}

	template <typename T>
	void Grid<T>::AddBox(glm::vec3 min, glm::vec3 max, int center_density, int outer_density)
	{
		int min_x = std::clamp((int)(min.x / (float)chunk_size), 0, chunks_x - 1);
		int max_x = std::clamp((int)(max.x / (float)chunk_size), 0, chunks_x - 1);
		int min_y = std::clamp((int)(min.y / (float)chunk_size), 0, chunks_y - 1);
		int max_y = std::clamp((int)(max.y / (float)chunk_size), 0, chunks_y - 1);
		int min_z = std::clamp((int)(min.z / (float)chunk_size), 0, chunks_z - 1);
		int max_z = std::clamp((int)(max.z / (float)chunk_size), 0, chunks_z - 1);

		for (int iz = min_z; iz <= max_z; iz++)
		{
			for (int iy = min_y; iy <= max_y; iy++)
			{
				for (int ix = min_x; ix <= max_x; ix++)
				{
					int i = Math::Index3DIn1DArray(ix, iy, iz, chunks_x, chunks_y);
					glm::vec3 offset = glm::vec3{ (float)ix, (float)iy, (float)iz };
					offset *= (float)chunk_size;

					chunk_grid.at(i).AddBox(min - offset, max - offset, center_density, outer_density);
				}
			}
		}

		has_updated = true;
	}

	template <typename T>
	void Grid<T>::SetGridUpdateEvent(GridUpdateEvent<T> func)
	{
		grid_update_function = func;
	}

	template <typename T>
	void Grid<T>::SetChunkUpdateEvent(ChunkUpdateEvent<T> func)
	{
		for (auto& chunk : chunk_grid)
		{
			chunk.chunk_update_function = func;
		}
	}

	template <typename T>
	void Grid<T>::PollEvents()
	{
		if (!has_updated) return;

		if (grid_update_function)
			grid_update_function(this);

		for (auto& chunk : chunk_grid)
		{
			if (chunk.has_updated)
			{
				if (chunk.chunk_update_function)
					chunk.chunk_update_function(&chunk, chunk.x_in_owner, chunk.y_in_owner, chunk.z_in_owner);
			}

			chunk.has_updated = false;
		}

		has_updated = false;
	}

	template <typename T>
	void Grid<T>::SetUserPointer(void* ptr)
	{
		user_ptr = ptr;
	}

	template <typename T>
	void* Grid<T>::GetUserPointer() const
	{
		return user_ptr;
	}
}
