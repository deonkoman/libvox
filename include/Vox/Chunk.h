#pragma once
#include <algorithm>
#include <array>
#include <vector>
#include <type_traits>

#include <glm/vec3.hpp>
#include <glm/geometric.hpp>
#include <qef_simd.h>
#include <glm/gtc/type_ptr.hpp>

#include "Vox/Voxel.h"
#include "Vox/Math.h"
#include "Vox/Mesh.h"
#include "Vox/Events.h"

#define VOX_QEF_BIAS_STRENGTH_F 0.5f

namespace Vox
{
	template<typename T>
	class Grid;

	template<typename T>
	class Chunk
	{
		static_assert(std::is_base_of_v<Voxel, T>, "T must derive from Vox::Voxel!");

		std::vector<T> voxel_grid;
		int size_cubed = 0;

		density_t threshold = 0;

		Grid<T>* owner = nullptr;
		int x_in_owner = 0;
		int y_in_owner = 0;
		int z_in_owner = 0;

		bool has_updated = false;

		ChunkUpdateEvent<T> chunk_update_function;
	public:

		Chunk(int init_size_cubed, Grid<T>* owner, density_t fill);

		int GetChunkXPositionInGrid() const;
		int GetChunkYPositionInGrid() const;
		int GetChunkZPositionInGrid() const;
		int GetChunkSizeCubed() const;

		Grid<T>* GetOwner() const;

		T& GetVoxelAtCoordinate(int x, int y, int z, bool check_neighbour_chunks = false);

		void SetDensityAtCoordinate(density_t density, int x, int y, int z, bool check_neighbour_chunks = false);
		density_t GetDensityAtCoordinate(int x, int y, int z, bool check_neighbour_chunks = false);

		glm::vec3 GetNormalOfVoxel(int x, int y, int z);

		void SetThreshold(density_t new_threshold);
		density_t GetThreshold() const;

		void AddSphere(glm::vec3 center_local, float radius, int center_density, int outer_density);
		void AddBox(glm::vec3 min_local, glm::vec3 max_local, int center_density, int outer_density);

		Mesh* GenerateMesh(glm::vec3 mesh_offset);

		friend Grid<T>;
	};

	template <typename T>
	Chunk<T>::Chunk(int init_size_cubed, Grid<T>* owner, density_t fill) : size_cubed(init_size_cubed), owner(owner)
	{
		voxel_grid.assign(size_cubed * size_cubed * size_cubed, T{ fill });
	}

	template <typename T>
	int Chunk<T>::GetChunkXPositionInGrid() const
	{
		return x_in_owner;
	}

	template <typename T>
	int Chunk<T>::GetChunkYPositionInGrid() const
	{
		return y_in_owner;
	}

	template <typename T>
	int Chunk<T>::GetChunkZPositionInGrid() const
	{
		return z_in_owner;
	}

	template <typename T>
	int Chunk<T>::GetChunkSizeCubed() const
	{
		return size_cubed;
	}

	template <typename T>
	Grid<T>* Chunk<T>::GetOwner() const
	{
		return owner;
	}

	template <typename T>
	T& Chunk<T>::GetVoxelAtCoordinate(int x, int y, int z, bool check_neighbour_chunks)
	{
		if (check_neighbour_chunks)
		{
			int voxel_x_in_grid = x_in_owner * size_cubed + x;
			int voxel_y_in_grid = y_in_owner * size_cubed + y;
			int voxel_z_in_grid = z_in_owner * size_cubed + z;

			Chunk<T>& neighbour_chunk = owner->GetChunkAtVoxelCoordinate(voxel_x_in_grid, voxel_y_in_grid, voxel_z_in_grid);
			
			if (&neighbour_chunk != this)
			{
				int coord_in_chunk_x = voxel_x_in_grid % size_cubed;
				int coord_in_chunk_y = voxel_y_in_grid % size_cubed;
				int coord_in_chunk_z = voxel_z_in_grid % size_cubed;

				return neighbour_chunk.GetVoxelAtCoordinate(coord_in_chunk_x, coord_in_chunk_y, coord_in_chunk_z);
			}
		}

		return voxel_grid.at(Math::Index3DIn1DArray(x, y, z, size_cubed));
	}

	template <typename T>
	void Chunk<T>::SetDensityAtCoordinate(density_t density, int x, int y, int z, bool check_neighbour_chunks)
	{
		T& voxel = GetVoxelAtCoordinate(x, y, z);
		voxel.density = density;

		has_updated = true;
	}

	template <typename T>
	density_t Chunk<T>::GetDensityAtCoordinate(int x, int y, int z, bool check_neighbour_chunks)
	{
		return GetVoxelAtCoordinate(x, y, z).density;
	}

	template <typename T>
	glm::vec3 Chunk<T>::GetNormalOfVoxel(int x, int y, int z)
	{
		density_t x_upper, x_lower, y_upper, y_lower, z_upper, z_lower;
		x_upper = x_lower = y_upper = y_lower = z_upper = z_lower = 0;

		// right
		if (x + 1 == std::clamp(x + 1, 0, size_cubed - 1))
		{
			x_upper = GetDensityAtCoordinate(x + 1, y, z);
		}
		else if (x_in_owner < owner->GetChunkCountX() - 1) // check neighbour chunk (if we have one). We do this for each direction
		{
			Chunk<T>& neighbour_chunk = owner->GetChunkAtChunkCoordinate(x_in_owner + 1, y_in_owner, z_in_owner);
			x_upper = neighbour_chunk.GetDensityAtCoordinate(0, y, z);
		}

		// left
		if (x - 1 == std::clamp(x - 1, 0, size_cubed - 1))
		{
			x_lower = GetDensityAtCoordinate(x - 1, y, z);
		}
		else if (x_in_owner > 0)
		{
			Chunk<T>& neighbour_chunk = owner->GetChunkAtChunkCoordinate(x_in_owner - 1, y_in_owner, z_in_owner);
			x_lower = neighbour_chunk.GetDensityAtCoordinate(size_cubed - 1, y, z);
		}

		// up
		if (y + 1 == std::clamp(y + 1, 0, size_cubed - 1))
		{
			y_upper = GetDensityAtCoordinate(x, y + 1, z);
		}
		else if (y_in_owner < owner->GetChunkCountY() - 1)
		{
			Chunk<T>& neighbour_chunk = owner->GetChunkAtChunkCoordinate(x_in_owner, y_in_owner + 1, z_in_owner);
			y_upper = neighbour_chunk.GetDensityAtCoordinate(x, 0, z);
		}

		// down
		if (y - 1 == std::clamp(y - 1 , 0, size_cubed - 1))
		{
			y_lower = GetDensityAtCoordinate(x, y - 1, z);
		}
		else if (y_in_owner > 0)
		{
			Chunk<T>& neighbour_chunk = owner->GetChunkAtChunkCoordinate(x_in_owner, y_in_owner - 1, z_in_owner);
			y_lower = neighbour_chunk.GetDensityAtCoordinate(x, size_cubed - 1, z);
		}

		// front
		if (z + 1 == std::clamp(z + 1, 0, size_cubed - 1))
		{
			z_upper = GetDensityAtCoordinate(x, y, z + 1);
		}
		else if (z_in_owner < owner->GetChunkCountY() - 1)
		{
			Chunk<T>& neighbour_chunk = owner->GetChunkAtChunkCoordinate(x_in_owner, y_in_owner, z_in_owner + 1);
			z_upper = neighbour_chunk.GetDensityAtCoordinate(x, y, 0);
		}

		// back
		if (z - 1 == std::clamp(z - 1, 0, size_cubed - 1))
		{
			z_lower = GetDensityAtCoordinate(x, y, z - 1);
		}
		else if (z_in_owner > 0)
		{
			Chunk<T>& neighbour_chunk = owner->GetChunkAtChunkCoordinate(x_in_owner, y_in_owner, z_in_owner - 1);
			z_lower = neighbour_chunk.GetDensityAtCoordinate(x, y, size_cubed - 1);
		}

		glm::vec3 normal{
			x_upper - x_lower,
			y_upper - y_lower,
			z_upper - z_lower
		};
		
		return glm::normalize(normal);
	}

	template <typename T>
	void Chunk<T>::SetThreshold(density_t new_threshold)
	{
		threshold = new_threshold;
		has_updated = true;
	}

	template <typename T>
	density_t Chunk<T>::GetThreshold() const
	{
		return threshold;
	}

	template <typename T>
	void Chunk<T>::AddSphere(glm::vec3 center_local, float radius, int center_density, int outer_density)
	{
		for (int iz = 0; iz < size_cubed; iz++)
		{
			for (int iy = 0; iy < size_cubed; iy++)
			{
				for (int ix = 0; ix < size_cubed; ix++)
				{
					glm::vec3 voxel_pos = { static_cast<float>(ix), static_cast<float>(iy), static_cast<float>(iz) };
					float distance_from_sphere = glm::distance(voxel_pos, center_local);
					float percent_inside_sphere = std::max(1 - (distance_from_sphere/radius), 0.0f);
					int sphere_density = static_cast<int>(std::round(Math::Lerp<float>((float)outer_density, (float)center_density, percent_inside_sphere)));

					//std::cout << std::to_string(sphere_density) << '\n';

					if (distance_from_sphere - radius < 0.0f)
					{
						SetDensityAtCoordinate((density_t)std::clamp(GetDensityAtCoordinate(ix, iy, iz) + sphere_density, -128, 127), ix, iy, iz);
						has_updated = true;
					}
				}
			}
		}
	}

	template <typename T>
	void Chunk<T>::AddBox(glm::vec3 min_local, glm::vec3 max_local, int center_density, int outer_density)
	{
		for (int iz = 0; iz < size_cubed; iz++)
		{
			for (int iy = 0; iy < size_cubed; iy++)
			{
				for (int ix = 0; ix < size_cubed; ix++)
				{
					glm::vec3 voxel_pos{ (float)ix, (float)iy, (float)iz };

					glm::vec3 voxel_pos_in_box
					{
						std::clamp(voxel_pos.x, min_local.x, max_local.x),
						std::clamp(voxel_pos.y, min_local.y, max_local.y),
						std::clamp(voxel_pos.z, min_local.z, max_local.z),
					};

					// voxel isnt in box
					if (voxel_pos != voxel_pos_in_box) continue;

					float max_possible_distance = std::min((max_local.x - min_local.x) / 2, (max_local.y - min_local.y) / 2);

					std::array<float, 6> distances
					{
						voxel_pos.x - min_local.x,
						voxel_pos.y - min_local.y,
						voxel_pos.z - min_local.z,
						max_local.x - voxel_pos.x,
						max_local.y - voxel_pos.y,
						max_local.z - voxel_pos.z,
					};

					auto result = std::min_element(distances.begin(), distances.end());
					float min_distance = distances[std::distance(distances.begin(), result)];

					int cube_density = static_cast<int>(std::round(Math::Remap(min_distance, 0.0f, max_possible_distance, (float)outer_density, (float)center_density)));

					SetDensityAtCoordinate((density_t)std::clamp(GetDensityAtCoordinate(ix, iy, iz) + cube_density, -128, 127), ix, iy, iz);
					has_updated = true;
				}
			}
		}
	}

	template <typename T>
	Mesh* Chunk<T>::GenerateMesh(glm::vec3 mesh_offset)
	{
		Mesh* mesh = new Mesh;
		
		std::vector<int> index_grid;
		index_grid.assign(size_cubed * size_cubed * size_cubed, -1);
		int current_index = 0;

		glm::vec3 pos_in_cell;

		// these two correlate to each other
		std::vector<glm::vec3> edge_positions;
		edge_positions.reserve(12);
		std::vector<glm::vec3> edge_normals;
		edge_normals.reserve(12);

		// make verts
		for (int iz = 0; iz < size_cubed - 1; iz++)
		{
			for (int iy = 0; iy < size_cubed - 1; iy++)
			{
				for (int ix = 0; ix < size_cubed - 1; ix++)
				{
					edge_positions.clear();
					edge_normals.clear();

					struct VoxelInfo
					{
						density_t density;
						glm::vec3 pos;
						glm::vec3 normal;
					};

					struct Edge
					{
						VoxelInfo* a = nullptr;
						VoxelInfo* b = nullptr;
					};

					// corners
					VoxelInfo left_up_front = {
						GetDensityAtCoordinate(ix, iy, iz, true),
						{(float)ix, (float)iy, (float)iz},
						GetNormalOfVoxel(ix, iy, iz)
					};
					VoxelInfo left_up_back = {
						GetDensityAtCoordinate(ix, iy, iz + 1, true),
						{(float)ix, (float)iy, (float)(iz + 1)},
						GetNormalOfVoxel(ix, iy, iz + 1)
					};
					VoxelInfo right_up_back = {
						GetDensityAtCoordinate(ix + 1, iy, iz + 1, true),
						{(float)(ix + 1), (float)iy, (float)(iz + 1)},
						GetNormalOfVoxel(ix + 1, iy, iz + 1)
					};
					VoxelInfo right_up_front = {
						GetDensityAtCoordinate(ix + 1, iy, iz, true),
						{(float)(ix + 1), (float)iy, (float)iz},
						GetNormalOfVoxel(ix + 1, iy, iz)
					};
					VoxelInfo left_down_front = {
						GetDensityAtCoordinate(ix, iy + 1, iz, true),
						{(float)ix, (float)(iy + 1), (float)iz},
						GetNormalOfVoxel(ix, iy + 1, iz)
					};
					VoxelInfo left_down_back = {
						GetDensityAtCoordinate(ix, iy + 1, iz + 1, true),
						{(float)ix, (float)(iy + 1), (float)(iz + 1)},
						GetNormalOfVoxel(ix, iy + 1, iz + 1)
					};
					VoxelInfo right_down_back = {
						GetDensityAtCoordinate(ix + 1, iy + 1, iz + 1, true),
						{(float)(ix + 1), (float)(iy + 1), (float)(iz + 1)},
						GetNormalOfVoxel(ix + 1, iy + 1, iz + 1)
					};
					VoxelInfo right_down_front = {
						GetDensityAtCoordinate(ix + 1, iy + 1, iz, true),
						{(float)(ix + 1), (float)(iy + 1), (float)iz},
						GetNormalOfVoxel(ix + 1, iy + 1, iz)
					};

					// assemble edges
					Edge edges[12] {
						// top
						{ &left_up_front, &left_up_back },
						{ &left_up_back, &right_up_back },
						{ &right_up_back, &right_up_front },
						{ &right_up_front, &left_up_front },

						// sides
						{ &left_up_front, &left_down_front },
						{ &left_up_back, &left_down_back },
						{ &right_up_back, &right_down_back },
						{ &right_up_front, &right_down_front },

						// bottom
						{ &left_down_front, &left_down_back },
						{ &left_down_back, &right_down_back },
						{ &right_down_back, &right_down_front },
						{ &right_down_front, &left_down_front },
					};

					for (int i = 0; i < 12; i++)
					{
						if (edges[i].a->density == edges[i].b->density) continue;
						if (edges[i].a->density > threshold && edges[i].b->density > threshold) continue;
						if (edges[i].a->density < threshold && edges[i].b->density < threshold) continue;

						float lerp = Math::InverseLerp<density_t>(edges[i].a->density, edges[i].b->density, threshold);

						// not within threshold
						if (lerp != std::clamp(lerp, 0.0f, 1.0f)) continue;

						edge_positions.push_back(Math::Lerp<glm::vec3>(edges[i].a->pos, edges[i].b->pos, lerp));
						edge_normals.push_back(Math::Lerp<glm::vec3>(edges[i].a->normal, edges[i].b->normal, lerp));
					}

					if (edge_positions.size() < 2 || edge_positions.size() == 12) continue;

					// we need the average position to both constrain the qef position or use it as a fallback position if anything goes bad
					glm::vec3 average_pos(0.0f);

					for (auto& pos : edge_positions)
					{
						average_pos += pos;
					}

					average_pos /= edge_positions.size();

					edge_normals.push_back({ VOX_QEF_BIAS_STRENGTH_F, 0.0f, 0.0f });
					edge_normals.push_back({ 0.0f, VOX_QEF_BIAS_STRENGTH_F, 0.0f });
					edge_normals.push_back({ 0.0f, 0.0f, VOX_QEF_BIAS_STRENGTH_F });
					edge_positions.push_back(average_pos);
					edge_positions.push_back(average_pos);
					edge_positions.push_back(average_pos);

					qef_solve_from_points_3d(
						(const float*)edge_positions.data(),
						(const float*)edge_normals.data(),
						edge_positions.size(),
						glm::value_ptr(pos_in_cell)
					);

					// nans seem to occur with colinear (or almost colinear) planes, so we just average the edge positions and use that instead
					if (std::isnan(pos_in_cell.x) || std::isnan(pos_in_cell.y) || std::isnan(pos_in_cell.z))
					{
						mesh->positions.push_back(average_pos + mesh_offset);
					} 
					else
					{
						mesh->positions.push_back(pos_in_cell + mesh_offset);
					}
					
					index_grid.at(Math::Index3DIn1DArray(ix, iy, iz, size_cubed)) = current_index;
					current_index++;
				}
			}
		}

		mesh->index_list.reserve(current_index); // doesnt really correlate as we're gonna have more in the index list then the max index num

		// make index list for triangles
		for (int iz = 0; iz < size_cubed - 1; iz++)
		{
			for (int iy = 0; iy < size_cubed - 1; iy++)
			{
				for (int ix = 0; ix < size_cubed - 1; ix++)
				{
					// clamp so we dont wrap to indexes on the other side of the chunk
					int ix_ext = std::clamp(ix + 1, 0, size_cubed - 1);
					int iy_ext = std::clamp(iy + 1, 0, size_cubed - 1);
					int iz_ext = std::clamp(iz + 1, 0, size_cubed - 1);

					auto index = index_grid.at(Math::Index3DIn1DArray(ix, iy, iz, size_cubed));

					if (index < 0) continue;

					int index_back = index_grid.at(Math::Index3DIn1DArray(ix, iy, iz_ext, size_cubed));
					int index_right = index_grid.at(Math::Index3DIn1DArray(ix_ext, iy, iz, size_cubed));
					int index_front_right = index_grid.at(Math::Index3DIn1DArray(ix_ext, iy, iz_ext, size_cubed));

					// top quad?
					if (index_back > -1 && index_right > -1 && index_front_right > -1)
						mesh->index_list.insert(mesh->index_list.end(), { index, index_back, index_right, index_right, index_back, index_front_right });

					int index_down = index_grid.at(Math::Index3DIn1DArray(ix, iy_ext, iz, size_cubed));
					int index_right_down = index_grid.at(Math::Index3DIn1DArray(ix_ext, iy_ext, iz, size_cubed));

					// front quad?
					if (index_down > -1 && index_right > -1 && index_right_down > -1)
						mesh->index_list.insert(mesh->index_list.end(), { index, index_right, index_down, index_down, index_right, index_right_down });

					int index_down_back = index_grid.at(Math::Index3DIn1DArray(ix, iy_ext, iz_ext, size_cubed));

					// left quad?
					if (index_down > -1 && index_back > -1 && index_down_back > -1)
						mesh->index_list.insert(mesh->index_list.end(), { index, index_down, index_back, index_back, index_down, index_down_back  });
				}
			}
		}

		return mesh;
	}
}
