#pragma once
#include <vector>

#include "glm/vec3.hpp"

namespace Vox
{
	struct Mesh
	{
		std::vector<glm::vec3> positions;
		std::vector<int> index_list;
	};
}
