// Evaluation only: load the same OBJ/Collada triangles as Gazebo, once per asset.
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <gz/math/Vector3.hh>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

using Vec = gz::math::Vector3d;
struct Triangle { Vec a, ab, ac; };
using Surface = std::vector<Triangle>;

extern "C" Surface *load_mesh(const char *path) {
  const auto *mesh = gz::common::MeshManager::Instance()->Load(path);
  if (!mesh) return nullptr;
  auto *result = new Surface;
  for (unsigned i = 0; i < mesh->SubMeshCount(); ++i) {
    const auto part = mesh->SubMeshByIndex(i).lock();
    if (!part || part->SubMeshPrimitiveType() != gz::common::SubMesh::TRIANGLES) continue;
    for (unsigned j = 0; j + 2 < part->IndexCount(); j += 3) {
      auto a = part->Vertex(part->Index(j));
      result->push_back({a, part->Vertex(part->Index(j+1))-a, part->Vertex(part->Index(j+2))-a});
    }
  }
  if (!result->empty()) return result;
  delete result;
  return nullptr;
}

extern "C" void free_mesh(Surface *mesh) { delete mesh; }

// Two-sided Moller-Trumbore intersection. The ray parameter is axial depth.
extern "C" double first_hit(const Surface *mesh, double x, double y, double z,
                            double dx, double dy, double dz) {
  const Vec origin(x,y,z), direction(dx,dy,dz);
  double best = std::numeric_limits<double>::infinity();
  for (const auto &tri : *mesh) {
    const Vec h = direction.Cross(tri.ac);
    const double det = tri.ab.Dot(h);
    if (std::abs(det) < 1e-12) continue;
    const Vec s = origin-tri.a;
    const double u = s.Dot(h)/det;
    if (u < 0 || u > 1) continue;
    const Vec q = s.Cross(tri.ab);
    const double v = direction.Dot(q)/det;
    if (v < 0 || u+v > 1) continue;
    const double t = tri.ac.Dot(q)/det;
    if (t > 0) best = std::min(t,best);
  }
  return best;
}
