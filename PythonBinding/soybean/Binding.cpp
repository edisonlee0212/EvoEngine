#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>
#include <random>
#include <unordered_map>

#include "Model.hpp"

namespace py = pybind11;
namespace soybean {

// Order rows like the bracketed word. Preserve the main axis even when a lateral
// was evaluated later. Rows are local to this sample, organ IDs persist across days.
struct Word {
  string text, symbols;
  vector<int> order, row, parents;
  explicit Word(const vector<Module>& modules) : row(modules.size()) {
    std::unordered_map<string, int> lookup;
    vector<vector<int>> children(modules.size());
    for (int i = 0; i < int(modules.size()); ++i) {
      const auto& m = modules[i];
      if (i)
        children[lookup.at(m.parent)].push_back(i);
      if (!lookup.emplace(m.id, i).second)
        throw std::logic_error("Duplicate organ ID");
    }
    auto visit = [&](auto& self, int i, int parent) -> void {
      const auto& m = modules[i];
      row[i] = int(order.size());
      order.push_back(i);
      parents.push_back(parent);
      text += m.symbol;
      symbols += m.symbol;
      int continuation = -1;
      for (int child : children[i]) {
        const auto& c = modules[child];
        bool continues = children[i].size() == 1;
        if (m.symbol == 'I') {
          const auto axis = common.size();  // First extra field of an internode.
          continues = c.symbol == 'A' || (c.symbol == 'I' && c.values[axis] == m.values[axis]);
        }
        if (continues) {
          continuation = child;
        } else {
          text += '[';
          self(self, child, row[i]);
          text += ']';
        }
      }
      if (continuation >= 0)
        self(self, continuation, row[i]);
    };
    visit(visit, 0, -1);
    if (order.size() != modules.size())
      throw std::logic_error("Incomplete module tree");
  }
};

using Surfaces = std::array<const Surface*, 3>;

void sample(const Surfaces& surfaces, const Word& word, unsigned sample_seed, int count, float* xyz, int* labels,
            int* triangles) {
  // Sample by area across all surfaces. Zero-area triangles have zero probability.
  std::array<vector<double>, 3> cdf;
  double total = 0;
  std::array<int, 3> offset{};
  for (size_t n = 0; n < surfaces.size(); ++n) {
    const auto& s = *surfaces[n];
    if (n)
      offset[n] = offset[n - 1] + int(surfaces[n - 1]->f.size());
    cdf[n].reserve(s.f.size());
    for (size_t i = 0; i < s.f.size(); ++i) {
      auto t = s.f[i];

      total += length(cross(s.v[t.y] - s.v[t.x], s.v[t.z] - s.v[t.x]));
      cdf[n].push_back(total);
    }
  }
  if (!(total > 0) || !std::isfinite(total))
    throw std::runtime_error("No finite shoot surface");
  std::mt19937 rng(sample_seed);
  auto uniform = [&]() {
    return double(rng()) / 4294967296.;
  };
  for (int i = 0; i < count; ++i) {
    const double target = uniform() * total;
    size_t n = 0;
    while (cdf[n].empty() || target >= cdf[n].back())
      ++n;
    const auto& s = *surfaces[n];
    const auto j = std::upper_bound(cdf[n].begin(), cdf[n].end(), target) - cdf[n].begin();
    const auto t = s.f[j];
    float u = std::sqrt(float(uniform())), v = float(uniform());
    V p = mix(s.v[t.x], mix(s.v[t.y], s.v[t.z], v), u);
    xyz[3 * i] = p.x;
    xyz[3 * i + 1] = p.y;
    xyz[3 * i + 2] = p.z;
    labels[i] = word.row[s.owner[j]];
    if (triangles)
      triangles[i] = offset[n] + int(j);
  }
}

// Keep the indexed mesh optional. Online training needs only the sampled rows.
void add_mesh(py::dict& result, const Surfaces& surfaces, const Word& word) {
  int nv = 0, nf = 0;
  for (auto s : surfaces) {
    nv += int(s->v.size());
    nf += int(s->f.size());
  }
  py::array_t<float> vertices({nv, 3});
  py::array_t<int> triangles({nf, 3}), owners(nf);
  int start = 0, face = 0;
  for (auto s : surfaces) {
    for (int i = 0; i < int(s->v.size()); i++)
      for (int k = 0; k < 3; k++)
        vertices.mutable_at(start + i, k) = s->v[i][k];
    for (size_t j = 0; j < s->f.size(); j++, face++) {
      for (int k = 0; k < 3; k++)
        triangles.mutable_at(face, k) = start + s->f[j][k];
      owners.mutable_at(face) = word.row[s->owner[j]];
    }
    start += int(s->v.size());
  }
  result["vertices"] = vertices;
  result["triangles"] = triangles;
  result["triangle_module"] = owners;
}

py::dict generate(float day, unsigned seed, int points, unsigned sample_seed, bool coarse, double diversity,
                  const Settings& overrides, bool mesh, float axis_scale, float petiole_scale, float blade_scale,
                  float lift) {
  if (!(day >= 2.5f && day <= 125.f))
    throw py::value_error("day must be in [2.5, 125]");
  if (seed > 1000000)
    throw py::value_error("seed must be in [0, 1000000]");
  if (points < 0 || points > 10000000)
    throw py::value_error("points must be in [0, 10000000]");
  for (float x : {axis_scale, petiole_scale, blade_scale})
    if (!(x > 0 && x <= 10))
      throw py::value_error("shape scales must be in (0, 10]");
  if (!std::isfinite(lift))
    throw py::value_error("lift must be finite");

  Model plant{day, seed, axis_scale, petiole_scale, blade_scale, lift, coarse, draw(seed, diversity, overrides)};
  const Surfaces surfaces{&plant.skin, &plant.leaf, &plant.petals};
  py::array_t<float> xyz({points, 3});
  py::array_t<int> labels(points);
  py::array_t<int> triangles(mesh ? points : 0);
  auto* tri = mesh ? triangles.mutable_data() : nullptr;
  auto* data = xyz.mutable_data();
  auto* ids = labels.mutable_data();
  Word word = [&]() {
    py::gil_scoped_release release;
    plant.grow();
    Word w(plant.modules);
    if (points)
      sample(surfaces, w, sample_seed, points, data, ids, tri);
    return w;
  }();

  size_t width = 0;
  for (const auto& entry : fields)
    width = std::max(width, common.size() + entry.second.size());
  const int n = int(word.order.size());
  py::array_t<float> params({n, int(width)});
  py::array_t<int> parents(n), counts(n);
  std::fill_n(params.mutable_data(), params.size(), 0.f);
  py::list names;
  for (int i = 0; i < n; ++i) {
    const auto& m = plant.modules[word.order[i]];
    names.append(m.id);
    parents.mutable_at(i) = word.parents[i];
    counts.mutable_at(i) = int(m.values.size());
    std::copy(m.values.begin(), m.values.end(), params.mutable_data(i, 0));
  }
  py::dict result;
  result["word"] = word.text;
  result["symbols"] = word.symbols;
  result["parameters"] = params;
  result["counts"] = counts;
  result["parents"] = parents;
  result["ids"] = names;
  result["points"] = xyz;
  result["point_module"] = labels;
  if (mesh) {
    result["point_triangle"] = triangles;
    add_mesh(result, surfaces, word);
  }
  return result;
}
}  // namespace soybean

PYBIND11_MODULE(soybean, m) {
  m.doc() = "Developmental soybean shoots with paired surface points and parametric module targets.";
  py::dict names;
  for (const auto& [symbol, extra] : soybean::fields) {
    auto fields = soybean::common;
    fields.insert(fields.end(), extra.begin(), extra.end());
    names[py::str(std::string(1, symbol))] = py::cast(fields);
  }
  m.attr("parameter_names") = names;
  py::dict population;
  for (const auto& p : soybean::priors) {
    py::dict item;
    item["unit"] = p.unit;
    item["mean"] = p.mean;
    item["sd"] = p.sd;
    item["low"] = p.lo;
    item["high"] = p.hi;
    py::dict factors;
    factors[soybean::factor_names[p.a]] = p.wa;
    if (p.b != soybean::none)
      factors[soybean::factor_names[p.b]] = p.wb;
    item["loadings"] = factors;
    population[p.name] = item;
  }
  m.attr("population") = population;
  m.def(
      "sample_traits",
      [](unsigned seed, double diversity, const soybean::Settings& overrides) {
        return soybean::values(soybean::draw(seed, diversity, overrides));
      },
      py::arg("seed"), py::arg("diversity") = 1., py::arg("overrides") = soybean::Settings{});
  m.def("generate", &soybean::generate, "Grow a single shoot at an absolute model day. Lengths in metres, Y up.",
        py::arg("day"), py::arg("seed") = 251, py::kw_only(), py::arg("points") = 4096, py::arg("sample_seed") = 0,
        py::arg("coarse") = false, py::arg("diversity") = 1., py::arg("overrides") = soybean::Settings{},
        py::arg("mesh") = false, py::arg("axis_scale") = .975f, py::arg("petiole_scale") = 1.09f,
        py::arg("blade_scale") = 1.12f, py::arg("lift") = -.225f);
}
