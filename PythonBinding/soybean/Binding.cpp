#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>
#include <charconv>
#include <limits>
#include <numeric>
#include <random>
#include <unordered_map>

#include <string_view>
#include "Interpreter.hpp"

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

inline void check_points(int points) {
  if (points < 0 || points > 10000000)
    throw py::value_error("points must be in [0, 10000000]");
}

struct Face {
  V a, b, c;
  int row, index;
};

template <typename Select>
void sample_points(unsigned sample_seed, int count, float* xyz, int* labels, int* triangles, double total,
                   Select select) {
  std::mt19937 rng(sample_seed);
  auto uniform = [&]() {
    return double(rng()) / 4294967296.;
  };
  for (int i = 0; i < count; ++i) {
    const double target = uniform() * total;
    const auto face = select(target);
    float u = std::sqrt(float(uniform())), v = float(uniform());
    V p = mix(face.a, mix(face.b, face.c, v), u);
    xyz[3 * i] = p.x;
    xyz[3 * i + 1] = p.y;
    xyz[3 * i + 2] = p.z;
    labels[i] = face.row;
    if (triangles)
      triangles[i] = face.index;
  }
}

// Snapshot one generated surface. Face order in the mesh differs from the L-string:
// leaf, skin and petal faces are stored separately and axes share node rings.
class PrefixRenderer {
  string word;
  vector<vector<float>> parameters;
  vector<V> vertices;
  vector<glm::ivec3> triangles;
  vector<int> owners, by_row, offsets;
  vector<double> original_area, prefix_area;

  size_t prefix_rows(const string& prefix) const {
    const bool numeric = prefix.find('(') != string::npos;
    size_t pos = 0, rows = 0;
    const char* p = prefix.data();
    const char* end = p + prefix.size();
    while (p != end) {
      if (pos == word.size() || *p != word[pos++])
        throw py::value_error("Expected a prefix of this plant's bracketed word");
      const char token = *p++;
      if (token == '[' || token == ']')
        continue;
      const auto& values = parameters[rows++];
      if (!numeric)
        continue;
      if (p == end || *p++ != '(')
        throw py::value_error("Each module needs a complete parameter list");
      for (size_t i = 0; i < values.size(); ++i) {
        float value;
        auto r = std::from_chars(p, end, value);
        if (r.ec != std::errc{} || r.ptr == end || *r.ptr != (i + 1 == values.size() ? ')' : ','))
          throw py::value_error("Incomplete or invalid module parameters");
        if (value != values[i])
          throw py::value_error("Parameters do not match this plant");
        p = r.ptr + 1;
      }
    }
    return rows;
  }

 public:
  explicit PrefixRenderer(const py::dict& plant) {
    if (!plant.contains("vertices") || !plant.contains("triangles") || !plant.contains("triangle_module"))
      throw py::value_error("Generate the reference plant with mesh=True");
    word = plant["word"].cast<string>();
    const auto values = plant["parameters"].cast<py::array_t<float>>();
    const auto v = plant["vertices"].cast<py::array_t<float>>();
    const auto f = plant["triangles"].cast<py::array_t<int>>();
    const auto ids = plant["triangle_module"].cast<py::array_t<int>>();
    if (values.ndim() != 2 || v.ndim() != 2 || v.shape(1) != 3 || f.ndim() != 2 || f.shape(1) != 3 || ids.ndim() != 1 ||
        ids.size() != f.shape(0) || ids.size() > std::numeric_limits<int>::max())
      throw py::value_error("Invalid plant array dimensions");
    for (char token : word) {
      if (token == '[' || token == ']')
        continue;
      auto it = fields.find(token);
      if (it == fields.end() || parameters.size() >= size_t(values.shape(0)))
        throw py::value_error("Invalid plant word");
      const size_t width = common.size() + it->second.size();
      if (width > size_t(values.shape(1)))
        throw py::value_error("Missing parameter columns");
      const auto row = parameters.size();
      auto& dst = parameters.emplace_back(width);
      for (size_t j = 0; j < width; ++j)
        dst[j] = values.at(row, j);
    }
    if (parameters.size() != size_t(values.shape(0)))
      throw py::value_error("Parameter rows do not match the word");

    const auto coords = v.unchecked<2>();
    const auto faces = f.unchecked<2>();
    const auto rows = ids.unchecked<1>();
    vertices.reserve(v.shape(0));
    for (py::ssize_t i = 0; i < v.shape(0); ++i)
      vertices.emplace_back(coords(i, 0), coords(i, 1), coords(i, 2));
    const int n = int(ids.size());
    triangles.reserve(n);
    owners.reserve(n);
    offsets.resize(parameters.size() + 1);
    for (int i = 0; i < n; ++i) {
      const int row = rows(i);
      const glm::ivec3 t(faces(i, 0), faces(i, 1), faces(i, 2));
      if (row < 0 || size_t(row) >= parameters.size() || std::min({t.x, t.y, t.z}) < 0 ||
          size_t(std::max({t.x, t.y, t.z})) >= vertices.size())
        throw py::value_error("Invalid triangle or module index");
      triangles.push_back(t);
      owners.push_back(row);
      ++offsets[row + 1];
    }
    // Counting sort once. The first k organs then occupy one contiguous range.
    py::gil_scoped_release release;
    std::partial_sum(offsets.begin(), offsets.end(), offsets.begin());
    auto next = offsets;
    by_row.resize(n);
    original_area.resize(n);
    prefix_area.resize(n);
    double total = 0;
    for (int i = 0; i < n; ++i) {
      const auto t = triangles[i];
      const double area = length(cross(vertices[t.y] - vertices[t.x], vertices[t.z] - vertices[t.x]));
      total += area;
      original_area[i] = total;
      const int j = next[owners[i]]++;
      by_row[j] = i;
      prefix_area[j] = area;
    }
    std::partial_sum(prefix_area.begin(), prefix_area.end(), prefix_area.begin());
    if (!(total > 0) || !std::isfinite(total))
      throw std::invalid_argument("No finite plant surface");
  }

  py::dict render(const string& prefix, int points, unsigned sample_seed) const {
    check_points(points);
    const size_t rows = prefix_rows(prefix);
    if (rows == 0)
      points = 0;
    py::array_t<float> xyz({points, 3});
    py::array_t<int> labels(points), faces(points);
    if (points) {
      // Preserve the original face order for exact full-word replay with the same seed.
      const bool full = rows == parameters.size();
      const auto& area = full ? original_area : prefix_area;
      const auto end = area.begin() + offsets[rows];
      if (end == area.begin() || *(end - 1) <= 0)
        throw py::value_error("Prefix has no surface");
      auto* data = xyz.mutable_data();
      auto* ids = labels.mutable_data();
      auto* tri = faces.mutable_data();
      py::gil_scoped_release release;
      sample_points(sample_seed, points, data, ids, tri, *(end - 1), [&](double target) {
        const int j = int(std::upper_bound(area.begin(), end, target) - area.begin());
        const int i = full ? j : by_row[j];
        const auto t = triangles[i];
        return Face{vertices[t.x], vertices[t.y], vertices[t.z], owners[i], i};
      });
    }
    return py::dict(py::arg("points") = xyz, py::arg("point_module") = labels, py::arg("point_triangle") = faces);
  }
};

// Borrow input storage only for the duration of this call. Pybind's default array
// caster may allocate a temporary, so reject incompatible layouts explicitly.
template <class T>
const T* buffer(const py::array& a) {
  if (!a.dtype().is(py::dtype::of<T>()) || !(a.flags() & py::array::c_style) ||
      reinterpret_cast<uintptr_t>(a.data()) % alignof(T))
    throw py::type_error("Expected an aligned, C-contiguous array with the documented dtype");
  return static_cast<const T*>(a.data());
}

Program parse_word(py::handle word) {
  Program p;
  if (py::isinstance<py::str>(word)) {
    const auto text = word.cast<std::string_view>();
    p.parse(text.data(), text.size());
  } else if (py::isinstance<py::array>(word)) {
    const auto& a = py::reinterpret_borrow<py::array>(word);
    if (a.ndim() != 1)
      throw py::value_error("Tokens must be a 1-D array");
    if (a.dtype().is(py::dtype::of<uint8_t>()))
      p.parse(buffer<uint8_t>(a), a.size());
    else if (a.dtype().is(py::dtype::of<int32_t>()))
      p.parse(buffer<int32_t>(a), a.size());
    else if (a.dtype().is(py::dtype::of<int64_t>()))
      p.parse(buffer<int64_t>(a), a.size());
    else
      throw py::type_error("Use uint8, int32 or int64 ASCII tokens");
  } else
    throw py::type_error("Expected a bracketed string or 1-D token array");
  return p;
}

const float* input_rows(Program& p, const py::array& a) {
  if (a.ndim() != 1 && !(a.ndim() == 2 && a.shape(0) == py::ssize_t(p.symbols.size()) && a.shape(1) == stride))
    throw py::value_error("Expected a flat float32 buffer or a float32 matrix with one row of 23 per letter");
  p.set_width(a.size());
  return buffer<float>(a);
}

// Convenience path for saved sequence.lstring text. Numeric arrays avoid this parsing.
Program parse_text(std::string_view text, vector<float>& values) {
  string word;
  const char* s = text.data();
  const char* end = s + text.size();
  while (s != end) {
    const auto c = static_cast<unsigned char>(*s++);
    word.push_back(char(c));
    if (c == '[' || c == ']')
      continue;
    if (c >= layouts.size() || !layouts[c].count || s == end || *s++ != '(')
      throw py::value_error("Expected an L-string with parameters or a separate float32 array");
    for (int j = 0; j < layouts[c].count; ++j) {
      float v;
      auto r = std::from_chars(s, end, v);
      if (r.ec != std::errc{} || r.ptr == end || *r.ptr != (j + 1 == layouts[c].count ? ')' : ','))
        throw py::value_error("Invalid field " + to_string(j) + " for symbol " + char(c));
      values.push_back(v);
      s = r.ptr + 1;
    }
  }
  Program p;
  p.parse(word.data(), word.size());
  return p;
}

// A NumPy view keeps its C++ vector alive, even after the result dict is released.
template <class T, int Columns = 1, class Element>
py::array take(vector<Element>& src) {
  static_assert(sizeof(Element) == sizeof(T) * Columns);
  const py::ssize_t n = py::ssize_t(src.size());
  std::vector<py::ssize_t> shape{n};
  if constexpr (Columns != 1)
    shape.push_back(Columns);
  if (!n)
    return py::array_t<T>(shape);
  auto* v = new vector<Element>(std::move(src));
  py::capsule owner(v, [](void* data) {
    delete static_cast<vector<Element>*>(data);
  });
  return py::array(py::dtype::of<T>(), shape, v->data(), owner);
}

py::array_t<float> transform_rows(py::handle tokens, const py::array& parameters, bool decode) {
  Program p = parse_word(tokens);
  const float* src = input_rows(p, parameters);
  py::array_t<float> out(parameters.request().shape);
  float* dest = out.mutable_data();
  if (out.size())
    std::fill_n(dest, out.size(), 0.f);
  for (size_t i = 0; i < p.symbols.size(); ++i) {
    const auto& spec = layouts[p.symbols[i]];
    for (int j = 0; j < spec.count; ++j) {
      auto k = p.offsets[i] + j;
      if (!std::isfinite(src[k]))
        throw py::value_error("Non-finite training value");
      dest[k] = convert_value(src[k], spec.bounds[j], decode);
    }
  }
  return out;
}

py::dict interpret(py::handle tokens, py::object parameters, bool normalized, bool coarse, bool mesh, int points,
                   unsigned sample_seed) {
  check_points(points);
  vector<float> embedded;
  Program p;
  const float* src;
  if (parameters.is_none()) {
    if (!py::isinstance<py::str>(tokens))
      throw py::type_error("Provide parameters with a token array");
    p = parse_text(tokens.cast<std::string_view>(), embedded);
    src = embedded.data();
  } else {
    if (!py::isinstance<py::array>(parameters))
      throw py::type_error("Provide a float32 NumPy array");
    p = parse_word(tokens);
    src = input_rows(p, py::reinterpret_borrow<py::array>(parameters));
  }
  Interpreter model{};
  model.coarse = coarse;
  auto& s = model.skin;
  vector<float> xyz;
  vector<int> labels, faces;
  {
    py::gil_scoped_release release;
    model.draw(p, src, normalized);
    if (points) {
      vector<double> cdf;
      cdf.reserve(s.f.size());
      double total = 0;
      for (auto t : s.f) {
        const auto area = length(cross(s.v[t.y] - s.v[t.x], s.v[t.z] - s.v[t.x]));
        if (std::isfinite(area))
          total += area;
        cdf.push_back(total);
      }
      if (total > 0 && std::isfinite(total)) {
        xyz.resize(3 * points);
        labels.resize(points);
        if (mesh)
          faces.resize(points);
        sample_points(sample_seed, points, xyz.data(), labels.data(), mesh ? faces.data() : nullptr, total,
                      [&](double target) {
                        const int j = int(std::upper_bound(cdf.begin(), cdf.end(), target) - cdf.begin());
                        const auto t = s.f[j];
                        return Face{s.v[t.x], s.v[t.y], s.v[t.z], s.owner[j], j};
                      });
      }
    }
  }
  py::dict d;
  d["symbol_codes"] = take<uint8_t>(p.symbols);
  d["counts"] = take<int>(p.counts);
  d["parents"] = take<int>(p.parents);
  d["status"] = take<uint8_t>(model.status);
  d["open_branches"] = p.open_branches;
  d["unmatched_closes"] = p.unmatched_closes;
  if (mesh) {
    d["vertices"] = take<float, 3>(s.v);
    d["triangles"] = take<int, 3>(s.f);
    d["triangle_module"] = take<int>(s.owner);
    d["point_triangle"] = take<int>(faces);
  }
  const auto npoints = py::ssize_t(labels.size());
  d["points"] = take<float>(xyz).reshape({npoints, py::ssize_t(3)});
  d["point_module"] = take<int>(labels);
  return d;
}

void bind_interpreter(py::module_& m) {
  py::dict bounds, discrete;
  for (const auto& [c, names] : fields) {
    const auto& spec = layouts[c];
    py::array_t<float> a({spec.count, 2});
    py::array_t<bool> mask(spec.count);
    for (int j = 0; j < spec.count; ++j) {
      a.mutable_at(j, 0) = spec.bounds[j].low;
      a.mutable_at(j, 1) = spec.bounds[j].high;
      mask.mutable_at(j) = spec.bounds[j].discrete;
    }
    const auto key = py::str(string(1, c));
    bounds[key] = a;
    discrete[key] = mask;
  }
  m.attr("parameter_bounds") = bounds;
  m.attr("parameter_discrete") = discrete;
  m.def(
      "normalize_parameters",
      [](py::handle tokens, const py::array& a) {
        return transform_rows(tokens, a, false);
      },
      "Map active parameters into [0,1].", py::arg("tokens"), py::arg("parameters").noconvert());
  m.def(
      "denormalize_parameters",
      [](py::handle tokens, const py::array& a) {
        return transform_rows(tokens, a, true);
      },
      "Decode [0,1] parameters into model units.", py::arg("tokens"), py::arg("parameters").noconvert());
  m.def("interpret", &interpret, "Build a mesh or points directly from predicted tokens and parameters.",
        py::arg("tokens"), py::arg("parameters") = py::none(), py::kw_only(), py::arg("normalized") = false,
        py::arg("coarse") = false, py::arg("mesh") = true, py::arg("points") = 0, py::arg("sample_seed") = 0);
}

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
  sample_points(sample_seed, count, xyz, labels, triangles, total, [&](double target) {
    size_t n = 0;
    while (cdf[n].empty() || target >= cdf[n].back())
      ++n;
    const auto& s = *surfaces[n];
    const auto j = std::upper_bound(cdf[n].begin(), cdf[n].end(), target) - cdf[n].begin();
    const auto t = s.f[j];
    return Face{s.v[t.x], s.v[t.y], s.v[t.z], word.row[s.owner[j]], offset[n] + int(j)};
  });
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
  check_points(points);
  for (float x : {axis_scale, petiole_scale, blade_scale})
    if (!(x > 0 && x <= 10))
      throw py::value_error("shape scales must be in (0, 10]");
  if (!std::isfinite(lift))
    throw py::value_error("lift must be finite");

  Model plant{{coarse}, day, seed, axis_scale, petiole_scale, blade_scale, lift, draw(seed, diversity, overrides)};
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
  soybean::bind_interpreter(m);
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
  using soybean::PrefixRenderer;
  py::class_<PrefixRenderer>(m, "PrefixRenderer", "Prepare a generated mesh once for repeated prefix sampling.")
      .def(py::init<const py::dict&>(), py::arg("plant"))
      .def("__call__", &PrefixRenderer::render, "Sample a word or parameterized prefix, including open branches.",
           py::arg("prefix"), py::kw_only(), py::arg("points") = 4096, py::arg("sample_seed") = 0);
  m.def(
      "render_prefix",
      [](const py::dict& plant, const std::string& prefix, int points, unsigned sample_seed) {
        return PrefixRenderer(plant).render(prefix, points, sample_seed);
      },
      "Sample only the organs of a prefix of a plant generated with mesh=True.", py::arg("plant"), py::arg("prefix"),
      py::kw_only(), py::arg("points") = 4096, py::arg("sample_seed") = 0);
  m.def("generate", &soybean::generate, "Grow a single shoot at an absolute model day. Lengths in metres, Y up.",
        py::arg("day"), py::arg("seed") = 251, py::kw_only(), py::arg("points") = 4096, py::arg("sample_seed") = 0,
        py::arg("coarse") = false, py::arg("diversity") = 1., py::arg("overrides") = soybean::Settings{},
        py::arg("mesh") = false, py::arg("axis_scale") = .975f, py::arg("petiole_scale") = 1.09f,
        py::arg("blade_scale") = 1.12f, py::arg("lift") = -.225f);
}
