#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include "Model.hpp"

namespace soybean {

// Training bounds in the same order as parameter_names. They are encoding
// intervals, not botanical constraints on a raw prediction.
constexpr int stride = 23;
struct Range {
  float low, high;
  bool discrete = false;
};

struct Layout {
  int count = 0;
  std::array<Range, stride> bounds{};
};
inline const auto layouts = [] {
  std::array<Layout, 128> table{};
  constexpr Range xz{-2, 2}, y{-.25f, 2.25f}, radius{0, .012f}, az{-16, 144}, signed_unit{-1, 1}, fraction{0, 1},
      flag{0, 1, true}, small{0, .003f}, arch{-.01f, .01f}, tilt{-1.6f, 1.6f};
  auto set = [&](char token, std::initializer_list<Range> extra) {
    auto& l = table[token];
    const Range shared[] = {{0, 125}, xz, y, xz, xz, y, xz, {0, .2f}};
    if (std::size(shared) != common.size() || fields.at(token).size() != extra.size() ||
        common.size() + extra.size() > stride)
      throw std::logic_error("Parameter layout mismatch");
    for (Range r : shared)
      l.bounds[l.count++] = r;
    for (Range r : extra)
      l.bounds[l.count++] = r;
  };
  set('I', {{0, 21, true}, {0, 21, true}, {0, .25f}, signed_unit, signed_unit, signed_unit, radius, radius});
  set('A', {az, radius});
  set('C', {signed_unit, signed_unit, signed_unit, radius, radius});
  set('S', {signed_unit, signed_unit, signed_unit, small, small, arch});
  set('P', {az, tilt, {0, .42f}, {-.03f, .03f}, {-.04f, .09f}, {-.03f, .03f}, small, small, {0, 125}, flag});
  set('H', {arch, small, small});
  set('U', {arch, small, small, {-1, 1, true}});
  set('L', {az,
            tilt,
            {0, .3f},
            {0, .3f},
            fraction,
            fraction,
            {-piF, piF},
            signed_unit,
            signed_unit,
            {0, 2.1f},
            {0, 1.7f},
            signed_unit,
            {-.25f, .25f},
            flag,
            {0, 2}});
  set('R', {az, fraction, small, small});
  set('D', {az, fraction, fraction, arch, small, small, flag, {0, 8, true}});
  set('F', {az, {0, 1.5f}, fraction, {0, 1.5f}});
  set('O', {{0, .09f},
            signed_unit,
            signed_unit,
            signed_unit,
            radius,
            radius,
            {-.01f, .02f},
            fraction,
            fraction,
            fraction,
            fraction,
            fraction,
            {0, .006f}});
  return table;
}();

inline float convert_value(float v, Range r, bool decode) {
  if (!decode)
    return unit((v - r.low) / (r.high - r.low));
  const float x = r.low + unit(v) * (r.high - r.low);
  return r.discrete ? std::round(x) : x;
}

struct Program {
  vector<uint8_t> symbols;
  vector<int> parents, counts;
  vector<size_t> offsets;
  size_t packed_size = 0;
  int unmatched_closes = 0, open_branches = 0;

  template <class T>
  void parse(const T* tokens, size_t n) {
    vector<int> stack;
    int parent = -1;
    for (size_t i = 0; i < n; ++i) {
      auto c = tokens[i];
      if (c == '[') {
        stack.push_back(parent);
      } else if (c == ']') {
        if (stack.empty()) {
          ++unmatched_closes;
          continue;
        }
        parent = stack.back();
        stack.pop_back();
      } else {
        if (uint64_t(c) >= layouts.size() || layouts[c].count == 0)
          throw std::invalid_argument("Unknown symbol at token " + to_string(i));
        if (symbols.size() >= size_t(std::numeric_limits<int>::max()) / 2500)
          throw std::invalid_argument("Too many modules for a 32-bit mesh");
        parents.push_back(parent);
        parent = int(symbols.size());
        symbols.push_back(uint8_t(c));
        counts.push_back(layouts[c].count);
        offsets.push_back(packed_size);
        packed_size += counts.back();
      }
    }
    open_branches = int(stack.size());
  }

  void set_width(size_t size) {
    if (size == symbols.size() * stride) {
      for (size_t i = 0; i < symbols.size(); ++i)
        offsets[i] = i * stride;
    } else if (size != packed_size) {
      throw std::invalid_argument("Expected " + to_string(packed_size) + " packed floats or " +
                                  to_string(symbols.size() * stride) + " padded floats for " +
                                  to_string(symbols.size()) + " modules");
    }
  }
};

// Appearance comes from the current row, not a growth simulation. Absolute
// coordinates let us render a detached subtree or an unusual parent directly.
struct Interpreter : Geometry {
  struct Segment {
    V start, end, bend;
    float base, tip, axis;
    int row, next = -1;
    bool joined = false;
  };
  vector<Segment> stems;
  vector<uint8_t> status;

  void axes() {
    // Adjacent internodes share rings. Never bridge a gap in a prediction.
    vector<Station> path;
    vector<int> ids;
    int axis = 0;
    for (const auto& root : stems) {
      if (root.joined)
        continue;
      path.clear();
      ids.clear();
      path.push_back({root.start, root.base});
      for (auto* part = &root; part; part = part->next < 0 ? nullptr : &stems[part->next]) {
        // end_radius_m already contains the nodal swelling in extend().
        extend(path, part->start, part->end, part->bend, part->base, part->tip / 1.16f);
        ids.push_back(part->row);
      }
      tube(path, 12, 135 + axis++, ids);
    }
  }

  void draw(const Program& program, const float* values, bool normalized) {
    const size_t n = program.symbols.size();
    // Estimate vertex counts once to avoid repeatedly copying large pod meshes.
    // Only use this as a reservation hint. Unusually large words can grow on demand.
    const size_t stalk_size = coarse ? 25 : 63, oval_size = coarse ? 25 : 156;
    size_t vertices = 0;
    for (auto c : program.symbols) {
      switch (c) {
        case 'I':
          vertices += 12 * (axisSteps + 1);
          break;
        case 'A':
          vertices += 3 * oval_size;
          break;
        case 'C':
        case 'S':
          vertices += oval_size;
          break;
        case 'L':
          vertices += 187;
          break;
        case 'R':
          vertices += stalk_size + oval_size;
          break;
        case 'D':
          vertices += stalk_size + 3 * oval_size;
          break;
        case 'F':
          vertices += (coarse ? 20 : 475) + 4 * oval_size;
          break;
        case 'O':
          vertices += stalk_size + (coarse ? 80 : 1176);
          break;
        default:
          vertices += stalk_size;
          break;
      }
    }
    vertices = std::min(vertices, size_t(1000000));
    skin.v.reserve(vertices);
    skin.f.reserve(2 * vertices);
    skin.owner.reserve(2 * vertices);
    status.resize(n);
    vector<int> stem_index(n, -1);
    std::array<float, stride> decoded;
    for (int i = 0; i < int(n); ++i) {
      const auto token = program.symbols[i];
      const float* v = values + program.offsets[i];
      const auto& layout = layouts[token];
      for (int k = 0; k < layout.count; ++k) {
        if (!std::isfinite(v[k]) || (!normalized && abs(v[k]) > 10000)) {
          status[i] |= 2;
          break;
        }
        if (normalized) {
          if (v[k] < 0 || v[k] > 1)
            status[i] = 1;
          decoded[k] = convert_value(v[k], layout.bounds[k], true);
        }
      }
      if (status[i] & 2)
        continue;
      if (normalized)
        v = decoded.data();
      const V p(v[1], v[2], v[3]);
      V q(v[4], v[5], v[6]);
      // A fresh network can predict identical endpoints even with a usable length.
      if (p == q) {
        if (token == 'I' && v[10] != 0)
          q += abs(v[10]) * up;
        if (token == 'P' && v[10] != 0)
          q += abs(v[10]) * dir(v[8], v[9]);
        if (token == 'O' && v[8] != 0)
          q -= abs(v[8]) * up;
        if (p != q)
          status[i] |= 8;
      }
      const auto before = skin.f.size();
      switch (token) {
        case 'I': {
          if (distance(p, q) < 1e-9f || (v[14] == 0 && v[15] == 0))
            break;
          int parent = program.parents[i];
          int prev = parent < 0 ? -1 : stem_index[parent];
          stem_index[i] = int(stems.size());
          auto& s = stems.emplace_back(Segment{p, q, V(v[11], v[12], v[13]), abs(v[14]), abs(v[15]), v[8], i});
          if (prev >= 0 && stems[prev].next < 0 && stems[prev].axis == s.axis && distance(stems[prev].end, p) < 1e-6f) {
            stems[prev].next = stem_index[i];
            s.joined = true;
          }
          continue;
        }
        case 'A':
          bud_surface({p, abs(v[9])}, safe(q - p), q, v[8]);
          break;
        case 'C':
        case 'S':
          oval(skin, p, q, V(v[8], v[9], v[10]), abs(v[11]), abs(v[12]), token == 'S' ? v[13] : 0);
          break;
        case 'P':
          stalk(p, q, V(v[11], v[12], v[13]), abs(v[14]), abs(v[15]));
          break;
        case 'H':
        case 'U':
          stalk(p, q, v[8] * up, abs(v[9]), abs(v[10]));
          break;
        case 'L': {
          if (v[10] == 0 || v[11] == 0)
            break;
          float floor = p.y;
          blade_surface(skin, p, v[8], v[9], abs(v[10]), abs(v[11]), v[12], v[14], v[15], v[16], v[17], v[18], v[19],
                        v[20], v[21] >= .5f, v[22], floor);
          break;
        }
        case 'R':
          stalk(p, q, V(0), abs(v[10]), abs(v[11]));
          oval(skin, q, q + .0019f * v[9] * safe(q - p), radial(v[8] + 1.57f), .00064f * abs(v[9]),
               .00049f * abs(v[9]));
          break;
        case 'D':
          stalk(p, q, v[11] * up, abs(v[12]), abs(v[13]));
          sepals(q, v[8], radial(v[8] + piF / 2), abs(v[10]));
          break;
        case 'F':
          if (v[9] != 0)
            flower_surface(skin, p, q, dir(v[8], .15f), radial(v[8] + piF / 2), abs(v[9]), v[10]);
          break;
        case 'O': {
          const V across(v[9], v[10], v[11]);
          oval(skin, p, q, across, abs(v[12]), abs(v[13]), v[14], std::max(v[15], .001f), v[16]);
          stalk(q, q + v[20] * (safe(q - p) - .5f * across), V(0), .00065f * abs(v[17]), .00009f * abs(v[17]));
          break;
        }
      }
      skin.finish(i);
      if (before == skin.f.size())
        status[i] |= 4;
    }
    axes();
  }
};
}  // namespace soybean
