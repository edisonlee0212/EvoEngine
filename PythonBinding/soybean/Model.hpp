#pragma once

#include <glm/glm.hpp>
#include "Traits.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace soybean {
using glm::mix;
using std::abs;
using std::string;
using std::to_string;
using std::vector;
using V = glm::vec3;
constexpr V up(0, 1, 0);
// Metres, Y up. Stable organ keys keep every local variation fixed as time advances.
constexpr float piF = 3.14159265f;
inline float unit(float x) {
  return glm::clamp(x, 0.f, 1.f);
}
inline float S(float a, float b, float d) {
  float q = unit((d - a) / (b - a));
  return q * q * (3 - 2 * q);
}
inline float rand01(unsigned x) {
  return float(mix_bits(x) >> 8) / 16777216.f;
}
// Fixed local variation per plant, axis, rank and organ, independent of sample time.
inline float jitter(unsigned k) {
  return glm::clamp(float(.49 * normal(k)), -1.f, 1.f);
}
inline V radial(float a) {
  return {cosf(a), 0, sinf(a)};
}
inline V dir(float a, float e) {
  return radial(a) * cosf(e) + up * sinf(e);
}
inline V safe(V x, V fallback = up) {
  return dot(x, x) > 1e-19f ? normalize(x) : fallback;
}

// Every symbol has the same eight leading fields. Additional fields are in
// evaluation order, including the actual per-blade variation used below.
inline const vector<string> common = {"birth_day", "base_x", "base_y", "base_z", "tip_x", "tip_y", "tip_z", "radius_m"};
inline const std::map<char, vector<string>> fields = {
    {'I', {"axis", "rank", "length_m", "bend_x", "bend_y", "bend_z", "start_radius_m", "end_radius_m"}},
    {'A', {"azimuth_rad", "bud_radius_m"}},
    {'C', {"across_x", "across_y", "across_z", "half_width_m", "half_thickness_m"}},
    {'S', {"across_x", "across_y", "across_z", "half_width_m", "half_thickness_m", "bow_m"}},
    {'P',
     {"azimuth_rad", "elevation_rad", "length_m", "arch_x", "arch_y", "arch_z", "start_radius_m", "end_radius_m",
      "drop_day", "simple"}},
    {'H', {"arch_y", "start_radius_m", "end_radius_m"}},
    {'U', {"arch_y", "start_radius_m", "end_radius_m", "side"}},
    {'L',
     {"azimuth_rad", "pitch_rad", "length_m", "width_m", "open", "senescence", "phase_rad", "twist_rad", "roll_rad",
      "sag_rad", "fold_rad", "turn_rad", "asymmetry", "simple", "ripple_scale"}},
    {'R', {"azimuth_rad", "growth", "start_radius_m", "end_radius_m"}},
    {'D', {"azimuth_rad", "insertion", "size", "arch_y", "start_radius_m", "end_radius_m", "retained", "slot"}},
    {'F', {"azimuth_rad", "size", "open", "scale"}},
    {'O',
     {"length_m", "across_x", "across_y", "across_z", "half_width_m", "half_thickness_m", "bow_m", "taper", "relief",
      "growth", "dry", "plumpness", "beak_m"}}};

struct Module {
  char symbol;
  string id, parent;
  vector<float> values;
};

struct Surface {
  vector<V> v;
  vector<glm::uvec3> f;
  vector<int> owner;
  void finish(int module) {
    owner.resize(f.size(), module);
  }
  void bridge(unsigned first, int count, bool wrap) {
    for (int i = 0; i < count - int(!wrap); ++i) {
      unsigned a = first + i, b = first + (i + 1) % count;
      f.emplace_back(a, b, b + count);
      f.emplace_back(a, b + count, a + count);
    }
  }
};

struct Station {
  V p;
  float r;
};
// Shared surface equations for developmental growth and direct interpretation.
struct Geometry {
  bool coarse;
  Surface skin;
  // An axis shares its ring at a node. Give each strip to the internode that grew it.
  static constexpr int axisSteps = 9;
  void tube(const vector<Station>& path, int sides, int key, const vector<int>& axis = {}) {
    V x(0);
    for (int j = 0; j < int(path.size()); ++j) {
      auto [p, r] = path[j];
      V d = safe(path[std::min(j + 1, int(path.size()) - 1)].p - path[std::max(0, j - 1)].p);
      if (!j)
        x = abs(d.x) < .86f ? V(1, 0, 0) : V(0, 0, 1);
      V z = safe(cross(d, x));
      x = safe(cross(z, d));
      unsigned start = unsigned(skin.v.size());
      for (int i = 0; i < sides; i++) {
        float a = 2 * piF * i / sides;
        V n = x * cosf(a) + z * sinf(a);
        float factor = axis.empty() ? 1 : 1 + .035f * cosf(6 * a + .07f * j + key);
        skin.v.push_back(p + r * factor * n);
      }
      if (j)
        skin.bridge(start - sides, sides, true);
      if (!j || j == int(path.size()) - 1)
        for (int i = 1; i < sides - 1; i++)
          skin.f.emplace_back(start, start + i + unsigned(j == 0), start + i + unsigned(j != 0));
      if (!axis.empty())
        skin.finish(axis[std::max(0, j - 1) / axisSteps]);
    }
  }

  void stalk(V p, V q, V arch, float a, float b) {
    if (distance(p, q) < 1e-6f)
      return;
    vector<Station> v;
    const int intervals = coarse ? 4 : 8;
    v.reserve(intervals + 1);
    for (int i = 0; i <= intervals; i++) {
      float u = float(i) / intervals;
      v.push_back(
          {mix(p, q, u) + 4 * u * (1 - u) * arch, mix(a, b, u) * (1 + .29f * expf(-u * u * 55) + .2f * powf(u, 8))});
    }
    tube(v, coarse ? 5 : 7, 0);
  }

  void oval(Surface& m, V p, V q, V across, float w, float thick, float bow = 0, float taper = 0, float relief = 0) {
    if (distance(p, q) < 1e-6f || w < 1e-7f)
      return;
    V d = safe(q - p), z = safe(cross(d, across)), x = safe(cross(z, d));
    int N = coarse ? (taper ? 9 : 4) : (taper ? 48 : 12);
    int M = coarse ? (taper ? 8 : 5) : (taper ? 24 : 12);
    // All cross sections use the same angles and pod seam.
    struct Sample {
      float co, si, seam;
    };
    Sample ring[24];
    for (int k = 0; k < M; k++) {
      const float phi = k * 2 * piF / M, co = cosf(phi);
      ring[k] = {co, sinf(phi), taper ? powf(abs(co), 36) : 0};
    }
    for (int j = 0; j <= N; j++) {
      float u = j / float(N), theta = piF * u;
      float envelope = powf(glm::max(.00001f, sinf(theta)), taper ? taper : .64f);
      // One continuous pod envelope with a shallow waist.
      float lobing = relief * sinf(theta) * cosf(4 * piF * u);
      float a = w * envelope * (1 + .28f * lobing), b = thick * envelope * (1 + lobing);
      V center = mix(p, q, u) + x * (bow * sinf(theta));
      unsigned offset = (unsigned)m.v.size();
      for (int k = 0; k < M; k++) {
        const auto [co, si, seam] = ring[k];
        m.v.push_back(center + x * (a * co * (1 + .06f * seam)) + z * (b * si));
      }
      if (j)
        m.bridge(offset - M, M, true);
      if (!j || j == N)
        for (int k = 1; k < M - 1; k++)
          m.f.emplace_back(offset, offset + k + unsigned(j == 0), offset + k + unsigned(j != 0));
    }
  }

  void extend(vector<Station>& rings, V start, V end, V bend, float r0, float r1) {
    for (int k = 1; k <= axisSteps; k++) {
      float u = float(k) / axisSteps;
      V x = mix(start, end, u) + distance(start, end) * u * (1 - u) * bend;
      float swell = 1 + .16f * powf(u, 10);
      rings.push_back({x, mix(r0, r1, u) * swell});
    }
  }
  void bud_surface(Station top, V previous, V bud, float az) {
    oval(skin, top.p - previous * .55f * top.r, bud, radial(az), top.r, top.r);
    for (int sign : {-1, 1}) {
      V side = radial(az + 1.57f);
      V tip = top.p + top.r * (previous * 3.4f + radial(az) * float(sign) * .87f);
      oval(skin, top.p, tip, side, top.r * .83f, top.r * .37f);
    }
  }
  void sepals(V s, float a, V side, float size) {
    for (int k = -1; k < 2; k++) {
      V sep = s + (.002f * dir(a, .15f) + .0014f * k * side + .0012f * (k ? -.5f : 1.f) * up) * size;
      oval(skin, s - .0007f * size * dir(a, 0), sep, side, .00086f * size, .00049f * size);
    }
  }
  void flower_surface(Surface& petals, V s, V top, V front, V side, float flower, float open) {
    // Cupped, notched standard petal, with a pale throat and nectar guides.
    const int stride = coarse ? 6 : 1;
    for (int k = 0; k <= 18; k += stride) {
      float u = k / 18.f;
      unsigned start = unsigned(petals.v.size());
      const float half = .0042f * (.34f + .66f * open) * flower;
      const float width = half * powf(glm::max(.0001f, sinf(piF * u)), .59f) * (.52f + .89f * u);
      for (int l = 0; l <= 24; l += stride) {
        float v = (l - 12) / 12.f;
        V pt = mix(s, top, u) + side * v * width + front * (.0013f * flower * sinf(piF * u) + .40f * width * v * v) -
               up * (.0005f * flower * powf(u, 5) * expf(-18 * v * v));

        petals.v.push_back(pt);
      }
      const unsigned columns = 24 / stride + 1;
      if (k)
        petals.bridge(start - columns, columns, false);
    }
    for (float sign : {-1.f, 1.f}) {
      V forward = front * (.0052f * flower);
      oval(petals, s, s + forward + side * sign * .0025f * open * flower, up, .00163f * flower, .00058f * flower);
      oval(petals, s, s + forward * .93f + flower * (side * sign * .00034f - up * .00047f), up, .00114f * flower,
           .00062f * flower, -.00067f * flower);
    }
  }
  V blade_surface(Surface& leaf, V base, float az, float pitch, float len, float width, float open, float phase,
                  float twist, float roll, float sag, float fold, float turnNoise, float sideNoise, bool simple,
                  float ripple, float& floorY) {
    constexpr int N = 16, M = 10;
    V mid = base;
    auto tangent = [&](float u) {
      return dir(az + u * turnNoise, pitch - sag * (u + .55f * u * u) + .067f * sinf(6 * u));
    };
    for (int i = 0; i <= N; i++) {
      float u = i / float(N);
      if (i)
        mid += len / N * tangent(u - .5f / N);
      V d = tangent(u), x = safe(cross(up, d)), n = safe(cross(d, x));
      float angle = roll + twist * u + .055f * sinf(7 * u + phase);
      x = x * cosf(angle) + n * sinf(angle);
      n = safe(cross(d, x));
      float profile =
          powf(glm::max(.000012f, sinf(piF * u)), simple ? .55f : (.52f + .42f * u)) * (1 + .34f * (.5f - u));
      unsigned start = (unsigned)leaf.v.size();
      for (int j = 0; j <= M; ++j) {
        float v = 2.f * j / M - 1, y = abs(v);
        float r = .5f * width * profile * v * (1 + v * sideNoise + .019f * sinf(17 * u + phase + v));
        float ripples = .021f * sinf(29 * u + phase + v * 2) + .011f * sinf(52 * u + v * 6);
        float h = abs(r) * (sinf(fold) - .27f * open * y * y + ripple * ripples * y + .025f * cosf(43 * u - 4 * y));
        h += width * profile * .006f * sinf(25 * u + phase + 4 * v) * sinf(17 * v) * open;
        V p = mid + x * (r * cosf(fold)) + n * h + d * (r * v * .09f * sinf(piF * u * 1.7f));

        floorY = glm::min(floorY, p.y);
        leaf.v.push_back(p);
      }
      if (i) {
        leaf.bridge(start - M - 1, M + 1, false);
        for (int k = 1; k <= M * 2; k++) {
          auto& f = leaf.f[leaf.f.size() - k];
          std::swap(f.x, f.y);
        }
      }
    }

    return mid;
  }
};

struct Model : Geometry {
  float day;
  unsigned seed;
  float elong, spread, bladeSize, lift;
  Traits g;
  Surface leaf, petals;
  vector<Module> modules;

  void record(char symbol, const string& id, const string& parent, float birth, V p, V q, float r,
              std::initializer_list<float> extra) {
    if (fields.at(symbol).size() != extra.size())
      throw std::logic_error("Inconsistent module width");
    const int index = int(modules.size());
    modules.push_back({symbol, id, parent, {birth, p.x, p.y, p.z, q.x, q.y, q.z, r}});
    auto& values = modules.back().values;
    values.insert(values.end(), extra);
    // Close all faces emitted since the previous module (e.g. a pedicel includes its sepals).
    skin.finish(index);
    leaf.finish(index);
    petals.finish(index);
  }

  void lamina(V base, float az, float pitch, float len, float width, float open, float old, int id, const string& label,
              const string& parent, float birth, bool simple) {
    if (len < 1e-5f)
      return;
    float turnNoise = g.leaf_turn + .21f * jitter(id + 2), sideNoise = g.leaf_asym + .07f * jitter(id + 4);
    float phase = jitter(id) * piF, twist = g.leaf_twist + .30f * jitter(id + 1),
          roll = g.leaf_roll + .28f * jitter(id + 7);
    float sag = (g.leaf_sag * (1 + .39f * jitter(id + 3)) + old * .34f) * open;
    float fold = (1 - open) * 1.09f + g.leaf_fold * (1 + .32f * jitter(id + 6));
    const size_t startV = leaf.v.size(), startF = leaf.f.size();
    float floorY = base.y;
    V mid = blade_surface(leaf, base, az, pitch, len, width, open, phase, twist, roll, sag, fold, turnNoise, sideNoise,
                          simple, g.leaf_ripple, floorY);
    // Raise a low blade at its hinge before committing the geometry and label.
    // Preserve its length and surface instead of flattening vertices against the soil.
    if (floorY < 0 && pitch < 1.38f && base.y > 0) {
      leaf.v.resize(startV);
      leaf.f.resize(startF);
      lamina(base, az, glm::min(1.38f, pitch + .07f - 1.5f * floorY / len), len, width, open, old, id, label, parent,
             birth, simple);
      return;
    }
    record('L', label, parent, birth, base, mid, width * .5f,
           {az, pitch, len, width, open, old, phase, twist, roll, sag, fold, turnNoise, sideNoise, float(simple),
            g.leaf_ripple});
  }
  void foliage(V p, float a, float birth, float scale, int id, string parent, bool simple = false) {
    float age = day - birth;
    float drop =
        simple ? g.simple_drop + 2 * jitter(id)
               : glm::min(g.last_drop, g.last_drop - g.drop_span + g.drop_span * unit(birth / 53.f) + 6 * jitter(id));
    drop = glm::min(g.last_drop, glm::max(drop, birth + g.blade_days + 4));
    float old = S(drop - g.senesce_days * (simple ? .61f : 1.f), drop - 1, day);
    float growth = S(0, g.petiole_days, age), leafGrowth = S(0, g.blade_days, age), open = S(.6f, g.open_days, age);
    scale *= simple ? .82f : (.72f + .40f * S(7, 32, birth));
    float extension = scale * growth, tip = S(0, 3, age) * g.support_scale;
    V side = radial(a + piF / 2);
    string stem = parent + "/pet" + to_string(id);
    if (tip < .002f)
      return;
    for (int sign : {-1, 1}) {
      V end = p + tip * (.004f * radial(a) + .005f * up + .003f * float(sign) * side);

      oval(skin, p, end, side, .0017f * tip, .0005f * tip, .0005f);
      record('S', stem + "/stip" + to_string(sign), parent, birth, p, end, 0,
             {side.x, side.y, side.z, .0017f * tip, .0005f * tip, .0005f});
    }
    if (day >= drop || growth < .0001f)
      return;
    // Petioles bend and hang before the discrete abscission event.
    float fall = S(drop - g.fall_days, drop, day);
    float tilt = (simple ? .22f : g.petiole_angle) + .26f * jitter(id + 31) + .16f * S(31, 50, birth) + lift + .225f +
                 .62f * (1 - open) - .49f * old - .58f * fall;
    float len = extension * (simple ? .027f : .133f) * (.93f + .195f * jitter(id + 8)) * spread * g.petiole_scale;
    len *= 1 - .23f * S(41, 53, birth) + .07f * S(20, 37, birth);
    if (simple)
      len *= .89f;
    float blade = bladeSize * g.leaf_scale * scale * leafGrowth * (simple ? .067f : .104f);
    float clearance = blade * (.56f + .36f * old);
    tilt = glm::clamp(tilt, asinf(glm::clamp((clearance - p.y) / glm::max(.001f, len), -.94f, .78f)), 1.45f);
    V q = p + len * dir(a, tilt);

    V arch = len * (g.petiole_arch * up + .037f * jitter(id + 11) * side);
    stalk(p, q, arch, .00133f * tip, .00086f * tip);
    record('P', stem, parent, birth, p, q, .00133f * tip,
           {a, tilt, len, arch.x, arch.y, arch.z, .00133f * tip, .00086f * tip, drop, float(simple)});
    V joint = q + dir(a, .22f + .48f * (1 - open)) * g.rachis_length * extension;
    if (!simple) {
      stalk(q, joint, up * .001f * extension, .00077f * tip, .00053f * tip);
      record('H', stem + "/rachis", stem, birth, q, joint, 0, {.001f * extension, .00077f * tip, .00053f * tip});
    }
    for (int i = -1; i <= 1; i++) {
      if (i && simple)
        continue;
      int key = id + 13 * i;
      float az = a + i * (g.leaf_fan + .12f * jitter(key + 3)) * (.55f + .45f * open);
      float pitch = glm::clamp(g.leaf_pitch + .25f * jitter(key + 1) + 1.04f * (1 - open) - old * .53f - .55f * fall,
                               -1.18f, 1.44f);
      V b = (i || simple) ? q : joint;
      V start = b + .0038f * tip * dir(az, pitch + .13f);

      stalk(b, start, up * .0004f * tip, .00062f * tip, .00055f * tip);
      string base = stem + "/pulvinus" + to_string(i);
      record('U', base, i || simple ? stem : stem + "/rachis", birth, b, start, 0,
             {.0004f * tip, .00062f * tip, .00055f * tip, float(i)});
      float L = blade * (i ? g.lateral_ratio : 1) * (1 + .113f * jitter(key + 45));
      lamina(start, az, pitch, L, L * (simple ? .84f : g.leaf_ratio * (1 + .105f * jitter(key + 4))), open, old, key,
             base + "/blade", base, birth, simple);
    }
  }
  // Axillary raceme -> successive pedicels -> bud -> open flower -> retained ovary or abortion.
  void raceme(V p, float az, float first, int key, string parent) {
    const float budStart = first - g.bud_days - 2;
    float extent = S(budStart, first + 4, day);
    if (extent < .003f)
      return;
    V q = p + dir(az, g.raceme_angle) * (g.raceme_length * extent * (1 + .14f * jitter(key + 41)));
    string rid = parent + "/raceme";
    stalk(p, q, V(0), .00081f * extent, .00024f * extent);
    oval(skin, q, q + .0019f * extent * dir(az, g.raceme_angle), radial(az + 1.57f), .00064f * extent,
         .00049f * extent);
    record('R', rid, parent, budStart, p, q, 0, {az, extent, .00081f * extent, .00024f * extent});
    int slots = glm::clamp(int(std::round(g.pedicels + 1.3f * jitter(key + 45))), 2, 9);
    for (int j = 0; j < slots; j++) {
      float t = first + j * g.floret_gap, age = day - t;
      if (t > glm::min(g.last_drop - g.pod_start - .76f * g.pod_days - 4,
                       124.f - g.pod_start - .76f * g.pod_days - g.plump_days))
        break;
      // Reduce set on unusually floriferous architectures without a hard pod cap.
      float potential = (g.main_nodes - 3 + g.branches * g.branch_nodes) * g.pedicels * g.retention;
      float setRate = g.retention * powf(glm::min(1.f, 91.f / potential), .86f);
      bool retain = rand01(key + 400 + 81 * j) < glm::clamp(setRate + .16f - .32f * j / (slots - 1), .04f, .94f);
      float flower = S(-g.bud_days, .1f, age) * (1 - S(.32f * g.bloom_days, g.bloom_days, age));
      float size = S(-g.bud_days, 0, age) * (retain ? 1 : 1 - S(.32f * g.bloom_days, g.bloom_days + .6f, age));
      if (size < .003f)
        continue;
      float a = az + (j % 2 ? 1 : -1) * (.42f + .315f * j) + jitter(key + j) * .18f;
      float insertion = .25f + .72f * j / (slots - 1);
      V b = mix(p, q, insertion), side = radial(a + piF / 2);
      V s = b + size * g.pedicel_length * dir(a, .42f - .17f * j);
      string ped = rid + "/" + to_string(j);
      stalk(b, s, .001f * size * up, .00049f * size, .00038f * size);
      sepals(s, a, side, size);
      record('D', ped, rid, t - g.bud_days, b, s, 0,
             {a, insertion, size, .001f * size, .00049f * size, .00038f * size, float(retain), float(j)});
      if (flower > .01f) {
        float open = S(-.35f * g.bud_days, .1f * g.bloom_days, age);
        flower *= g.flower_scale;
        V front = dir(a, .15f);
        V top = s + flower * (front * (.005f - .0059f * open) + up * (.002f + open * .0047f));
        flower_surface(petals, s, top, front, side, flower, open);
        record('F', ped + "/flower", ped, t - g.bud_days, s, top, 0, {a, flower, open, g.flower_scale});
      }
      if (!retain || age <= g.pod_start)
        continue;
      float grow = S(g.pod_start, g.pod_start + g.pod_days, age);
      if (grow < .0001f)
        continue;
      float wide = S(g.pod_start, g.pod_start + 1.09f * g.pod_days, age);
      const float swellStart = t + g.pod_start + .76f * g.pod_days;
      float plump = S(swellStart, swellStart + g.plump_days, day);
      float dry = S(glm::max(swellStart, g.last_drop - g.dry_days) + 2 * jitter(key + j), g.last_drop + 3, day);
      float len = g.pod_length * grow * (1 + .185f * jitter(key + 201 + j * 72));
      V d = dir(a, .04f - (g.pod_angle + .19f * jitter(key + j * 13)) *
                              S(g.pod_start, g.pod_start + 1.38f * g.pod_days, age));
      V end = s + len * d;
      float roll = g.pod_roll + .44f * jitter(key + j + 10);
      V across = safe(cross(side, d) * cosf(roll) + sinf(roll) * side);
      float w = .5f * g.pod_width * wide * (1 - .065f * dry),
            h = .5f * g.pod_thickness * wide * (.39f + .61f * plump) * (1 - .12f * dry);
      float bow = g.pod_bow * len, relief = g.pod_relief * plump, beak = .003f * grow;
      oval(skin, s, end, across, w, h, bow, g.pod_taper, relief);
      stalk(end, end + beak * (d - .5f * across), V(0), .00065f * grow, .00009f * grow);
      record('O', ped + "/pod", ped, t + g.pod_start, s, end, w,
             {len, across.x, across.y, across.z, w, h, bow, g.pod_taper, relief, grow, dry, plump, beak});
    }
  }
  struct Apex {
    int branch, rank;
    float birth, az;
    string parent;
    V p;
  };
  // Each apex adds an internode, foliage, eligible racemes and laterals, then advances.
  // Apices are evaluated in axis order at an absolute age. The returned word uses tree order.
  void grow() {
    int nMain = int(g.main_nodes);
    // Choose distinct axils once. This order cannot depend on the requested day.
    vector<std::pair<float, int>> candidates;
    for (int r = 2; r < nMain; r++)
      candidates.emplace_back(abs(float(r) - g.branch_zone * nMain) + 2.6f * jitter(seed + 65537u * r), r);
    std::sort(candidates.begin(), candidates.end());
    vector<int> selected;
    for (int i = 0; i < int(g.branches); i++)
      selected.push_back(candidates[i].second);
    std::sort(selected.begin(), selected.end());
    float startAz = .28f + piF * jitter(seed + 87);
    vector<Apex> apices = {{0, 0, 0, startAz, "origin", V(0)}};
    const float nodeInterval = glm::min(g.node_days, (g.last_drop - 33 - 7 * g.seedling_rate) / (nMain - 3));
    const float lastBloom = glm::min(g.last_drop - g.pod_start - .76f * g.pod_days - 4,
                                     124.f - g.pod_start - .76f * g.pod_days - g.plump_days);
    for (size_t axis = 0; axis < apices.size(); axis++) {
      Apex a = apices[axis];
      int B = a.branch;
      int n = B ? glm::clamp(int(std::round(g.branch_nodes + 1.9f * jitter(seed + 4131 * B))), 2, 11) : nMain;
      const float step =
          B ? glm::min(nodeInterval * g.branch_rate, (g.last_drop - 16 - a.birth) / (n - 1)) : nodeInterval;
      vector<Station> rings;
      vector<int> internodes;
      V previous = up;
      for (; a.rank < n && day > a.birth;) {
        int r = a.rank;
        // Leave room for per-organ offsets without aliasing neighbouring ranks.
        int key = 10000 + (B * 32 + r) * 4096 + int(mix_bits(seed) & 0x0fffffff);
        float age = day - a.birth;
        float grown = S(0, (B ? 1.13f : r < 2 ? .58f : 1 + .18f * S(.55f, .8f, r / float(n))) * g.extension_days, age);
        if (grown < 1e-5f)
          break;
        string id = "A" + to_string(B) + "." + to_string(r);
        float rank = r / float(n);
        float profile = (1 + g.internode_profile * (rank - .46f));
        float L = B        ? (.056f + .017f * sinf(piF * rank)) * g.branch_length
                  : r == 0 ? g.basal_length
                  : r == 1
                      ? .027f
                      : (.039f + .017f * sinf(piF * rank) + .014f * S(.42f, .7f, rank) - .013f * S(.79f, .95f, rank)) *
                            profile;
        L *= glm::min(g.internode_scale, 26.f / nMain);
        if (B) {
          // Upper axils have less headroom. Use rank, not the current moving attachment height.
          float available = .074f * (nMain - B - 1) + .115f;
          L *= glm::min(1.f, available / (n * .068f * g.branch_length));
        }
        float phi = a.az + .24f * sinf(1.53f * r) + .17f * jitter(key + 34);
        float lean =
            glm::clamp(g.branch_angle * (1 + .16f * jitter(key + 74)) * expf(-g.branch_turn * r) + .035f, .03f, 1.34f);
        V d = B ? dir(phi, piF / 2 - lean)
                : safe(up + radial(startAz) * g.lean + radial(startAz + 1.57f) * g.sweep * (2 * rank - 1) +
                       g.crook * (radial(.51f + r * 3.03f) * (.072f + .063f * jitter(key)) +
                                  radial(float(key % 911)) * .051f));
        V end = a.p + L * elong * grown * (1 + .135f * jitter(key + 7)) * d;
        float mature = S(0, g.thicken_days, age);
        float radius =
            g.stem_radius * (B ? g.branch_girth : 1.f) * (1 - g.taper * rank) * (.36f * S(0, 4, age) + .64f * mature);
        if (!r)
          rings.push_back({a.p, radius * 1.09f});
        auto base = rings.back();
        V bend = .39f * (previous - d) + .054f * radial(key);
        extend(rings, a.p, end, bend, base.r, radius * S(0, 1.4f, age));
        internodes.push_back(int(modules.size()));
        record('I', id, a.parent, a.birth, a.p, end, radius,
               {float(B), float(r), distance(a.p, end), bend.x, bend.y, bend.z, base.r, rings.back().r});
        float az = (B ? a.az + 1.12f : startAz) + r * g.divergence + g.azimuth_noise * jitter(key + 16) +
                   .26f * sinf(1.3f * r + B);
        if (!B && r == 0) {
          float f =
              g.cotyledon_scale * S(0, 4 * g.seedling_rate, age) * (1 - S(g.cotyledon_drop - 5, g.cotyledon_drop, age));
          for (int i = 0; i < 2 && f > .001f; ++i) {
            V tip = end + dir(a.az + piF * i, 1.36f - 1.75f * S(0, 6, age)) * .021f * f;

            V across = radial(a.az + piF / 2);
            oval(skin, end, tip, across, .0069f * f, .0036f * f);
            record('C', "cot" + to_string(i), id, 0, end, tip, 0,
                   {across.x, across.y, across.z, .0069f * f, .0036f * f});
          }
        } else if (!B && r == 1) {
          for (int i = 0; i < 2; i++)
            foliage(end, a.az + piF * (.5f + i), a.birth + .3f, 1, key + i * 32, id, true);
        } else {
          float scale = (B ? .85f : 1.f) * (.76f + .32f * sinf(rank * piF));
          foliage(end, az, a.birth + .35f, scale, key, id);
          if (!B && std::binary_search(selected.begin(), selected.end(), r)) {
            float release =
                glm::max(a.birth + 5, glm::min(g.last_drop - 30, g.branch_start + (r - 2) * g.branch_delay));
            if (day > release)
              apices.push_back({r - 1, 0, release, az, id, end});
          }
          if (B || r >= 3) {
            float first =
                glm::max(a.birth + g.bud_days + 2, g.flower_start + (B ? 3.f : g.flower_step * abs(r - g.flower_rank)));
            if (first <= glm::min(g.flower_start + g.flower_window, lastBloom))
              raceme(end, az - 1.19f, first, key, id);
          }
        }
        previous = d;
        a.parent = id;
        a.p = end;
        a.birth = (!B && r < 2) ? (r == 0 ? 2.1f : 7.f) * g.seedling_rate : a.birth + step;
        ++a.rank;
      }
      if (rings.size() > 1) {
        auto top = rings.back();
        V bud = top.p + previous * top.r * 2.8f;
        bud_surface(top, previous, bud, a.az);
        record('A', a.parent + "/tip", a.parent, modules[internodes.back()].values[0], top.p, bud, 0, {a.az, top.r});
        tube(rings, 12, 135 + int(axis), internodes);
      }
    }
  }
};
}  // namespace soybean
