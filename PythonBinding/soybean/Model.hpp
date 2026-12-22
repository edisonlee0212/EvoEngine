#pragma once

#include <glm/glm.hpp>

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
  x ^= x >> 16;
  x *= 0x7feb352du;
  x ^= x >> 15;
  x *= 0x846ca68bu;
  x ^= x >> 16;
  return float(x >> 8) / 16777216.f;
}
inline float jitter(unsigned k) {
  return rand01(k) * 2 - 1;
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
      "sag_rad", "fold_rad", "turn_rad", "asymmetry", "simple"}},
    {'R', {"azimuth_rad", "growth", "start_radius_m", "end_radius_m"}},
    {'D', {"azimuth_rad", "insertion", "size", "arch_y", "start_radius_m", "end_radius_m", "retained", "slot"}},
    {'F', {"azimuth_rad", "size", "open"}},
    {'O',
     {"length_m", "across_x", "across_y", "across_z", "half_width_m", "half_thickness_m", "bow_m", "seed_count", "fill",
      "growth", "dry"}},
    {'B', {"across_x", "across_y", "across_z", "half_width_m", "half_thickness_m", "fill", "slot"}}};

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
struct Model {
  float day;
  unsigned seed;
  float elong, spread, bladeSize, lift;
  bool coarse;
  Surface skin, leaf, petals;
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
    for (int i = 0; i <= intervals; i++) {
      float u = float(i) / intervals;
      v.push_back(
          {mix(p, q, u) + 4 * u * (1 - u) * arch, mix(a, b, u) * (1 + .29f * expf(-u * u * 55) + .2f * powf(u, 8))});
    }
    tube(v, coarse ? 5 : 7, 0);
  }

  void oval(Surface& m, V p, V q, V across, float w, float thick, float bow = 0, int seedCount = 0, float fill = 0) {
    if (distance(p, q) < 1e-6f || w < 1e-7f)
      return;
    V d = safe(q - p), z = safe(cross(d, across)), x = safe(cross(z, d));
    int N = coarse ? (seedCount ? 9 : 4) : (seedCount ? 48 : 12);
    int M = coarse ? (seedCount ? 8 : 5) : (seedCount ? 24 : 12);
    for (int j = 0; j <= N; j++) {
      float u = j / float(N), theta = piF * u;
      float envelope = powf(glm::max(.00001f, sinf(theta)), seedCount ? .32f : .64f);
      float bulge = seedCount ? powf(sinf(piF * seedCount * u), 2) * fill : 0;
      float a = w * envelope * (1 + .22f * bulge), b = thick * envelope * (1 + .83f * bulge);
      V center = mix(p, q, u) + x * (bow * sinf(theta));
      unsigned offset = (unsigned)m.v.size();
      for (int k = 0; k < M; k++) {
        float phi = k * 2 * piF / M, co = cosf(phi), si = sinf(phi);

        float seam = seedCount ? powf(abs(co), 36) : 0;
        m.v.push_back(center + x * (a * co * (1 + .06f * seam)) + z * (b * si));
      }
      if (j)
        m.bridge(offset - M, M, true);
      if (!j || j == N)
        for (int k = 1; k < M - 1; k++)
          m.f.emplace_back(offset, offset + k + unsigned(j == 0), offset + k + unsigned(j != 0));
    }
  }

  void lamina(V base, float az, float pitch, float len, float width, float open, float old, int id, const string& label,
              const string& parent, float birth, bool simple) {
    if (len < 1e-5f)
      return;
    constexpr int N = 16, M = 10;
    float turnNoise = jitter(id + 2), sideNoise = jitter(id + 4);
    float phase = jitter(id) * piF, twist = .37f * jitter(id + 1), roll = .38f * jitter(id + 7);
    float sag = (.64f + .31f * jitter(id + 3) + old * .43f) * open;
    float fold = (1 - open) * 1.22f + .105f + .095f * rand01(id + 6);
    V mid = base;
    auto tangent = [&](float u) {
      return dir(az + .25f * u * turnNoise, pitch - sag * (u + .55f * u * u) + .067f * sinf(6 * u));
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
        float r = .5f * width * profile * v * (1 + .084f * v * sideNoise + .019f * sinf(17 * u + phase + v));
        float ripples = .021f * sinf(29 * u + phase + v * 2) + .011f * sinf(52 * u + v * 6);
        float h = abs(r) * (sinf(fold) - .27f * open * y * y + ripples * y + .025f * cosf(43 * u - 4 * y));
        h += width * profile * .006f * sinf(25 * u + phase + 4 * v) * sinf(17 * v) * open;
        V p = mid + x * (r * cosf(fold)) + n * h + d * (r * v * .09f * sinf(piF * u * 1.7f));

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

    record('L', label, parent, birth, base, mid, width * .5f,
           {az, pitch, len, width, open, old, phase, twist, roll, sag, fold, .25f * turnNoise, .084f * sideNoise,
            float(simple)});
  }
  void foliage(V p, float a, float birth, float scale, int id, string parent, bool simple = false) {
    float age = day - birth;
    float drop = simple ? 35 + 2 * jitter(id) : glm::min(119.f, 81 + .66f * birth + 7 * jitter(id));
    float old = S(drop - (simple ? 8 : 16), drop - 1, day);
    float growth = S(0, 12, age), leafGrowth = S(0, 11, age), open = S(.8, 9, age);
    scale *= simple ? .82f : (.72f + .40f * S(7, 32, birth));
    float extension = scale * growth, tip = S(0, 3, age);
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
    float fall = S(drop - 3.5f, drop, day);
    float tilt = (simple ? .2f : .56f) + .28f * jitter(id + 31) + .19f * S(31, 50, birth) + lift + .74f * (1 - open) -
                 .56f * old - .79f * fall;
    float len = extension * (simple ? .027f : .133f) * (.93f + .195f * jitter(id + 8)) * spread;
    len *= 1 - .23f * S(41, 53, birth) + .07f * S(20, 37, birth);
    if (simple)
      len *= .89f;
    V q = p + len * dir(a, tilt);

    V arch = len * (.08f * up + .037f * jitter(id + 11) * side);
    stalk(p, q, arch, .00133f * tip, .00086f * tip);
    record('P', stem, parent, birth, p, q, .00133f * tip,
           {a, tilt, len, arch.x, arch.y, arch.z, .00133f * tip, .00086f * tip, drop, float(simple)});
    V joint = q + dir(a, .22f + .48f * (1 - open)) * .021f * extension;
    if (!simple) {
      stalk(q, joint, up * .001f * extension, .00077f * tip, .00053f * tip);
      record('H', stem + "/rachis", stem, birth, q, joint, 0, {.001f * extension, .00077f * tip, .00053f * tip});
    }
    for (int i = -1; i <= 1; i++) {
      if (i && simple)
        continue;
      int key = id + 13 * i;
      float az = a + i * (1.30f + .12f * jitter(key + 3)) * (.55f + .45f * open);
      float pitch = .24f + .25f * jitter(key + 1) + 1.08f * (1 - open) - old * .61f - .61f * fall;
      V b = (i || simple) ? q : joint;
      V start = b + .0038f * tip * dir(az, pitch + .13f);

      stalk(b, start, up * .0004f * tip, .00062f * tip, .00055f * tip);
      string base = stem + "/pulvinus" + to_string(i);
      record('U', base, i || simple ? stem : stem + "/rachis", birth, b, start, 0,
             {.0004f * tip, .00062f * tip, .00055f * tip, float(i)});
      float L =
          bladeSize * scale * leafGrowth * (simple ? .067f : (i ? .087f : .104f)) * (1 + .113f * jitter(key + 45));
      lamina(start, az, pitch, L, L * (simple ? .84f : .645f + .076f * jitter(key + 4)), open, old, key,
             base + "/blade", base, birth, simple);
    }
  }
  // Axillary raceme -> successive pedicels -> bud -> open flower -> retained ovary or abortion.
  void raceme(V p, float az, float first, int key, string parent) {
    float g = S(first - 6, first + 4, day);
    if (g < .003f)
      return;
    V q = p + dir(az, .89f) * (.024f * g);
    string rid = parent + "/raceme";

    stalk(p, q, V(0), .00081f * g, .00024f * g);
    oval(skin, q, q + .0019f * g * dir(az, .92f), radial(az + 1.57f), .00064f * g, .00049f * g);
    record('R', rid, parent, first - 6, p, q, 0, {az, g, .00081f * g, .00024f * g});
    for (int j = 0; j < 5; j++) {
      float t = first + j * 1.31f, age = day - t;
      bool retain = j == 0 || (j < 4 && rand01(key + 81 * j) > .43f);
      float flower = S(-4, .1f, age) * (1 - S(1, 3.5f, age));
      float size = S(-4, 0, age) * (retain ? 1 : 1 - S(1, 4, age));
      if (size < .003f)
        continue;
      float a = az + (j % 2 ? 1 : -1) * (.42f + .315f * j) + jitter(key + j) * .18f;
      V b = mix(p, q, .25f + .18f * j), side = radial(a + piF / 2);
      V s = b + size * .0082f * dir(a, .42f - .17f * j);
      string ped = rid + "/" + to_string(j);

      stalk(b, s, .001f * size * up, .00049f * size, .00038f * size);
      for (int k = -1; k < 2; k++) {
        V sep = s + (.002f * dir(a, .15f) + .0014f * k * side + .0012f * (k ? -.5f : 1.f) * up) * size;
        oval(skin, s - .0007f * size * dir(a, 0), sep, side, .00086f * size, .00049f * size);
      }
      record('D', ped, rid, t - 4, b, s, 0,
             {a, .25f + .18f * j, size, .001f * size, .00049f * size, .00038f * size, float(retain), float(j)});
      if (flower > .01f) {
        float open = S(-1.4f, .35f, age);
        V front = dir(a, .15f);
        V top = s + flower * (front * (.005f - .0059f * open) + up * (.002f + open * .0047f));
        // Cupped, notched standard petal, with a pale throat and nectar guides.
        const int stride = coarse ? 6 : 1;
        for (int k = 0; k <= 18; k += stride) {
          float u = k / 18.f;
          unsigned start = unsigned(petals.v.size());
          for (int l = 0; l <= 24; l += stride) {
            float v = (l - 12) / 12.f, half = .0042f * (.34f + .66f * open) * flower;
            float width = half * powf(glm::max(.0001f, sinf(piF * u)), .59f) * (.52f + .89f * u);
            V pt = mix(s, top, u) + side * v * width +
                   front * (.0013f * flower * sinf(piF * u) + .40f * width * v * v) -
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

        record('F', ped + "/flower", ped, t - 4, s, top, 0, {a, flower, open});
      }
      if (!retain || age <= 2)
        continue;
      int count = rand01(key + j + 17) > .33f ? 3 : 2;
      float grow = S(2, 21, age), wide = S(2, 23, age), fill = S(glm::max(57.f, t + 14), glm::max(78.f, t + 33), day);
      if (grow < .0001f)
        continue;
      float dry = S(89 + 6 * jitter(key + j), 115 + 4 * jitter(key + j), day);
      float len = (.017f + .011f * count) * grow * (1 + .108f * jitter(key + j * 72));
      V d = dir(a, .04f - (1.06f + .26f * jitter(key + j * 13)) * S(2, 29, age));
      V end = s + len * d;
      V across = safe(cross(side, d) + .44f * jitter(key + j + 10) * side);
      float w = .0047f * wide, h = wide * (.00114f + .00128f * fill);

      oval(skin, s, end, across, w, h, .0046f * grow, count, fill);
      stalk(end, end + grow * (.003f * d - .0015f * across), V(0), .00065f * grow, .00009f * grow);
      record('O', ped + "/pod", ped, t + 2, s, end, w,
             {len, across.x, across.y, across.z, w, h, .0046f * grow, float(count), fill, grow, dry});
      for (int k = 0; k < count && fill > 0; k++) {
        float u = (k + .5f) / count;
        V center = mix(s, end, u) + across * .0046f * grow * sinf(piF * u);
        V halfD = d * .0044f * fill;

        oval(skin, center - halfD, center + halfD, across, .00332f * fill, .00276f * fill);
        record('B', ped + "/pod/seed" + to_string(k), ped + "/pod", glm::max(57.f, t + 14), center - halfD,
               center + halfD, .00332f * fill,
               {across.x, across.y, across.z, .00332f * fill, .00276f * fill, fill, float(k)});
      }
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
    vector<Apex> apices = {{0, 0, 0, .28f, "origin", V(0)}};
    for (size_t axis = 0; axis < apices.size(); ++axis) {
      Apex a = apices[axis];
      int B = a.branch;
      vector<Station> rings;
      vector<int> internodes;
      V previous = up;
      for (; a.rank < (B ? 6 : 14) && day > a.birth;) {
        int r = a.rank, key = 1000 * (B + 1) + r * 83 + seed;
        float age = day - a.birth;
        float g = S(0, B ? 16.f : (r < 2 ? 8.f : 14.f + 3.f * S(7, 10, r)), age);
        if (g < 1e-5f)
          break;
        string id = "A" + to_string(B) + "." + to_string(r);
        float rank = r / (B ? 6.f : 14.f);
        float L = (B ? .063f + .018f * sinf(piF * rank)
                     : (r == 0   ? .037f
                        : r == 1 ? .027f
                                 : .031f + .017f * sinf(piF * rank) + .029f * S(6, 10, r) - .023f * S(11, 13, r)));
        float theta = B ? a.az + .18f * sinf(1.53f * r) : .51f + r * 3.03f;
        float angle = B ? .49f * expf(-.53f * r) + .043f : .088f + .064f * jitter(key);
        V d = safe(up + radial(theta) * angle + radial(a.az + .9f) * .046f + radial(key) * .053f);
        V end = a.p + L * elong * g * (1 + .104f * jitter(key + 7)) * d;
        float mature = S(0, 53, age);
        float radius = (B ? .00235f : .00391f) * (1 - .50f * rank) * (.36f * S(0, 4, age) + .64f * mature);

        if (!r)
          rings.push_back({a.p, radius * 1.09f});
        auto base = rings.back();
        V bend = .39f * (previous - d) + .054f * radial(key);
        for (int k = 1; k <= axisSteps; k++) {
          float u = float(k) / axisSteps;
          V x = mix(a.p, end, u) + distance(a.p, end) * u * (1 - u) * bend;
          float swell = 1 + .16f * powf(u, 10);
          rings.push_back({x, mix(base.r, radius * S(0, 1.4f, age), u) * swell});
        }
        internodes.push_back(int(modules.size()));
        record('I', id, a.parent, a.birth, a.p, end, radius,
               {float(B), float(r), distance(a.p, end), bend.x, bend.y, bend.z, base.r, rings.back().r});
        float az = (B ? a.az + 1.12f : .28f) + (r % 2) * piF + .19f * r + .38f * jitter(key + 16);
        if (!B && r == 0) {
          float f = S(0, 4, age) * (1 - S(13, 18, age));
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
          if (!B && r >= 2 && r <= 4) {
            float release = 29 + (r - 2) * 3.75f;
            if (day > release)
              apices.push_back({r - 1, 0, release, az, id, end});
          }
          if (B || r >= 3) {
            float t = B ? glm::max(39.f, a.birth + 6.0f) : glm::max(a.birth + 4, 36 + 1.28f * abs(r - 5));
            if (t <= 60)
              raceme(end, az - 1.19f, t, key, id);
          }
        }
        previous = d;
        a.parent = id;
        a.p = end;
        a.birth = B ? a.birth + 4.55f : (r == 0 ? 2.1f : r == 1 ? 7.f : a.birth + 4.11f);
        ++a.rank;
      }
      if (rings.size() > 1) {
        auto top = rings.back();
        V bud = top.p + previous * top.r * 2.8f;
        oval(skin, top.p - previous * .55f * top.r, bud, radial(a.az), top.r, top.r);
        for (int sign : {-1, 1}) {
          V side = radial(a.az + 1.57f);
          V tip = top.p + top.r * (previous * 3.4f + radial(a.az) * float(sign) * .87f);
          oval(skin, top.p, tip, side, top.r * .83f, top.r * .37f);
        }

        record('A', a.parent + "/tip", a.parent, axis ? apices[axis].birth : 0, top.p, bud, 0, {a.az, top.r});
        tube(rings, 12, 135 + int(axis), internodes);
      }
    }
  }
};
}  // namespace soybean
