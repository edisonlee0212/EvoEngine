#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace soybean {
// A single population draw per plant. The shared factors make a Gaussian
// copula; transform its percentiles to bounded marginals before rounding counts.
enum Factor { stature, timing, spread, none, habit, posture, foliage, fertility, fruit, factor_count };
inline const char* factor_names[] = {"stature", "timing",  "spread",    "none", "habit",
                                     "posture", "foliage", "fertility", "fruit"};
struct Traits {
  float main_nodes;
  float branches;
  float branch_nodes;
  float branch_zone;
  float node_days;
  float seedling_rate;
  float extension_days;
  float thicken_days;
  float branch_start;
  float branch_delay;
  float branch_rate;
  float internode_scale;
  float internode_profile;
  float basal_length;
  float stem_radius;
  float taper;
  float lean;
  float sweep;
  float crook;
  float divergence;
  float azimuth_noise;
  float branch_length;
  float branch_angle;
  float branch_turn;
  float branch_girth;
  float cotyledon_scale;
  float cotyledon_drop;
  float simple_drop;
  float petiole_scale;
  float petiole_angle;
  float petiole_arch;
  float support_scale;
  float rachis_length;
  float petiole_days;
  float leaf_scale;
  float leaf_ratio;
  float leaf_fan;
  float lateral_ratio;
  float leaf_pitch;
  float leaf_sag;
  float leaf_roll;
  float leaf_twist;
  float leaf_fold;
  float leaf_turn;
  float leaf_asym;
  float leaf_ripple;
  float blade_days;
  float open_days;
  float last_drop;
  float drop_span;
  float senesce_days;
  float fall_days;
  float flower_start;
  float flower_window;
  float flower_rank;
  float flower_step;
  float raceme_length;
  float raceme_angle;
  float pedicels;
  float pedicel_length;
  float floret_gap;
  float bud_days;
  float bloom_days;
  float flower_scale;
  float retention;
  float pod_start;
  float pod_days;
  float pod_length;
  float pod_width;
  float pod_thickness;
  float pod_bow;
  float pod_angle;
  float pod_roll;
  float pod_taper;
  float pod_relief;
  float plump_days;
  float dry_days;
};
struct Prior {
  const char* name;
  float Traits::* field;
  const char* unit;
  double mean, sd, lo, hi;
  Factor a;
  double wa;
  Factor b = none;
  double wb = 0;
};
#define SOY_PRIOR(name, unit, ...) {#name, &Traits::name, #unit, __VA_ARGS__}
inline const std::vector<Prior> priors = {
    // Development and branching
    SOY_PRIOR(main_nodes, count, 15, 2.75, 10, 22, stature, .6, timing, .35),
    SOY_PRIOR(branches, count, 3.0, 1.82, 0, 8, spread, .75, stature, -.22),
    SOY_PRIOR(branch_nodes, count, 5, 1.6, 2, 10, spread, .56, stature, .23),
    SOY_PRIOR(branch_zone, fraction, .29, .13, .14, .62, spread, .23),
    SOY_PRIOR(node_days, days, 3.85, .69, 2.35, 5.65, timing, .38, stature, -.45),
    SOY_PRIOR(seedling_rate, ratio, 1, .15, .68, 1.42, timing, .69),
    SOY_PRIOR(extension_days, days, 14.5, 3.1, 8, 23, timing, .57),
    SOY_PRIOR(thicken_days, days, 52, 11, 26, 83, timing, .57),
    SOY_PRIOR(branch_start, days, 27, 6.5, 13, 44, timing, .65, spread, -.35),
    SOY_PRIOR(branch_delay, days, 3.2, 1.3, .8, 6.2, timing, .37),
    SOY_PRIOR(branch_rate, ratio, 1.13, .2, .7, 1.65, timing, .21, spread, -.4),
    // Shoot form
    SOY_PRIOR(internode_scale, ratio, .96, .202, .51, 1.54, stature, .48),
    SOY_PRIOR(internode_profile, ratio, .48, .33, -.22, 1.2, stature, .25),
    SOY_PRIOR(basal_length, m, .038, .008, .021, .062, stature, .4),
    SOY_PRIOR(stem_radius, m, .004, .00085, .0022, .0075, stature, .44, spread, .53),
    SOY_PRIOR(taper, fraction, .51, .12, .22, .78, stature, -.1),
    SOY_PRIOR(lean, rad, .0, .125, -.33, .33, habit, .34),
    SOY_PRIOR(sweep, rad, .0, .155, -.38, .38, habit, -.29),
    SOY_PRIOR(crook, ratio, 1, .36, .1, 2.0, habit, .37),
    SOY_PRIOR(divergence, rad, 3.34, .247, 2.67, 3.94, habit, .23),
    SOY_PRIOR(azimuth_noise, rad, .50, .18, .12, .94, habit, .18),
    SOY_PRIOR(branch_length, ratio, .91, .21, .42, 1.5, spread, .5, stature, .32),
    SOY_PRIOR(branch_angle, rad, .65, .25, .22, 1.22, spread, .66, posture, -.2),
    SOY_PRIOR(branch_turn, ratio, .38, .175, .08, .86, spread, -.48),
    SOY_PRIOR(branch_girth, ratio, .60, .10, .36, .82, spread, .5),
    // Leaves and support
    SOY_PRIOR(cotyledon_scale, ratio, 1, .16, .58, 1.45, foliage, .68),
    SOY_PRIOR(cotyledon_drop, days, 18, 3.1, 11, 26, timing, .63),
    SOY_PRIOR(simple_drop, days, 35, 6.5, 20, 52, timing, .65),
    SOY_PRIOR(petiole_scale, ratio, 1, .235, .44, 1.65, foliage, .56, spread, .41),
    SOY_PRIOR(petiole_angle, rad, .38, .27, -.12, .99, posture, .82),
    SOY_PRIOR(petiole_arch, ratio, .085, .053, -.044, .21, posture, .5),
    SOY_PRIOR(support_scale, ratio, 1, .17, .58, 1.55, foliage, .46, spread, .25),
    SOY_PRIOR(rachis_length, m, .021, .005, .009, .036, foliage, .55),
    SOY_PRIOR(petiole_days, days, 11.6, 2.7, 6, 19, timing, .5, foliage, .33),
    SOY_PRIOR(leaf_scale, ratio, 1, .197, .52, 1.54, foliage, .71),
    SOY_PRIOR(leaf_ratio, fraction, .614, .126, .33, .86, foliage, .17),
    SOY_PRIOR(leaf_fan, rad, 1.39, .185, .86, 1.68, spread, .43),
    SOY_PRIOR(lateral_ratio, ratio, .835, .081, .62, 1.04, foliage, .18),
    SOY_PRIOR(leaf_pitch, rad, .30, .225, -.13, .84, posture, .72),
    SOY_PRIOR(leaf_sag, rad, .635, .24, .17, 1.14, posture, -.54),
    SOY_PRIOR(leaf_roll, rad, 0, .205, -.52, .52, habit, .31),
    SOY_PRIOR(leaf_twist, rad, 0, .245, -.62, .62, habit, .42),
    SOY_PRIOR(leaf_fold, rad, .15, .084, .018, .39, posture, .18),
    SOY_PRIOR(leaf_turn, rad, 0, .16, -.42, .42, habit, .36),
    SOY_PRIOR(leaf_asym, ratio, 0, .055, -.13, .13, habit, .32),
    SOY_PRIOR(leaf_ripple, ratio, 1, .39, .14, 1.96, habit, .36),
    SOY_PRIOR(blade_days, days, 11, 2.45, 6.2, 18, timing, .52, foliage, .3),
    SOY_PRIOR(open_days, days, 8.6, 2.2, 4, 14, timing, .52),
    SOY_PRIOR(last_drop, days, 114, 8, 92, 124.8, timing, .68),
    SOY_PRIOR(drop_span, days, 38, 11, 13, 58, timing, -.15),
    SOY_PRIOR(senesce_days, days, 15.5, 4.2, 7, 27, timing, .5),
    SOY_PRIOR(fall_days, days, 4, 1.4, 1.4, 8, timing, .43),
    // Flowering
    SOY_PRIOR(flower_start, days, 38, 6.5, 26, 56, timing, .75, stature, .16),
    SOY_PRIOR(flower_window, days, 24, 5.7, 13, 40, timing, .2, stature, .3),
    SOY_PRIOR(flower_rank, count, 5, 1.3, 3, 8, stature, .47),
    SOY_PRIOR(flower_step, days, 1.52, .62, .36, 3.4, timing, .3),
    SOY_PRIOR(raceme_length, m, .025, .0075, .011, .046, fertility, .38),
    SOY_PRIOR(raceme_angle, rad, .9, .26, .32, 1.37, posture, .43),
    SOY_PRIOR(pedicels, count, 5, 1.05, 3, 8, fertility, .45),
    SOY_PRIOR(pedicel_length, m, .0082, .0019, .004, .0135, fertility, .27),
    SOY_PRIOR(floret_gap, days, 1.34, .375, .58, 2.4, timing, .32),
    SOY_PRIOR(bud_days, days, 4, .87, 2.3, 6.3, timing, .41),
    SOY_PRIOR(bloom_days, days, 3.5, .91, 1.9, 6, timing, .24),
    SOY_PRIOR(flower_scale, ratio, 1, .175, .62, 1.47, fruit, .43),
    SOY_PRIOR(retention, probability, .485, .135, .18, .81, fertility, .62, spread, -.28),
    // One pod per retained flower
    SOY_PRIOR(pod_start, days, 2.2, .61, 1.1, 3.8, timing, .33),
    SOY_PRIOR(pod_days, days, 19, 3.9, 11, 30, timing, .53),
    SOY_PRIOR(pod_length, m, .044, .0067, .027, .064, fruit, .68),
    SOY_PRIOR(pod_width, m, .0094, .00155, .0058, .014, fruit, .48),
    SOY_PRIOR(pod_thickness, m, .007, .0014, .004, .0102, fruit, .53),
    SOY_PRIOR(pod_bow, ratio, .086, .049, -.045, .205, fruit, -.2),
    SOY_PRIOR(pod_angle, rad, 1.1, .24, .47, 1.53, posture, -.24),
    SOY_PRIOR(pod_roll, rad, 0, .37, -.98, .98, habit, .36),
    SOY_PRIOR(pod_taper, ratio, .365, .10, .18, .64, fruit, -.2),
    SOY_PRIOR(pod_relief, fraction, .19, .075, .02, .38, fruit, .24),
    SOY_PRIOR(plump_days, days, 20, 4.6, 10, 30, timing, .45),
    SOY_PRIOR(dry_days, days, 22, 5, 11, 34, timing, .5),
};
#undef SOY_PRIOR

inline unsigned mix_bits(unsigned x) {
  x ^= x >> 16;
  x *= 0x7feb352du;
  x ^= x >> 15;
  x *= 0x846ca68bu;
  x ^= x >> 16;
  return x;
}
inline double normal(unsigned k) {
  double u = (mix_bits(2u * k) + .5) / 4294967296.;
  double v = (mix_bits(2u * k + 1u) + .5) / 4294967296.;
  return std::sqrt(-2 * std::log(u)) * std::cos(6.283185307179586 * v);
}
inline double cdf(double z) {
  return .5 * std::erfc(-z / std::sqrt(2.));
}
inline double marginal(const Prior& p, double z, double diversity) {
  if (diversity == 0)
    return p.mean;
  const double sd = diversity * p.sd;
  double a = std::max(-9., (p.lo - p.mean) / sd), b = std::min(9., (p.hi - p.mean) / sd);
  const double u = cdf(a) + (cdf(b) - cdf(a)) * cdf(z);
  for (int i = 0; i < 28; i++) {
    double mid = (a + b) * .5;
    if (cdf(mid) < u)
      a = mid;
    else
      b = mid;
  }
  return p.mean + sd * (a + b) * .5;
}
using Settings = std::map<std::string, double>;
inline Traits draw(unsigned seed, double diversity, const Settings& overrides) {
  if (seed > 1000000 || !(diversity >= 0 && diversity <= 3))
    throw std::invalid_argument("Check seed [0, 1000000] and diversity [0, 3]");
  const unsigned k = mix_bits(seed ^ 0x1391cedbu);
  std::array<double, factor_count> z{};
  for (unsigned i = 0; i < z.size(); ++i)
    z[i] = normal(k + i);
  Traits traits{};
  size_t used = 0;
  unsigned i = 100;
  for (const auto& p : priors) {
    const double r = p.wa * z[p.a] + p.wb * z[p.b] + std::sqrt(1 - p.wa * p.wa - p.wb * p.wb) * normal(k + i++);
    const auto it = overrides.find(p.name);
    double value;
    if (it == overrides.end()) {
      value = marginal(p, r, diversity);
      if (std::string(p.unit) == "count")
        value = std::round(value);
    } else {
      ++used;
      value = it->second;
      if (!(value >= float(p.lo) && value <= float(p.hi)) && !(value >= p.lo && value <= p.hi))
        throw std::invalid_argument(std::string("Out of range: ") + p.name);
      if (std::string(p.unit) == "count" && value != std::round(value))
        throw std::invalid_argument(std::string("Expected integer: ") + p.name);
    }
    traits.*(p.field) = float(value);
  }
  if (used != overrides.size())
    throw std::invalid_argument("Unknown soybean trait");
  return traits;
}
inline Settings values(const Traits& t) {
  Settings out;
  for (const auto& p : priors)
    out[p.name] = t.*(p.field);
  return out;
}
}  // namespace soybean
