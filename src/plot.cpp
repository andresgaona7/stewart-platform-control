#include "stewart/plot.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace stewart {

namespace {

const char* kLegColours[kLegCount] = {"#1f77b4", "#ff7f0e", "#2ca02c",
                                      "#d62728", "#9467bd", "#8c564b"};

std::string fmt(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.2f", v);
  return buf;
}

std::string escape(const std::string& text) {
  std::string out;
  for (char c : text) {
    switch (c) {
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '&': out += "&amp;"; break;
      default: out += c;
    }
  }
  return out;
}

bool save(const std::string& path, const std::string& content) {
  std::ofstream file(path);
  if (!file) return false;
  file << content;
  return static_cast<bool>(file);
}

}  // namespace

bool writeCsv(const std::string& path, const std::vector<Sample>& samples) {
  std::ostringstream out;
  out << "time_s,x_mm,y_mm,z_mm,roll_deg,pitch_deg,yaw_deg";
  for (std::size_t i = 1; i <= kLegCount; ++i) out << ",leg" << i << "_mm";
  out << "\n";
  char buf[64];
  for (const Sample& s : samples) {
    std::snprintf(buf, sizeof buf, "%.4f", s.time);
    out << buf;
    const auto p = s.pose.toArray();
    for (std::size_t a = 0; a < kAxisCount; ++a) {
      const double v = a < 3 ? p[a] * 1e3 : rad2deg(p[a]);
      std::snprintf(buf, sizeof buf, ",%.4f", v);
      out << buf;
    }
    for (double leg : s.legs) {
      std::snprintf(buf, sizeof buf, ",%.4f", leg * 1e3);
      out << buf;
    }
    out << "\n";
  }
  return save(path, out.str());
}

bool writeLegLengthSvg(const std::string& path, const std::vector<Sample>& samples,
                       const PlatformGeometry& geometry, const std::string& title) {
  const double width = 760, height = 400, left = 70, right = 110, top = 40, bottom = 50;
  const double plot_w = width - left - right, plot_h = height - top - bottom;

  double t_max = samples.empty() ? 1.0 : samples.back().time;
  if (t_max <= 0.0) t_max = 1.0;
  double lo = geometry.min_leg_length, hi = geometry.max_leg_length;
  for (const Sample& s : samples) {
    for (double leg : s.legs) {
      lo = std::min(lo, leg);
      hi = std::max(hi, leg);
    }
  }
  const double pad = 0.05 * (hi - lo);
  lo -= pad;
  hi += pad;

  auto x = [&](double t) { return left + plot_w * t / t_max; };
  auto y = [&](double length) { return top + plot_h * (hi - length) / (hi - lo); };

  std::ostringstream svg;
  svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << width << "\" height=\""
      << height << "\" font-family=\"sans-serif\" font-size=\"12\">\n"
      << "<rect width=\"100%\" height=\"100%\" fill=\"white\"/>\n"
      << "<text x=\"" << left << "\" y=\"24\" font-size=\"15\">" << escape(title) << "</text>\n";

  // Axes and grid.
  svg << "<rect x=\"" << left << "\" y=\"" << top << "\" width=\"" << plot_w << "\" height=\""
      << plot_h << "\" fill=\"none\" stroke=\"#444\"/>\n";
  for (int i = 0; i <= 5; ++i) {
    const double length = lo + (hi - lo) * i / 5.0;
    svg << "<line x1=\"" << left << "\" x2=\"" << left + plot_w << "\" y1=\"" << fmt(y(length))
        << "\" y2=\"" << fmt(y(length)) << "\" stroke=\"#eee\"/>\n"
        << "<text x=\"" << left - 8 << "\" y=\"" << fmt(y(length) + 4)
        << "\" text-anchor=\"end\">" << static_cast<long>(std::lround(length * 1e3))
        << "</text>\n";
    const double t = t_max * i / 5.0;
    svg << "<text x=\"" << fmt(x(t)) << "\" y=\"" << top + plot_h + 18
        << "\" text-anchor=\"middle\">" << fmt(t) << "</text>\n";
  }
  svg << "<text x=\"" << left + plot_w / 2 << "\" y=\"" << height - 10
      << "\" text-anchor=\"middle\">time (s)</text>\n"
      << "<text transform=\"translate(18," << top + plot_h / 2
      << ") rotate(-90)\" text-anchor=\"middle\">leg length (mm)</text>\n";

  // Stroke limits.
  for (double limit : {geometry.min_leg_length, geometry.max_leg_length}) {
    svg << "<line x1=\"" << left << "\" x2=\"" << left + plot_w << "\" y1=\"" << fmt(y(limit))
        << "\" y2=\"" << fmt(y(limit))
        << "\" stroke=\"#c00\" stroke-dasharray=\"6 4\"/>\n";
  }

  // One polyline per leg (thin out long logs to about 2000 points).
  const std::size_t stride = std::max<std::size_t>(1, samples.size() / 2000);
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    svg << "<polyline fill=\"none\" stroke-width=\"1.5\" stroke=\"" << kLegColours[leg]
        << "\" points=\"";
    for (std::size_t k = 0; k < samples.size(); k += stride) {
      svg << fmt(x(samples[k].time)) << "," << fmt(y(samples[k].legs[leg])) << " ";
    }
    svg << "\"/>\n";
    const double ly = top + 14 + 18.0 * static_cast<double>(leg);
    svg << "<line x1=\"" << left + plot_w + 12 << "\" x2=\"" << left + plot_w + 32 << "\" y1=\""
        << ly << "\" y2=\"" << ly << "\" stroke=\"" << kLegColours[leg]
        << "\" stroke-width=\"2\"/>\n"
        << "<text x=\"" << left + plot_w + 38 << "\" y=\"" << ly + 4 << "\">leg " << leg + 1
        << "</text>\n";
  }
  svg << "<text x=\"" << left + plot_w + 12 << "\" y=\"" << top + 14 + 18 * 6 + 4
      << "\" fill=\"#c00\">stroke limits</text>\n";
  svg << "</svg>\n";
  return save(path, svg.str());
}

bool writePlatformSvg(const std::string& path, const PlatformGeometry& geometry,
                      const Pose& pose, const std::string& title) {
  const auto top_points = platformAnchorsInBase(geometry, pose);
  double reach = 0.0;
  for (const Vec3& b : geometry.base_anchors) reach = std::max(reach, norm(b));
  reach *= 1.2;
  const double panel = 320, margin = 30;
  const double scale = (panel / 2 - margin) / reach;

  using Point = std::pair<double, double>;
  std::ostringstream svg;
  svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << 3 * panel << "\" height=\""
      << panel + 70 << "\" font-family=\"sans-serif\" font-size=\"12\">\n"
      << "<rect width=\"100%\" height=\"100%\" fill=\"white\"/>\n"
      << "<text x=\"16\" y=\"22\" font-size=\"15\">" << escape(title) << "</text>\n"
      << "<text x=\"16\" y=\"42\">" << escape(toString(pose)) << "</text>\n";

  // Anchors are stored in leg order, which goes around the circle, so they
  // can be joined into the outline of the base and of the top plate.
  auto polygon = [&](const std::array<Vec3, kLegCount>& points, auto project,
                     const char* stroke, const char* fill) {
    svg << "<polygon fill=\"" << fill << "\" stroke=\"" << stroke
        << "\" stroke-width=\"1.5\" points=\"";
    for (const Vec3& p : points) {
      const Point q = project(p);
      svg << fmt(q.first) << "," << fmt(q.second) << " ";
    }
    svg << "\"/>\n";
  };
  auto legs = [&](auto project) {
    for (std::size_t i = 0; i < kLegCount; ++i) {
      const Point a = project(geometry.base_anchors[i]);
      const Point b = project(top_points[i]);
      svg << "<line x1=\"" << fmt(a.first) << "\" y1=\"" << fmt(a.second) << "\" x2=\""
          << fmt(b.first) << "\" y2=\"" << fmt(b.second) << "\" stroke=\"" << kLegColours[i]
          << "\" stroke-width=\"3\"/>\n";
    }
  };
  auto label = [&](double x, const char* text) {
    svg << "<text x=\"" << x << "\" y=\"" << panel + 62 << "\" text-anchor=\"middle\">" << text
        << "</text>\n";
  };

  // Top view: x right, y up.
  const double cx = panel / 2, cy = 60 + panel / 2;
  auto top_view = [&](const Vec3& p) { return Point{cx + scale * p.x, cy - scale * p.y}; };
  label(cx, "top view");
  polygon(geometry.base_anchors, top_view, "#777", "#ddd");
  legs(top_view);
  polygon(top_points, top_view, "#1f4e9c", "rgba(31,78,156,0.25)");

  // Two side views with the floor near the bottom of the panel: looking
  // along y (x right, z up) shows pitch; looking along x (y right, z up)
  // shows roll.
  const double floor_y = 60 + panel - margin;
  auto floor = [&](double left) {
    svg << "<line x1=\"" << left + margin << "\" x2=\"" << left + panel - margin << "\" y1=\""
        << floor_y << "\" y2=\"" << floor_y << "\" stroke=\"#777\" stroke-width=\"3\"/>\n";
  };
  const double fx = panel + panel / 2;
  auto front_view = [&](const Vec3& p) { return Point{fx + scale * p.x, floor_y - scale * p.z}; };
  label(fx, "side view along y (shows pitch)");
  floor(panel);
  legs(front_view);
  polygon(top_points, front_view, "#1f4e9c", "none");

  const double sx = 2 * panel + panel / 2;
  auto side_view = [&](const Vec3& p) { return Point{sx - scale * p.y, floor_y - scale * p.z}; };
  label(sx, "side view along x (shows roll)");
  floor(2 * panel);
  legs(side_view);
  polygon(top_points, side_view, "#1f4e9c", "none");
  svg << "</svg>\n";
  return save(path, svg.str());
}

}  // namespace stewart
