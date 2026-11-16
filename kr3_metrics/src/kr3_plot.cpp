// kr3_plot - figures for reports, as SVG (GitHub renders them inline), from a CSV table.
//
//   kr3_plot line|bar|scatter <out.svg> <title> <x label> <y label> <table.csv> [caption]
//
// CSV: a header row, then one row per x value. Column 1 is x (a number for line/scatter, a
// category for bar); every further column is one series, named by its header. Empty cells are
// skipped (a series may have gaps). Lines connect the points of a series in row order; bars are
// grouped per category. Colours: Okabe-Ito (colour-blind safe), in column order.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace
{
struct Table
{
  std::vector<std::string> header;
  std::vector<std::string> x;                       // as written
  std::vector<std::vector<double>> y;               // [series][row], NaN = empty
};

std::vector<std::string> split(const std::string & line)
{
  std::vector<std::string> out;
  std::string cell;
  std::stringstream ss(line);
  while (std::getline(ss, cell, ',')) out.push_back(cell);
  if (!line.empty() && line.back() == ',') out.emplace_back();
  return out;
}

Table read_csv(const std::string & path)
{
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read " + path);
  Table t;
  std::string line;
  if (!std::getline(f, line)) throw std::runtime_error(path + " is empty");
  t.header = split(line);
  if (t.header.size() < 2) throw std::runtime_error(path + ": need x and at least one series");
  t.y.resize(t.header.size() - 1);
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    auto c = split(line);
    t.x.push_back(c.empty() ? "" : c[0]);
    for (size_t s = 0; s < t.y.size(); ++s) {
      const std::string v = s + 1 < c.size() ? c[s + 1] : "";
      t.y[s].push_back(v.empty() ? std::nan("") : std::stod(v));
    }
  }
  if (t.x.empty()) throw std::runtime_error(path + ": no data rows");
  return t;
}

std::string esc(const std::string & s)
{
  std::string o;
  for (char ch : s) {
    if (ch == '&') o += "&amp;";
    else if (ch == '<') o += "&lt;";
    else if (ch == '>') o += "&gt;";
    else o += ch;
  }
  return o;
}

// "nice" tick step for a range (1, 2, 5 x 10^k), about `n` ticks
double nice_step(double range, int n)
{
  const double raw = range / std::max(1, n);
  const double mag = std::pow(10.0, std::floor(std::log10(raw)));
  const double r = raw / mag;
  return (r < 1.5 ? 1 : r < 3 ? 2 : r < 7 ? 5 : 10) * mag;
}

std::string num(double v, double step)
{
  char b[32];
  const int dec = std::max(0, static_cast<int>(-std::floor(std::log10(step) + 1e-9)));
  std::snprintf(b, sizeof(b), "%.*f", dec, v);
  return b;
}

const char * kColors[] = {"#0072B2", "#E69F00", "#009E73", "#D55E00", "#CC79A7", "#56B4E9", "#F0E442",
                          "#000000"};
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 7) {
    std::cerr << "usage: kr3_plot line|bar|scatter <out.svg> <title> <x label> <y label> <table.csv> [caption]\n";
    return 2;
  }
  try {
    const std::string kind = argv[1], out = argv[2], title = argv[3], xl = argv[4], yl = argv[5];
    const std::string caption = argc > 7 ? argv[7] : "";
    if (kind != "line" && kind != "bar" && kind != "scatter") throw std::runtime_error("unknown kind " + kind);
    const Table t = read_csv(argv[6]);
    const size_t ns = t.y.size(), nr = t.x.size();

    // data ranges (bars start at zero)
    double ymin = std::numeric_limits<double>::infinity(), ymax = -ymin;
    for (const auto & s : t.y) for (double v : s) if (!std::isnan(v)) { ymin = std::min(ymin, v); ymax = std::max(ymax, v); }
    if (!std::isfinite(ymin)) throw std::runtime_error("no numeric values");
    if (kind == "bar") ymin = std::min(0.0, ymin);
    if (ymax - ymin < 1e-12) { ymax += 1.0; ymin -= kind == "bar" ? 0.0 : 1.0; }
    const double ystep = nice_step(ymax - ymin, 6);
    const double y0 = std::floor(ymin / ystep) * ystep, y1 = std::ceil(ymax / ystep) * ystep;

    std::vector<double> xs(nr);
    double xmin = 0, xmax = 1, xstep = 1;
    if (kind != "bar") {
      for (size_t i = 0; i < nr; ++i) xs[i] = std::stod(t.x[i]);
      xmin = *std::min_element(xs.begin(), xs.end());
      xmax = *std::max_element(xs.begin(), xs.end());
      if (xmax - xmin < 1e-12) { xmax += 1.0; xmin -= 1.0; }
      xstep = nice_step(xmax - xmin, 8);
      xmin = std::floor(xmin / xstep) * xstep;
      xmax = std::ceil(xmax / xstep) * xstep;
    }

    // layout
    size_t longest = 0;  // legend width follows the longest series name (~7 px per character)
    for (size_t k = 1; k < t.header.size(); ++k) longest = std::max(longest, t.header[k].size());
    const double R = std::max(180.0, 40.0 + 7.0 * static_cast<double>(longest));
    const double W = 680 + R, H = caption.empty() ? 480 : 510, L = 80, T = 50, B = 70;
    const double pw = W - L - R, ph = 480 - T - B;
    auto px = [&](double x) { return L + (x - xmin) / (xmax - xmin) * pw; };
    auto py = [&](double y) { return T + ph - (y - y0) / (y1 - y0) * ph; };

    std::ostringstream s;
    s << "<svg xmlns='http://www.w3.org/2000/svg' width='" << W << "' height='" << H << "' viewBox='0 0 " << W << " "
      << H << "' font-family='Helvetica, Arial, sans-serif' font-size='13'>\n";
    s << "<rect width='100%' height='100%' fill='#ffffff'/>\n";
    s << "<text x='" << L << "' y='28' font-size='16' font-weight='bold'>" << esc(title) << "</text>\n";
    // grid + y ticks
    const int ny = static_cast<int>(std::lround((y1 - y0) / ystep));
    for (int i = 0; i <= ny; ++i) {  // integer ticks: no float accumulation
      const double v = y0 + static_cast<double>(i) * ystep;
      s << "<line x1='" << L << "' x2='" << L + pw << "' y1='" << py(v) << "' y2='" << py(v)
        << "' stroke='#e5e5e5'/>\n";
      s << "<text x='" << L - 8 << "' y='" << py(v) + 4 << "' text-anchor='end' fill='#333'>" << num(v, ystep)
        << "</text>\n";
    }
    // x ticks
    if (kind == "bar") {
      const double gw = pw / static_cast<double>(nr);
      for (size_t i = 0; i < nr; ++i) {
        s << "<text x='" << L + gw * (static_cast<double>(i) + 0.5) << "' y='" << T + ph + 20
          << "' text-anchor='middle' fill='#333'>" << esc(t.x[i]) << "</text>\n";
      }
    } else {
      const int nx = static_cast<int>(std::lround((xmax - xmin) / xstep));
      for (int i = 0; i <= nx; ++i) {
        const double v = xmin + static_cast<double>(i) * xstep;
        s << "<line x1='" << px(v) << "' x2='" << px(v) << "' y1='" << T + ph << "' y2='" << T + ph + 5
          << "' stroke='#333'/>\n";
        s << "<text x='" << px(v) << "' y='" << T + ph + 20 << "' text-anchor='middle' fill='#333'>"
          << num(v, xstep) << "</text>\n";
      }
    }
    s << "<rect x='" << L << "' y='" << T << "' width='" << pw << "' height='" << ph
      << "' fill='none' stroke='#333'/>\n";
    s << "<text x='" << L + pw / 2 << "' y='" << T + ph + 48 << "' text-anchor='middle'>" << esc(xl) << "</text>\n";
    s << "<text transform='translate(22," << T + ph / 2 << ") rotate(-90)' text-anchor='middle'>" << esc(yl)
      << "</text>\n";

    // series
    for (size_t k = 0; k < ns; ++k) {
      const char * c = kColors[k % 8];
      if (kind == "bar") {
        const double gw = pw / static_cast<double>(nr), bw = gw * 0.8 / static_cast<double>(ns);
        for (size_t i = 0; i < nr; ++i) {
          const double v = t.y[k][i];
          if (std::isnan(v)) continue;
          const double x = L + gw * static_cast<double>(i) + gw * 0.1 + bw * static_cast<double>(k);
          const double top = py(std::max(v, 0.0)), base = py(std::min(v, 0.0));
          s << "<rect x='" << x << "' y='" << top << "' width='" << bw * 0.92 << "' height='"
            << std::max(0.5, base - top) << "' fill='" << c << "'><title>" << esc(t.header[k + 1]) << " "
            << esc(t.x[i]) << ": " << v << "</title></rect>\n";
        }
      } else {
        std::string path;
        for (size_t i = 0; i < nr; ++i) {
          const double v = t.y[k][i];
          if (std::isnan(v)) continue;
          char b[64];
          std::snprintf(b, sizeof(b), "%s%.1f,%.1f ", path.empty() ? "M" : "L", px(xs[i]), py(v));
          path += b;
          s << "<circle cx='" << px(xs[i]) << "' cy='" << py(v) << "' r='3.5' fill='" << c << "'><title>"
            << esc(t.header[k + 1]) << " (" << esc(t.x[i]) << ", " << v << ")</title></circle>\n";
        }
        if (kind == "line" && !path.empty()) {
          s << "<path d='" << path << "' fill='none' stroke='" << c << "' stroke-width='2'/>\n";
        }
      }
      // legend
      const double ly = T + 10 + 22 * static_cast<double>(k);
      s << "<rect x='" << L + pw + 16 << "' y='" << ly << "' width='14' height='14' fill='" << c << "'/>\n";
      s << "<text x='" << L + pw + 36 << "' y='" << ly + 12 << "'>" << esc(t.header[k + 1]) << "</text>\n";
    }
    if (!caption.empty()) {
      s << "<text x='" << L << "' y='" << H - 14 << "' font-size='11' fill='#555'>" << esc(caption) << "</text>\n";
    }
    s << "</svg>\n";
    std::ofstream f(out);
    if (!f) throw std::runtime_error("cannot write " + out);
    f << s.str();
    std::cout << out << ": " << ns << " series, " << nr << " rows\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "kr3_plot: " << e.what() << "\n";
    return 1;
  }
}
