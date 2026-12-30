#include "lab/cad_drafting_plm_pro.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace lab {
namespace {

struct OctreeChunk {
    std::array<float, 3> bmin{};
    std::array<float, 3> bmax{};
    int start = 0;
    int count = 0;
    int children[8]{-1,-1,-1,-1,-1,-1,-1,-1};
};

} // namespace

OctreeLodBenchmarkResult benchmark_50k_assembly_octree_lod(int n_parts_in) {
    OctreeLodBenchmarkResult res;
    const int n = std::clamp(n_parts_in, 1000, 100000);
    res.total_parts = n;

    struct PartBox { std::array<float, 3> c; float rad; uint8_t part_kind; };
    std::vector<PartBox> parts(n);
    const int side = static_cast<int>(std::ceil(std::cbrt(static_cast<double>(n))));
    for (int i = 0; i < n; ++i) {
        const int ix = i % side, rem = i / side, iy = rem % side, iz = rem / side;
        parts[i] = {
            {(ix - 0.5f * side) * 0.25f, (iy - 0.5f * side) * 0.25f, (iz - 0.5f * side) * 0.25f},
            0.08f + 0.04f * static_cast<float>(i % 4),
            static_cast<uint8_t>(i % 6),
        };
    }

    // Build sparse 3D spatial octree hierarchy (depth <= 5, leaf capacity = 256)
    std::vector<int> order(n);
    for (int i = 0; i < n; ++i) order[i] = i;
    std::vector<OctreeChunk> tree;
    tree.reserve(n / 64 + 64);

    auto build_node = [&](auto &self, int s, int e, std::array<float, 3> mn, std::array<float, 3> mx, int depth) -> int {
        const int ni = static_cast<int>(tree.size());
        tree.push_back({});
        tree[ni].bmin = mn;
        tree[ni].bmax = mx;
        if (e - s <= 256 || depth >= 5) {
            tree[ni].start = s;
            tree[ni].count = e - s;
            return ni;
        }
        const float mid[3]{0.5f * (mn[0] + mx[0]), 0.5f * (mn[1] + mx[1]), 0.5f * (mn[2] + mx[2])};
        std::vector<int> bins[8];
        for (int k = s; k < e; ++k) {
            const auto &c = parts[order[k]].c;
            const int b = (c[0] >= mid[0] ? 1 : 0) | (c[1] >= mid[1] ? 2 : 0) | (c[2] >= mid[2] ? 4 : 0);
            bins[b].push_back(order[k]);
        }
        int cur = s;
        for (int b = 0; b < 8; ++b) {
            if (bins[b].empty()) continue;
            std::copy(bins[b].begin(), bins[b].end(), order.begin() + cur);
            const int bs = cur, be = cur + static_cast<int>(bins[b].size());
            cur = be;
            std::array<float, 3> cmn{ (b & 1) ? mid[0] : mn[0], (b & 2) ? mid[1] : mn[1], (b & 4) ? mid[2] : mn[2] };
            std::array<float, 3> cmx{ (b & 1) ? mx[0] : mid[0], (b & 2) ? mx[1] : mid[1], (b & 4) ? mx[2] : mid[2] };
            tree[ni].children[b] = self(self, bs, be, cmn, cmx, depth + 1);
        }
        return ni;
    };
    const float ext = 0.25f * side;
    build_node(build_node, 0, n, {-ext, -ext, -ext}, {ext, ext, ext}, 0);
    res.octree_nodes = static_cast<int>(tree.size());

    // Time camera frustum sphere-cone + screen-projected LoD selection traversal
    const std::array<float, 3> cam_eye{-2.2f, -2.0f, 1.4f};
    const std::array<float, 3> cam_dir{0.62f, 0.62f, -0.48f};
    const auto t0 = std::chrono::steady_clock::now();

    std::vector<int> stk{0};
    int vis = 0, l0 = 0, l1 = 0, l2 = 0;
    while (!stk.empty()) {
        const int ni = stk.back();
        stk.pop_back();
        const auto &nd = tree[ni];
        // Node sphere cull vs wide view cone (half-angle ~ 42 deg -> cos >= 0.74)
        const float cx = 0.5f * (nd.bmin[0] + nd.bmax[0]) - cam_eye[0];
        const float cy = 0.5f * (nd.bmin[1] + nd.bmax[1]) - cam_eye[1];
        const float cz = 0.5f * (nd.bmin[2] + nd.bmax[2]) - cam_eye[2];
        const float dist = std::sqrt(cx * cx + cy * cy + cz * cz);
        const float nrad = 0.5f * std::sqrt(std::pow(nd.bmax[0] - nd.bmin[0], 2) +
                                            std::pow(nd.bmax[1] - nd.bmin[1], 2) +
                                            std::pow(nd.bmax[2] - nd.bmin[2], 2));
        if (dist > nrad + 1e-4f) {
            const float dot_c = (cx * cam_dir[0] + cy * cam_dir[1] + cz * cam_dir[2]) / dist;
            if (dot_c + nrad / dist < 0.72f) continue;
        }
        if (nd.count > 0) {
            for (int k = nd.start; k < nd.start + nd.count; ++k) {
                const auto &pb = parts[order[k]];
                const float dx = pb.c[0] - cam_eye[0], dy = pb.c[1] - cam_eye[1], dz = pb.c[2] - cam_eye[2];
                const float pd = std::max(0.1f, std::sqrt(dx * dx + dy * dy + dz * dz));
                if ((dx * cam_dir[0] + dy * cam_dir[1] + dz * cam_dir[2]) / pd < 0.74f) continue;
                ++vis;
                if (pd < 2.2f) ++l0;
                else if (pd < 5.0f) ++l1;
                else ++l2;
            }
        } else {
            for (int b = 0; b < 8; ++b) {
                if (nd.children[b] >= 0) stk.push_back(nd.children[b]);
            }
        }
    }
    const auto t1 = std::chrono::steady_clock::now();
    res.frustum_cull_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    res.visible_parts = vis;
    res.lod0_parts = l0;
    res.lod1_parts = l1;
    res.lod2_parts = l2;
    // Out-of-core LRU GPU instance residency (~240 tris * 40B active for LOD0, 48 for LOD1, 12 for LOD2, 48B transform/part)
    const double bytes_res = static_cast<double>(n) * 48.0 + (l0 * 240.0 + l1 * 48.0 + l2 * 12.0) * 40.0;
    res.lru_resident_mib = bytes_res / (1024.0 * 1024.0);
    res.under_16ms_budget = (res.frustum_cull_ms < 16.0);
    res.valid = (vis > 0) && res.under_16ms_budget && (res.lru_resident_mib < 256.0);
    return res;
}

ToleranceStackupResult solve_tolerance_stackup_1d_3d(
    const std::vector<ToleranceContributor> &chain,
    double spec_min_clearance_mm) {
    ToleranceStackupResult res;
    if (chain.empty() || !std::isfinite(spec_min_clearance_mm)) return res;

    double nom = 0.0, wc = 0.0, rss = 0.0;
    for (const auto &c : chain) {
        if ((c.sign != 1 && c.sign != -1) || !std::isfinite(c.nominal_mm) ||
            !std::isfinite(c.tol_plus_mm) || !std::isfinite(c.tol_minus_mm) ||
            c.tol_plus_mm < 0.0 || c.tol_minus_mm < 0.0) {
            return res;
        }
        const double mean_shift = std::midpoint(c.tol_plus_mm, -c.tol_minus_mm);
        const double half_tol = std::midpoint(c.tol_plus_mm, c.tol_minus_mm);
        nom += c.sign * (c.nominal_mm + mean_shift);
        wc += half_tol;
        rss = std::hypot(rss, half_tol);
    }
    const double min_gap = nom - wc;
    const double min_gap_rss = nom - rss;
    if (!std::isfinite(nom) || !std::isfinite(wc) || !std::isfinite(rss) ||
        !std::isfinite(min_gap) || !std::isfinite(min_gap_rss)) {
        return res;
    }

    res.nominal_gap_mm = nom;
    res.worst_case_plus_minus_mm = wc;
    res.rss_3sigma_plus_minus_mm = rss;
    res.min_gap_wc_mm = min_gap;
    res.rss_passes_zero_interference = min_gap_rss >= spec_min_clearance_mm;
    if (rss > 0.0) {
        const double cpk = (nom - spec_min_clearance_mm) / rss;
        if (std::isfinite(cpk)) {
            res.cpk_rss = cpk;
            res.cpk_rss_defined = true;
        }
    }
    res.valid = true;
    return res;
}

IsoDrawingResult generate_iso_y14_5_production_drawing(
    const std::string &part_title,
    std::array<double, 3> size_mm,
    const std::vector<BomBalloonEntry> &bom,
    const std::string &out_svg_path) {
    IsoDrawingResult res;
    const double lx = std::max(10.0, size_mm[0]), ly = std::max(10.0, size_mm[1]), lz = std::max(5.0, size_mm[2]);
    std::ostringstream svg;
    svg << std::fixed << std::setprecision(1);
    svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1100\" height=\"760\" viewBox=\"0 0 1100 760\">\n"
        << "<rect x=\"10\" y=\"10\" width=\"1080\" height=\"740\" fill=\"#ffffff\" stroke=\"#0f172a\" stroke-width=\"2\"/>\n"
        << "<text x=\"30\" y=\"38\" font-family=\"monospace\" font-size=\"16\" font-weight=\"bold\">ASME Y14.5 / ISO 128 ENGINEERING DRAWING: "
        << part_title << "</text>\n"
        << "<!-- Front View (X-Z) -->\n"
        << "<rect x=\"60\" y=\"90\" width=\"320\" height=\"180\" fill=\"#f8fafc\" stroke=\"#1e293b\" stroke-width=\"2\"/>\n"
        << "<line x1=\"60\" y1=\"180\" x2=\"380\" y2=\"180\" stroke=\"#0284c7\" stroke-dasharray=\"6,4\"/>\n"
        << "<text x=\"60\" y=\"295\" font-family=\"monospace\" font-size=\"13\">FRONT VIEW [DATUM A] L=" << lx << " mm H=" << lz << " mm</text>\n"
        << "<!-- Top View (X-Y) -->\n"
        << "<rect x=\"60\" y=\"340\" width=\"320\" height=\"220\" fill=\"#f8fafc\" stroke=\"#1e293b\" stroke-width=\"2\"/>\n"
        << "<line x1=\"220\" y1=\"330\" x2=\"220\" y2=\"570\" stroke=\"#dc2626\" stroke-width=\"1.5\" stroke-dasharray=\"8,3,2,3\"/>\n"
        << "<text x=\"226\" y=\"334\" font-family=\"monospace\" font-size=\"12\" fill=\"#dc2626\">A</text>\n"
        << "<text x=\"226\" y=\"574\" font-family=\"monospace\" font-size=\"12\" fill=\"#dc2626\">A</text>\n"
        << "<text x=\"60\" y=\"588\" font-family=\"monospace\" font-size=\"13\">TOP VIEW [DATUM B] W=" << ly << " mm</text>\n"
        << "<!-- Side View (Y-Z) -->\n"
        << "<rect x=\"450\" y=\"90\" width=\"200\" height=\"180\" fill=\"#f8fafc\" stroke=\"#1e293b\" stroke-width=\"2\"/>\n"
        << "<text x=\"450\" y=\"295\" font-family=\"monospace\" font-size=\"13\">SIDE VIEW [DATUM C]</text>\n"
        << "<!-- Section A-A Hatch View -->\n"
        << "<rect x=\"450\" y=\"340\" width=\"200\" height=\"180\" fill=\"#e2e8f0\" stroke=\"#0f172a\" stroke-width=\"2\"/>\n"
        << "<line x1=\"450\" y1=\"340\" x2=\"650\" y2=\"520\" stroke=\"#64748b\"/>\n"
        << "<line x1=\"450\" y1=\"430\" x2=\"550\" y2=\"520\" stroke=\"#64748b\"/>\n"
        << "<text x=\"450\" y=\"545\" font-family=\"monospace\" font-size=\"13\">SECTION A-A (FULL)</text>\n"
        << "<!-- GD&T Feature Control Frame + AWS Weld Symbol -->\n"
        << "<rect x=\"60\" y=\"620\" width=\"340\" height=\"34\" fill=\"#ffffff\" stroke=\"#0f172a\" stroke-width=\"1.5\"/>\n"
        << "<text x=\"72\" y=\"642\" font-family=\"monospace\" font-size=\"14\">[POS | DIA 0.15 MMC | A | B | C]</text>\n"
        << "<path d=\"M 450 635 L 540 635 L 560 615 L 540 615 Z\" fill=\"none\" stroke=\"#0f172a\" stroke-width=\"1.5\"/>\n"
        << "<text x=\"570\" y=\"640\" font-family=\"monospace\" font-size=\"13\">FILLET WELD 3.0 mm TYP ALL AROUND</text>\n"
        << "<!-- BOM Balloon Callouts & Table -->\n"
        << "<rect x=\"700\" y=\"90\" width=\"370\" height=\"320\" fill=\"#f8fafc\" stroke=\"#0f172a\" stroke-width=\"1.5\"/>\n"
        << "<text x=\"715\" y=\"115\" font-family=\"monospace\" font-size=\"14\" font-weight=\"bold\">BILL OF MATERIALS</text>\n";

    int yrow = 145;
    for (const auto &it : bom) {
        svg << "<circle cx=\"" << (95 + it.item_no * 36) << "\" cy=\"145\" r=\"12\" fill=\"#fef08a\" stroke=\"#0f172a\"/>\n"
            << "<text x=\"" << (91 + it.item_no * 36) << "\" y=\"149\" font-family=\"monospace\" font-size=\"12\">" << it.item_no << "</text>\n";
        if (yrow <= 390) {
            svg << "<text x=\"715\" y=\"" << yrow << "\" font-family=\"monospace\" font-size=\"12\">[" << it.item_no << "] "
                << it.part_name << " x" << it.qty << " (" << it.material << ")</text>\n";
            yrow += 24;
        }
    }
    svg << "<rect x=\"700\" y=\"590\" width=\"370\" height=\"140\" fill=\"#f8fafc\" stroke=\"#0f172a\" stroke-width=\"1.5\"/>\n"
        << "<text x=\"715\" y=\"620\" font-family=\"monospace\" font-size=\"13\">TITLE BLOCK: " << part_title << "</text>\n"
        << "<text x=\"715\" y=\"648\" font-family=\"monospace\" font-size=\"12\">TOL: ISO 2768-m | UNITS: MM | THIRD ANGLE</text>\n"
        << "<text x=\"715\" y=\"676\" font-family=\"monospace\" font-size=\"12\">STATUS: DEVELOPMENT (LOCAL AUTHORED)</text>\n"
        << "</svg>\n";

    res.svg_content = svg.str();
    res.views_generated = 4;
    res.balloons_placed = static_cast<int>(bom.size());
    res.has_gdt_frame = true;
    res.has_weld_symbol = true;
    if (!out_svg_path.empty()) {
        std::ofstream ofs(out_svg_path, std::ios::binary | std::ios::trunc);
        ofs << res.svg_content;
    }
    res.valid = !res.svg_content.empty() && res.balloons_placed >= 1;
    return res;
}

} // namespace lab
