#include "ffb_core/wheelcheck_lut.hpp"

#include <charconv>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace gta6sim::ffb {

namespace {

std::string_view trim_view(std::string_view sv) noexcept {
    while (!sv.empty()) {
        const char ch = sv.front();
        if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n') {
            sv.remove_prefix(1);
        } else {
            break;
        }
    }
    while (!sv.empty()) {
        const char ch = sv.back();
        if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n') {
            sv.remove_suffix(1);
        } else {
            break;
        }
    }
    return sv;
}

std::string_view strip_comment(std::string_view sv) noexcept {
    const std::size_t hash_pos = sv.find('#');
    const std::size_t slash_pos = sv.find("//");
    std::size_t cut = std::string_view::npos;
    if (hash_pos != std::string_view::npos) {
        cut = hash_pos;
    }
    if (slash_pos != std::string_view::npos && (cut == std::string_view::npos || slash_pos < cut)) {
        cut = slash_pos;
    }
    if (cut != std::string_view::npos) {
        sv = sv.substr(0, cut);
    }
    return trim_view(sv);
}

bool parse_strict_float(std::string_view token, float& out) noexcept {
    token = trim_view(token);
    if (token.empty()) {
        return false;
    }
    // Locale-independent std::from_chars rejects hex floats (0x...) and trailing junk.
    float val = 0.0f;
    const char* begin = token.data();
    const char* end = token.data() + token.size();
    const auto [ptr, ec] = std::from_chars(begin, end, val, std::chars_format::general);
    if (ec != std::errc{} || ptr != end || !std::isfinite(val)) {
        return false;
    }
    out = val;
    return true;
}

} // namespace

bool parse_wheelcheck_lut(std::istream& in, config::Curve2D<32>& out_lut, std::string& err) {
    err.clear();
    out_lut = config::Curve2D<32>{};

    std::vector<config::CurvePoint> rows;
    rows.reserve(64);

    std::string line;
    std::size_t line_no = 0;
    bool saw_header = false;

    while (std::getline(in, line)) {
        ++line_no;
        if (line_no == 1 && line.size() >= 3 &&
            static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB &&
            static_cast<unsigned char>(line[2]) == 0xBF) {
            line.erase(0, 3);
        }
        const std::string_view sv = strip_comment(line);
        if (sv.empty()) {
            continue;
        }

        const std::size_t pipe_pos = sv.find('|');
        const std::size_t comma_pos = sv.find(',');
        const bool has_pipe = (pipe_pos != std::string_view::npos);
        const bool has_comma = (comma_pos != std::string_view::npos);
        if (has_pipe && has_comma) {
            err = "LUT line " + std::to_string(line_no) + ": mixed '|' and ',' delimiters";
            return false;
        }

        char delim = '\0';
        std::size_t delim_pos = std::string_view::npos;
        if (has_pipe) {
            delim = '|';
            delim_pos = pipe_pos;
        } else if (has_comma) {
            delim = ',';
            delim_pos = comma_pos;
        }

        if (delim == '\0') {
            err = "LUT line " + std::to_string(line_no) + ": expected '|' or ',' delimiter";
            return false;
        }

        const std::string_view lhs = trim_view(sv.substr(0, delim_pos));
        const std::string_view rhs = trim_view(sv.substr(delim_pos + 1));
        if (rhs.find(delim) != std::string_view::npos) {
            err = "LUT line " + std::to_string(line_no) + ": expected exactly 2 columns";
            return false;
        }

        float x = 0.0f;
        float y = 0.0f;
        const bool ok_x = parse_strict_float(lhs, x);
        const bool ok_y = parse_strict_float(rhs, y);
        if (!ok_x || !ok_y) {
            if (rows.empty() && !saw_header && !lhs.empty() && !rhs.empty()) {
                saw_header = true;
                continue;
            }
            err = "LUT line " + std::to_string(line_no) + ": invalid numeric value";
            return false;
        }

        if (x < 0.0f || x > 1.0f || y < 0.0f || y > 1.0f) {
            err = "LUT line " + std::to_string(line_no) +
                  ": values must be finite and within [0, 1]";
            return false;
        }

        if (!rows.empty() && x < rows.back().x) {
            err = "LUT line " + std::to_string(line_no) +
                  ": input axis must be monotonic non-decreasing";
            return false;
        }

        rows.push_back(config::CurvePoint{x, y});
    }

    if (rows.size() < 2) {
        err = "LUT must contain at least 2 valid data rows";
        return false;
    }

    out_lut.points.fill(config::CurvePoint{});
    if (rows.size() <= 32) {
        for (std::size_t i = 0; i < rows.size(); ++i) {
            out_lut.points[i] = rows[i];
        }
        out_lut.count = static_cast<std::uint8_t>(rows.size());
    } else {
        const std::size_t n = rows.size();
        for (std::size_t k = 0; k < 32; ++k) {
            const std::size_t idx =
                (k == 31)
                    ? (n - 1U)
                    : static_cast<std::size_t>(
                          (static_cast<double>(k) * static_cast<double>(n - 1U)) / 31.0 + 0.5);
            out_lut.points[k] = rows[idx];
        }
        out_lut.count = 32;
    }

    return true;
}

bool load_wheelcheck_lut_csv(const std::filesystem::path& path,
                             config::Curve2D<32>& out_lut,
                             std::string& err) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        err = "failed to open LUT file: " + path.string();
        return false;
    }
    return parse_wheelcheck_lut(ifs, out_lut, err);
}

} // namespace gta6sim::ffb
