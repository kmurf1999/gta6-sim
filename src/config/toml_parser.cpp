#include "config/toml_parser.hpp"

#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace gta6sim::config {

namespace {

class Cursor {
public:
    Cursor(std::string_view src, std::string_view name) noexcept
        : src_(src), name_(name) {}

    [[nodiscard]] bool eof() const noexcept { return pos_ >= src_.size(); }
    [[nodiscard]] char peek() const noexcept { return eof() ? '\0' : src_[pos_]; }
    [[nodiscard]] std::size_t line() const noexcept { return line_; }

    char advance() noexcept {
        if (eof()) {
            return '\0';
        }
        const char c = src_[pos_++];
        if (c == '\n') {
            ++line_;
        }
        return c;
    }

    void skip_hspace() noexcept {
        while (!eof()) {
            const char c = peek();
            if (c == ' ' || c == '\t' || c == '\r') {
                advance();
            } else {
                break;
            }
        }
    }

    void skip_comment_if_any() noexcept {
        if (peek() == '#') {
            while (!eof() && peek() != '\n') {
                advance();
            }
        }
    }

    void skip_ws_and_comments() noexcept {
        while (!eof()) {
            const char c = peek();
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                advance();
            } else if (c == '#') {
                skip_comment_if_any();
            } else {
                break;
            }
        }
    }

    bool error(std::string& err, std::string_view msg) const {
        std::ostringstream oss;
        oss << name_ << ':' << line_ << ": " << msg;
        err = oss.str();
        return false;
    }

private:
    std::string_view src_;
    std::string_view name_;
    std::size_t pos_ = 0;
    std::size_t line_ = 1;
};

[[nodiscard]] bool is_key_char(char c) noexcept {
    const unsigned char uc = static_cast<unsigned char>(c);
    return std::isalnum(uc) != 0 || c == '_' || c == '-';
}

[[nodiscard]] std::string strip_underscores(std::string_view token) {
    std::string out;
    out.reserve(token.size());
    for (const char c : token) {
        if (c != '_') {
            out.push_back(c);
        }
    }
    return out;
}

bool parse_string_literal(Cursor& cur, char quote, std::string& out, std::string& err) {
    out.clear();
    const std::size_t start_line = cur.line();
    cur.advance(); // opening quote
    while (!cur.eof()) {
        const char c = cur.advance();
        if (c == quote) {
            return true;
        }
        if (c == '\n') {
            std::ostringstream oss;
            oss << "unclosed string literal started on line " << start_line;
            return cur.error(err, oss.str());
        }
        if (quote == '"' && c == '\\') {
            if (cur.eof()) {
                return cur.error(err, "unterminated escape sequence in string");
            }
            const char esc = cur.advance();
            switch (esc) {
            case '"':
                out.push_back('"');
                break;
            case '\\':
                out.push_back('\\');
                break;
            case 'n':
                out.push_back('\n');
                break;
            case 't':
                out.push_back('\t');
                break;
            case 'r':
                out.push_back('\r');
                break;
            default:
                return cur.error(err, std::string("unsupported escape sequence '\\") + esc + "'");
            }
        } else {
            out.push_back(c);
        }
    }
    return cur.error(err, "unclosed string literal at end of input");
}

bool parse_scalar_token(Cursor& cur, TomlValue& out, std::string& err) {
    std::string tok;
    while (!cur.eof()) {
        const char c = cur.peek();
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '#' || c == ',' || c == ']') {
            break;
        }
        tok.push_back(cur.advance());
    }

    if (tok.empty()) {
        return cur.error(err, "expected value");
    }

    if (tok == "true") {
        out = true;
        return true;
    }
    if (tok == "false") {
        out = false;
        return true;
    }

    // Hex integer: 0x... (disallow underscores adjacent or empty digits)
    if (tok.size() >= 2 && tok[0] == '0' && (tok[1] == 'x' || tok[1] == 'X')) {
        const std::string clean = strip_underscores(std::string_view(tok).substr(2));
        if (clean.empty()) {
            return cur.error(err, "invalid hex integer literal");
        }
        std::uint64_t uval = 0;
        const char* begin = clean.data();
        const char* end = begin + clean.size();
        const auto [ptr, ec] = std::from_chars(begin, end, uval, 16);
        if (ec != std::errc{} || ptr != end) {
            return cur.error(err, "invalid hex integer literal: " + tok);
        }
        out = static_cast<std::int64_t>(uval);
        return true;
    }

    const std::string clean = strip_underscores(tok);
    if (clean.empty()) {
        return cur.error(err, "invalid numeric literal");
    }

    const bool looks_float = (clean.find('.') != std::string::npos) ||
                             (clean.find('e') != std::string::npos) ||
                             (clean.find('E') != std::string::npos);

    if (looks_float) {
        char* end_ptr = nullptr;
        const double dval = std::strtod(clean.c_str(), &end_ptr);
        if (end_ptr == clean.c_str() || *end_ptr != '\0' || !std::isfinite(dval)) {
            return cur.error(err, "invalid floating-point literal: " + tok);
        }
        out = dval;
        return true;
    }

    std::int64_t ival = 0;
    const char* begin = clean.data();
    const char* end = begin + clean.size();
    const auto [ptr, ec] = std::from_chars(begin, end, ival, 10);
    if (ec != std::errc{} || ptr != end) {
        return cur.error(err, "invalid token: " + tok);
    }
    out = ival;
    return true;
}

bool parse_number_for_array(Cursor& cur, double& out, std::string& err) {
    TomlValue val;
    if (!parse_scalar_token(cur, val, err)) {
        return false;
    }
    if (const auto* d = std::get_if<double>(&val)) {
        out = *d;
        return true;
    }
    if (const auto* i = std::get_if<std::int64_t>(&val)) {
        out = static_cast<double>(*i);
        return true;
    }
    return cur.error(err, "expected numeric element inside array");
}

bool parse_array_literal(Cursor& cur, TomlValue& out, std::string& err) {
    cur.advance(); // '['
    cur.skip_ws_and_comments();

    if (cur.peek() == ']') {
        cur.advance();
        out = TomlArray1D{};
        return true;
    }

    if (cur.peek() == '[') {
        TomlArray2D arr2d;
        while (!cur.eof()) {
            cur.skip_ws_and_comments();
            if (cur.peek() == ']') {
                cur.advance();
                out = std::move(arr2d);
                return true;
            }
            if (cur.peek() != '[') {
                return cur.error(err, "expected '[' for 2D array pair");
            }
            cur.advance(); // inner '['
            cur.skip_ws_and_comments();

            double x = 0.0;
            if (!parse_number_for_array(cur, x, err)) {
                return false;
            }
            cur.skip_ws_and_comments();
            if (cur.peek() != ',') {
                return cur.error(err, "expected ',' between pair elements");
            }
            cur.advance();
            cur.skip_ws_and_comments();

            double y = 0.0;
            if (!parse_number_for_array(cur, y, err)) {
                return false;
            }
            cur.skip_ws_and_comments();
            if (cur.peek() == ',') {
                cur.advance();
                cur.skip_ws_and_comments();
            }
            if (cur.peek() != ']') {
                return cur.error(err, "expected ']' closing 2D pair");
            }
            cur.advance();
            arr2d.emplace_back(x, y);

            cur.skip_ws_and_comments();
            if (cur.peek() == ',') {
                cur.advance();
                cur.skip_ws_and_comments();
                continue;
            }
            if (cur.peek() == ']') {
                cur.advance();
                out = std::move(arr2d);
                return true;
            }
            return cur.error(err, "expected ',' or ']' after 2D array pair");
        }
        return cur.error(err, "unterminated 2D array");
    }

    TomlArray1D arr1d;
    while (!cur.eof()) {
        cur.skip_ws_and_comments();
        if (cur.peek() == ']') {
            cur.advance();
            out = std::move(arr1d);
            return true;
        }
        double elem = 0.0;
        if (!parse_number_for_array(cur, elem, err)) {
            return false;
        }
        arr1d.push_back(elem);

        cur.skip_ws_and_comments();
        if (cur.peek() == ',') {
            cur.advance();
            cur.skip_ws_and_comments();
            continue;
        }
        if (cur.peek() == ']') {
            cur.advance();
            out = std::move(arr1d);
            return true;
        }
        return cur.error(err, "expected ',' or ']' after array element");
    }
    return cur.error(err, "unterminated array");
}

bool parse_section_header(Cursor& cur, std::string& section_out, std::string& err) {
    cur.advance(); // '['
    cur.skip_hspace();

    std::string sec;
    bool expect_ident = true;
    while (!cur.eof()) {
        const char c = cur.peek();
        if (c == ']') {
            break;
        }
        if (c == '\n' || c == '#') {
            return cur.error(err, "unterminated section header");
        }
        if (c == ' ' || c == '\t') {
            cur.skip_hspace();
            if (cur.peek() == '.') {
                if (expect_ident) {
                    return cur.error(err, "unexpected '.' in section header");
                }
                sec.push_back(cur.advance());
                cur.skip_hspace();
                expect_ident = true;
                continue;
            }
            if (cur.peek() != ']') {
                return cur.error(err, "unexpected token in section header");
            }
            break;
        }
        if (c == '.') {
            if (expect_ident) {
                return cur.error(err, "unexpected '.' in section header");
            }
            sec.push_back(cur.advance());
            cur.skip_hspace();
            expect_ident = true;
            continue;
        }
        if (!is_key_char(c)) {
            return cur.error(err, "invalid character in section name");
        }
        sec.push_back(cur.advance());
        expect_ident = false;
    }

    if (cur.peek() != ']' || sec.empty() || expect_ident) {
        return cur.error(err, "invalid section header");
    }
    cur.advance(); // ']'
    cur.skip_hspace();
    cur.skip_comment_if_any();
    if (!cur.eof() && cur.peek() != '\n') {
        return cur.error(err, "unexpected trailing characters after section header");
    }
    if (cur.peek() == '\n') {
        cur.advance();
    }

    section_out = std::move(sec);
    return true;
}

bool parse_key(Cursor& cur, std::string& key_out, std::string& err) {
    key_out.clear();
    bool expect_ident = true;
    while (!cur.eof()) {
        const char c = cur.peek();
        if (is_key_char(c)) {
            key_out.push_back(cur.advance());
            expect_ident = false;
        } else if (c == '.') {
            if (expect_ident) {
                return cur.error(err, "unexpected '.' in key");
            }
            key_out.push_back(cur.advance());
            expect_ident = true;
        } else {
            break;
        }
    }
    if (key_out.empty() || expect_ident) {
        return cur.error(err, "invalid key");
    }
    return true;
}

} // namespace

void TomlDocument::merge_from(const TomlDocument& overlay) {
    for (const auto& [k, v] : overlay.entries) {
        entries.insert_or_assign(k, v);
    }
}

const TomlEntry* TomlDocument::find(std::string_view key) const noexcept {
    const auto it = entries.find(key);
    return (it != entries.end()) ? &it->second : nullptr;
}

bool TomlDocument::get_bool(std::string_view key, bool& out) const noexcept {
    const auto* e = find(key);
    if (e == nullptr) {
        return false;
    }
    if (const auto* b = std::get_if<bool>(&e->value)) {
        out = *b;
        return true;
    }
    return false;
}

bool TomlDocument::get_int(std::string_view key, std::int64_t& out) const noexcept {
    const auto* e = find(key);
    if (e == nullptr) {
        return false;
    }
    if (const auto* i = std::get_if<std::int64_t>(&e->value)) {
        out = *i;
        return true;
    }
    return false;
}

bool TomlDocument::get_number(std::string_view key, double& out) const noexcept {
    const auto* e = find(key);
    if (e == nullptr) {
        return false;
    }
    if (const auto* d = std::get_if<double>(&e->value)) {
        out = *d;
        return true;
    }
    if (const auto* i = std::get_if<std::int64_t>(&e->value)) {
        out = static_cast<double>(*i);
        return true;
    }
    return false;
}

bool TomlDocument::get_string(std::string_view key, std::string& out) const {
    const auto* e = find(key);
    if (e == nullptr) {
        return false;
    }
    if (const auto* s = std::get_if<std::string>(&e->value)) {
        out = *s;
        return true;
    }
    return false;
}

bool TomlDocument::get_array1d(std::string_view key, TomlArray1D& out) const {
    const auto* e = find(key);
    if (e == nullptr) {
        return false;
    }
    if (const auto* a = std::get_if<TomlArray1D>(&e->value)) {
        out = *a;
        return true;
    }
    return false;
}

bool TomlDocument::get_array2d(std::string_view key, TomlArray2D& out) const {
    const auto* e = find(key);
    if (e == nullptr) {
        return false;
    }
    if (const auto* a = std::get_if<TomlArray2D>(&e->value)) {
        out = *a;
        return true;
    }
    return false;
}

bool parse_toml_string(std::string_view text,
                       TomlDocument& out,
                       std::string& err,
                       std::string_view source_name) {
    out.entries.clear();
    err.clear();

    Cursor cur(text, source_name);
    std::string current_section;

    while (true) {
        cur.skip_ws_and_comments();
        if (cur.eof()) {
            return true;
        }

        if (cur.peek() == '[') {
            if (!parse_section_header(cur, current_section, err)) {
                return false;
            }
            continue;
        }

        const std::size_t key_line = cur.line();
        std::string key;
        if (!parse_key(cur, key, err)) {
            return false;
        }

        cur.skip_hspace();
        if (cur.peek() != '=') {
            return cur.error(err, "expected '=' after key '" + key + "'");
        }
        cur.advance();
        cur.skip_hspace();

        TomlValue val;
        const char next = cur.peek();
        if (next == '"' || next == '\'') {
            std::string s;
            if (!parse_string_literal(cur, next, s, err)) {
                return false;
            }
            val = std::move(s);
        } else if (next == '[') {
            if (!parse_array_literal(cur, val, err)) {
                return false;
            }
        } else if (next == '\n' || next == '#' || cur.eof()) {
            return cur.error(err, "missing value for key '" + key + "'");
        } else {
            if (!parse_scalar_token(cur, val, err)) {
                return false;
            }
        }

        cur.skip_hspace();
        cur.skip_comment_if_any();
        if (!cur.eof() && cur.peek() != '\n') {
            return cur.error(err, "unexpected trailing characters on line");
        }
        if (cur.peek() == '\n') {
            cur.advance();
        }

        const std::string full_key =
            current_section.empty() ? key : (current_section + "." + key);
        out.entries.insert_or_assign(full_key, TomlEntry{std::move(val), key_line});
    }
}

bool parse_toml_file(const std::filesystem::path& path,
                     TomlDocument& out,
                     std::string& err) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) {
        err = "failed to open TOML file: " + path.string();
        return false;
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return parse_toml_string(oss.str(), out, err, path.string());
}

} // namespace gta6sim::config
