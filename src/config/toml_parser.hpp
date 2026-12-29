#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace gta6sim::config {

using TomlArray1D = std::vector<double>;
using TomlArray2D = std::vector<std::pair<double, double>>;
using TomlValue = std::variant<bool, std::int64_t, double, std::string, TomlArray1D, TomlArray2D>;

struct TomlEntry {
    TomlValue value;
    std::size_t line = 0;
};

struct TomlDocument {
    std::map<std::string, TomlEntry, std::less<>> entries;

    void merge_from(const TomlDocument& overlay);

    [[nodiscard]] const TomlEntry* find(std::string_view key) const noexcept;
    [[nodiscard]] bool get_bool(std::string_view key, bool& out) const noexcept;
    [[nodiscard]] bool get_int(std::string_view key, std::int64_t& out) const noexcept;
    [[nodiscard]] bool get_number(std::string_view key, double& out) const noexcept;
    [[nodiscard]] bool get_string(std::string_view key, std::string& out) const;
    [[nodiscard]] bool get_array1d(std::string_view key, TomlArray1D& out) const;
    [[nodiscard]] bool get_array2d(std::string_view key, TomlArray2D& out) const;
};

bool parse_toml_string(std::string_view text,
                       TomlDocument& out,
                       std::string& err,
                       std::string_view source_name = "<memory>");

bool parse_toml_file(const std::filesystem::path& path,
                     TomlDocument& out,
                     std::string& err);

} // namespace gta6sim::config
