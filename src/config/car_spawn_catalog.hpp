#pragma once

#include <cstddef>
#include <cstdint>
#include <iterator>

namespace gta6sim::config {

enum class SpawnCategory : std::uint8_t {
    Super = 0,
    Sports,
    Muscle,
    Classics,
    RallySuv,
    Count,
};

struct SpawnCarDef {
    std::uint64_t model_hash64;
    const char* model_name;
    const char* display_name;
    const char* spec_tag;
    SpawnCategory category;
    bool is_addon = false; // Shown in F5 only when STREAMING::IS_MODEL_IN_CDIMAGE is true
};

inline constexpr const char* kSpawnCategoryNames[5] = {
    "SUPER",
    "SPORTS",
    "MUSCLE",
    "CLASSICS",
    "RALLY & SUV",
};

static_assert(static_cast<std::size_t>(SpawnCategory::Count) == std::size(kSpawnCategoryNames),
              "kSpawnCategoryNames must match SpawnCategory::Count");

// Curated 27-car GTA VI 1.0.2.1 roster (+ conditional add-ons) across 5 categories.
// Every entry has a matching tuned TOML profile at configs/cars/0x<16-hex-lowercase>.toml
// and a 64-bit model hash verified against the 1.0.2.1 vehicle catalog.
inline constexpr SpawnCarDef kSpawnCarCatalog[] = {
    // Category 0 — SUPER (5 stock cars + conditional add-ons, inheriting gt3)
    {0xF061C09618DF81F2ULL, "comet7", "Pfister Comet S2 GT3 RS", "RR Flat-6 RWD", SpawnCategory::Super},
    {0x9132B1FA6B156C7CULL, "emerus", "Progen Emerus", "MR TT-V8 RWD", SpawnCategory::Super},
    {0xFC18EF4CCE88602DULL, "italirsx", "Grotti Itali RSX", "MR Hybrid V8 AWD", SpawnCategory::Super},
    {0xC5DFEB180225A12AULL, "tempesta", "Pegassi Tempesta", "MR NA V10 AWD", SpawnCategory::Super},
    {0x98616824B640027AULL, "thrax", "Truffade Thrax", "MR W16 AWD", SpawnCategory::Super},
    {0x4148BF1BE9A38AE3ULL, "r8", "Audi R8 V10 Performance", "MR NA V10 AWD [Add-On]", SpawnCategory::Super, true},

    // Category 1 — SPORTS (7 stock cars + conditional add-ons, inheriting sports_modern)
    {0xCECE28CC3ED61D3EULL, "spritz", "Benefactor Spritz (MX-5)", "FE 2.0L I4 Roadster", SpawnCategory::Sports},
    {0xEAAF21F38026627DULL, "coquette", "Invetero Coquette", "FE 6.2L V8 RWD", SpawnCategory::Sports},
    {0x321B763D05866BADULL, "cypher", "Ubermacht Cypher", "FE TT-I6 RWD", SpawnCategory::Sports},
    {0x4892BE1F9E76DE37ULL, "banshee", "Bravado Banshee", "8.4L V10 RWD", SpawnCategory::Sports},
    {0x96F79E5E3405B7E9ULL, "coquette4", "Invetero Coquette D10", "MR V8 RWD", SpawnCategory::Sports},
    {0x45F41128D3E3CCE2ULL, "growler", "Pfister Growler", "MR Flat-6 RWD", SpawnCategory::Sports},
    {0xAB50F48174204E80ULL, "carbonizzare", "Grotti Carbonizzare", "FE NA V8 RWD", SpawnCategory::Sports},
    {0x58F3F714FC10A770ULL, "gt63", "Mercedes-AMG GT 63", "FE TT-V8 4MATIC+ [Add-On]", SpawnCategory::Sports, true},

    // Category 2 — MUSCLE (5 cars, inheriting muscle_classic)
    {0x72D7BF7ED381CA0CULL, "dominator9", "Vapid Dominator GT", "FE 5.0L V8 RWD", SpawnCategory::Muscle},
    {0x1E4C5B339626C217ULL, "gauntlet4", "Bravado Gauntlet Hellfire", "FE SC V8 RWD", SpawnCategory::Muscle},
    {0xC9B18CF6B7CCF553ULL, "dominator7", "Vapid Dominator ASP", "FE 4.6 SC V8 RWD", SpawnCategory::Muscle},
    {0x006FB8715D528CAEULL, "buffalo6", "'19 Bravado Buffalo", "FE 6.2L V8 RWD", SpawnCategory::Muscle},
    {0x89A0FB6C8537830EULL, "gauntlet5", "'69 Bravado Gauntlet Custom", "FE 426 V8 RWD", SpawnCategory::Muscle},

    // Category 3 — CLASSICS (5 cars, inheriting sports_modern / muscle_classic)
    {0x4C4015FEB328AF2CULL, "futo", "'85 Karin Futo", "FE AE86 I4 RWD", SpawnCategory::Classics},
    {0xD13C87879EDBAE35ULL, "cometretro", "'88 Pfister Comet", "RR 930 Turbo RWD", SpawnCategory::Classics},
    {0x7BC49229355A3150ULL, "mambagt", "'64 Declasse Mamba GT", "FE 427 V8 RWD", SpawnCategory::Classics},
    {0x4956E53AFB9AE09AULL, "sentinelclassic2", "'85 Ubermacht Sentinel", "FE E30 I4 RWD", SpawnCategory::Classics},
    {0xD3A19CECE719C563ULL, "elegy", "'90 Annis Elegy", "FE RB26 TT AWD", SpawnCategory::Classics},

    // Category 4 — RALLY & SUV (5 cars, inheriting sedan / rally / suv)
    {0xFD47A5EC186F2E11ULL, "vstr", "Albany V-STR", "FE SC V8 Sedan", SpawnCategory::RallySuv},
    {0x17E47FD641C94862ULL, "sultan", "Emperor Sultan", "AWD Turbo Rally", SpawnCategory::RallySuv},
    {0x503D4B6178ED53FFULL, "schafter3", "Benefactor Schafter V12", "FE TT-V12 RWD", SpawnCategory::RallySuv},
    {0xA01897A6CC17886AULL, "toros", "Pegassi Toros", "FE TT-V8 SUV AWD", SpawnCategory::RallySuv},
    {0x42DC813EB4C33611ULL, "kamacho", "Canis Kamacho", "FE V8 4x4 Off-Road", SpawnCategory::RallySuv},
};

inline constexpr std::size_t kSpawnCarCount = std::size(kSpawnCarCatalog);
static_assert(kSpawnCarCount <= 64U, "installed_addon_mask supports up to 64 catalog cars");

[[nodiscard]] constexpr bool is_spawn_car_visible(std::size_t catalog_idx,
                                                  std::uint64_t installed_addon_mask) noexcept {
    if (catalog_idx >= kSpawnCarCount) {
        return false;
    }
    const auto& car = kSpawnCarCatalog[catalog_idx];
    return !car.is_addon || ((installed_addon_mask & (1ULL << catalog_idx)) != 0ULL);
}

[[nodiscard]] constexpr std::size_t count_cars_in_category(
    SpawnCategory cat, std::uint64_t installed_addon_mask = ~0ULL) noexcept {
    std::size_t count = 0;
    for (std::size_t i = 0; i < kSpawnCarCount; ++i) {
        if (kSpawnCarCatalog[i].category == cat && is_spawn_car_visible(i, installed_addon_mask)) {
            ++count;
        }
    }
    return count;
}

[[nodiscard]] constexpr const SpawnCarDef* get_car_in_category(
    SpawnCategory cat, std::size_t idx, std::uint64_t installed_addon_mask = ~0ULL) noexcept {
    std::size_t seen = 0;
    for (std::size_t i = 0; i < kSpawnCarCount; ++i) {
        if (kSpawnCarCatalog[i].category == cat && is_spawn_car_visible(i, installed_addon_mask)) {
            if (seen == idx) {
                return &kSpawnCarCatalog[i];
            }
            ++seen;
        }
    }
    return nullptr;
}

[[nodiscard]] constexpr const SpawnCarDef* find_spawn_car_by_hash(std::uint64_t hash64) noexcept {
    if (hash64 == 0ULL) {
        return nullptr;
    }
    for (const auto& car : kSpawnCarCatalog) {
        if (car.model_hash64 == hash64) {
            return &car;
        }
    }
    return nullptr;
}

static_assert(kSpawnCarCount == 29U, "Expected 27 stock + 2 conditional add-on spawn cars");
static_assert(count_cars_in_category(SpawnCategory::Super, 0ULL) == 5U, "Super stock count mismatch");
static_assert(count_cars_in_category(SpawnCategory::Super, ~0ULL) == 6U, "Super + add-on count mismatch");
static_assert(count_cars_in_category(SpawnCategory::Sports, 0ULL) == 7U, "Sports stock count mismatch");
static_assert(count_cars_in_category(SpawnCategory::Sports, ~0ULL) == 8U, "Sports + add-on count mismatch");
static_assert(count_cars_in_category(SpawnCategory::Muscle, 0ULL) == 5U, "Muscle count mismatch");
static_assert(count_cars_in_category(SpawnCategory::Classics, 0ULL) == 5U, "Classics count mismatch");
static_assert(count_cars_in_category(SpawnCategory::RallySuv, 0ULL) == 5U, "RallySuv count mismatch");

} // namespace gta6sim::config
