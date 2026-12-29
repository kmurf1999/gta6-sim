#pragma once

#include <cmath>

namespace gta6sim::math {

inline constexpr float kPi = 3.14159265358979323846f;

template <typename T>
[[nodiscard]] constexpr T clamp(T value, T lo, T hi) noexcept {
    return (value < lo) ? lo : ((value > hi) ? hi : value);
}

[[nodiscard]] constexpr float lerp(float a, float b, float t) noexcept {
    return a + (b - a) * t;
}

[[nodiscard]] constexpr float deg_to_rad(float deg) noexcept {
    return deg * (kPi / 180.0f);
}

[[nodiscard]] constexpr float rad_to_deg(float rad) noexcept {
    return rad * (180.0f / kPi);
}

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    [[nodiscard]] constexpr Vec3 operator+(const Vec3& o) const noexcept {
        return {x + o.x, y + o.y, z + o.z};
    }

    [[nodiscard]] constexpr Vec3 operator-(const Vec3& o) const noexcept {
        return {x - o.x, y - o.y, z - o.z};
    }

    [[nodiscard]] constexpr Vec3 operator-() const noexcept {
        return {-x, -y, -z};
    }

    [[nodiscard]] constexpr Vec3 operator*(float s) const noexcept {
        return {x * s, y * s, z * s};
    }

    [[nodiscard]] constexpr Vec3 operator/(float s) const noexcept {
        const float inv = 1.0f / s;
        return {x * inv, y * inv, z * inv};
    }

    constexpr Vec3& operator+=(const Vec3& o) noexcept {
        x += o.x;
        y += o.y;
        z += o.z;
        return *this;
    }

    constexpr Vec3& operator-=(const Vec3& o) noexcept {
        x -= o.x;
        y -= o.y;
        z -= o.z;
        return *this;
    }

    constexpr Vec3& operator*=(float s) noexcept {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }

    constexpr Vec3& operator/=(float s) noexcept {
        const float inv = 1.0f / s;
        x *= inv;
        y *= inv;
        z *= inv;
        return *this;
    }

    [[nodiscard]] static constexpr float dot(const Vec3& a, const Vec3& b) noexcept {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    [[nodiscard]] constexpr float dot(const Vec3& o) const noexcept {
        return dot(*this, o);
    }

    [[nodiscard]] static constexpr Vec3 cross(const Vec3& a, const Vec3& b) noexcept {
        return {
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x,
        };
    }

    [[nodiscard]] constexpr Vec3 cross(const Vec3& o) const noexcept {
        return cross(*this, o);
    }

    [[nodiscard]] constexpr float length_sq() const noexcept {
        return x * x + y * y + z * z;
    }

    [[nodiscard]] float length() const noexcept {
        return std::sqrt(length_sq());
    }

    [[nodiscard]] Vec3 normalized() const noexcept {
        const float len_sq = length_sq();
        if (len_sq <= 1e-12f) {
            return {};
        }
        const float inv_len = 1.0f / std::sqrt(len_sq);
        return {x * inv_len, y * inv_len, z * inv_len};
    }
};

[[nodiscard]] constexpr Vec3 operator*(float s, const Vec3& v) noexcept {
    return v * s;
}

struct Quat {
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    [[nodiscard]] static constexpr Quat identity() noexcept {
        return {1.0f, 0.0f, 0.0f, 0.0f};
    }

    [[nodiscard]] static Quat from_axis_angle(const Vec3& axis, float angle_rad) noexcept {
        const float len_sq = axis.length_sq();
        if (len_sq <= 1e-12f) {
            return identity();
        }
        const Vec3 n = axis * (1.0f / std::sqrt(len_sq));
        const float half = 0.5f * angle_rad;
        const float s = std::sin(half);
        const float c = std::cos(half);
        return {c, n.x * s, n.y * s, n.z * s};
    }

    [[nodiscard]] constexpr float norm_sq() const noexcept {
        return w * w + x * x + y * y + z * z;
    }

    [[nodiscard]] float norm() const noexcept {
        return std::sqrt(norm_sq());
    }

    [[nodiscard]] Quat normalized() const noexcept {
        const float n_sq = norm_sq();
        if (n_sq <= 1e-12f) {
            return identity();
        }
        const float inv = 1.0f / std::sqrt(n_sq);
        return {w * inv, x * inv, y * inv, z * inv};
    }

    [[nodiscard]] constexpr Quat conjugate() const noexcept {
        return {w, -x, -y, -z};
    }

    [[nodiscard]] constexpr Quat operator*(const Quat& r) const noexcept {
        return {
            w * r.w - x * r.x - y * r.y - z * r.z,
            w * r.x + x * r.w + y * r.z - z * r.y,
            w * r.y - x * r.z + y * r.w + z * r.x,
            w * r.z + x * r.y - y * r.x + z * r.w,
        };
    }

    [[nodiscard]] constexpr Vec3 rotate(const Vec3& v) const noexcept {
        const Vec3 u{x, y, z};
        const Vec3 t = Vec3::cross(u, v) + v * w;
        return v + 2.0f * Vec3::cross(u, t);
    }

    /// Extracts local orthonormal basis in RAGE convention (X=right, Y=forward, Z=up).
    constexpr void basis(Vec3& right, Vec3& fwd, Vec3& up) const noexcept {
        right = rotate({1.0f, 0.0f, 0.0f});
        fwd = rotate({0.0f, 1.0f, 0.0f});
        up = rotate({0.0f, 0.0f, 1.0f});
    }
};

struct Mat3 {
    // Row-major 3x3 matrix: m[row * 3 + col]
    float m[9]{
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f,
    };

    [[nodiscard]] static constexpr Mat3 identity() noexcept {
        return {};
    }

    [[nodiscard]] static constexpr Mat3 from_quat(const Quat& q) noexcept {
        const float xx = q.x * q.x;
        const float yy = q.y * q.y;
        const float zz = q.z * q.z;
        const float xy = q.x * q.y;
        const float xz = q.x * q.z;
        const float yz = q.y * q.z;
        const float wx = q.w * q.x;
        const float wy = q.w * q.y;
        const float wz = q.w * q.z;

        return {{
            1.0f - 2.0f * (yy + zz), 2.0f * (xy - wz),        2.0f * (xz + wy),
            2.0f * (xy + wz),        1.0f - 2.0f * (xx + zz), 2.0f * (yz - wx),
            2.0f * (xz - wy),        2.0f * (yz + wx),        1.0f - 2.0f * (xx + yy),
        }};
    }

    [[nodiscard]] constexpr Vec3 mul(const Vec3& v) const noexcept {
        return {
            m[0] * v.x + m[1] * v.y + m[2] * v.z,
            m[3] * v.x + m[4] * v.y + m[5] * v.z,
            m[6] * v.x + m[7] * v.y + m[8] * v.z,
        };
    }

    [[nodiscard]] constexpr Vec3 operator*(const Vec3& v) const noexcept {
        return mul(v);
    }

    [[nodiscard]] constexpr Mat3 transposed() const noexcept {
        return {{
            m[0], m[3], m[6],
            m[1], m[4], m[7],
            m[2], m[5], m[8],
        }};
    }
};

} // namespace gta6sim::math
