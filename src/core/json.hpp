// Minimal dependency-free JSON DOM, parser, serializer and atomic file helpers.
#pragma once

#include <cctype>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <cstddef>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace fs = std::filesystem;

struct Json {
    using Array = std::vector<Json>;
    using Object = std::map<std::string, Json>;
    std::variant<std::nullptr_t, bool, double, std::string, Array, Object> v;

    Json() : v(nullptr) {}
    Json(std::nullptr_t) : v(nullptr) {}
    Json(bool b) : v(b) {}
    Json(int i) : v(static_cast<double>(i)) {}
    Json(int64_t i) : v(static_cast<double>(i)) {}
    Json(size_t i) : v(static_cast<double>(i)) {}
    Json(double d) : v(d) {}
    Json(const char* s) : v(std::string(s)) {}
    Json(std::string s) : v(std::move(s)) {}
    Json(Array a) : v(std::move(a)) {}
    Json(Object o) : v(std::move(o)) {}

    bool is_null() const {
        return std::holds_alternative<std::nullptr_t>(v);
    }
    bool is_bool() const {
        return std::holds_alternative<bool>(v);
    }
    bool is_num() const {
        return std::holds_alternative<double>(v);
    }
    bool is_str() const {
        return std::holds_alternative<std::string>(v);
    }
    bool is_arr() const {
        return std::holds_alternative<Array>(v);
    }
    bool is_obj() const {
        return std::holds_alternative<Object>(v);
    }

    bool b(bool def = false) const {
        auto p = std::get_if<bool>(&v);
        return p ? *p : def;
    }
    double n(double def = 0) const {
        auto p = std::get_if<double>(&v);
        return p ? *p : def;
    }
    const std::string& s() const {
        static const std::string empty;
        auto p = std::get_if<std::string>(&v);
        return p ? *p : empty;
    }
    const std::string& s(const std::string& def) const {
        auto p = std::get_if<std::string>(&v);
        return p ? *p : def;
    }
    const Array& a() const {
        static const Array empty;
        auto p = std::get_if<Array>(&v);
        return p ? *p : empty;
    }
    Array& a() {
        static Array empty;
        auto p = std::get_if<Array>(&v);
        return p ? *p : empty;
    }
    const Object& o() const {
        static const Object empty;
        auto p = std::get_if<Object>(&v);
        return p ? *p : empty;
    }
    Object& o() {
        static Object empty;
        auto p = std::get_if<Object>(&v);
        return p ? *p : empty;
    }
    bool has(const std::string& k) const {
        return is_obj() && o().count(k) != 0;
    }
    const Json& at(const std::string& k) const {
        static const Json null_value;
        if (!is_obj())
            return null_value;
        auto it = o().find(k);
        return it == o().end() ? null_value : it->second;
    }
    Json& operator[](const std::string& k) {
        if (!is_obj())
            v = Object{};
        return std::get<Object>(v)[k];
    }
    const Json& operator[](size_t i) const {
        static const Json null_value;
        if (!is_arr() || i >= a().size())
            return null_value;
        return a()[i];
    }
    void push_back(Json x) {
        if (!is_arr())
            v = Array{};
        std::get<Array>(v).push_back(std::move(x));
    }
};

std::string json_escape(const std::string& s);
std::string json_dump(const Json& j, int indent = 2, int precision = 15);
struct JsonParser {
    const std::string& s;
    size_t p = 0;

    explicit JsonParser(const std::string& text) : s(text) {}

    [[noreturn]] void err(const std::string& message) const {
        throw std::runtime_error("JSON parse error at byte " + std::to_string(p) + ": " + message);
    }
    void ws() {
        while (p < s.size() && std::isspace((unsigned char)s[p]))
            ++p;
    }
    char peek() {
        ws();
        return p < s.size() ? s[p] : '\0';
    }
    bool take(char c) {
        ws();
        if (p < s.size() && s[p] == c) {
            ++p;
            return true;
        }
        return false;
    }
    void expect(char c) {
        if (!take(c))
            err(std::string("expected '") + c + "'");
    }

    Json parse() {
        Json value = parse_value();
        ws();
        if (p != s.size())
            err("trailing characters");
        return value;
    }

    Json parse_value() {
        const char c = peek();
        if (c == '{')
            return parse_object();
        if (c == '[')
            return parse_array();
        if (c == '"')
            return Json(parse_string());
        if (c == 't') {
            parse_literal("true");
            return Json(true);
        }
        if (c == 'f') {
            parse_literal("false");
            return Json(false);
        }
        if (c == 'n') {
            parse_literal("null");
            return Json(nullptr);
        }
        if (c == '-' || (c >= '0' && c <= '9'))
            return parse_number();
        err("unexpected value");
    }

    void parse_literal(const char* text) {
        const size_t n = std::strlen(text);
        if (s.compare(p, n, text) != 0)
            err(std::string("expected ") + text);
        p += n;
    }

    Json parse_object() {
        expect('{');
        Json::Object object;
        if (take('}'))
            return Json(std::move(object));
        for (;;) {
            if (peek() != '"')
                err("expected object key");
            std::string key = parse_string();
            expect(':');
            Json value = parse_value();
            if (!object.emplace(std::move(key), std::move(value)).second)
                err("duplicate object key");
            if (take('}'))
                break;
            expect(',');
        }
        return Json(std::move(object));
    }

    Json parse_array() {
        expect('[');
        Json::Array array;
        if (take(']'))
            return Json(std::move(array));
        for (;;) {
            array.push_back(parse_value());
            if (take(']'))
                break;
            expect(',');
        }
        return Json(std::move(array));
    }

    static int hex_digit(char c) {
        if (c >= '0' && c <= '9')
            return c - '0';
        if (c >= 'a' && c <= 'f')
            return c - 'a' + 10;
        if (c >= 'A' && c <= 'F')
            return c - 'A' + 10;
        return -1;
    }

    static void append_utf8(std::string& out, uint32_t cp) {
        if (cp <= 0x7f) {
            out.push_back((char)cp);
        } else if (cp <= 0x7ff) {
            out.push_back((char)(0xc0 | (cp >> 6)));
            out.push_back((char)(0x80 | (cp & 0x3f)));
        } else if (cp <= 0xffff) {
            out.push_back((char)(0xe0 | (cp >> 12)));
            out.push_back((char)(0x80 | ((cp >> 6) & 0x3f)));
            out.push_back((char)(0x80 | (cp & 0x3f)));
        } else {
            out.push_back((char)(0xf0 | (cp >> 18)));
            out.push_back((char)(0x80 | ((cp >> 12) & 0x3f)));
            out.push_back((char)(0x80 | ((cp >> 6) & 0x3f)));
            out.push_back((char)(0x80 | (cp & 0x3f)));
        }
    }

    std::string parse_string() {
        expect('"');
        std::string out;
        while (p < s.size()) {
            char c = s[p++];
            if (c == '"')
                return out;
            if (c != '\\') {
                if ((unsigned char)c < 0x20)
                    err("control character in std::string");
                out.push_back(c);
                continue;
            }
            if (p >= s.size())
                err("bad escape");
            char e = s[p++];
            switch (e) {
                case '"':
                    out.push_back('"');
                    break;
                case '\\':
                    out.push_back('\\');
                    break;
                case '/':
                    out.push_back('/');
                    break;
                case 'b':
                    out.push_back('\b');
                    break;
                case 'f':
                    out.push_back('\f');
                    break;
                case 'n':
                    out.push_back('\n');
                    break;
                case 'r':
                    out.push_back('\r');
                    break;
                case 't':
                    out.push_back('\t');
                    break;
                case 'u': {
                    if (p + 4 > s.size())
                        err("short unicode escape");
                    uint32_t cp = 0;
                    for (int i = 0; i < 4; ++i) {
                        int d = hex_digit(s[p++]);
                        if (d < 0)
                            err("bad unicode escape");
                        cp = (cp << 4) | (uint32_t)d;
                    }
                    if (cp >= 0xd800 && cp <= 0xdbff && p + 6 <= s.size() && s[p] == '\\' &&
                        s[p + 1] == 'u') {
                        p += 2;
                        uint32_t low = 0;
                        for (int i = 0; i < 4; ++i) {
                            int d = hex_digit(s[p++]);
                            if (d < 0)
                                err("bad low surrogate");
                            low = (low << 4) | (uint32_t)d;
                        }
                        if (low < 0xdc00 || low > 0xdfff)
                            err("bad low surrogate");
                        cp = 0x10000 + ((cp - 0xd800) << 10) + (low - 0xdc00);
                    }
                    append_utf8(out, cp);
                    break;
                }
                default:
                    err("unknown escape");
            }
        }
        err("unterminated std::string");
    }

    Json parse_number() {
        ws();
        const size_t start = p;
        if (p < s.size() && s[p] == '-')
            ++p;
        if (p >= s.size())
            err("bad number");
        if (s[p] == '0') {
            ++p;
        } else if (s[p] >= '1' && s[p] <= '9') {
            while (p < s.size() && std::isdigit((unsigned char)s[p]))
                ++p;
        } else {
            err("bad number");
        }
        if (p < s.size() && s[p] == '.') {
            ++p;
            if (p >= s.size() || !std::isdigit((unsigned char)s[p]))
                err("bad fraction");
            while (p < s.size() && std::isdigit((unsigned char)s[p]))
                ++p;
        }
        if (p < s.size() && (s[p] == 'e' || s[p] == 'E')) {
            ++p;
            if (p < s.size() && (s[p] == '+' || s[p] == '-'))
                ++p;
            if (p >= s.size() || !std::isdigit((unsigned char)s[p]))
                err("bad exponent");
            while (p < s.size() && std::isdigit((unsigned char)s[p]))
                ++p;
        }
        const std::string token = s.substr(start, p - start);
        char* end = nullptr;
        double value = std::strtod(token.c_str(), &end);
        if (end != token.c_str() + token.size() || !std::isfinite(value))
            err("number out of range");
        return Json(value);
    }
};

Json parse_json_file(const std::string& fn);

// Write a file through a same-directory temporary file.  This keeps result and
// checkpoint files from being observed half-written if the process exits.
template <class Write> inline void write_file_atomic(const std::string& fn, Write write) {
    const auto parent = fs::path(fn).parent_path();
    if (!parent.empty())
        fs::create_directories(parent);
    const std::string tmp =
        fn + ".tmp." + std::to_string((long long)std::chrono::steady_clock::now().time_since_epoch().count());
    try {
        std::ofstream f(tmp, std::ios::binary);
        if (!f)
            throw std::runtime_error("cannot write " + tmp);
        write(f);
        f.close();
        if (!f)
            throw std::runtime_error("write failed " + tmp);
        std::error_code rename_error;
        fs::rename(tmp, fn, rename_error);
        if (rename_error && fs::exists(fn)) {
            // Some Windows filesystem implementations cannot replace an
            // existing destination with rename(). Keep the visible-file window
            // as small as possible and retry after removing the old file.
            std::error_code ignored;
            fs::remove(fn, ignored);
            fs::rename(tmp, fn);
        } else if (rename_error) {
            throw std::filesystem::filesystem_error("rename failed", tmp, fn, rename_error);
        }
    } catch (...) {
        std::error_code ignored;
        fs::remove(tmp, ignored);
        throw;
    }
}

inline void write_text_atomic(const std::string& fn, const std::string& data) {
    write_file_atomic(fn, [&](std::ostream& out) { out << data; });
}

std::string base64_encode(const std::string& in);
std::string base64_decode(const std::string& in);
