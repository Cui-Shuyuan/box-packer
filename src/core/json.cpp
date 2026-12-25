#include "json.hpp"

#include <cctype>
#include <cstdlib>
#include <cstring>
#include <iterator>

using namespace std;

string json_escape(const string& s) {
    ostringstream o;
    o << '"';
    for (unsigned char c : s) {
        switch (c) {
            case '"':
                o << "\\\"";
                break;
            case '\\':
                o << "\\\\";
                break;
            case '\b':
                o << "\\b";
                break;
            case '\f':
                o << "\\f";
                break;
            case '\n':
                o << "\\n";
                break;
            case '\r':
                o << "\\r";
                break;
            case '\t':
                o << "\\t";
                break;
            default:
                if (c < 0x20)
                    o << "\\u" << hex << setw(4) << setfill('0') << (int)c << dec << setfill(' ');
                else
                    o << c;
        }
    }
    o << '"';
    return o.str();
}

static void json_dump_rec(ostringstream& o, const Json& j, int indent, int level, int precision) {
    auto pad = [&](int l) {
        if (indent > 0)
            o << string((size_t)l * indent, ' ');
    };
    if (j.is_null()) {
        o << "null";
        return;
    }
    if (j.is_bool()) {
        o << (j.b() ? "true" : "false");
        return;
    }
    if (j.is_num()) {
        double d = j.n();
        if (std::isfinite(d)) {
            if (d == 0)
                d = 0;
            o << setprecision(precision) << d;
        } else {
            o << "null";
        }
        return;
    }
    if (j.is_str()) {
        o << json_escape(j.s());
        return;
    }
    if (j.is_arr()) {
        o << "[";
        if (!j.a().empty() && indent > 0)
            o << '\n';
        for (size_t i = 0; i < j.a().size(); ++i) {
            if (indent > 0)
                pad(level + 1);
            json_dump_rec(o, j.a()[i], indent, level + 1, precision);
            if (i + 1 < j.a().size())
                o << ',';
            if (indent > 0)
                o << '\n';
        }
        if (indent > 0 && !j.a().empty())
            pad(level);
        o << "]";
        return;
    }
    o << "{";
    if (!j.o().empty() && indent > 0)
        o << '\n';
    size_t i = 0;
    for (const auto& [k, v] : j.o()) {
        if (indent > 0)
            pad(level + 1);
        o << json_escape(k) << (indent > 0 ? ": " : ":");
        json_dump_rec(o, v, indent, level + 1, precision);
        if (++i < j.o().size())
            o << ',';
        if (indent > 0)
            o << '\n';
    }
    if (indent > 0 && !j.o().empty())
        pad(level);
    o << "}";
}

string json_dump(const Json& j, int indent, int precision) {
    ostringstream o;
    json_dump_rec(o, j, indent, 0, precision);
    return o.str();
}

Json parse_json_file(const std::string& fn) {
    ifstream f(fn, ios::binary);
    if (!f)
        throw runtime_error("cannot open input file: " + fn);
    string text((istreambuf_iterator<char>(f)), {});
    return JsonParser(text).parse();
}

string base64_encode(const string& in) {
    static const char* table = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    string out;
    out.reserve(((in.size() + 2) / 3) * 4);
    size_t i = 0;
    for (; i + 2 < in.size(); i += 3) {
        const uint32_t a = (unsigned char)in[i];
        const uint32_t b = (unsigned char)in[i + 1];
        const uint32_t c = (unsigned char)in[i + 2];
        const uint32_t t = (a << 16) | (b << 8) | c;
        out.push_back(table[(t >> 18) & 63]);
        out.push_back(table[(t >> 12) & 63]);
        out.push_back(table[(t >> 6) & 63]);
        out.push_back(table[t & 63]);
    }
    if (i < in.size()) {
        const uint32_t a = (unsigned char)in[i];
        const uint32_t b = i + 1 < in.size() ? (unsigned char)in[i + 1] : 0;
        const uint32_t t = (a << 16) | (b << 8);
        out.push_back(table[(t >> 18) & 63]);
        out.push_back(table[(t >> 12) & 63]);
        out.push_back(i + 1 < in.size() ? table[(t >> 6) & 63] : '=');
        out.push_back('=');
    }
    return out;
}

string base64_decode(const string& in) {
    auto value = [](char c) -> int {
        if (c >= 'A' && c <= 'Z')
            return c - 'A';
        if (c >= 'a' && c <= 'z')
            return c - 'a' + 26;
        if (c >= '0' && c <= '9')
            return c - '0' + 52;
        if (c == '+')
            return 62;
        if (c == '/')
            return 63;
        return -1;
    };
    string out;
    uint32_t buffer = 0;
    int bits = 0;
    for (char c : in) {
        if (c == '=')
            break;
        const int x = value(c);
        if (x < 0)
            continue;
        buffer = (buffer << 6) | (uint32_t)x;
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out.push_back((char)((buffer >> bits) & 0xff));
        }
    }
    return out;
}
