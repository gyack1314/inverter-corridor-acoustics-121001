#include "json.hpp"

#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace json {
namespace {

struct Parser {
    const std::string& text;
    std::size_t pos = 0;

    [[noreturn]] void fail(const char* message) const {
        throw std::runtime_error(std::string("JSON 解析失败: ") + message + "（位置 " + std::to_string(pos) + "）");
    }

    void skip_space() {
        while (pos < text.size()) {
            const unsigned char ch = static_cast<unsigned char>(text[pos]);
            if (ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r') {
                ++pos;
            } else {
                break;
            }
        }
    }

    char peek() {
        skip_space();
        if (pos >= text.size()) fail("提前结束");
        return text[pos];
    }

    void expect(char ch) {
        if (peek() != ch) fail("字符不匹配");
        ++pos;
    }

    std::string parse_string() {
        expect('"');
        std::string out;
        while (pos < text.size()) {
            const char ch = text[pos++];
            if (ch == '"') return out;
            if (ch == '\\') {
                if (pos >= text.size()) fail("转义不完整");
                const char esc = text[pos++];
                switch (esc) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'b': out.push_back('\b'); break;
                case 'f': out.push_back('\f'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case 'u': {
                    if (pos + 4 > text.size()) fail("Unicode 转义不完整");
                    unsigned code = 0;
                    for (int i = 0; i < 4; ++i) {
                        const char h = text[pos++];
                        code <<= 4;
                        if (h >= '0' && h <= '9') code |= static_cast<unsigned>(h - '0');
                        else if (h >= 'a' && h <= 'f') code |= static_cast<unsigned>(h - 'a' + 10);
                        else if (h >= 'A' && h <= 'F') code |= static_cast<unsigned>(h - 'A' + 10);
                        else fail("Unicode 转义无效");
                    }
                    if (code < 0x80) {
                        out.push_back(static_cast<char>(code));
                    } else if (code < 0x800) {
                        out.push_back(static_cast<char>(0xC0 | (code >> 6)));
                        out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
                    } else {
                        out.push_back(static_cast<char>(0xE0 | (code >> 12)));
                        out.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
                        out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
                    }
                    break;
                }
                default: fail("未知转义");
                }
            } else {
                out.push_back(ch);
            }
        }
        fail("字符串未结束");
    }

    Value parse_value() {
        const char ch = peek();
        if (ch == '{') return parse_object();
        if (ch == '[') return parse_array();
        if (ch == '"') return Value::make_string(parse_string());
        if (ch == 't') {
            if (text.compare(pos, 4, "true") != 0) fail("true 无效");
            pos += 4;
            return Value::make_bool(true);
        }
        if (ch == 'f') {
            if (text.compare(pos, 5, "false") != 0) fail("false 无效");
            pos += 5;
            return Value::make_bool(false);
        }
        if (ch == 'n') {
            if (text.compare(pos, 4, "null") != 0) fail("null 无效");
            pos += 4;
            return Value::make_null();
        }
        return parse_number();
    }

    Value parse_number() {
        const std::size_t start = pos;
        if (pos < text.size() && (text[pos] == '-' || text[pos] == '+')) ++pos;
        bool digits = false;
        while (pos < text.size() && std::isdigit(static_cast<unsigned char>(text[pos]))) {
            ++pos;
            digits = true;
        }
        if (pos < text.size() && text[pos] == '.') {
            ++pos;
            while (pos < text.size() && std::isdigit(static_cast<unsigned char>(text[pos]))) {
                ++pos;
                digits = true;
            }
        }
        if (!digits) fail("数值无效");
        if (pos < text.size() && (text[pos] == 'e' || text[pos] == 'E')) {
            ++pos;
            if (pos < text.size() && (text[pos] == '-' || text[pos] == '+')) ++pos;
            while (pos < text.size() && std::isdigit(static_cast<unsigned char>(text[pos]))) ++pos;
        }
        errno = 0;
        char* end = nullptr;
        const double value = std::strtod(text.c_str() + start, &end);
        if (end != text.c_str() + pos || errno == ERANGE) fail("数值溢出");
        return Value::make_number(value);
    }

    Value parse_array() {
        expect('[');
        Value out = Value::make_array();
        if (peek() == ']') {
            ++pos;
            return out;
        }
        while (true) {
            out.push(parse_value());
            const char ch = peek();
            if (ch == ',') {
                ++pos;
                continue;
            }
            if (ch == ']') {
                ++pos;
                return out;
            }
            fail("数组分隔符无效");
        }
    }

    Value parse_object() {
        expect('{');
        Value out = Value::make_object();
        if (peek() == '}') {
            ++pos;
            return out;
        }
        while (true) {
            const std::string key = parse_string();
            expect(':');
            out.set(key, parse_value());
            const char ch = peek();
            if (ch == ',') {
                ++pos;
                continue;
            }
            if (ch == '}') {
                ++pos;
                return out;
            }
            fail("对象分隔符无效");
        }
    }
};

} // namespace

Value parse(const std::string& text) {
    Parser parser{text};
    Value value = parser.parse_value();
    parser.skip_space();
    if (parser.pos != text.size()) parser.fail("尾部残留内容");
    return value;
}

} // namespace json

namespace json {

Value load_file(const std::string& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("无法读取 JSON 文件: " + path);
    std::ostringstream buffer;
    buffer << input.rdbuf();
    return parse(buffer.str());
}

} // namespace json
