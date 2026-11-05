#pragma once
// Minimal JSON value for the renderer: parses the manager's /g1/navigation/state
// string and writes the view-bounds string. Output matches Python's
// json.dumps(ensure_ascii=False, separators=(',', ':')) for the types used here.
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace fusion_map_renderer {

// Python repr(float): shortest decimal that round-trips, always with '.' or exponent.
inline std::string python_float_repr(double value) {
  if (!std::isfinite(value)) throw std::invalid_argument("non-finite number cannot be written as JSON");
  if (value == 0) return std::signbit(value) ? "-0.0" : "0.0";
  char buffer[40];
  for (int precision = 1; precision <= 17; ++precision) {
    std::snprintf(buffer, sizeof buffer, "%.*e", precision - 1, value);
    if (std::strtod(buffer, nullptr) == value) break;
  }
  // buffer is d.ddde[+-]XX; re-layout as Python does (positional for 1e-4 <= |x| < 1e16).
  std::string text(buffer);
  const auto e = text.find('e');
  std::string mantissa = text.substr(0, e);
  const int exponent = std::atoi(text.c_str() + e + 1);
  const bool negative = mantissa[0] == '-';
  if (negative) mantissa.erase(0, 1);
  std::string digits;
  for (char c : mantissa) if (c != '.') digits += c;
  std::string out;
  if (exponent >= -5 && exponent < 16) {
    if (exponent >= 0) {
      if (static_cast<int>(digits.size()) <= exponent + 1) {
        out = digits + std::string(exponent + 1 - digits.size(), '0') + ".0";
      } else {
        out = digits.substr(0, exponent + 1) + "." + digits.substr(exponent + 1);
      }
    } else {
      out = "0." + std::string(-exponent - 1, '0') + digits;
    }
  } else {
    out = digits.substr(0, 1);
    if (digits.size() > 1) out += "." + digits.substr(1);
    char tail[16];
    std::snprintf(tail, sizeof tail, "e%c%02d", exponent < 0 ? '-' : '+', std::abs(exponent));
    out += tail;
  }
  return negative ? "-" + out : out;
}

class Json {
 public:
  enum class Type { Null, Bool, Int, Double, String, Array, Object };
  using Object = std::vector<std::pair<std::string, Json>>;
  using Array = std::vector<Json>;

  Json() = default;
  Json(std::nullptr_t) {}
  Json(bool v) : type_(Type::Bool), bool_(v) {}
  Json(int v) : type_(Type::Int), int_(v) {}
  Json(std::int64_t v) : type_(Type::Int), int_(v) {}
  Json(double v) : type_(Type::Double), double_(v) {}
  Json(const char* v) : type_(Type::String), string_(v) {}
  Json(std::string v) : type_(Type::String), string_(std::move(v)) {}
  static Json array() { Json j; j.type_ = Type::Array; return j; }
  static Json object() { Json j; j.type_ = Type::Object; return j; }

  Type type() const { return type_; }
  bool is_null() const { return type_ == Type::Null; }
  bool is_number() const { return type_ == Type::Int || type_ == Type::Double; }
  bool is_object() const { return type_ == Type::Object; }
  double number(double fallback = 0) const {
    return type_ == Type::Int ? static_cast<double>(int_) : type_ == Type::Double ? double_ : fallback;
  }
  std::int64_t integer(std::int64_t fallback = 0) const {
    return type_ == Type::Int ? int_ : type_ == Type::Double ? static_cast<std::int64_t>(double_) : fallback;
  }
  bool boolean(bool fallback = false) const { return type_ == Type::Bool ? bool_ : fallback; }
  const std::string& string() const { return string_; }
  const Array& items() const { return array_; }
  const Object& members() const { return object_; }

  // Returns a shared null for missing keys so chained lookups on absent state are safe.
  const Json& operator[](const std::string& key) const {
    static const Json null_value;
    if (type_ == Type::Object) for (const auto& m : object_) if (m.first == key) return m.second;
    return null_value;
  }
  Json& set(const std::string& key, Json value) {
    for (auto& m : object_) if (m.first == key) { m.second = std::move(value); return m.second; }
    object_.emplace_back(key, std::move(value));
    return object_.back().second;
  }
  void push(Json value) { array_.push_back(std::move(value)); }

  std::string dump() const { std::string out; write(out); return out; }
  static Json parse(const std::string& text) {
    std::size_t pos = 0;
    Json value = parse_value(text, pos, 0);
    skip(text, pos);
    if (pos != text.size()) throw std::invalid_argument("trailing JSON characters");
    return value;
  }

 private:
  static void skip(const std::string& s, std::size_t& p) {
    while (p < s.size() && (s[p] == ' ' || s[p] == '\n' || s[p] == '\t' || s[p] == '\r')) ++p;
  }
  static void write_string(std::string& out, const std::string& s) {
    out += '"';
    for (unsigned char c : s) {
      switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
          if (c < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", c); out += b; }
          else out += static_cast<char>(c);
      }
    }
    out += '"';
  }
  void write(std::string& out) const {
    switch (type_) {
      case Type::Null: out += "null"; break;
      case Type::Bool: out += bool_ ? "true" : "false"; break;
      case Type::Int: out += std::to_string(int_); break;
      case Type::Double: out += python_float_repr(double_); break;
      case Type::String: write_string(out, string_); break;
      case Type::Array: {
        out += '[';
        for (std::size_t i = 0; i < array_.size(); ++i) { if (i) out += ','; array_[i].write(out); }
        out += ']'; break;
      }
      case Type::Object: {
        out += '{';
        for (std::size_t i = 0; i < object_.size(); ++i) {
          if (i) out += ',';
          write_string(out, object_[i].first); out += ':'; object_[i].second.write(out);
        }
        out += '}'; break;
      }
    }
  }
  static Json parse_value(const std::string& s, std::size_t& p, int depth) {
    if (depth > 64) throw std::invalid_argument("JSON nesting too deep");
    skip(s, p);
    if (p >= s.size()) throw std::invalid_argument("unexpected end of JSON");
    const char c = s[p];
    if (c == '{') {
      Json j = object(); ++p; skip(s, p);
      if (p < s.size() && s[p] == '}') { ++p; return j; }
      for (;;) {
        skip(s, p);
        std::string key = parse_string(s, p);
        skip(s, p);
        if (p >= s.size() || s[p++] != ':') throw std::invalid_argument("expected ':'");
        j.set(key, parse_value(s, p, depth + 1));
        skip(s, p);
        if (p >= s.size()) throw std::invalid_argument("unterminated object");
        if (s[p] == ',') { ++p; continue; }
        if (s[p] == '}') { ++p; return j; }
        throw std::invalid_argument("expected ',' or '}'");
      }
    }
    if (c == '[') {
      Json j = array(); ++p; skip(s, p);
      if (p < s.size() && s[p] == ']') { ++p; return j; }
      for (;;) {
        j.push(parse_value(s, p, depth + 1));
        skip(s, p);
        if (p >= s.size()) throw std::invalid_argument("unterminated array");
        if (s[p] == ',') { ++p; continue; }
        if (s[p] == ']') { ++p; return j; }
        throw std::invalid_argument("expected ',' or ']'");
      }
    }
    if (c == '"') return Json(parse_string(s, p));
    if (s.compare(p, 4, "true") == 0) { p += 4; return Json(true); }
    if (s.compare(p, 5, "false") == 0) { p += 5; return Json(false); }
    if (s.compare(p, 4, "null") == 0) { p += 4; return Json(); }
    const std::size_t start = p;
    bool real = false;
    while (p < s.size() && (std::isdigit(static_cast<unsigned char>(s[p])) || s[p] == '-' || s[p] == '+' ||
                            s[p] == '.' || s[p] == 'e' || s[p] == 'E')) {
      if (s[p] == '.' || s[p] == 'e' || s[p] == 'E') real = true;
      ++p;
    }
    if (p == start) throw std::invalid_argument("invalid JSON value");
    const std::string number = s.substr(start, p - start);
    return real ? Json(std::strtod(number.c_str(), nullptr)) : Json(static_cast<std::int64_t>(std::strtoll(number.c_str(), nullptr, 10)));
  }
  static std::string parse_string(const std::string& s, std::size_t& p) {
    if (p >= s.size() || s[p] != '"') throw std::invalid_argument("expected string");
    ++p;
    std::string out;
    while (p < s.size() && s[p] != '"') {
      if (s[p] == '\\') {
        if (++p >= s.size()) break;
        switch (s[p]) {
          case 'n': out += '\n'; break;
          case 'r': out += '\r'; break;
          case 't': out += '\t'; break;
          case 'b': out += '\b'; break;
          case 'f': out += '\f'; break;
          case 'u': {
            if (p + 4 >= s.size()) throw std::invalid_argument("bad unicode escape");
            const unsigned code = static_cast<unsigned>(std::strtoul(s.substr(p + 1, 4).c_str(), nullptr, 16));
            p += 4;
            if (code < 0x80) out += static_cast<char>(code);
            else if (code < 0x800) { out += static_cast<char>(0xC0 | (code >> 6)); out += static_cast<char>(0x80 | (code & 0x3F)); }
            else { out += static_cast<char>(0xE0 | (code >> 12)); out += static_cast<char>(0x80 | ((code >> 6) & 0x3F)); out += static_cast<char>(0x80 | (code & 0x3F)); }
            break;
          }
          default: out += s[p];
        }
        ++p;
      } else {
        out += s[p++];
      }
    }
    if (p >= s.size()) throw std::invalid_argument("unterminated string");
    ++p;
    return out;
  }

  Type type_{Type::Null};
  bool bool_{false};
  std::int64_t int_{0};
  double double_{0};
  std::string string_;
  Array array_;
  Object object_;
};

}  // namespace fusion_map_renderer
