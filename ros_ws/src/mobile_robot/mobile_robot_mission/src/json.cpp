#include "mobile_robot_mission/json.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

namespace mobile_robot_mission
{

namespace
{
const Json & null_json()
{
  static const Json n;
  return n;
}

struct Parser
{
  const std::string & s;
  size_t i = 0;

  void ws()
  {
    while (i < s.size() && (s[i] == ' ' || s[i] == '\n' || s[i] == '\r' || s[i] == '\t')) {++i;}
  }
  [[noreturn]] void fail(const char * what)
  {
    throw std::runtime_error(std::string("JSON: ") + what + " at " + std::to_string(i));
  }
  bool lit(const char * w)
  {
    size_t n = std::strlen(w);
    if (s.compare(i, n, w) == 0) {
      i += n;
      return true;
    }
    return false;
  }
  static void utf8(std::string & out, unsigned cp)
  {
    if (cp < 0x80) {
      out += static_cast<char>(cp);
    } else if (cp < 0x800) {
      out += static_cast<char>(0xC0 | (cp >> 6));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    } else if (cp < 0x10000) {
      out += static_cast<char>(0xE0 | (cp >> 12));
      out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    } else {
      out += static_cast<char>(0xF0 | (cp >> 18));
      out += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
      out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    }
  }
  unsigned hex4()
  {
    if (i + 4 > s.size()) {fail("짧은 \\u");}
    unsigned v = static_cast<unsigned>(std::strtoul(s.substr(i, 4).c_str(), nullptr, 16));
    i += 4;
    return v;
  }
  std::string str()
  {
    if (s[i] != '"') {fail("문자열이 아님");}
    ++i;
    std::string out;
    while (i < s.size() && s[i] != '"') {
      char c = s[i++];
      if (c != '\\') {
        out += c;
        continue;
      }
      if (i >= s.size()) {fail("끝난 \\");}
      char e = s[i++];
      switch (e) {
        case '"': out += '"'; break;
        case '\\': out += '\\'; break;
        case '/': out += '/'; break;
        case 'b': out += '\b'; break;
        case 'f': out += '\f'; break;
        case 'n': out += '\n'; break;
        case 'r': out += '\r'; break;
        case 't': out += '\t'; break;
        case 'u': {
            unsigned cp = hex4();
            if (cp >= 0xD800 && cp < 0xDC00 && i + 6 <= s.size() && s[i] == '\\' && s[i + 1] == 'u') {
              i += 2;
              unsigned lo = hex4();
              cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
            }
            utf8(out, cp);
            break;
          }
        default: fail("모르는 \\");
      }
    }
    if (i >= s.size()) {fail("닫히지 않은 문자열");}
    ++i;
    return out;
  }
  Json value()
  {
    ws();
    if (i >= s.size()) {fail("값이 없음");}
    char c = s[i];
    if (c == '{') {
      ++i;
      Json o = Json::object();
      ws();
      if (s[i] == '}') {
        ++i;
        return o;
      }
      while (true) {
        ws();
        std::string k = str();
        ws();
        if (s[i] != ':') {fail(": 없음");}
        ++i;
        o.set(k, value());
        ws();
        if (s[i] == ',') {
          ++i;
          continue;
        }
        if (s[i] == '}') {
          ++i;
          return o;
        }
        fail(", 또는 } 없음");
      }
    }
    if (c == '[') {
      ++i;
      Json a = Json::array();
      ws();
      if (s[i] == ']') {
        ++i;
        return a;
      }
      while (true) {
        a.push(value());
        ws();
        if (s[i] == ',') {
          ++i;
          continue;
        }
        if (s[i] == ']') {
          ++i;
          return a;
        }
        fail(", 또는 ] 없음");
      }
    }
    if (c == '"') {return Json(str());}
    if (lit("true")) {return Json(true);}
    if (lit("false")) {return Json(false);}
    if (lit("null")) {return Json();}
    if (lit("NaN")) {return Json(std::nan(""));}
    if (lit("Infinity")) {return Json(HUGE_VAL);}
    if (lit("-Infinity")) {return Json(-HUGE_VAL);}
    size_t st = i;
    bool is_int = true;
    if (s[i] == '-') {++i;}
    while (i < s.size() && (std::isdigit(static_cast<unsigned char>(s[i])) || s[i] == '.' || s[i] == 'e' ||
      s[i] == 'E' || s[i] == '+' || s[i] == '-'))
    {
      if (s[i] == '.' || s[i] == 'e' || s[i] == 'E') {is_int = false;}
      ++i;
    }
    if (st == i) {fail("모르는 값");}
    std::string num = s.substr(st, i - st);
    if (is_int) {return Json(static_cast<int64_t>(std::strtoll(num.c_str(), nullptr, 10)));}
    return Json(std::strtod(num.c_str(), nullptr));
  }
};

void dump_str(std::string & out, const std::string & s)
{
  out += '"';
  for (unsigned char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      default:
        if (c < 0x20) {
          char b[8];
          std::snprintf(b, sizeof(b), "\\u%04x", c);
          out += b;
        } else {
          out += static_cast<char>(c);
        }
    }
  }
  out += '"';
}

void dump_to(std::string & out, const Json & j)
{
  switch (j.type()) {
    case Json::NUL: out += "null"; break;
    case Json::BOOL: out += j.b() ? "true" : "false"; break;
    case Json::NUM:
      if (j.is_int()) {
        out += std::to_string(static_cast<int64_t>(j.num()));
      } else {
        out += py_float(j.num());
      }
      break;
    case Json::STR: dump_str(out, j.str()); break;
    case Json::ARR:
      out += '[';
      for (size_t k = 0; k < j.arr().size(); ++k) {
        if (k) {out += ", ";}
        dump_to(out, j.arr()[k]);
      }
      out += ']';
      break;
    case Json::OBJ:
      out += '{';
      for (size_t k = 0; k < j.items().size(); ++k) {
        if (k) {out += ", ";}
        dump_str(out, j.items()[k].first);
        out += ": ";
        dump_to(out, j.items()[k].second);
      }
      out += '}';
      break;
  }
}
}  // namespace

bool Json::truthy() const
{
  switch (t_) {
    case NUL: return false;
    case BOOL: return b_;
    case NUM: return n_ != 0;
    case STR: return !s_.empty();
    case ARR: return !a_.empty();
    case OBJ: return !o_.empty();
  }
  return false;
}

bool Json::has(const std::string & k) const
{
  for (const auto & kv : o_) {
    if (kv.first == k) {return true;}
  }
  return false;
}

const Json & Json::get(const std::string & k) const
{
  if (t_ == OBJ) {
    for (const auto & kv : o_) {
      if (kv.first == k) {return kv.second;}
    }
  }
  return null_json();
}

Json & Json::set(const std::string & k, Json v)
{
  t_ = OBJ;
  for (auto & kv : o_) {
    if (kv.first == k) {
      kv.second = std::move(v);
      return kv.second;
    }
  }
  o_.emplace_back(k, std::move(v));
  return o_.back().second;
}

Json Json::parse(const std::string & text)
{
  Parser p{text};
  Json v = p.value();
  p.ws();
  if (p.i != text.size()) {p.fail("뒤에 남은 글자");}
  return v;
}

std::string Json::dump() const
{
  std::string out;
  dump_to(out, *this);
  return out;
}

bool Json::operator==(const Json & o) const
{
  if (t_ != o.t_) {return false;}
  switch (t_) {
    case NUL: return true;
    case BOOL: return b_ == o.b_;
    case NUM: return n_ == o.n_ || (std::isnan(n_) && std::isnan(o.n_));
    case STR: return s_ == o.s_;
    case ARR: return a_ == o.a_;
    case OBJ:
      if (o_.size() != o.o_.size()) {return false;}
      for (const auto & kv : o_) {
        if (!o.has(kv.first) || !(o.get(kv.first) == kv.second)) {return false;}
      }
      return true;
  }
  return false;
}

std::string py_float(double v)
{
  if (std::isnan(v)) {return "NaN";}
  if (std::isinf(v)) {return v > 0 ? "Infinity" : "-Infinity";}
  if (v == 0) {return std::signbit(v) ? "-0.0" : "0.0";}
  // 가장 짧은 자릿수로 다시 읽어도 같은 값
  char b[40];
  int prec = 1;
  for (; prec <= 17; ++prec) {
    std::snprintf(b, sizeof(b), "%.*e", prec - 1, v);
    if (std::strtod(b, nullptr) == v) {break;}
  }
  // b = d.ddde±XX → 숫자와 지수
  std::string m(b);
  size_t e = m.find('e');
  int exp = std::atoi(m.c_str() + e + 1);
  std::string digits;
  bool neg = m[0] == '-';
  for (size_t k = neg ? 1 : 0; k < e; ++k) {
    if (m[k] != '.') {digits += m[k];}
  }
  while (digits.size() > 1 && digits.back() == '0') {digits.pop_back();}
  std::string out = neg ? "-" : "";
  if (exp < -4 || exp >= 16) {                         // 파이썬 repr 의 과학 표기 기준
    out += digits.substr(0, 1);
    if (digits.size() > 1) {out += "." + digits.substr(1);}
    char eb[16];
    std::snprintf(eb, sizeof(eb), "e%c%02d", exp < 0 ? '-' : '+', std::abs(exp));
    return out + eb;
  }
  if (exp < 0) {
    out += "0." + std::string(-exp - 1, '0') + digits;
  } else if (static_cast<int>(digits.size()) <= exp + 1) {
    out += digits + std::string(exp + 1 - digits.size(), '0') + ".0";
  } else {
    out += digits.substr(0, exp + 1) + "." + digits.substr(exp + 1);
  }
  return out;
}

}  // namespace mobile_robot_mission
