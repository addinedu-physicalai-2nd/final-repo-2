// 작은 JSON 도우미: 평평한 객체에서 값 꺼내기 + 문자열 이스케이프.
// ai_service 는 Python json.dumps 기본값(", " ": ")으로 보내므로 콜론 앞뒤 공백을 허용한다.
#pragma once

#include <cstdio>
#include <string>

namespace main_service
{

// "key" 뒤 콜론 다음 값이 시작하는 위치 (없으면 npos)
inline size_t json_value_pos(const std::string & js, const std::string & key)
{
  const std::string k = "\"" + key + "\"";
  size_t a = 0;
  while ((a = js.find(k, a)) != std::string::npos) {
    size_t p = a + k.size();
    while (p < js.size() && (js[p] == ' ' || js[p] == '\t' || js[p] == '\n' || js[p] == '\r')) {
      ++p;
    }
    if (p < js.size() && js[p] == ':') {
      ++p;
      while (p < js.size() && (js[p] == ' ' || js[p] == '\t' || js[p] == '\n' || js[p] == '\r')) {
        ++p;
      }
      return p;
    }
    a = p;
  }
  return std::string::npos;
}

// 문자열 값 (\uXXXX 는 UTF-8 로 바꿈, null·없음 → def)
inline std::string json_str(const std::string & js, const std::string & key, const std::string & def = "")
{
  size_t p = json_value_pos(js, key);
  if (p == std::string::npos || p >= js.size() || js[p] != '"') {
    return def;
  }
  std::string out;
  for (size_t i = p + 1; i < js.size(); ++i) {
    const char c = js[i];
    if (c == '"') {
      return out;
    }
    if (c != '\\' || i + 1 >= js.size()) {
      out += c;
      continue;
    }
    const char e = js[++i];
    switch (e) {
      case 'n': out += '\n'; break;
      case 't': out += '\t'; break;
      case 'r': out += '\r'; break;
      case 'b': out += '\b'; break;
      case 'f': out += '\f'; break;
      case 'u': {
          if (i + 4 >= js.size()) {
            return out;
          }
          unsigned cp = std::stoul(js.substr(i + 1, 4), nullptr, 16);
          i += 4;
          if (cp >= 0xD800 && cp <= 0xDBFF && i + 6 < js.size() && js[i + 1] == '\\' && js[i + 2] == 'u') {
            const unsigned lo = std::stoul(js.substr(i + 3, 4), nullptr, 16);
            cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
            i += 6;
          }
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
          break;
        }
      default: out += e;
    }
  }
  return out;
}

// 수 값 (null·없음·문자열 → def)
inline double json_num(const std::string & js, const std::string & key, double def = 0.0)
{
  const size_t p = json_value_pos(js, key);
  if (p == std::string::npos) {
    return def;
  }
  try {
    size_t used = 0;
    const double v = std::stod(js.substr(p, 32), &used);
    return used ? v : def;
  } catch (...) {
    return def;
  }
}

inline std::string json_esc(const std::string & s)
{
  std::string o = "\"";
  for (const unsigned char c : s) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\t': o += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          o += buf;
        } else {
          o += static_cast<char>(c);
        }
    }
  }
  return o + "\"";
}

}  // namespace main_service
