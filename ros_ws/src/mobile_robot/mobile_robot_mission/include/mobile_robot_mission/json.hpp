// 작은 JSON (12-14 C++ 전환 ⑤): 요청·손 화면(/person/wrists)·tray_seq·보정 파일·임무 기록이 모두 JSON.
// 파이썬 json 과 같게: 객체는 넣은 순서 유지, 출력은 json.dumps(ensure_ascii=False) 모양 (", " / ": ").
#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace mobile_robot_mission
{

class Json
{
public:
  enum Type { NUL, BOOL, NUM, STR, ARR, OBJ };
  Json() = default;
  Json(std::nullptr_t) {}
  Json(bool b) : t_(BOOL), b_(b) {}
  Json(int v) : t_(NUM), n_(v), is_int_(true) {}
  Json(int64_t v) : t_(NUM), n_(static_cast<double>(v)), is_int_(true) {}
  Json(double v) : t_(NUM), n_(v) {}
  Json(const char * s) : t_(STR), s_(s) {}
  Json(std::string s) : t_(STR), s_(std::move(s)) {}
  static Json array() {Json j; j.t_ = ARR; return j;}
  static Json object() {Json j; j.t_ = OBJ; return j;}
  static Json integer(int64_t v) {return Json(v);}

  Type type() const {return t_;}
  bool is_null() const {return t_ == NUL;}
  bool is_bool() const {return t_ == BOOL;}
  bool is_num() const {return t_ == NUM;}
  bool is_int() const {return t_ == NUM && is_int_;}
  bool is_str() const {return t_ == STR;}
  bool is_arr() const {return t_ == ARR;}
  bool is_obj() const {return t_ == OBJ;}

  bool b() const {return b_;}
  double num() const {return n_;}
  const std::string & str() const {return s_;}
  // 파이썬 bool(x)
  bool truthy() const;

  // 배열
  size_t size() const {return t_ == ARR ? a_.size() : t_ == OBJ ? o_.size() : 0;}
  const Json & operator[](size_t i) const {return a_.at(i);}
  Json & operator[](size_t i) {return a_.at(i);}
  void push(Json v) {t_ = ARR; a_.push_back(std::move(v));}
  const std::vector<Json> & arr() const {return a_;}
  std::vector<Json> & arr() {return a_;}

  // 객체 (넣은 순서)
  bool has(const std::string & k) const;
  const Json & get(const std::string & k) const;          // 없으면 null
  Json & set(const std::string & k, Json v);               // 있으면 덮어씀 (순서 유지)
  const std::vector<std::pair<std::string, Json>> & items() const {return o_;}
  const Json & operator[](const std::string & k) const {return get(k);}

  static Json parse(const std::string & text);             // 틀리면 std::runtime_error
  std::string dump() const;                                // json.dumps(ensure_ascii=False)

  bool operator==(const Json & o) const;

private:
  Type t_ = NUL;
  bool b_ = false;
  double n_ = 0;
  bool is_int_ = false;
  std::string s_;
  std::vector<Json> a_;
  std::vector<std::pair<std::string, Json>> o_;
};

// 파이썬 float repr (짧고 다시 읽으면 같은 값): 1.0, 0.1, 1e-05 …
std::string py_float(double v);

}  // namespace mobile_robot_mission
