// 最小 JSON 读取器：只支持本工程资料用到的语法，便于离线构建。
#pragma once

#include <cctype>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace json {

class Value {
public:
    enum class Kind { Null, Bool, Number, String, Array, Object };

    Value() = default;
    static Value make_null() { return Value(); }
    static Value make_bool(bool v) { Value x; x.kind_ = Kind::Bool; x.bool_ = v; return x; }
    static Value make_number(double v) { Value x; x.kind_ = Kind::Number; x.number_ = v; return x; }
    static Value make_string(std::string v) { Value x; x.kind_ = Kind::String; x.string_ = std::move(v); return x; }
    static Value make_array() { Value x; x.kind_ = Kind::Array; return x; }
    static Value make_object() { Value x; x.kind_ = Kind::Object; return x; }

    Kind kind() const { return kind_; }
    bool is_null() const { return kind_ == Kind::Null; }
    bool is_bool() const { return kind_ == Kind::Bool; }
    bool is_number() const { return kind_ == Kind::Number; }
    bool is_string() const { return kind_ == Kind::String; }
    bool is_array() const { return kind_ == Kind::Array; }
    bool is_object() const { return kind_ == Kind::Object; }

    bool as_bool() const {
        if (!is_bool()) throw std::runtime_error("JSON 字段不是布尔值");
        return bool_;
    }
    double as_number() const {
        if (!is_number()) throw std::runtime_error("JSON 字段不是数值");
        return number_;
    }
    int as_int() const {
        const double v = as_number();
        if (std::floor(v) != v) throw std::runtime_error("JSON 数值不是整数");
        return static_cast<int>(v);
    }
    const std::string& as_string() const {
        if (!is_string()) throw std::runtime_error("JSON 字段不是字符串");
        return string_;
    }
    const std::vector<Value>& as_array() const {
        if (!is_array()) throw std::runtime_error("JSON 字段不是数组");
        return array_;
    }
    const std::map<std::string, Value>& as_object() const {
        if (!is_object()) throw std::runtime_error("JSON 字段不是对象");
        return object_;
    }

    bool contains(const std::string& key) const {
        return is_object() && object_.find(key) != object_.end();
    }
    const Value& at(const std::string& key) const {
        if (!is_object()) throw std::runtime_error("JSON 字段不是对象");
        const auto it = object_.find(key);
        if (it == object_.end()) throw std::runtime_error("JSON 缺少字段: " + key);
        return it->second;
    }
    const Value* find(const std::string& key) const {
        if (!is_object()) return nullptr;
        const auto it = object_.find(key);
        return it == object_.end() ? nullptr : &it->second;
    }
    const Value& at(std::size_t index) const {
        if (!is_array() || index >= array_.size()) throw std::runtime_error("JSON 数组越界");
        return array_[index];
    }

    std::size_t size() const {
        if (is_array()) return array_.size();
        if (is_object()) return object_.size();
        return 0;
    }

    // 构造辅助
    void push(Value v) {
        if (kind_ == Kind::Null) kind_ = Kind::Array;
        if (kind_ != Kind::Array) throw std::runtime_error("JSON 不是数组");
        array_.push_back(std::move(v));
    }
    void set(const std::string& key, Value v) {
        if (kind_ == Kind::Null) kind_ = Kind::Object;
        if (kind_ != Kind::Object) throw std::runtime_error("JSON 不是对象");
        object_[key] = std::move(v);
    }

    // 读取便捷函数
    double number_or(const std::string& key, double fallback) const {
        const Value* v = find(key);
        return v && v->is_number() ? v->number_ : fallback;
    }
    std::string string_or(const std::string& key, const std::string& fallback) const {
        const Value* v = find(key);
        return v && v->is_string() ? v->string_ : fallback;
    }
    bool bool_or(const std::string& key, bool fallback) const {
        const Value* v = find(key);
        return v && v->is_bool() ? v->bool_ : fallback;
    }

private:
    Kind kind_ = Kind::Null;
    bool bool_ = false;
    double number_ = 0;
    std::string string_;
    std::vector<Value> array_;
    std::map<std::string, Value> object_;
};

Value parse(const std::string& text);
Value load_file(const std::string& path);

} // namespace json
