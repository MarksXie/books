// =============================================================================
// 《从零构建具身智能》零第三方依赖轻量键值配置文件解析器
// 文件路径: companion_src/deploy_cpp/include/embodied/config_parser.hpp
//
// 支持语法:
//   - 井号 '#' 开头的整行注释与行尾内联注释
//   - key = value 键值对 (自动剥离首尾空白与可选双引号)
//   - 字符串、int64、double、bool 以及逗号分隔的 6 维 JointArray 数组解析
// =============================================================================

#ifndef EMBODIED_CONFIG_PARSER_HPP_
#define EMBODIED_CONFIG_PARSER_HPP_

#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "embodied/types.hpp"

namespace embodied {

class ConfigParser {
public:
    ConfigParser() = default;

    /// 从磁盘配置文件加载并解析全部键值对
    bool load_file(const std::string& filepath) {
        std::ifstream ifs(filepath);
        if (!ifs.is_open()) {
            return false;
        }
        std::ostringstream buffer;
        buffer << ifs.rdbuf();
        return load_string(buffer.str());
    }

    /// 从内存字符串直接加载并解析 (便于单元测试与嵌入式内置默认配置)
    bool load_string(const std::string& content) {
        entries_.clear();
        std::istringstream iss(content);
        std::string line;
        while (std::getline(iss, line)) {
            // 剥离 '#' 注释
            const std::size_t comment_pos = line.find('#');
            if (comment_pos != std::string::npos) {
                line.erase(comment_pos);
            }
            line = trim(line);
            if (line.empty()) {
                continue;
            }

            const std::size_t eq_pos = line.find('=');
            if (eq_pos == std::string::npos) {
                return false;  // 非空非注释行缺少 '=' 视为语法错误
            }

            std::string key = trim(line.substr(0, eq_pos));
            std::string val = strip_quotes(trim(line.substr(eq_pos + 1)));
            if (key.empty()) {
                return false;
            }
            entries_[key] = val;
        }
        return true;
    }

    /// 检查配置项是否存在
    bool has_key(const std::string& key) const {
        return entries_.find(key) != entries_.end();
    }

    /// 读取字符串配置项
    std::string get_string(const std::string& key,
                           const std::string& default_val = "") const {
        const auto it = entries_.find(key);
        return (it != entries_.end()) ? it->second : default_val;
    }

    /// 读取双精度浮点数配置项
    double get_double(const std::string& key, double default_val = 0.0) const {
        const auto it = entries_.find(key);
        if (it == entries_.end() || it->second.empty()) {
            return default_val;
        }
        char* end_ptr = nullptr;
        const double v = std::strtod(it->second.c_str(), &end_ptr);
        return (end_ptr != it->second.c_str()) ? v : default_val;
    }

    /// 读取 64 位有符号整数配置项
    std::int64_t get_int(const std::string& key, std::int64_t default_val = 0) const {
        const auto it = entries_.find(key);
        if (it == entries_.end() || it->second.empty()) {
            return default_val;
        }
        char* end_ptr = nullptr;
        const std::int64_t v = std::strtoll(it->second.c_str(), &end_ptr, 10);
        return (end_ptr != it->second.c_str()) ? v : default_val;
    }

    /// 读取布尔值配置项 (支持 true/false/1/0/yes/no)
    bool get_bool(const std::string& key, bool default_val = false) const {
        const auto it = entries_.find(key);
        if (it == entries_.end()) {
            return default_val;
        }
        std::string lower;
        lower.reserve(it->second.size());
        for (unsigned char ch : it->second) {
            lower.push_back(static_cast<char>(std::tolower(ch)));
        }
        if (lower == "true" || lower == "1" || lower == "yes" || lower == "on") {
            return true;
        }
        if (lower == "false" || lower == "0" || lower == "no" || lower == "off") {
            return false;
        }
        return default_val;
    }

    /// 解析逗号分隔的 6 维 JointArray 数组 (例如关节限位、最大速度、反归一化均值与标准差)
    bool get_joint_array(const std::string& key, JointArray& out_arr) const {
        const auto it = entries_.find(key);
        if (it == entries_.end()) {
            return false;
        }

        std::vector<double> parsed;
        parsed.reserve(kNumJoints);
        std::istringstream ss(it->second);
        std::string token;
        while (std::getline(ss, token, ',')) {
            const std::string clean = trim(token);
            if (clean.empty()) {
                return false;
            }
            char* end_ptr = nullptr;
            const double val = std::strtod(clean.c_str(), &end_ptr);
            if (end_ptr == clean.c_str() || *end_ptr != '\0') {
                return false;
            }
            parsed.push_back(val);
        }

        if (parsed.size() != kNumJoints) {
            return false;
        }
        for (std::size_t i = 0; i < kNumJoints; ++i) {
            out_arr[i] = parsed[i];
        }
        return true;
    }

    /// 带默认回退值的 6 维 JointArray 读取便捷函数
    JointArray get_joint_array_or(const std::string& key,
                                  const JointArray& default_arr) const {
        JointArray res = default_arr;
        if (!get_joint_array(key, res)) {
            return default_arr;
        }
        return res;
    }

private:
    static std::string trim(const std::string& s) {
        std::size_t start = 0;
        while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) {
            ++start;
        }
        std::size_t end = s.size();
        while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
            --end;
        }
        return s.substr(start, end - start);
    }

    static std::string strip_quotes(const std::string& s) {
        if (s.size() >= 2 &&
            ((s.front() == '"' && s.back() == '"') ||
             (s.front() == '\'' && s.back() == '\''))) {
            return s.substr(1, s.size() - 2);
        }
        return s;
    }

    std::unordered_map<std::string, std::string> entries_;
};

}  // namespace embodied

#endif  // EMBODIED_CONFIG_PARSER_HPP_
