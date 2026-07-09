#ifndef TEMPLATE_CACHE_H_
#define TEMPLATE_CACHE_H_

#include <string>
#include <unordered_map>
#include <vector>

namespace web_video_server {

class TemplateCache {
public:
  TemplateCache() = default;

  void load(const std::string& dir);

  std::string render(const std::string& name,
                     const std::unordered_map<std::string, std::string>& vars =
                         std::unordered_map<std::string, std::string>()) const;

  bool has(const std::string& name) const { return templates_.count(name) > 0; }

private:
  std::unordered_map<std::string, std::string> templates_;
};

}  // namespace web_video_server

#endif  // TEMPLATE_CACHE_H_
