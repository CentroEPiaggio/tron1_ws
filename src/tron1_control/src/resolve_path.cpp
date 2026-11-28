#include <ament_index_cpp/get_package_share_directory.hpp>

#include "tron1_control/controller_base.hpp"

namespace tron1_control
{

std::string resolvePath(const std::string & path)
{
  const std::string scheme = "package://";
  if (path.rfind(scheme, 0) != 0) return path;
  const auto rest = path.substr(scheme.size());
  const auto slash = rest.find('/');
  return ament_index_cpp::get_package_share_directory(rest.substr(0, slash)) +
         (slash == std::string::npos ? "" : rest.substr(slash));
}

}  // namespace tron1_control
