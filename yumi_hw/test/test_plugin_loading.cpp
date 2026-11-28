#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_loader.hpp"

TEST(YumiRapidSystemPlugin, IsExportedAndConstructible)
{
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
    "hardware_interface", "hardware_interface::SystemInterface");
  const std::vector<std::string> classes = loader.getDeclaredClasses();
  ASSERT_NE(std::find(classes.begin(), classes.end(), "yumi_hw/YumiRapidSystem"), classes.end());
  EXPECT_NO_THROW({
    auto system = loader.createSharedInstance("yumi_hw/YumiRapidSystem");
    EXPECT_NE(system, nullptr);
  });
}
