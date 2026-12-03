
#include <yaml-cpp/yaml.h>
#include <rclcpp/rclcpp.hpp>

#include "unitree_lowlevel/lowlevel_controller.h"
#include <logger/CsvLogger.h>
#include <unitree_lowlevel/csv_log_path.hpp>

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);

  if (argc < 3) {
    std::cout << "Usage: " << argv[0] << " networkInterface configFile\n";
    rclcpp::shutdown();
    return -1;
  }

  std::cout << "WARNING: Make sure the robot is hung up or lying on the ground.\n"
            << "Press Enter to continue..." << std::endl;
  std::cin.ignore();

  const std::string configFile = argv[2];
  std::cout << "[unitree_lowlevel_node] Load config from " << configFile << std::endl;

  YAML::Node configNode = YAML::LoadFile(configFile);

  std::string log_path;
  // One file per run (data_<YYYYMMDD_HHMMSS>_<config stem>.csv) instead of a fixed data.csv that every
  // launch overwrote; see unitree_lowlevel/csv_log_path.hpp.
  log_path = unitree_lowlevel::makeRunCsvPath(
      legged_base::getEnv("WORKSPACE") + "/" + configNode["log_path"].as<std::string>(), configFile);
  std::cout << "[CsvLogger] this run will be saved to " << log_path << " (written when the node exits)"
            << std::endl;

  CsvLogger& csvLogger = CsvLogger::getInstance();
  csvLogger.setCsvPath(log_path);
  csvLogger.init();

  auto lowlevel_node = std::make_shared<LowLevelController>();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(lowlevel_node);

  lowlevel_node->start(configFile);

  exec.spin();

  rclcpp::shutdown();
  // Never overwrite an existing file (two runs started in the same second with the same config).
  log_path = unitree_lowlevel::uniqueCsvPath(log_path);
  csvLogger.setCsvPath(log_path);
  csvLogger.save();
  unitree_lowlevel::updateLatestCsvLink(log_path);
  return 0;
}
