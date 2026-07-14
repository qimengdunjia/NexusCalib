/**
 * @file main.cpp
 * @brief NexusCalib 命令行入口。
 * @details 解析配置路径及帮助/版本参数，初始化日志并驱动标定流水线。
 */

#include "common.hpp"
#include "file_io.hpp"
#include "pipeline.hpp"

#include <chrono>
#include <iostream>
#include <string>

#ifndef NEXUS_CALIB_VERSION
#define NEXUS_CALIB_VERSION "dev"
#endif

namespace {

/**
 * @brief 打印命令行帮助。
 * @param program_name 当前可执行文件名称。
 * @return 无返回值。
 */
void printHelp(const char* program_name) {
    std::cout << "NexusCalib 多传感器外参标定工具\n\n"
              << "用法:\n"
              << "  " << program_name << " --config <path>\n"
              << "  " << program_name << " <config_path>\n"
              << "  " << program_name << " --help\n"
              << "  " << program_name << " --version\n";
}

/**
 * @brief 解析命令行并返回配置路径。
 * @param argc 参数数量。
 * @param argv 参数数组。
 * @param config_path 输出配置路径。
 * @param should_exit 输出是否应在解析后直接退出。
 * @param exit_code 输出直接退出时的返回码。
 * @return 参数合法返回 true，否则返回 false。
 */
bool parseArguments(int argc,
                    char** argv,
                    std::string& config_path,
                    bool& should_exit,
                    int& exit_code) {
    config_path = "examples/config/vehicle_alpha.yaml";
    should_exit = false;
    exit_code = 0;

    if (argc == 1) return true;
    const std::string first = argv[1];
    if (first == "--help" || first == "-h") {
        printHelp(argv[0]);
        should_exit = true;
        return true;
    }
    if (first == "--version") {
        std::cout << "NexusCalib " << NEXUS_CALIB_VERSION << '\n';
        should_exit = true;
        return true;
    }
    if (first == "--config") {
        if (argc != 3) {
            std::cerr << "错误: --config 必须且只能跟一个配置路径。\n";
            exit_code = 2;
            return false;
        }
        config_path = argv[2];
        return true;
    }
    if (!first.empty() && first.front() == '-') {
        std::cerr << "错误: 不支持的参数 " << first << "。\n";
        exit_code = 2;
        return false;
    }
    if (argc != 2) {
        std::cerr << "错误: 位置参数模式只接受一个配置路径。\n";
        exit_code = 2;
        return false;
    }
    config_path = first;
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    std::string config_path;
    bool should_exit = false;
    int exit_code = 0;
    if (!parseArguments(argc, argv, config_path, should_exit, exit_code)) {
        printHelp(argv[0]);
        return exit_code;
    }
    if (should_exit) return exit_code;

    logging::Logger::initializeFromEnv();
    LOG_INFO() << "app=nexus_calib phase=start status=start config=" << config_path;

    Params params;
    if (!loadParameters(config_path, params)) {
        LOG_ERROR() << "app=nexus_calib phase=init status=failed reason=load_parameters";
        return 1;
    }
    params.print();

    CalibrationPipeline pipeline(params);
    const auto calibration_start = std::chrono::steady_clock::now();
    if (!pipeline.run()) {
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - calibration_start).count();
        LOG_ERROR() << "app=nexus_calib phase=pipeline status=failed reason=run_pipeline";
        LOG_INFO() << "app=nexus_calib phase=timing status=failed elapsed_ms=" << elapsed_ms;
        return 1;
    }

    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - calibration_start).count();
    LOG_SUCCESS() << "app=nexus_calib phase=done status=ok elapsed_ms=" << elapsed_ms;
    return 0;
}
