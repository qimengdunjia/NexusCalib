/**
 * @file file_utils.cpp
 * @brief 确定性文件枚举工具实现。
 * @details 为图像和点云输入提供统一的按文件名排序逻辑，避免依赖文件系统遍历顺序。
 */

#include "file_io.hpp"

#include <algorithm>
#include <filesystem>

std::vector<std::string> listFilesWithExtensionSorted(const std::string& directory,
                                                      const std::string& extension) {
    namespace fs = std::filesystem;
    std::vector<std::string> files;
    if (!fs::is_directory(directory)) return files;

    for (const auto& entry : fs::directory_iterator(directory)) {
        if (entry.is_regular_file() && entry.path().extension() == extension) {
            files.push_back(entry.path().string());
        }
    }
    std::sort(files.begin(), files.end());
    return files;
}
