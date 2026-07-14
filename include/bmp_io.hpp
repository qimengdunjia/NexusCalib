/**
 * @file bmp_io.hpp
 * @brief 轻量级 24 位 BMP 图像容器和读写绘制工具。
 * @details 避免核心标定流程依赖 OpenCV，仅实现 AprilTag 检测和诊断图所需能力。
 */

#ifndef BMP_IO_HPP
#define BMP_IO_HPP

#include <vector>
#include <string>
#include <fstream>
#include <iostream>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <cstdint>

/**
 * @brief 24 位 RGB 位图容器。
 * @details 像素按行优先 RGB 顺序存储，提供 BMP 读写、灰度转换和基础绘制能力。
 */
struct Bitmap {
    int width = 0;               // 图像宽度，单位像素。
    int height = 0;              // 图像高度，单位像素。
    std::vector<uint8_t> data;   // RGB 行优先像素数据。

    /** @brief 判断图像是否不含像素数据。 */
    bool empty() const { return data.empty(); }

    /**
     * @brief 读取 24 位 BMP 文件。
     * @param filename 输入文件路径。
     * @return 成功返回 true，格式或读取失败返回 false。
     */
    bool load(const std::string& filename) {
        std::ifstream file(filename, std::ios::binary);
        if (!file) return false;

        unsigned char header[54];
        if (!file.read(reinterpret_cast<char*>(header), 54)) return false;

        if (header[0] != 'B' || header[1] != 'M') return false;

        width = *(int*)&header[18];
        height = *(int*)&header[22];
        int dataPos = *(int*)&header[10];
        int imageSize = *(int*)&header[34];

        if (imageSize == 0) imageSize = width * height * 3;
        if (dataPos == 0) dataPos = 54;

        data.resize(imageSize);
        file.seekg(dataPos);
        file.read(reinterpret_cast<char*>(data.data()), imageSize);

        // BMP 存储通常是 BGR 且倒序 (bottom-up)，这里简单处理 BGR -> RGB
        // 且处理行填充 (padding)
        int padding = (4 - (width * 3) % 4) % 4;
        std::vector<uint8_t> rgb_data(width * height * 3);

        for (int y = 0; y < height; y++) {
             // BMP 实际上是上下颠倒的
            int bmp_y = height - 1 - y;
            int file_offset = bmp_y * (width * 3 + padding);

            for (int x = 0; x < width; x++) {
                int index = (y * width + x) * 3;
                int bmp_index = file_offset + x * 3;

                rgb_data[index] = data[bmp_index + 2];     // R
                rgb_data[index + 1] = data[bmp_index + 1]; // G
                rgb_data[index + 2] = data[bmp_index];     // B
            }
        }
        data = rgb_data;
        return true;
    }

    /**
     * @brief 将当前 RGB 数据保存为 24 位 BMP。
     * @param filename 输出文件路径。
     * @return 无返回值。
     */
    void save(const std::string& filename) const {
        if (width == 0 || height == 0) return;

        std::ofstream file(filename, std::ios::binary);
        unsigned char bmpPad[3] = {0, 0, 0};
        int padding = (4 - (width * 3) % 4) % 4;
        int filesize = 54 + (3 * width + padding) * height;

        unsigned char header[54] = {
            'B','M', 0,0,0,0, 0,0,0,0, 54,0,0,0,
            40,0,0,0, 0,0,0,0, 0,0,0,0, 1,0, 24,0
        };
        *(int*)&header[2] = filesize;
        *(int*)&header[18] = width;
        *(int*)&header[22] = height;
        *(int*)&header[34] = filesize - 54;

        file.write(reinterpret_cast<char*>(header), 54);

        for (int y = height - 1; y >= 0; y--) { // Bottom-up
            for (int x = 0; x < width; x++) {
                int idx = (y * width + x) * 3;
                unsigned char bgr[3] = { data[idx+2], data[idx+1], data[idx] };
                file.write(reinterpret_cast<char*>(bgr), 3);
            }
            file.write(reinterpret_cast<char*>(bmpPad), padding);
        }
    }

    /** @brief 转换为 AprilTag 检测使用的 8 位灰度图。 */
    std::vector<uint8_t> toGray() const {
        std::vector<uint8_t> gray(width * height);
        for (int i = 0; i < width * height; ++i) {
            // Y = 0.299R + 0.587G + 0.114B
            gray[i] = (uint8_t)(0.299 * data[i*3] + 0.587 * data[i*3+1] + 0.114 * data[i*3+2]);
        }
        return gray;
    }

    /** @brief 使用 Bresenham 算法绘制诊断线段。 */
    void drawLine(int x0, int y0, int x1, int y1, uint8_t r, uint8_t g, uint8_t b) {
        int dx = std::abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
        int dy = -std::abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
        int err = dx + dy, e2;
        while (true) {
            if (x0 >= 0 && x0 < width && y0 >= 0 && y0 < height) {
                int idx = (y0 * width + x0) * 3;
                data[idx] = r; data[idx+1] = g; data[idx+2] = b;
            }
            if (x0 == x1 && y0 == y1) break;
            e2 = 2 * err;
            if (e2 >= dy) { err += dy; x0 += sx; }
            if (e2 <= dx) { err += dx; y0 += sy; }
        }
    }

    /** @brief 绘制诊断圆周。 */
    void drawCircle(int xc, int yc, int radius, uint8_t r, uint8_t g, uint8_t b) {
        int x = 0, y = radius;
        int d = 3 - 2 * radius;
        auto plot = [&](int x, int y) {
            if (x >= 0 && x < width && y >= 0 && y < height) {
                int idx = (y * width + x) * 3;
                data[idx] = r; data[idx+1] = g; data[idx+2] = b;
            }
        };
        while (y >= x) {
            plot(xc+x, yc+y); plot(xc-x, yc+y); plot(xc+x, yc-y); plot(xc-x, yc-y);
            plot(xc+y, yc+x); plot(xc-y, yc+x); plot(xc+y, yc-x); plot(xc-y, yc-x);
            x++;
            if (d > 0) { y--; d = d + 4 * (x - y) + 10; }
            else d = d + 4 * x + 6;
        }
    }

    /** @brief 使用七段线段绘制 0 到 9 的诊断数字。 */
    void drawDigit(int x, int y, int digit, int size, uint8_t r, uint8_t g, uint8_t b) {
        if (digit < 0 || digit > 9) return;
        // 定义 7 段显示器的线段
        //    0
        //  5   1
        //    6
        //  4   2
        //    3
        bool segments[10][7] = {
            {1, 1, 1, 1, 1, 1, 0}, // 0
            {0, 1, 1, 0, 0, 0, 0}, // 1
            {1, 1, 0, 1, 1, 0, 1}, // 2
            {1, 1, 1, 1, 0, 0, 1}, // 3
            {0, 1, 1, 0, 0, 1, 1}, // 4
            {1, 0, 1, 1, 0, 1, 1}, // 5
            {1, 0, 1, 1, 1, 1, 1}, // 6
            {1, 1, 1, 0, 0, 0, 0}, // 7
            {1, 1, 1, 1, 1, 1, 1}, // 8
            {1, 1, 1, 1, 0, 1, 1}  // 9
        };

        int w = size;
        int h = size * 2;
        int pts[7][4] = {
            {x, y, x + w, y},             // 0
            {x + w, y, x + w, y + w},     // 1
            {x + w, y + w, x + w, y + h}, // 2
            {x + w, y + h, x, y + h},     // 3
            {x, y + h, x, y + w},         // 4
            {x, y + w, x, y},             // 5
            {x, y + w, x + w, y + w}      // 6
        };

        for (int i = 0; i < 7; ++i) {
            if (segments[digit][i]) {
                drawLine(pts[i][0], pts[i][1], pts[i][2], pts[i][3], r, g, b);
            }
        }
    }
};

#endif
