// Copyright 2025 Fictionlab sp. z o.o.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "ros_aruco_opencv/board_loader.hpp"

#include <numeric>
#include <fmt/compile.h>

#include "yaml-cpp/yaml.h"

namespace ros_aruco_opencv {
    static bool parse_board(const YAML::Node& desc, BoardDescription& out, std::string& err) {
        try {
            out.name = desc["name"].as<std::string>();
            out.frame_at_center = desc["frame_at_center"].as<bool>();
            out.markers_x = desc["markers_x"].as<int>();
            out.markers_y = desc["markers_y"].as<int>();
            out.marker_size = desc["marker_size"].as<double>();
            out.separation = desc["separation"].as<double>();

            // Optional independent x/y spacing for non-square (rectangular) boards.
            // If not given, fall back to the uniform 'separation' value so existing
            // boards keep working exactly as before.
            if (desc["separation_x"]) {
                out.separation_x = desc["separation_x"].as<double>();
            } else {
                out.separation_x = out.separation;
            }
            if (desc["separation_y"]) {
                out.separation_y = desc["separation_y"].as<double>();
            } else {
                out.separation_y = out.separation;
            }

            out.first_id = desc["first_id"].as<int>();
            return true;
        } catch (const YAML::Exception& e) {
            err = e.what();
            return false;
        }
    }

    static cv::Ptr<cv::aruco::Board> make_grid_board(const BoardDescription& bd, const cv::Ptr<cv::aruco::Dictionary>& dict) {
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
        std::vector<int> ids(bd.markers_x * bd.markers_y);
        std::iota(ids.begin(), ids.end(), bd.first_id);
        cv::Ptr<cv::aruco::Board> board = cv::makePtr<cv::aruco::GridBoard>(
            cv::Size(bd.markers_x, bd.markers_y), bd.marker_size, bd.separation, *dict, ids
        );
#else
        cv::Ptr<cv::aruco::Board> board = cv::aruco::GridBoard::create(
            bd.markers_x, bd.markers_y, bd.marker_size, bd.separation, dict, bd.first_id
        );
#endif
        if (!bd.frame_at_center) {
            return board;
        }
        const double offset_x = (bd.markers_x * (bd.marker_size + bd.separation) - bd.separation) / 2.0;
        const double offset_y = (bd.markers_y * (bd.marker_size + bd.separation) - bd.separation) / 2.0;
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
        auto obj_points = std::vector(board->getObjPoints());
#else
        auto obj_points = std::vector(board->objPoints);
#endif
        for (auto& obj : obj_points) {
            for (auto& point : obj) {
                point.x -= offset_x;
                point.y -= offset_y;
            }
        }
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
        return cv::makePtr<cv::aruco::Board>(obj_points, *dict, board->getIds());
#else
        return cv::aruco::Board::create(obj_points, dict, board->ids);
#endif
    }

    // New: builds a board where horizontal and vertical marker spacing differ
    // (e.g. the long, narrow rectangle of corner markers around a keyboard),
    // which cv::aruco::GridBoard cannot represent since it only takes one
    // 'separation' value for both axes. Each marker's 4 corners are placed
    // manually in a markers_x x markers_y grid using separation_x/separation_y.
    static cv::Ptr<cv::aruco::Board> make_rect_board(const BoardDescription& bd, const cv::Ptr<cv::aruco::Dictionary>& dict) {
        std::vector<std::vector<cv::Point3f>> obj_points;
        std::vector<int> ids;

        int id = bd.first_id;
        for (int row = 0; row < bd.markers_y; ++row) {
            for (int col = 0; col < bd.markers_x; ++col) {
                const double x0 = col * (bd.marker_size + bd.separation_x);
                const double y0 = row * (bd.marker_size + bd.separation_y);

                // Corner order: top-left, top-right, bottom-right, bottom-left
                // (matches OpenCV's documented marker corner convention; verify
                // against RViz once this is built and detecting real markers).
                std::vector<cv::Point3f> corners(4);
                corners[0] = cv::Point3f(x0, y0, 0.0f);
                corners[1] = cv::Point3f(x0 + bd.marker_size, y0, 0.0f);
                corners[2] = cv::Point3f(x0 + bd.marker_size, y0 + bd.marker_size, 0.0f);
                corners[3] = cv::Point3f(x0, y0 + bd.marker_size, 0.0f);

                obj_points.push_back(corners);
                ids.push_back(id);
                ++id;
            }
        }

        if (bd.frame_at_center) {
            const double offset_x = (bd.markers_x * (bd.marker_size + bd.separation_x) - bd.separation_x) / 2.0;
            const double offset_y = (bd.markers_y * (bd.marker_size + bd.separation_y) - bd.separation_y) / 2.0;
            for (auto& obj : obj_points) {
                for (auto& point : obj) {
                    point.x -= offset_x;
                    point.y -= offset_y;
                }
            }
        }

#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
        return cv::makePtr<cv::aruco::Board>(obj_points, *dict, ids);
#else
        return cv::aruco::Board::create(obj_points, dict, ids);
#endif
    }

    bool BoardLoader::load_from_file(
        const std::string& path,
        const cv::Ptr<cv::aruco::Dictionary>& dictionary,
        std::vector<std::pair<std::string, cv::Ptr<cv::aruco::Board>>>& out_boards,
        std::string& error_message
    ) {
        out_boards.clear();
        YAML::Node descriptions;
        try {
            descriptions = YAML::LoadFile(path);
        } catch (const YAML::Exception& e) {
            error_message = fmt::format("Failed to load board descriptions: {}", e.what());
            return false;
        }

        if (!descriptions.IsSequence()) {
            error_message = "Failed to load board descriptions: root node is not a sequence";
            return false;
        }

        for (const YAML::Node& desc : descriptions) {
            BoardDescription bd;
            if (std::string perr; !parse_board(desc, bd, perr)) {
                error_message = fmt::format("Failed to parse board: {}", perr);
                return false;
            }
            // Uniform spacing (existing boards) still uses the original GridBoard
            // path; only a board with different x/y spacing uses the new one.
            auto board = (bd.separation_x == bd.separation_y)
                ? make_grid_board(bd, dictionary)
                : make_rect_board(bd, dictionary);
            out_boards.push_back(std::make_pair(bd.name, board));
        }
        return true;
    }
}
