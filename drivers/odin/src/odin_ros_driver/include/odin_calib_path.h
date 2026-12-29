// Resolve driver configuration relative to the running executable, including relocated builds.
/*
Copyright 2025 Manifold Tech Ltd.(www.manifoldtech.com.co)
Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at
   http://www.apache.org/licenses/LICENSE-2.0
Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
*/

#ifndef ODIN_CALIB_PATH_H
#define ODIN_CALIB_PATH_H

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <regex>
#include <stdexcept>
#include <string>

// Single source of truth for the calibration file location, shared by the
// writer (host_sdk_sample) and every reader (cloud_reprojection, pcd2depth).
// Header-only inline functions avoid multiple-definition across translation units.
namespace odin_ros_driver {

// Stop at the filesystem root even when the project or its sources have moved.
inline std::filesystem::path GetProjectRoot(const std::string& start) {
    auto root = std::filesystem::path(start);
    while (!std::filesystem::exists(root / "project_configuration.py")) {
        const auto parent = root.parent_path();
        if (parent.empty() || parent == root) {
            throw std::runtime_error("Project configuration root not found from " + start);
        }
        root = parent;
    }
    return root;
}

// Workspace data belongs to the running binary, regardless of cwd, underlays and build paths.
inline std::string GetOdinPackageDir() {
    const auto executable = std::filesystem::read_symlink("/proc/self/exe");
    return (GetProjectRoot(executable.parent_path().string()) / "drivers/odin/src/odin_ros_driver").string();
}

// Resolve the same local selector used by shell and Python entry points.
inline std::string GetProjectConfigDir(const std::string& start) {
    const auto root = GetProjectRoot(start);
    std::string aircraft = "simulation";
    const auto path = root / "config/aircraft.local.env";
    if (std::filesystem::exists(path) || std::filesystem::is_symlink(path)) {
        if (!std::filesystem::is_regular_file(path)) {
            throw std::runtime_error("Unreadable AIRCRAFT_ID selector: " + path.string());
        }
        std::ifstream selector(path);
        // A present selector must name exactly one profile, with optional matching quotes.
        const std::regex assignment(
            R"(^\s*(?:export[ \t]+)?AIRCRAFT_ID[ \t]*=[ \t]*(["']?)([A-Za-z0-9_-]+)\1\s*$)");
        std::smatch match;
        std::string line;
        aircraft.clear();
        while (std::getline(selector, line)) {
            line = line.substr(0, line.find('#'));
            if (line.find_first_not_of(" \t\r\n") == std::string::npos) continue;
            if (!aircraft.empty() || !std::regex_match(line, match, assignment)) {
                throw std::runtime_error("Expected one valid AIRCRAFT_ID assignment in " + path.string());
            }
            aircraft = match[2];
        }
        if (aircraft.empty() || selector.bad()) {
            throw std::runtime_error("Missing or unreadable AIRCRAFT_ID in " + path.string());
        }
    }
    const auto config = root / "config/aircraft" / aircraft;
    if (!std::filesystem::is_directory(config)) {
        throw std::runtime_error("Invalid aircraft configuration: " + config.string());
    }
    return config.string();
}

// Resolve the writable runtime directory that stores calib.yaml.
// Project launchers export ODIN_CALIB_DIR; direct binaries use the same selector.
inline std::string GetOdinRuntimeDir() {
    if (const char* custom = std::getenv("ODIN_CALIB_DIR")) {
        return std::string(custom);
    }
    return GetProjectConfigDir(std::filesystem::read_symlink("/proc/self/exe").string()) +
        "/odin/calibration";
}

// Canonical calib.yaml path shared by writer and all readers.
inline std::string GetOdinCalibFile() {
    return GetOdinRuntimeDir() + "/calib.yaml";
}

}  // namespace odin_ros_driver

#endif  // ODIN_CALIB_PATH_H
