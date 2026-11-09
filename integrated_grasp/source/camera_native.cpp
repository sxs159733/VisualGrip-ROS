// Linux SDK helper: read-only camera connection/capture, binary result for Wine client.
#include "src/camera_device.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <cstdint>
int main(int argc, char** argv) {
    if (argc != 4) return 2;
    try {
        const auto s = capture_camera(argv[1], std::string(argv[2]) == "capture");
        nlohmann::json meta{{"connected",s.connected},{"model",s.model},{"serial",s.serial},
            {"firmware",s.firmware},{"error",s.error},{"image_width",s.image_width},
            {"image_height",s.image_height},{"cloud_width",s.cloud_width},{"cloud_height",s.cloud_height}};
        auto text = meta.dump();
        std::ofstream out(argv[3], std::ios::binary);
        const uint32_t header[]{0x31434756, uint32_t(text.size()), uint32_t(s.image_bgr.size()), uint32_t(s.cloud.size())};
        out.write(reinterpret_cast<const char*>(header), sizeof(header));
        out.write(text.data(), text.size());
        out.write(reinterpret_cast<const char*>(s.image_bgr.data()), s.image_bgr.size());
        for (const auto& p:s.cloud) {
            const double xyz[]{p.x,p.y,p.z};
            out.write(reinterpret_cast<const char*>(xyz),sizeof(xyz));
        }
        return out.good() ? 0 : 3;
    } catch(const std::exception& e) { return 4; }
}
