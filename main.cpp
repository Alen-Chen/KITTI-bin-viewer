#include <iostream>
#include <fstream>
#include <string>
#include <thread>
#include <chrono>

#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/visualization/pcl_visualizer.h>

int main(int argc, char** argv){
    if(argc < 2){
        std::cerr << "Usage: " << argv[0] << " <input.bin> [output.pcd]\n";
        return 1;
    }

    std::string bin_path = argv[1];
    std::string pcd_path;
    if(argc >= 3) pcd_path = argv[2];
    else {
        pcd_path = bin_path;
        // replace extension .bin with .pcd if present
        auto pos = pcd_path.rfind(".bin");
        if(pos != std::string::npos) pcd_path.replace(pos, 4, ".pcd");
        else pcd_path += ".pcd";
    }

    std::ifstream input(bin_path, std::ios::binary);
    if(!input){
        std::cerr << "Failed to open input file: " << bin_path << "\n";
        return 1;
    }

    input.seekg(0, std::ios::end);
    std::streamoff file_size = input.tellg();
    input.seekg(0, std::ios::beg);

    const std::size_t point_size = 4 * sizeof(float); // x, y, z, intensity
    if(file_size <= 0){
        std::cerr << "Input file is empty or inaccessible.\n";
        return 1;
    }

    if(file_size % point_size != 0){
        std::cerr << "Warning: file size is not a multiple of point size (" << point_size << ").\n";
    }

    std::size_t num_points = static_cast<std::size_t>(file_size) / point_size;

    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
    cloud->points.reserve(num_points);

    for(std::size_t i = 0; i < num_points; ++i){
        float x, y, z, intensity;
        input.read(reinterpret_cast<char*>(&x), sizeof(float));
        input.read(reinterpret_cast<char*>(&y), sizeof(float));
        input.read(reinterpret_cast<char*>(&z), sizeof(float));
        input.read(reinterpret_cast<char*>(&intensity), sizeof(float));
        if(!input) break;

        if(std::isnan(x) || std::isnan(y) || std::isnan(z)) continue;

        pcl::PointXYZI pt;
        pt.x = x; pt.y = y; pt.z = z; pt.intensity = intensity;
        cloud->points.push_back(pt);
    }

    cloud->width = static_cast<uint32_t>(cloud->points.size());
    cloud->height = 1;
    cloud->is_dense = false;

    std::cout << "Loaded " << cloud->points.size() << " points from " << bin_path << "\n";

    if(!pcd_path.empty()){
        if(pcl::io::savePCDFileBinary(pcd_path, *cloud) == 0)
            std::cout << "Saved " << cloud->points.size() << " points to " << pcd_path << "\n";
        else
            std::cerr << "Failed to save PCD to " << pcd_path << "\n";
    }

    pcl::visualization::PCLVisualizer viewer("KITTI bin viewer");
    viewer.setBackgroundColor(0.0, 0.0, 0.0);

    pcl::visualization::PointCloudColorHandlerGenericField<pcl::PointXYZI> color_handler(cloud, "intensity");
    viewer.addPointCloud<pcl::PointXYZI>(cloud, color_handler, "velodyne_cloud");
    viewer.setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "velodyne_cloud");

    viewer.addArrow(pcl::PointXYZ(1,0,0), pcl::PointXYZ(0,0,0), 1.0, 0.0, 0.0, false, "axis_x"); // red X
    viewer.addArrow(pcl::PointXYZ(0,1,0), pcl::PointXYZ(0,0,0), 0.0, 1.0, 0.0, false, "axis_y"); // green Y
    viewer.addArrow(pcl::PointXYZ(0,0,1), pcl::PointXYZ(0,0,0), 0.0, 0.0, 1.0, false, "axis_z"); // blue Z
    viewer.initCameraParameters();

    viewer.setCameraPosition(-5, 0.0, 2.0,
                            0.0, 0.0, 1.0,
                            0.2, 0.0, 1.0);

    pcl::visualization::Camera cam;
    viewer.getCameraParameters(cam);

    auto formatCamText = [&cam]() {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(3);
        oss << "Pos: [" << cam.pos[0] << ", " << cam.pos[1] << ", " << cam.pos[2] << "]\n";
        oss << "Focal: [" << cam.focal[0] << ", " << cam.focal[1] << ", " << cam.focal[2] << "]\n";
        oss << "Up: [" << cam.view[0] << ", " << cam.view[1] << ", " << cam.view[2] << "]";
        return oss.str();
    };

    std::string cam_text = formatCamText();
    viewer.addText(cam_text, 10, 10, 12, 1.0, 1.0, 1.0, "cam_position");

    pcl::visualization::Camera prev_cam = cam;

    while(!viewer.wasStopped()){
        viewer.spinOnce(100);

        // check for camera changes and update overlay
        viewer.getCameraParameters(cam);
        const float eps = 1e-3f;
        bool changed = false;
        for(int i = 0; i < 3; ++i){
            if(std::abs(cam.pos[i] - prev_cam.pos[i]) > eps ||
               std::abs(cam.focal[i] - prev_cam.focal[i]) > eps ||
               std::abs(cam.view[i] - prev_cam.view[i]) > eps){
                changed = true;
                break;
            }
        }
        if(changed){
            std::string new_text = formatCamText();
            viewer.removeShape("cam_position");
            viewer.addText(new_text, 10, 10, 12, 1.0, 1.0, 1.0, "cam_position");
            prev_cam = cam;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    return 0;
}
