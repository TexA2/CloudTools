#include <iostream>
#include <fstream>
#include <vector>
#include <filesystem>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/filter.h>
#include <pcl/PointIndices.h>

namespace fs = std::filesystem;

class Csv{
public:
    Csv(const std::string head);

    ~Csv() = default;

    void rgbToCsv(const std::string path);

    void mergeRgbIntensutyCsv(const std::string path);

    void recMergeRgbIntensutyCsv(const std::string path);

    void simpleCsv(const std::string path);

private:
    std::string _head;
};